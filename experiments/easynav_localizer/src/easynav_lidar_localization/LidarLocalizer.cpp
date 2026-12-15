#include "easynav_lidar_localization/LidarLocalizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "pcl/io/pcd_io.h"
#include "pcl/io/ply_io.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "easynav_common/Parameters.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "lidar_localization/core_c_api.h"
#include "tf2/exceptions.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer_interface.h"

namespace easynav
{
namespace lidar_localization
{

namespace
{

void toRowMajor(const Eigen::Isometry3d & pose, double out[16])
{
  const Eigen::Matrix4d m = pose.matrix();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      out[4 * r + c] = m(r, c);
    }
  }
}

Eigen::Isometry3d fromRowMajor(const double in[16])
{
  Eigen::Matrix4d m;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      m(r, c) = in[4 * r + c];
    }
  }
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  // Re-orthonormalize: the core works in float.
  pose.linear() = Eigen::Quaterniond(m.topLeftCorner<3, 3>()).normalized().toRotationMatrix();
  pose.translation() = m.topRightCorner<3, 1>();
  return pose;
}

bool endsWith(const std::string & s, const std::string & suffix)
{
  if (s.size() < suffix.size()) {
    return false;
  }
  std::string tail = s.substr(s.size() - suffix.size());
  std::transform(tail.begin(), tail.end(), tail.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return tail == suffix;
}

std::string frameOr(const std::string & value, const std::string & fallback)
{
  return value.empty() ? fallback : value;
}

}  // namespace

void LidarLocalizer::CoreDeleter::operator()(lidarloc_core * core) const
{
  lidarloc_destroy(core);
}

LidarLocalizer::LidarLocalizer() = default;

LidarLocalizer::~LidarLocalizer()
{
  if (global_search_.valid()) {
    global_search_.wait();  // it uses the core
  }
}

void LidarLocalizer::on_initialize()
{
  declare_and_read_parameters();

  auto node = get_node();
  const std::string prefix = node->get_node_base_interface()->get_fully_qualified_name() +
    std::string("/") + get_plugin_name();

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
  pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    prefix + "/pose", 10);
  // Per scan, as the node's /alignment_status (the same keys, for its benchmark tools).
  alignment_status_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "alignment_status", rclcpp::QoS(10).reliable().transient_local());
  initial_pose_sub_ = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&LidarLocalizer::initial_pose_callback, this, std::placeholders::_1));
}

void LidarLocalizer::declare_and_read_parameters()
{
  auto node = get_node();
  const std::string & p = get_plugin_name();
  auto param = [&](const std::string & name, auto default_value) {
      using T = decltype(default_value);
      easynav::declare_parameter_if_absent<T>(*node, p + "." + name, default_value);
      T value = default_value;
      node->get_parameter<T>(p + "." + name, value);
      return value;
    };

  sensor_ = param("sensor", std::string(""));
  base_frame_ = param("base_frame", std::string(""));
  use_odom_ = param("use_odom", true);
  publish_tf_ = param("publish_tf", true);
  transform_tolerance_ = param("transform_tolerance", 0.1);
  scan_min_range_ = param("scan_min_range", 1.0);
  scan_max_range_ = param("scan_max_range", 100.0);
  const auto covariance = param(
    "pose_covariance_diagonal",
    std::vector<double>(pose_covariance_diagonal_.begin(), pose_covariance_diagonal_.end()));
  if (covariance.size() == 6) {
    std::copy(covariance.begin(), covariance.end(), pose_covariance_diagonal_.begin());
  } else {
    RCLCPP_WARN(
      node->get_logger(), "%s.pose_covariance_diagonal needs 6 values; keeping the default",
      p.c_str());
  }

  // The registration (lidarloc_config). Its defaults are the core's, NDT_OMP.
  lidarloc_config config = lidarloc_default_config();
  const std::string method = param("registration_method", std::string(config.registration_method));
  config.registration_method = method.c_str();  // copied by lidarloc_create
  config.ndt_resolution = param("ndt_resolution", config.ndt_resolution);
  config.ndt_step_size = param("ndt_step_size", config.ndt_step_size);
  config.ndt_max_iterations = param("ndt_max_iterations", config.ndt_max_iterations);
  config.ndt_num_threads = param("ndt_num_threads", config.ndt_num_threads);
  config.transform_epsilon = param("transform_epsilon", config.transform_epsilon);
  config.gicp_max_correspondence_distance =
    param("gicp_max_correspondence_distance", config.gicp_max_correspondence_distance);
  config.voxel_leaf_size = param("voxel_leaf_size", config.voxel_leaf_size);
  config.filter_scan = param("enable_scan_voxel_filter", config.filter_scan != 0) ? 1 : 0;
  config.enable_local_map_crop =
    param("enable_local_map_crop", config.enable_local_map_crop != 0) ? 1 : 0;
  config.local_map_radius = param("local_map_radius", config.local_map_radius);
  config.local_map_update_distance =
    param("local_map_update_distance", config.local_map_update_distance);
  config.local_map_async_rebuild =
    param("local_map_async_rebuild", config.local_map_async_rebuild != 0) ? 1 : 0;
  config.scan_max_range = scan_max_range_;

  char error[256] = {0};
  core_.reset(lidarloc_create(&config, error, sizeof error));
  if (!core_) {
    throw std::runtime_error(std::string("LidarLocalizer: lidarloc_create failed: ") + error);
  }

  // The measurement gate and the tracking (lidarloc_tracking).
  lidarloc_tracking tracking = lidarloc_default_tracking();
  tracking.score_threshold = param("score_threshold", tracking.score_threshold);
  // As the node's reject_above_score_threshold: false accepts any converged scan.
  if (!param("reject_above_score_threshold", true)) {
    tracking.score_threshold = std::numeric_limits<double>::max();
  }
  tracking.min_inlier_ratio = param("min_inlier_ratio", tracking.min_inlier_ratio);
  tracking.enable_seed_correction_guard =
    param("enable_seed_correction_guard", tracking.enable_seed_correction_guard != 0) ? 1 : 0;
  tracking.seed_correction_guard_translation_m =
    param("seed_correction_guard_translation_m", tracking.seed_correction_guard_translation_m);
  tracking.seed_correction_guard_yaw_deg =
    param("seed_correction_guard_yaw_deg", tracking.seed_correction_guard_yaw_deg);
  tracking.enable_recovery_retry_from_last_pose = param(
    "enable_recovery_retry_from_last_pose",
    tracking.enable_recovery_retry_from_last_pose != 0) ? 1 : 0;
  tracking.predict_pose_from_previous_delta = param(
    "predict_pose_from_previous_delta", tracking.predict_pose_from_previous_delta != 0) ? 1 : 0;
  tracking.scan_period_sec = param("scan_period", tracking.scan_period_sec);
  if (lidarloc_set_tracking(core_.get(), &tracking) != 0) {
    throw std::runtime_error("LidarLocalizer: invalid tracking parameters");
  }

  const std::string map_path = param("map_path", std::string(""));
  if (map_path.empty()) {
    throw std::runtime_error("LidarLocalizer: " + p + ".map_path is not set");
  }
  if (!load_map(map_path)) {
    throw std::runtime_error("LidarLocalizer: cannot load the map " + map_path);
  }

  // Global localization (lidarloc_global_localize: 3D-BBS over the whole map, each candidate
  // refined by the registration) while there is no pose.
  global_localization_ = param("global_localization.enable", false);
  global_retry_interval_sec_ =
    param("global_localization.retry_interval_sec", global_retry_interval_sec_);
  global_config_ = std::make_shared<lidarloc_global_config>(lidarloc_default_global_config());
  auto & g = *global_config_;
  g.map_leaf_m = param("global_localization.map_leaf_m", g.map_leaf_m);
  g.min_level_res_m = param("global_localization.min_level_res_m", g.min_level_res_m);
  g.max_level = param("global_localization.max_level", g.max_level);
  g.scan_min_range_m = param("global_localization.scan_min_range_m", g.scan_min_range_m);
  g.scan_max_range_m = param("global_localization.scan_max_range_m", g.scan_max_range_m);
  g.scan_leaf_m = param("global_localization.scan_leaf_m", g.scan_leaf_m);
  g.top_k = param("global_localization.top_k", g.top_k);
  g.timeout_ms = param("global_localization.timeout_ms", g.timeout_ms);
  g.num_threads = param("global_localization.num_threads", g.num_threads);
  g.max_tilt_rad = param("global_localization.max_tilt_rad", g.max_tilt_rad);
  g.min_fitness_ratio = param("global_localization.min_fitness_ratio", g.min_fitness_ratio);

  if (param("set_initial_pose", false)) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(
      param("initial_pose_x", 0.0), param("initial_pose_y", 0.0), param("initial_pose_z", 0.0));
    const Eigen::Quaterniond q(
      param("initial_pose_qw", 1.0), param("initial_pose_qx", 0.0),
      param("initial_pose_qy", 0.0), param("initial_pose_qz", 0.0));
    pose.linear() = q.normalized().toRotationMatrix();
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_initial_pose_ = std::make_pair(pose, node->now());
  }
}

bool LidarLocalizer::load_map(const std::string & path)
{
  auto logger = get_node()->get_logger();
  pcl::PointCloud<pcl::PointXYZ> cloud;
  int status = -1;
  if (endsWith(path, ".pcd")) {
    status = pcl::io::loadPCDFile(path, cloud);
  } else if (endsWith(path, ".ply")) {
    status = pcl::io::loadPLYFile(path, cloud);
  } else {
    RCLCPP_ERROR(logger, "LidarLocalizer: the map must be a .pcd or .ply file: %s", path.c_str());
    return false;
  }
  if (status != 0) {
    return false;
  }
  std::vector<float> xyz;
  xyz.reserve(cloud.size() * 3);
  for (const auto & pt : cloud) {
    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
      xyz.insert(xyz.end(), {pt.x, pt.y, pt.z});
    }
  }
  if (xyz.empty() || lidarloc_set_map(core_.get(), xyz.data(), xyz.size() / 3) != 0) {
    RCLCPP_ERROR(logger, "LidarLocalizer: the map %s has no usable points", path.c_str());
    return false;
  }
  RCLCPP_INFO(
    logger, "LidarLocalizer: loaded %zu map points from %s", xyz.size() / 3, path.c_str());
  return true;
}

void LidarLocalizer::on_last_known_pose(
  const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
{
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (pending_initial_pose_) {
      return;  // set_initial_pose was given: it wins
    }
  }
  Eigen::Isometry3d map_to_base;
  tf2::fromMsg(pose.pose.pose, map_to_base);
  RCLCPP_INFO(
    get_node()->get_logger(), "LidarLocalizer: starting from the last known pose (%.3f, %.3f)",
    map_to_base.translation().x(), map_to_base.translation().y());
  std::lock_guard<std::mutex> lock(pending_mutex_);
  pending_initial_pose_ = std::make_pair(map_to_base, rclcpp::Time(pose.header.stamp));
}

void LidarLocalizer::initial_pose_callback(
  geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg)
{
  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != tf_info.map_frame) {
    RCLCPP_WARN(
      get_node()->get_logger(), "LidarLocalizer: ignoring an initial pose in frame %s (not %s)",
      msg->header.frame_id.c_str(), tf_info.map_frame.c_str());
    return;
  }
  Eigen::Isometry3d map_to_base;
  tf2::fromMsg(msg->pose.pose, map_to_base);
  std::lock_guard<std::mutex> lock(pending_mutex_);
  pending_initial_pose_ = std::make_pair(map_to_base, rclcpp::Time(msg->header.stamp));
}

void LidarLocalizer::set_initial_pose(
  const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp)
{
  std::lock_guard<std::mutex> lock(pending_mutex_);
  pending_initial_pose_ = std::make_pair(map_to_base, stamp);
}

void LidarLocalizer::apply_pending_initial_pose()
{
  if (global_search_.valid()) {
    return;  // the search holds the core; the pose is applied once it is done
  }
  std::optional<std::pair<Eigen::Isometry3d, rclcpp::Time>> pending;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending.swap(pending_initial_pose_);
  }
  if (!pending) {
    return;
  }
  const auto & [map_to_base, stamp] = *pending;
  double pose[16];
  toRowMajor(map_to_base, pose);
  lidarloc_set_initial_pose(core_.get(), pose, stamp.seconds());

  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  const std::string base = frameOr(base_frame_, tf_info.robot_footprint_frame);
  // At the pose's time (a global search's scan may be seconds old), else the latest.
  const auto odom_to_base =
    use_odom_ ? lookup(tf_info.odom_frame, base, stamp) : std::nullopt;

  std::lock_guard<std::mutex> lock(state_mutex_);
  localized_ = true;
  map_to_base_ = map_to_base;
  pose_stamp_ = stamp;
  have_odom_anchor_ = odom_to_base.has_value();
  if (have_odom_anchor_) {
    map_to_odom_ = map_to_base * odom_to_base->inverse();
  }
  RCLCPP_INFO(
    get_node()->get_logger(), "LidarLocalizer: initial pose (%.3f, %.3f, %.3f)%s",
    map_to_base.translation().x(), map_to_base.translation().y(), map_to_base.translation().z(),
    have_odom_anchor_ ? "" : ", without odometry");
}

std::optional<Eigen::Isometry3d> LidarLocalizer::lookup(
  const std::string & target, const std::string & source, const rclcpp::Time & stamp) const
{
  if (target == source) {
    return Eigen::Isometry3d::Identity();
  }
  auto * buffer = RTTFBuffer::getInstance();
  const tf2::TimePoint time = stamp.nanoseconds() == 0 ?
    tf2::TimePointZero : tf2_ros::fromRclcpp(stamp);
  try {
    return tf2::transformToEigen(
      buffer->lookupTransform(target, source, time, tf2::durationFromSec(0.0)));
  } catch (const tf2::TransformException &) {
  }
  if (time != tf2::TimePointZero) {
    try {  // not yet at the scan's time: the latest
      return tf2::transformToEigen(
        buffer->lookupTransform(target, source, tf2::TimePointZero, tf2::durationFromSec(0.0)));
    } catch (const tf2::TransformException &) {
    }
  }
  return std::nullopt;
}

std::optional<LidarLocalizer::ScanInput> LidarLocalizer::take_new_scan(const NavState & nav_state)
{
  PointPerceptions perceptions;
  if (!sensor_.empty()) {
    perceptions = nav_state.get_to_vector<PointPerception>(sensor_);
  } else {
    perceptions = nav_state.get_no_group<PointPerception>();
    if (nav_state.has_group(std::string(PointPerception::default_group_))) {
      const auto grouped =
        nav_state.get_group<PointPerception>(std::string(PointPerception::default_group_));
      perceptions.insert(perceptions.end(), grouped.begin(), grouped.end());
    }
  }

  std::shared_ptr<PointPerception> newest;
  for (const auto & perception : perceptions) {
    if (perception && perception->valid &&
      (!newest || perception->stamp.nanoseconds() > newest->stamp.nanoseconds()))
    {
      newest = perception;
    }
  }
  if (!newest || newest->stamp.nanoseconds() <= last_scan_ns_) {
    return std::nullopt;
  }

  const PointPerception copy(*newest);  // under the perception's lock
  last_scan_ns_ = copy.stamp.nanoseconds();

  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  const std::string base = frameOr(base_frame_, tf_info.robot_footprint_frame);
  // The sensor's mounting: rigid, so the latest transform.
  const auto base_to_sensor = lookup(base, copy.frame_id, rclcpp::Time());
  if (!base_to_sensor) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "LidarLocalizer: no transform %s -> %s", base.c_str(), copy.frame_id.c_str());
    return std::nullopt;
  }
  const Eigen::Isometry3f t = base_to_sensor->cast<float>();
  const float min_sq = static_cast<float>(scan_min_range_ * scan_min_range_);
  const float max_sq = static_cast<float>(scan_max_range_ * scan_max_range_);

  ScanInput scan;
  scan.stamp = copy.stamp;
  scan.frame_id = copy.frame_id;
  scan.xyz.reserve(copy.data.size() * 3);
  for (const auto & pt : copy.data) {
    const Eigen::Vector3f p(pt.x, pt.y, pt.z);
    if (!p.allFinite()) {
      continue;
    }
    const float range_sq = p.squaredNorm();
    if (range_sq < min_sq || range_sq > max_sq) {
      continue;
    }
    const Eigen::Vector3f q = t * p;
    scan.xyz.insert(scan.xyz.end(), {q.x(), q.y(), q.z()});
  }
  if (scan.xyz.empty()) {
    return std::nullopt;
  }
  return scan;
}

void LidarLocalizer::global_localization_step(const ScanInput * scan)
{
  if (global_search_.valid()) {
    if (global_search_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    const GlobalSearchResult result = global_search_.get();
    last_global_reason_ = result.reason;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "LidarLocalizer: global localization %s (%s) at (%.2f, %.2f), fitness %.3f, %.0f ms",
      result.found ? "found a pose" : "found none", result.reason.c_str(),
      result.pose.translation().x(), result.pose.translation().y(), result.fitness,
      result.total_ms);
    bool pending = false;
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      pending = pending_initial_pose_.has_value();  // an operator's pose wins
    }
    if (result.found && !pending) {
      set_initial_pose(result.pose, result.stamp);
    }
    apply_pending_initial_pose();
    return;
  }
  if (!scan) {
    return;
  }
  const int64_t now_ns = scan->stamp.nanoseconds();
  if (last_global_attempt_ns_ != 0 &&
    now_ns - last_global_attempt_ns_ < static_cast<int64_t>(global_retry_interval_sec_ * 1e9))
  {
    return;
  }
  last_global_attempt_ns_ = now_ns;
  RCLCPP_INFO(
    get_node()->get_logger(), "LidarLocalizer: global localization on a %zu point scan",
    scan->xyz.size() / 3);
  global_search_ = std::async(
    std::launch::async,
    [core = core_.get(), config = *global_config_, xyz = scan->xyz, stamp = scan->stamp]() {
      GlobalSearchResult out;
      out.stamp = stamp;
      lidarloc_global_result found;
      if (lidarloc_global_localize(core, xyz.data(), xyz.size() / 3, &config, &found) != 0) {
        out.reason = "search_failed";
        return out;
      }
      out.found = found.found != 0;
      out.reason = found.reason;
      out.pose = fromRowMajor(found.pose);
      out.fitness = found.fitness;
      out.total_ms = found.total_ms;
      return out;
    });
}

void LidarLocalizer::update(NavState & nav_state)
{
  apply_pending_initial_pose();

  bool localized = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    localized = localized_;
  }
  if (!localized) {
    if (global_localization_) {
      const auto scan = global_search_.valid() ? std::nullopt : take_new_scan(nav_state);
      global_localization_step(scan ? &*scan : nullptr);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 5000,
        "LidarLocalizer: waiting for an initial pose (/initialpose or set_initial_pose)");
    }
    return;
  }

  const auto scan = take_new_scan(nav_state);
  if (!scan) {
    return;
  }

  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  const std::string base = frameOr(base_frame_, tf_info.robot_footprint_frame);
  const auto odom_to_base =
    use_odom_ ? lookup(tf_info.odom_frame, base, scan->stamp) : std::nullopt;

  // The seed: the last map -> odom moved by odometry to the scan's time. Without odometry the
  // core extrapolates the last accepted motion.
  double seed[16];
  bool have_seed = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (odom_to_base && have_odom_anchor_) {
      toRowMajor(map_to_odom_ * *odom_to_base, seed);
      have_seed = true;
    }
  }

  lidarloc_update result;
  const int rc = lidarloc_localize(
    core_.get(), scan->xyz.data(), scan->xyz.size() / 3, scan->stamp.seconds(),
    have_seed ? seed : nullptr, &result);
  if (rc != 0) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "LidarLocalizer: lidarloc_localize failed: %s", lidarloc_last_log(core_.get()));
    return;
  }

  const bool accepted = result.accepted != 0;
  Eigen::Isometry3d map_to_base;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_accepted_ = accepted;
    last_status_ = result.status;
    if (last_accepted_) {
      map_to_base_ = fromRowMajor(result.pose);
      if (odom_to_base) {
        map_to_odom_ = map_to_base_ * odom_to_base->inverse();
        have_odom_anchor_ = true;
      }
    } else if (odom_to_base && have_odom_anchor_) {
      map_to_base_ = map_to_odom_ * *odom_to_base;  // odometry carries the pose
    }
    pose_stamp_ = scan->stamp;
    map_to_base = map_to_base_;
  }
  if (!accepted) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "LidarLocalizer: scan rejected (%s, fitness %.3f)", result.status,
      result.alignment.fitness_score);
  }

  publish_alignment_status(result, scan->stamp);
  const auto odom = make_robot_pose(map_to_base, scan->stamp);
  nav_state.set("robot_pose", odom);
  if (pose_pub_->get_subscription_count() > 0) {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header = odom.header;
    msg.pose = odom.pose;
    pose_pub_->publish(msg);
  }
}

void LidarLocalizer::update_rt(NavState & nav_state)
{
  Eigen::Isometry3d map_to_odom;
  Eigen::Isometry3d map_to_base;
  rclcpp::Time stamp;
  bool anchor = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!localized_) {
      return;
    }
    anchor = have_odom_anchor_ && use_odom_;
    map_to_odom = map_to_odom_;
    map_to_base = map_to_base_;
    stamp = pose_stamp_;
  }

  const auto now = get_node()->now();
  if (anchor) {
    const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
    const std::string base = frameOr(base_frame_, tf_info.robot_footprint_frame);
    if (const auto odom_to_base = lookup(tf_info.odom_frame, base, rclcpp::Time())) {
      map_to_base = map_to_odom * *odom_to_base;
      stamp = now;
      std::lock_guard<std::mutex> lock(state_mutex_);
      map_to_base_ = map_to_base;
      pose_stamp_ = stamp;
    }
    if (publish_tf_) {
      broadcast_map_to_odom(map_to_odom, now + rclcpp::Duration::from_seconds(transform_tolerance_));
    }
  }
  nav_state.set("robot_pose", make_robot_pose(map_to_base, stamp));
}

void LidarLocalizer::publish_alignment_status(
  const lidarloc_update & result, const rclcpp::Time & stamp)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = stamp;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_plugin_name() + ": alignment";
  status.hardware_id = "easynav_lidar_localization";
  status.level = static_cast<uint8_t>(std::clamp(result.status_level, 0, 2));
  status.message = result.status;
  auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
  const auto & a = result.alignment;
  add("accepted", result.accepted ? "true" : "false");
  add("has_converged", a.has_converged ? "true" : "false");
  add("fitness_score", std::to_string(a.fitness_score));
  add("inlier_ratio", std::to_string(a.inlier_ratio));
  add("alignment_time_sec", std::to_string(a.alignment_time_sec));
  add("registration_iterations", std::to_string(a.iterations));
  add("source_points", std::to_string(a.source_points));
  add("consecutive_rejected_updates", std::to_string(result.consecutive_rejected_updates));
  add("retried_from_last_pose", result.retried_from_last_pose ? "true" : "false");
  array.status.push_back(std::move(status));
  alignment_status_pub_->publish(array);
}

nav_msgs::msg::Odometry LidarLocalizer::make_robot_pose(
  const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp) const
{
  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = tf_info.map_frame;
  msg.child_frame_id = frameOr(base_frame_, tf_info.robot_footprint_frame);
  msg.pose.pose = tf2::toMsg(map_to_base);
  for (int i = 0; i < 6; ++i) {
    msg.pose.covariance[7 * i] = pose_covariance_diagonal_[i];
  }
  return msg;
}

void LidarLocalizer::broadcast_map_to_odom(
  const Eigen::Isometry3d & map_to_odom, const rclcpp::Time & stamp)
{
  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  geometry_msgs::msg::TransformStamped msg = tf2::eigenToTransform(map_to_odom);
  msg.header.stamp = stamp;
  msg.header.frame_id = tf_info.map_frame;
  msg.child_frame_id = tf_info.odom_frame;
  RTTFBuffer::getInstance()->setTransform(msg, "easynav", false);
  tf_broadcaster_->sendTransform(msg);
}

bool LidarLocalizer::is_localized() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return localized_;
}

bool LidarLocalizer::is_searching() const
{
  return global_search_.valid();
}

std::string LidarLocalizer::last_global_reason() const
{
  return last_global_reason_;
}

bool LidarLocalizer::last_scan_accepted() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return last_accepted_;
}

std::string LidarLocalizer::last_status() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return last_status_;
}

Eigen::Isometry3d LidarLocalizer::current_pose() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return map_to_base_;
}

}  // namespace lidar_localization
}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  easynav::lidar_localization::LidarLocalizer, easynav::LocalizerMethodBase)
