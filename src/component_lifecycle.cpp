#include "component_internal.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
namespace
{
// An initial pose is anchored to map -> odom through odom -> base at its own stamp.
// Global re-initialization stamps its reset with the scan it searched, and a search
// plus the settle time of the earlier candidates can take over a minute; with the
// default 10 s buffer that odom TF is already gone and the reset is dropped.
constexpr double kTfBufferCacheSec = 120.0;
}  // namespace

PCLLocalization::PCLLocalization(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("lidar_localization", options),
  clock_(RCL_ROS_TIME),
  tfbuffer_(std::make_shared<rclcpp::Clock>(clock_), tf2::durationFromSec(kTfBufferCacheSec)),
  tflistener_(tfbuffer_),
  broadcaster_(this)
{
  declare_parameter("global_frame_id", "map");
  declare_parameter("odom_frame_id", "odom");
  declare_parameter("base_frame_id", "base_link");
  declare_parameter("enable_map_odom_tf", false);
  declare_parameter("publish_tf", true);
  declare_parameter("use_odom_tf_prediction", false);
  declare_parameter("level_map_to_odom", false);
  declare_parameter("level_map_to_odom_tf_only", false);
  declare_parameter("odom_discontinuity_min_jump_m", 0.0);
  declare_parameter("odom_discontinuity_max_speed_mps", 3.0);
  declare_parameter("odom_restart_min_gap_s", 0.0);
  declare_parameter("odom_restart_origin_radius_m", 2.0);
  declare_parameter("odom_restart_origin_yaw_deg", 45.0);
  declare_parameter("odom_restart_min_jump_m", 1.0);
  declare_parameter("odom_restart_min_jump_yaw_deg", 20.0);
  declare_parameter("map_odom_tf_timer_only", false);
  declare_parameter("map_odom_tf_lead_s", 0.0);
  declare_parameter("publish_bridge_pose_when_lost", false);
  // Switches of removed features, declared so that on_configure() can refuse them.
  for (const auto & removed : lidar_localization::kRemovedSwitches) {
    declare_parameter(std::string(removed.name), false);
  }
  declare_parameter("registration_method", "NDT");
  declare_parameter("score_threshold", 2.0);
  declare_parameter("ndt_resolution", 1.0);
  declare_parameter("ndt_step_size", 0.1);
  declare_parameter("ndt_max_iterations", 35);
  declare_parameter("ndt_num_threads", 4);
  declare_parameter("ndt_neighbor_search_method", "DIRECT7");
  declare_parameter("min_inlier_ratio", 0.0);
  declare_parameter("inlier_ratio_distance_m", 0.5);
  declare_parameter("map_distance_filter_m", 0.0);
  declare_parameter("map_distance_filter_growth_m_per_s", 1.0);
  declare_parameter("map_distance_filter_max_m", 3.0);
  declare_parameter("map_distance_filter_warmup_accepts", 5);
  declare_parameter("map_distance_filter_min_kept_ratio", 0.3);
  declare_parameter("dynamic_objects_topic", "");
  declare_parameter("dynamic_objects_margin_m", 0.3);
  declare_parameter("dynamic_objects_max_age_sec", 0.5);
  declare_parameter("dynamic_objects_min_score", 0.0);
  declare_parameter("dynamic_objects_max_excluded_ratio", 0.5);
  declare_parameter("inlier_ratio_min_points", 200);
  declare_parameter("gicp_corr_randomness", 20);
  declare_parameter("gicp_max_correspondence_distance", 2.0);
  declare_parameter("vgicp_voxel_resolution", 1.0);
  declare_parameter("transform_epsilon", 0.01);
  declare_parameter("voxel_leaf_size", 0.2);
  declare_parameter("enable_scan_voxel_filter", true);
  declare_parameter("scan_max_range", 100.0);
  declare_parameter("scan_min_range", 1.0);
  declare_parameter("scan_period", 0.1);
  declare_parameter("scan_time_range_max_duration_ratio", 2.0);
  declare_parameter("cloud_queue_depth", 1);
  declare_parameter("cloud_reliable_qos", false);
  declare_parameter("imu_queue_depth", 2000);
  declare_parameter("min_scan_interval_sec", 0.0);
  declare_parameter("use_pcd_map", false);
  declare_parameter("map_path", "/map/map.pcd");
  declare_parameter("set_initial_pose", false);
  declare_parameter("initial_pose_x", 0.0);
  declare_parameter("initial_pose_y", 0.0);
  declare_parameter("initial_pose_z", 0.0);
  declare_parameter("initial_pose_qx", 0.0);
  declare_parameter("initial_pose_qy", 0.0);
  declare_parameter("initial_pose_qz", 0.0);
  declare_parameter("initial_pose_qw", 1.0);
  declare_parameter("use_odom", false);
  declare_parameter("use_twist_prediction", false);
  declare_parameter("twist_prediction_use_angular_velocity", true);
  declare_parameter("max_twist_prediction_dt", 0.5);
  // use_imu turned on the legacy IMU deskew, removed in 1.8.0. It stays declared so that
  // on_configure() can refuse it instead of ignoring it.
  declare_parameter("use_imu", false);
  declare_parameter("use_gtsam_smoother", false);
  declare_parameter("gtsam_odom_sigma_x", 0.05);
  declare_parameter("gtsam_odom_sigma_y", 0.02);
  declare_parameter("gtsam_odom_sigma_yaw", 0.01);
  declare_parameter("gtsam_ndt_sigma_x", 0.1);
  declare_parameter("gtsam_ndt_sigma_y", 0.1);
  declare_parameter("gtsam_ndt_sigma_yaw", 0.02);
  declare_parameter("gtsam_fitness_nominal", 1.0);
  declare_parameter("gtsam_fitness_scale_factor", 2.0);
  declare_parameter("gtsam_fitness_reject", 50.0);
  declare_parameter("gtsam_huber_k", 1.345);
  declare_parameter("gtsam_initial_sigma_xy", 0.0);
  declare_parameter("gtsam_initial_sigma_yaw", 0.0);
  declare_parameter("gtsam_z_gain", 1.0);
  declare_parameter("gtsam_roll_pitch_gain", 1.0);
  declareImuPreintegrationParameters();
  declareHealthParameters();
  declare_parameter("enable_debug", false);
  declare_parameter("predict_pose_from_previous_delta", true);
  declare_parameter("previous_delta_max_extrapolation_sec", 1.0);
  declare_parameter("enable_local_map_crop", false);
  declare_parameter("local_map_radius", 150.0);
  declare_parameter("local_map_min_points", 100);
  declare_parameter("min_registration_points", 0);
  declare_parameter("local_map_update_distance", 0.0);
  declare_parameter("local_map_async_rebuild", false);
  declare_parameter(
    "registration_source_cloud_keep_alive_count",
    static_cast<int>(lidar_localization::kDefaultRegistrationSourceCloudKeepAliveCount));
  declare_parameter(
    "registration_target_cloud_keep_alive_count",
    static_cast<int>(lidar_localization::kDefaultRegistrationTargetCloudKeepAliveCount));
  declare_parameter("point_timestamp_unit", "auto");
  declare_parameter("reject_above_score_threshold", true);
  declare_parameter("enable_post_reject_strict_score_threshold", false);
  declare_parameter("post_reject_strict_min_rejections", 100);
  declare_parameter("post_reject_strict_score_threshold", 5.5);
  declare_parameter("enable_borderline_seed_rejection_gate", false);
  declare_parameter("borderline_seed_gate_score_threshold", 5.25);
  declare_parameter("borderline_seed_gate_min_seed_translation_m", 1.0);
  declare_parameter("enable_seed_correction_guard", false);
  declare_parameter("enable_local_reacquisition", false);
  declare_parameter("local_reacquisition_occupancy_yaml", "");
  declare_parameter("local_reacquisition_min_rejections", 10);
  declare_parameter("local_reacquisition_attempt_interval_scans", 10);
  declare_parameter("local_reacquisition_search_radius_m", 15.0);
  declare_parameter("local_reacquisition_yaw_window_deg", 20.0);
  declare_parameter("local_reacquisition_max_candidates", 6);
  declare_parameter("enable_stale_reset_replay", false);
  declare_parameter("stale_reset_replay_min_age_sec", 0.5);
  declare_parameter("stale_reset_replay_max_age_sec", 20.0);
  declare_parameter("seed_correction_guard_translation_m", 0.5);
  declare_parameter("seed_correction_guard_yaw_deg", 15.0);
  declare_parameter("seed_correction_guard_release_rejections", 10);
  declare_parameter("seed_correction_guard_warmup_accepts", 5);
  declare_parameter("seed_correction_guard_exact_start_translation_m", 0.0);
  declare_parameter("seed_correction_guard_trusted_start_position_std_m", 0.0);
  declare_parameter("seed_confirmation_min_inlier_ratio", 0.0);
  declare_parameter("seed_confirmation_accepts", 5);
  declare_parameter("enable_seed_correction_window_guard", false);
  declare_parameter("seed_correction_window_guard_sec", 1.0);
  declare_parameter("seed_correction_window_guard_translation_m", 0.3);
  declare_parameter("seed_correction_guard_release_agreement_scans", 0);
  declare_parameter("seed_correction_guard_release_agreement_translation_m", 0.3);
  declare_parameter("seed_correction_guard_release_agreement_yaw_deg", 5.0);
  declare_parameter("seed_correction_guard_release_agreement_min_scans", 0);
  declare_parameter("seed_correction_guard_release_agreement_rigid", false);
  declare_parameter("seed_correction_guard_agreement_release_scans", 0);
  declare_parameter("seed_correction_guard_agreement_release_translation_m", 0.15);
  declare_parameter("seed_correction_guard_agreement_release_yaw_deg", 2.0);
  declare_parameter("seed_correction_guard_agreement_release_window_sec", 1.0);
  declare_parameter("seed_correction_guard_agreement_release_drift_sec", 5.0);
  declare_parameter("seed_correction_guard_agreement_release_drift_tolerance_m", 0.25);
  declare_parameter("seed_correction_guard_odometry_jump_release_m", 0.0);
  declare_parameter("seed_correction_guard_odometry_jump_release_tolerance_m", 0.2);
  declare_parameter("seed_correction_guard_odometry_jump_release_window_sec", 5.0);
  declare_parameter("seed_correction_guard_tilt_deg", 0.0);
  declare_parameter("seed_correction_guard_odometry_gap_sec", 1.0);
  declare_parameter("enable_rejected_seed_update", false);
  declare_parameter("rejected_seed_update_min_rejections", 0);
  declare_parameter("rejected_seed_update_max_fitness", 10.0);
  declare_parameter("rejected_seed_update_max_correction_translation_m", 2.0);
  declare_parameter("rejected_seed_update_max_correction_yaw_deg", 2.0);
  declare_parameter("enable_recovery_retry_from_last_pose", false);
  declare_parameter("recovery_retry_from_last_pose_min_rejections", 1);
  declare_parameter("recovery_retry_from_last_pose_max_accepted_gap_sec", 1.0);
  declare_parameter("recovery_retry_from_last_pose_max_seed_translation_m", 1000000000.0);
  declare_parameter("enable_reinitialization_request_output", true);
  declare_parameter("enable_reinitialization_request_latch", true);
  declare_parameter("reinitialization_request_clear_ok_samples", 5);
  declare_parameter("reinitialization_request_clear_max_fitness", 1.0);
  declare_parameter("reinitialization_request_clear_max_correction_translation_m", 0.5);
  declare_parameter("reinitialization_trigger_threshold", 0.95);
  declare_parameter("reinitialization_trigger_gap_scale_sec", 30.0);
  declare_parameter("reinitialization_trigger_seed_translation_scale_m", 100.0);
  declare_parameter("reinitialization_trigger_reject_streak_scale", 200.0);
  declare_parameter("reinitialization_trigger_fitness_explosion_threshold", 1000.0);
  declare_parameter("reinitialization_trigger_min_inlier_ratio", 0.0);
  declare_parameter("reinitialization_trigger_max_fitness", 0.0);
  declare_parameter("diagnostics_weak_overlap_min_filtered_points", 100);
  declare_parameter("diagnostics_stale_prediction_min_gap_sec", 2.0);
  declare_parameter("diagnostics_overload_alignment_time_sec", 0.3);
  declare_parameter("pose_covariance_mode", "error_floor");
  declare_parameter("covariance_xy_floor_std_m", 0.2);
  declare_parameter("covariance_xy_std_per_fitness_m", 0.1);
  declare_parameter("covariance_xy_max_std_m", 5.0);
  declare_parameter("covariance_z_floor_std_m", 0.3);
  declare_parameter("covariance_yaw_floor_std_deg", 2.0);
  declare_parameter("covariance_yaw_std_per_fitness_deg", 1.0);
  declare_parameter("covariance_yaw_max_std_deg", 30.0);
  declare_parameter("covariance_roll_pitch_floor_std_deg", 1.5);
  declare_parameter("enable_timer_publishing", false);
  declare_parameter("pose_publish_frequency", 10.0);
  declare_parameter(
    "path_max_poses", static_cast<int>(lidar_localization::kDefaultPathMaxPoses));
  declare_parameter("publish_initial_map", true);
  declare_parameter("viz_downsample", false);
  declare_parameter("viz_voxel_leaf_size", 0.5);
}

PCLLocalization::~PCLLocalization()
{
  releaseRuntimeResources(true);
}

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

CallbackReturn PCLLocalization::on_configure(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring");
  auto state_lock = callback_state_coordinator_.lockState();

  shutting_down_.store(false, std::memory_order_release);
  if (get_parameter("use_imu").as_bool()) {
    RCLCPP_ERROR(
      get_logger(),
      "use_imu was removed in 1.8.0. It turned on the legacy IMU deskew, which integrated "
      "the accelerometer without removing gravity (on Boreas: 1.7 m RMSE, 6%% of scans "
      "accepted). Set use_imu: false, and use use_imu_preintegration, with "
      "use_continuous_time_deskew for the deskew (docs/imu_estimation.md).");
    return CallbackReturn::FAILURE;
  }
  for (const auto & removed : lidar_localization::kRemovedSwitches) {
    if (get_parameter(std::string(removed.name)).as_bool()) {
      RCLCPP_ERROR(
        get_logger(), "%.*s was removed in %.*s. No preset turned it on; it %.*s. Remove it "
        "or set it to false.",
        static_cast<int>(removed.name.size()), removed.name.data(),
        static_cast<int>(removed.removed_in.size()), removed.removed_in.data(),
        static_cast<int>(removed.what_it_did.size()), removed.what_it_did.data());
      return CallbackReturn::FAILURE;
    }
  }
  initializeParameters();
  // Before the publishers and subscriptions, so that a failure leaves nothing to undo.
  if (!initializeRegistration()) {
    return CallbackReturn::FAILURE;
  }
  initializePubSub();

  path_ptr_ = std::make_shared<nav_msgs::msg::Path>();
  path_ptr_->header.frame_id = global_frame_id_;

  RCLCPP_INFO(get_logger(), "Configuring end");
  return CallbackReturn::SUCCESS;
}

bool PCLLocalization::loadMapFromPath(const std::string & path, bool reject_empty_map)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr map_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PCLPointCloud2 raw_map_cloud;
  const auto map_file_format = lidar_localization::detectMapFileFormat(path);
  if (map_file_format == lidar_localization::MapFileFormat::kPcd) {
    RCLCPP_INFO(get_logger(), "Loading pcd map from: %s", path.c_str());
    if (pcl::io::loadPCDFile(path, raw_map_cloud) == -1) {
      RCLCPP_ERROR(get_logger(), "Failed to load pcd file: %s", path.c_str());
      return false;
    }
  } else if (map_file_format == lidar_localization::MapFileFormat::kPly) {
    RCLCPP_INFO(get_logger(), "Loading ply map from: %s", path.c_str());
    if (pcl::io::loadPLYFile(path, raw_map_cloud) == -1) {
      RCLCPP_ERROR(get_logger(), "Failed to load ply file: %s", path.c_str());
      return false;
    }
  } else {
    RCLCPP_ERROR(
      get_logger(), "Unsupported map file format. Please use .pcd or .ply: %s",
      path.c_str());
    return false;
  }

  const bool map_has_intensity =
    lidar_localization::convertPclCloudToXyzi(raw_map_cloud, *map_cloud_ptr);
  if (!map_has_intensity) {
    RCLCPP_WARN(
      get_logger(),
      "Map point cloud does not contain intensity. Falling back to xyz with zero intensity.");
  }

  RCLCPP_INFO(get_logger(), "Map Size %ld", map_cloud_ptr->size());
  if (reject_empty_map && map_cloud_ptr->empty()) {
    RCLCPP_ERROR(get_logger(), "Map has no points: %s", path.c_str());
    return false;
  }
  const auto map_bounds = lidar_localization::computeMapBounds(*map_cloud_ptr);
  if (const auto warning = lidar_localization::largeMapCoordinateWarning(map_bounds)) {
    RCLCPP_WARN(get_logger(), "%s", warning->c_str());
  }

  // The publisher keeps the message for late subscribers: a second copy of the map.
  if (publish_initial_map_ && initial_map_pub_) {
    const auto map_msg = lidar_localization::makeInitialMapMessage(
      raw_map_cloud, global_frame_id_, viz_downsample_, viz_voxel_leaf_size_);
    initial_map_pub_->publish(map_msg);
    RCLCPP_INFO(get_logger(), "Initial Map Published");
  }
  // The file as read and the message are not needed any more: free them before the
  // registration target is built, the node's memory peak (24 MB for a 2.0M-point map).
  raw_map_cloud = pcl::PCLPointCloud2();

  // The map content changed: the engine drops the crop guards and the cached local
  // target, and builds the new registration target (registration_engine.hpp).
  registration_engine_.setMap(map_cloud_ptr, map_bounds);

  map_received_ = true;
  health_monitor_.setMapLoaded(true);
  return true;
}

CallbackReturn PCLLocalization::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating");
  auto state_lock = callback_state_coordinator_.lockState();
  // Before the initialPoseReceived() call below, which is gated on it.
  is_active_.store(true, std::memory_order_release);

  pose_pub_->on_activate();
  odom_bridge_pose_pub_->on_activate();
  path_pub_->on_activate();
  status_pub_->on_activate();
  reinitialization_request_pub_->on_activate();
  initial_map_pub_->on_activate();
  const builtin_interfaces::msg::Time activation_stamp = now();
  publishReinitializationRequest(activation_stamp, ReinitializationRequestDecision{});

  if (set_initial_pose_) {
    auto msg = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();

    msg->header.stamp = now();
    msg->header.frame_id = global_frame_id_;
    msg->pose.pose.position.x = initial_pose_x_;
    msg->pose.pose.position.y = initial_pose_y_;
    msg->pose.pose.position.z = initial_pose_z_;
    msg->pose.pose.orientation.x = initial_pose_qx_;
    msg->pose.pose.orientation.y = initial_pose_qy_;
    msg->pose.pose.orientation.z = initial_pose_qz_;
    msg->pose.pose.orientation.w = initial_pose_qw_;

    geometry_msgs::msg::PoseStamped::SharedPtr pose_stamped(new geometry_msgs::msg::PoseStamped);
    pose_stamped->header.stamp = msg->header.stamp;
    pose_stamped->header.frame_id = global_frame_id_;
    pose_stamped->pose = msg->pose.pose;
    lidar_localization::appendPoseToPath(*path_ptr_, *pose_stamped, path_max_poses_);

    initialPoseReceived(msg);
  }

  if (use_pcd_map_) {
    if (!loadMapFromPath(map_path_)) {
      is_active_.store(false, std::memory_order_release);
      return CallbackReturn::FAILURE;
    }
  }

  // Start Nav2 bond if available
#ifdef LIDAR_LOCALIZATION_HAVE_NAV2_BOND
  if (use_bond_) {
    bond_ = std::make_unique<bond::Bond>("bond", get_name(), shared_from_this());
    bond_->setHeartbeatPeriod(0.1);
    bond_->setHeartbeatTimeout(4.0);
    bond_->start();
    RCLCPP_INFO(get_logger(), "Nav2 bond started");
  }
#endif

  startRuntimeHealthMonitor();

  RCLCPP_INFO(get_logger(), "Activating end");
  return CallbackReturn::SUCCESS;
}

CallbackReturn PCLLocalization::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Deactivating");
  auto state_lock = callback_state_coordinator_.lockState();
  is_active_.store(false, std::memory_order_release);

#ifdef LIDAR_LOCALIZATION_HAVE_NAV2_BOND
  if (bond_) {
    bond_.reset();
    RCLCPP_INFO(get_logger(), "Nav2 bond stopped");
  }
#endif

  stopRuntimeHealthMonitor();
  pose_pub_->on_deactivate();
  odom_bridge_pose_pub_->on_deactivate();
  path_pub_->on_deactivate();
  status_pub_->on_deactivate();
  reinitialization_request_pub_->on_deactivate();
  initial_map_pub_->on_deactivate();

  RCLCPP_INFO(get_logger(), "Deactivating end");
  return CallbackReturn::SUCCESS;
}

CallbackReturn PCLLocalization::on_cleanup(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Cleaning Up");
  releaseRuntimeResources(false);

  RCLCPP_INFO(get_logger(), "Cleaning Up end");
  return CallbackReturn::SUCCESS;
}

CallbackReturn PCLLocalization::on_shutdown(const rclcpp_lifecycle::State & state)
{
  RCLCPP_INFO(get_logger(), "Shutting Down from %s", state.label().c_str());
  releaseRuntimeResources(false);

  return CallbackReturn::SUCCESS;
}

CallbackReturn PCLLocalization::on_error(const rclcpp_lifecycle::State & state)
{
  RCLCPP_FATAL(get_logger(), "Error Processing from %s", state.label().c_str());

  return CallbackReturn::SUCCESS;
}

void PCLLocalization::releaseRuntimeResources(bool leak_target_clouds_for_shutdown)
{
  shutting_down_.store(true, std::memory_order_release);
  auto state_lock = callback_state_coordinator_.lockState();

#ifdef LIDAR_LOCALIZATION_HAVE_NAV2_BOND
  bond_.reset();
#endif

  pose_publish_timer_.reset();
  stopRuntimeHealthMonitor();
  health_pub_.reset();
  health_callback_group_.reset();
  last_admitted_scan_stamp_sec_ = std::numeric_limits<double>::quiet_NaN();

  initial_pose_sub_.reset();
  map_sub_.reset();
  map_switch_sub_.reset();
  odom_sub_.reset();
  twist_sub_.reset();
  cloud_sub_.reset();
  imu_sub_.reset();
  dynamic_objects_sub_.reset();
  initial_pose_callback_group_.reset();
  pose_publish_callback_group_.reset();
  imu_callback_group_.reset();
  twist_callback_group_.reset();
  dynamic_objects_callback_group_.reset();
  {
    std::lock_guard<std::mutex> lock(dynamic_objects_mutex_);
    dynamic_objects_history_.clear();
  }

  {
    std::lock_guard<std::mutex> history_lock(twist_history_mutex_);
    ++twist_subscription_generation_;
    twist_history_.clear();
  }
  scan_twist_.reset();
  path_ptr_.reset();
  current_pose_with_cov_stamped_ptr_.reset();

  initial_map_pub_.reset();
  path_pub_.reset();
  status_pub_.reset();
  reinitialization_request_pub_.reset();
  pose_pub_.reset();
  odom_bridge_pose_pub_.reset();
  last_good_map_to_odom_ = geometry_msgs::msg::TransformStamped{};
  last_good_map_to_odom_anchor_ = geometry_msgs::msg::TransformStamped{};
  has_last_good_map_to_odom_ = false;
  odom_continuity_reference_.reset();
  odom_restart_reference_.reset();
  odom_discontinuity_warmup_pending_ = false;
  pending_reacquisition_map_to_odom_.reset();
  local_reacquisition_confirmation_scan_ = false;
  scans_since_local_reacquisition_attempt_ = 0;
  stale_reset_scans_.clear();
  stale_reset_replay_pending_ = false;
  stale_reset_replay_.reset();
  odom_bridge_transform_history_.clear();
  last_odom_bridge_source_advance_node_stamp_ = builtin_interfaces::msg::Time{};
  has_last_odom_bridge_source_advance_node_stamp_ = false;

  // The backend, targets and map; with leak_target_clouds_for_shutdown the target
  // and full-map clouds are leaked (NDT_OMP can still hold shutdown-path
  // ownership relationships to them, so freeing them during teardown crashes).
  registration_engine_.release(leak_target_clouds_for_shutdown);

  {
    std::lock_guard<std::mutex> lock(imu_preintegration_mutex_);
    imu_preintegration_fallback_mode_ = false;
    last_imu_stamp_ = 0.0;
    last_scan_stamp_for_imu_ = 0.0;
    latest_imu_seed_has_new_samples_ = false;
    latest_imu_seed_prediction_finite_ = true;
    latest_imu_seed_samples_ = {};
    latest_imu_seed_last_sample_age_sec_ = std::numeric_limits<double>::quiet_NaN();
    latest_imu_seed_integration_window_sec_ = 0.0;
    latest_imu_open_loop_prediction_ = Eigen::Matrix4f::Identity();
    latest_imu_open_loop_prediction_available_ = false;
    latest_imu_seed_consistency_translation_error_m_ =
      std::numeric_limits<double>::quiet_NaN();
    latest_imu_seed_consistency_rotation_error_deg_ =
      std::numeric_limits<double>::quiet_NaN();
    latest_imu_seed_consistency_sample_passed_ = false;
    imu_seed_consistency_state_ = {};
    imu_dual_queue_.clear();
    imu_optimization_anchor_sample_.reset();
    imu_prediction_anchor_sample_.reset();
    latest_dual_queue_integrated_stamp_ = 0.0;
    resetImuPreintegrationSampleCounters();
  }
  reinitialization_request_ = {};
  reinitialization_request_latch_ = {};
  recovery_supervisor_ = {RecoverySupervisorState::kTracking, "idle", 0.0, 0};
  map_received_ = false;
  initialpose_received_ = false;
  health_monitor_.setMapLoaded(false);
  health_monitor_.clearInitialPose();
}
