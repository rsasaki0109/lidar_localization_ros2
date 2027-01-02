#include "component_internal.hpp"
// Runtime health watchdog (include/lidar_localization/runtime_health_monitor.hpp):
// parameters, the evaluation timer and its /diagnostics output.

void PCLLocalization::declareHealthParameters()
{
  declare_parameter("health_diagnostics_period_sec", 1.0);
  declare_parameter("health_error_check_period_sec", 0.1);
  declare_parameter("health_diagnostics_topic", "/diagnostics");
  declare_parameter("health_cloud_timeout_sec", 1.0);
  declare_parameter("health_imu_timeout_sec", 0.5);
  declare_parameter("health_odom_timeout_sec", 1.0);
  declare_parameter("health_processing_stuck_sec", 5.0);
  declare_parameter("health_localization_warn_sec", 2.0);
  declare_parameter("health_localization_error_sec", 5.0);
  declare_parameter("health_localization_recover_sec", 1.0);
  declare_parameter("health_localization_min_inlier_ratio", 0.0);
  declare_parameter("health_localization_max_fitness", 0.0);
  declare_parameter("health_alignment_error_sec", 1.0);
  declare_parameter("health_max_scan_latency_sec", 1.0);
  declare_parameter("health_max_missing_scan_ratio", 0.2);
  declare_parameter("health_pose_consistency_window_sec", 0.0);
  declare_parameter("health_pose_consistency_warn_m", 1.0);
  declare_parameter("health_pose_consistency_warn_yaw_deg", 10.0);
  declare_parameter("scan_stamp_rewind_reset_sec", 1.0);
}

void PCLLocalization::loadHealthParameters()
{
  get_parameter("health_diagnostics_period_sec", health_diagnostics_period_sec_);
  get_parameter("health_error_check_period_sec", health_error_check_period_sec_);
  get_parameter("health_diagnostics_topic", health_diagnostics_topic_);
  get_parameter("health_cloud_timeout_sec", health_params_.cloud_timeout_sec);
  get_parameter("health_imu_timeout_sec", health_params_.imu_timeout_sec);
  get_parameter("health_odom_timeout_sec", health_params_.odom_timeout_sec);
  get_parameter("health_processing_stuck_sec", health_params_.processing_stuck_sec);
  get_parameter("health_localization_warn_sec", health_params_.localization_warn_sec);
  get_parameter("health_localization_error_sec", health_params_.localization_error_sec);
  get_parameter("health_localization_recover_sec", health_params_.localization_recover_sec);
  get_parameter(
    "health_localization_min_inlier_ratio", health_params_.localization_min_inlier_ratio);
  get_parameter("health_localization_max_fitness", health_params_.localization_max_fitness);
  get_parameter("health_alignment_error_sec", health_params_.alignment_error_sec);
  get_parameter("health_max_scan_latency_sec", health_params_.max_scan_latency_sec);
  get_parameter("health_max_missing_scan_ratio", health_params_.max_missing_scan_ratio);
  get_parameter(
    "health_pose_consistency_window_sec", health_params_.pose_consistency_window_sec);
  get_parameter("health_pose_consistency_warn_m", health_params_.pose_consistency_warn_m);
  get_parameter(
    "health_pose_consistency_warn_yaw_deg", health_params_.pose_consistency_warn_yaw_deg);
  get_parameter("scan_stamp_rewind_reset_sec", scan_stamp_rewind_reset_sec_);
  health_params_.scan_period_sec = scan_period_;

  const auto positive_or = [this](double & value, double fallback, const char * name) {
      if (!std::isfinite(value) || value <= 0.0) {
        RCLCPP_WARN(get_logger(), "%s must be finite and positive; using %.2f", name, fallback);
        value = fallback;
      }
    };
  positive_or(health_params_.cloud_timeout_sec, 1.0, "health_cloud_timeout_sec");
  positive_or(health_params_.imu_timeout_sec, 0.5, "health_imu_timeout_sec");
  positive_or(health_params_.odom_timeout_sec, 1.0, "health_odom_timeout_sec");
  // 0 turns these checks off; negative or NaN does too.
  const auto non_negative = [](double & value) {
      if (!std::isfinite(value) || value < 0.0) {value = 0.0;}
    };
  non_negative(health_params_.processing_stuck_sec);
  non_negative(health_params_.localization_warn_sec);
  non_negative(health_params_.localization_error_sec);
  non_negative(health_params_.localization_recover_sec);
  non_negative(health_params_.localization_min_inlier_ratio);
  non_negative(health_params_.localization_max_fitness);
  if (health_params_.localization_min_inlier_ratio > 1.0) {
    RCLCPP_WARN(
      get_logger(), "health_localization_min_inlier_ratio must be in [0, 1]; using 0 (off)");
    health_params_.localization_min_inlier_ratio = 0.0;
  }
  non_negative(health_params_.alignment_error_sec);
  non_negative(health_params_.max_scan_latency_sec);
  non_negative(health_params_.max_missing_scan_ratio);
  non_negative(health_params_.pose_consistency_window_sec);
  non_negative(health_params_.pose_consistency_warn_m);
  non_negative(health_params_.pose_consistency_warn_yaw_deg);
  if (!std::isfinite(health_diagnostics_period_sec_) || health_diagnostics_period_sec_ < 0.0) {
    health_diagnostics_period_sec_ = 0.0;
  }
  // 0 (or anything not below the publish period) checks only when publishing.
  if (!std::isfinite(health_error_check_period_sec_) || health_error_check_period_sec_ < 0.0) {
    health_error_check_period_sec_ = 0.0;
  }
  if (!std::isfinite(scan_stamp_rewind_reset_sec_)) {
    scan_stamp_rewind_reset_sec_ = 0.0;
  }
  if (health_diagnostics_topic_.empty()) {
    health_diagnostics_topic_ = "/diagnostics";
  }

  lidar_localization::RuntimeHealthExpectations expect;
  expect.imu = use_imu_preintegration_ || usesGyroPoseHistoryWithoutPreintegration();
  expect.odom = use_odom_;
  expect.twist = use_twist_prediction_ || use_gtsam_smoother_;
  expect.odom_tf = use_odom_tf_prediction_;
  health_monitor_.configure(health_params_, expect);

  RCLCPP_INFO(
    get_logger(), "health_diagnostics_period_sec: %lf (topic %s), error check every %lf s",
    health_diagnostics_period_sec_, health_diagnostics_topic_.c_str(),
    health_error_check_period_sec_);
  RCLCPP_INFO(
    get_logger(),
    "health timeouts: cloud %.2f s, imu %.2f s, odom %.2f s, stuck %.2f s, "
    "localization warn/error %.2f/%.2f s, alignment error %.2f s, max scan latency %.2f s",
    health_params_.cloud_timeout_sec, health_params_.imu_timeout_sec,
    health_params_.odom_timeout_sec, health_params_.processing_stuck_sec,
    health_params_.localization_warn_sec, health_params_.localization_error_sec,
    health_params_.alignment_error_sec, health_params_.max_scan_latency_sec);
  RCLCPP_INFO(
    get_logger(), "health_localization_recover_sec: %.2f (0 = the first accepted scan)",
    health_params_.localization_recover_sec);
  RCLCPP_INFO(
    get_logger(), "health_localization_min_inlier_ratio: %.2f (0 = every accepted scan counts)",
    health_params_.localization_min_inlier_ratio);
  RCLCPP_INFO(
    get_logger(), "health_localization_max_fitness: %.2f (0 = every accepted scan counts)",
    health_params_.localization_max_fitness);
  RCLCPP_INFO(
    get_logger(), "health_max_missing_scan_ratio: %.2f (0 = off)",
    health_params_.max_missing_scan_ratio);
  RCLCPP_INFO(
    get_logger(), "health pose consistency: window %.2f s (0 = off), warn %.2f m / %.2f deg",
    health_params_.pose_consistency_window_sec, health_params_.pose_consistency_warn_m,
    health_params_.pose_consistency_warn_yaw_deg);
  RCLCPP_INFO(get_logger(), "scan_stamp_rewind_reset_sec: %lf", scan_stamp_rewind_reset_sec_);
}

double PCLLocalization::steadyNowSec()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void PCLLocalization::startRuntimeHealthMonitor()
{
  health_monitor_.start(steadyNowSec());
  health_monitor_.setMapLoaded(map_received_);
  if (initialpose_received_) {
    health_monitor_.noteInitialPose(steadyNowSec());
  }
  health_logged_levels_.clear();
  health_published_errors_.clear();
  // The first full report one period after activation, as without the fast check:
  // until then every task is still "waiting", and an all-OK report before the first
  // scan would read as healthy to a consumer such as the safety gate. A fault in
  // that period (no cloud by the cloud timeout) is still published at once.
  health_next_publish_sec_ = steadyNowSec() + health_diagnostics_period_sec_;
  if (health_diagnostics_period_sec_ <= 0.0) {
    return;
  }
  if (!health_pub_) {
    health_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      health_diagnostics_topic_, rclcpp::QoS(rclcpp::KeepLast(10)));
  }
  health_pub_->on_activate();
  if (!health_callback_group_) {
    health_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }
  const bool fast_check = health_error_check_period_sec_ > 0.0 &&
    health_error_check_period_sec_ < health_diagnostics_period_sec_;
  health_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(
        fast_check ? health_error_check_period_sec_ : health_diagnostics_period_sec_)),
    std::bind(&PCLLocalization::onRuntimeHealthTimer, this),
    health_callback_group_);
}

void PCLLocalization::stopRuntimeHealthMonitor()
{
  std::lock_guard<std::mutex> lock(health_timer_mutex_);
  if (health_timer_) {
    health_timer_->cancel();
    health_timer_.reset();
  }
  if (health_pub_) {
    health_pub_->on_deactivate();
  }
}

void PCLLocalization::onRuntimeHealthTimer()
{
  std::lock_guard<std::mutex> lock(health_timer_mutex_);
  if (shutting_down_.load(std::memory_order_acquire) || !health_pub_) {
    return;
  }
  const double steady_now = steadyNowSec();
  const bool fast_check = health_error_check_period_sec_ > 0.0 &&
    health_error_check_period_sec_ < health_diagnostics_period_sec_;
  // A small slack so a tick that lands a hair before the period still publishes.
  const double slack = 0.25 * health_error_check_period_sec_;
  if (fast_check && steady_now + slack < health_next_publish_sec_) {
    // Between publications: publish early only when an ERROR appeared or cleared,
    // so a short dropout is reported (and acted on) without waiting a full period.
    const auto errors = lidar_localization::RuntimeHealthMonitor::windowFreeErrors(
      health_monitor_.evaluate(steady_now, false));
    if (errors == health_published_errors_) {
      return;
    }
  }
  publishRuntimeHealth();
  health_next_publish_sec_ = steady_now + health_diagnostics_period_sec_;
}

void PCLLocalization::publishRuntimeHealth()
{
  if (shutting_down_.load(std::memory_order_acquire) || !health_pub_) {
    return;
  }
  const double steady_now = steadyNowSec();
  const rclcpp::Time ros_now = now();
  const double clock_rewind = health_monitor_.noteRosTime(steady_now, ros_now.seconds());
  if (clock_rewind > 0.0) {
    RCLCPP_ERROR(
      get_logger(),
      "the ROS clock jumped back %.2f s (a restarted or looped bag?); the pose may be "
      "wrong until it is set again", clock_rewind);
  }
  const auto reports = health_monitor_.evaluate(steady_now);
  health_published_errors_ = lidar_localization::RuntimeHealthMonitor::windowFreeErrors(reports);

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = ros_now;
  const std::string prefix = std::string(get_name()) + ": ";
  if (health_logged_levels_.size() != reports.size()) {
    health_logged_levels_.assign(reports.size(), lidar_localization::HealthLevel::kOk);
  }
  for (std::size_t i = 0; i < reports.size(); ++i) {
    const auto & report = reports[i];
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.level = static_cast<uint8_t>(report.level);
    status.name = prefix + report.name;
    status.message = report.message;
    status.hardware_id = get_node_base_interface()->get_fully_qualified_name();
    for (const auto & [key, value] : report.values) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    }
    array.status.push_back(std::move(status));

    // One log line per transition, so a field log shows when and why it went wrong.
    if (report.level != health_logged_levels_[i]) {
      const auto previous = health_logged_levels_[i];
      health_logged_levels_[i] = report.level;
      if (report.level == lidar_localization::HealthLevel::kError) {
        RCLCPP_ERROR(get_logger(), "health [%s]: %s", report.name.c_str(), report.message.c_str());
      } else if (report.level == lidar_localization::HealthLevel::kWarn) {
        RCLCPP_WARN(get_logger(), "health [%s]: %s", report.name.c_str(), report.message.c_str());
      } else if (report.level == lidar_localization::HealthLevel::kOk) {
        RCLCPP_INFO(
          get_logger(), "health [%s]: recovered from %s (%s)", report.name.c_str(),
          lidar_localization::healthLevelName(previous), report.message.c_str());
      }
    }
  }
  health_pub_->publish(array);
}
