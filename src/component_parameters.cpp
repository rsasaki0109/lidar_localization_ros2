#include "component_internal.hpp"
void PCLLocalization::declareImuPreintegrationParameters()
{
  // Backend and input units.
  declare_parameter("use_imu_preintegration", true);
  declare_parameter("imu_preintegration_use_base_frame_transform", false);
  declare_parameter("imu_accel_scale", 1.0);
  declare_parameter("imu_dual_queue_enabled", true);

  // Seed safety and correction guards.
  declare_parameter("imu_seed_consistency_gate_enabled", true);
  declare_parameter("imu_seed_consistency_max_translation_error_m", 0.5);
  declare_parameter("imu_seed_consistency_max_rotation_error_deg", 5.0);
  declare_parameter("imu_seed_consistency_required_consecutive_passes", 5);
  declare_parameter("imu_prediction_correction_guard_translation_m", 2.0);
  declare_parameter("imu_prediction_correction_guard_yaw_deg", 10.0);
  declare_parameter("imu_prediction_correction_guard_warmup_accepts", 5);

  // Preintegration noise and factor model.
  declare_parameter("imu_gyro_noise_density", 0.01);
  declare_parameter("imu_accel_noise_density", 0.1);
  declare_parameter("imu_gyro_random_walk", 0.0001);
  declare_parameter("imu_accel_random_walk", 0.001);
  declare_parameter("imu_ndt_sigma_z", 0.1);
  declare_parameter("imu_ndt_sigma_roll", 0.05);
  declare_parameter("imu_ndt_sigma_pitch", 0.05);
  declare_parameter("imu_bias_prior_sigma_gyro", 0.01);
  declare_parameter("imu_bias_prior_sigma_accel", 0.1);
  // Accepted scans the smoother re-optimizes on each update; its cost grows with it.
  declare_parameter("imu_smoother_window_size", 50);

  // Deskew is enabled by default and falls back to the unmodified scan until
  // per-point timing and a usable motion estimate are available.
  declare_parameter("use_continuous_time_deskew", true);
  declare_parameter("continuous_time_deskew_mode", "relative_motion");
  declare_parameter("continuous_time_deskew_use_twist", false);
  declare_parameter("continuous_time_cloud_stamp_reference", "start");
  declare_parameter("continuous_time_deskew_reference_time_sec", 0.0);
  declare_parameter("continuous_time_pose_history_duration_sec", 2.0);
  declare_parameter("enable_registration_localizability_diagnostics", false);
  // Solution remapping of degenerate NDT_OMP alignments
  // (degeneracy_remapping_policy.hpp).
  declare_parameter("enable_degeneracy_remapping", false);
  declare_parameter("degeneracy_remapping_weak_ratio", 0.05);
  declare_parameter("degeneracy_remapping_min_horizontal_constraint", 0.0);
}

void PCLLocalization::loadImuPreintegrationParameters()
{
  // Backend and input units.
  get_parameter("use_imu_preintegration", use_imu_preintegration_);
  get_parameter(
    "imu_preintegration_use_base_frame_transform",
    imu_preintegration_use_base_frame_transform_);
  get_parameter("imu_accel_scale", imu_accel_scale_);
  get_parameter("imu_dual_queue_enabled", imu_dual_queue_enabled_);
  if (!std::isfinite(imu_accel_scale_) || imu_accel_scale_ <= 0.0) {
    RCLCPP_WARN(
      get_logger(), "Invalid imu_accel_scale %.6f; using 1.0", imu_accel_scale_);
    imu_accel_scale_ = 1.0;
  }

  // Seed safety and correction guards.
  get_parameter("imu_seed_consistency_gate_enabled", imu_seed_consistency_gate_enabled_);
  get_parameter(
    "imu_seed_consistency_max_translation_error_m",
    imu_seed_consistency_params_.max_translation_error_m);
  get_parameter(
    "imu_seed_consistency_max_rotation_error_deg",
    imu_seed_consistency_params_.max_rotation_error_deg);
  int required_consecutive_passes = 5;
  get_parameter(
    "imu_seed_consistency_required_consecutive_passes", required_consecutive_passes);
  imu_seed_consistency_params_.required_consecutive_passes = static_cast<std::size_t>(
    std::max(1, required_consecutive_passes));
  // Experimental deskew and localizability diagnostics.
  get_parameter("use_continuous_time_deskew", use_continuous_time_deskew_);
  get_parameter("continuous_time_deskew_mode", continuous_time_deskew_mode_);
  get_parameter("continuous_time_deskew_use_twist", continuous_time_deskew_use_twist_);
  get_parameter(
    "continuous_time_cloud_stamp_reference", continuous_time_cloud_stamp_reference_);
  get_parameter(
    "continuous_time_deskew_reference_time_sec",
    continuous_time_deskew_reference_time_sec_);
  get_parameter(
    "continuous_time_pose_history_duration_sec",
    continuous_time_pose_history_duration_sec_);
  get_parameter(
    "enable_registration_localizability_diagnostics",
    enable_registration_localizability_diagnostics_);
  get_parameter("enable_degeneracy_remapping", degeneracy_remapping_.enable);
  get_parameter("degeneracy_remapping_weak_ratio", degeneracy_remapping_.weak_ratio);
  get_parameter(
    "degeneracy_remapping_min_horizontal_constraint",
    degeneracy_remapping_.min_horizontal_constraint);
  if (degeneracy_remapping_.enable && registration_method_ != "NDT_OMP") {
    RCLCPP_WARN(
      get_logger(),
      "enable_degeneracy_remapping needs NDT_OMP's Hessian; it has no effect with %s",
      registration_method_.c_str());
  }
  if (
    continuous_time_deskew_mode_ != "relative_motion" &&
    continuous_time_deskew_mode_ != "imu_pose_history" &&
    continuous_time_deskew_mode_ != "lidar_constant_velocity")
  {
    RCLCPP_WARN(
      get_logger(), "Unsupported continuous_time_deskew_mode '%s'; using relative_motion",
      continuous_time_deskew_mode_.c_str());
    continuous_time_deskew_mode_ = "relative_motion";
  }
  if (
    continuous_time_cloud_stamp_reference_ != "start" &&
    continuous_time_cloud_stamp_reference_ != "end")
  {
    RCLCPP_WARN(
      get_logger(), "Unsupported continuous_time_cloud_stamp_reference '%s'; using start",
      continuous_time_cloud_stamp_reference_.c_str());
    continuous_time_cloud_stamp_reference_ = "start";
  }
  if (
    !std::isfinite(continuous_time_pose_history_duration_sec_) ||
    continuous_time_pose_history_duration_sec_ <= 0.0)
  {
    RCLCPP_WARN(
      get_logger(), "continuous_time_pose_history_duration_sec must be positive; using 2.0");
    continuous_time_pose_history_duration_sec_ = 2.0;
  }

  if (!use_imu_preintegration_) {
    return;
  }

  get_parameter(
    "imu_prediction_correction_guard_translation_m",
    imu_prediction_correction_guard_translation_m_);
  get_parameter(
    "imu_prediction_correction_guard_yaw_deg",
    imu_prediction_correction_guard_yaw_deg_);
  get_parameter(
    "imu_prediction_correction_guard_warmup_accepts",
    imu_prediction_correction_guard_warmup_accepts_);

  // Preintegration noise and factor model.
  ImuGtsamSmoother::Params imu_params;
  get_parameter("gtsam_ndt_sigma_x", imu_params.ndt_sigma_x);
  get_parameter("gtsam_ndt_sigma_y", imu_params.ndt_sigma_y);
  get_parameter("gtsam_ndt_sigma_yaw", imu_params.ndt_sigma_yaw);
  get_parameter("imu_ndt_sigma_z", imu_params.ndt_sigma_z);
  get_parameter("imu_ndt_sigma_roll", imu_params.ndt_sigma_roll);
  get_parameter("imu_ndt_sigma_pitch", imu_params.ndt_sigma_pitch);
  get_parameter("gtsam_fitness_nominal", imu_params.fitness_nominal);
  get_parameter("gtsam_fitness_scale_factor", imu_params.fitness_scale_factor);
  get_parameter("gtsam_fitness_reject", imu_params.fitness_reject);
  get_parameter("gtsam_huber_k", imu_params.huber_k);
  get_parameter("imu_gyro_noise_density", imu_params.imu_params.gyro_noise_density);
  get_parameter("imu_accel_noise_density", imu_params.imu_params.accel_noise_density);
  get_parameter("imu_gyro_random_walk", imu_params.imu_params.gyro_random_walk);
  get_parameter("imu_accel_random_walk", imu_params.imu_params.accel_random_walk);
  get_parameter("imu_bias_prior_sigma_gyro", imu_params.bias_prior_sigma_gyro);
  get_parameter("imu_bias_prior_sigma_accel", imu_params.bias_prior_sigma_accel);
  int window_size = imu_params.window_size;
  get_parameter("imu_smoother_window_size", window_size);
  // Two poses are the least the smoother optimizes.
  imu_params.window_size = std::max(2, window_size);
  imu_smoother_.params_ = imu_params;
  imu_prediction_smoother_.params_ = imu_params;
  RCLCPP_INFO(get_logger(), "IMU preintegration smoother enabled");
}

void PCLLocalization::initializeParameters()
{
  RCLCPP_INFO(get_logger(), "initializeParameters");
  get_parameter("global_frame_id", global_frame_id_);
  get_parameter("odom_frame_id", odom_frame_id_);
  get_parameter("base_frame_id", base_frame_id_);
  get_parameter("enable_map_odom_tf", enable_map_odom_tf_);
  get_parameter("publish_tf", publish_tf_);
  get_parameter("use_odom_tf_prediction", use_odom_tf_prediction_);
  get_parameter("level_map_to_odom", level_map_to_odom_);
  get_parameter("level_map_to_odom_tf_only", level_map_to_odom_tf_only_);
  get_parameter("odom_discontinuity_min_jump_m", odom_discontinuity_params_.min_jump_m);
  get_parameter("odom_discontinuity_max_speed_mps", odom_discontinuity_params_.max_speed_mps);
  get_parameter("odom_restart_min_gap_s", odom_discontinuity_params_.restart_min_gap_s);
  get_parameter("odom_restart_origin_radius_m", odom_discontinuity_params_.restart_origin_radius_m);
  get_parameter("odom_restart_min_jump_m", odom_discontinuity_params_.restart_min_jump_m);
  odom_discontinuity_params_.restart_origin_yaw_rad =
    get_parameter("odom_restart_origin_yaw_deg").as_double() * M_PI / 180.0;
  odom_discontinuity_params_.restart_min_jump_yaw_rad =
    get_parameter("odom_restart_min_jump_yaw_deg").as_double() * M_PI / 180.0;
  get_parameter("map_odom_tf_timer_only", map_odom_tf_timer_only_);
  get_parameter("map_odom_tf_lead_s", map_odom_tf_lead_s_);
  if (!(map_odom_tf_lead_s_ >= 0.0 && map_odom_tf_lead_s_ <= 1.0)) {
    RCLCPP_WARN(
      get_logger(), "map_odom_tf_lead_s must be in [0, 1] s; using 0 (got %f)",
      map_odom_tf_lead_s_);
    map_odom_tf_lead_s_ = 0.0;
  }
  get_parameter("publish_bridge_pose_when_lost", publish_bridge_pose_when_lost_);
  get_parameter("registration_method", registration_method_);
  get_parameter("score_threshold", measurement_gate_config_.score_threshold);
  get_parameter("ndt_resolution", ndt_resolution_);
  get_parameter("ndt_step_size", ndt_step_size_);
  get_parameter("ndt_num_threads", ndt_num_threads_);
  get_parameter("ndt_neighbor_search_method", ndt_neighbor_search_method_);
  get_parameter("min_inlier_ratio", min_inlier_ratio_);
  get_parameter("inlier_ratio_distance_m", inlier_ratio_distance_m_);
  get_parameter("inlier_ratio_min_points", inlier_ratio_min_points_);
  if (min_inlier_ratio_ < 0.0 || min_inlier_ratio_ >= 1.0 || !(inlier_ratio_distance_m_ > 0.0)) {
    if (min_inlier_ratio_ != 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "min_inlier_ratio must be in [0, 1) and inlier_ratio_distance_m above 0 "
        "(got %.3f and %.3f): the score stays the fitness score",
        min_inlier_ratio_, inlier_ratio_distance_m_);
    }
    min_inlier_ratio_ = 0.0;
  }
  inlier_ratio_min_points_ = std::max(0, inlier_ratio_min_points_);
  get_parameter("map_distance_filter_m", map_distance_filter_params_.distance_m);
  get_parameter(
    "map_distance_filter_growth_m_per_s", map_distance_filter_params_.growth_m_per_s);
  get_parameter("map_distance_filter_max_m", map_distance_filter_params_.max_distance_m);
  get_parameter("map_distance_filter_warmup_accepts", map_distance_filter_params_.warmup_accepts);
  get_parameter("map_distance_filter_min_kept_ratio", map_distance_filter_params_.min_kept_ratio);
  if (!std::isfinite(map_distance_filter_params_.distance_m) ||
    map_distance_filter_params_.distance_m < 0.0 ||
    !std::isfinite(map_distance_filter_params_.growth_m_per_s) ||
    map_distance_filter_params_.growth_m_per_s < 0.0 ||
    !(map_distance_filter_params_.max_distance_m >= map_distance_filter_params_.distance_m) ||
    !(map_distance_filter_params_.min_kept_ratio >= 0.0 &&
    map_distance_filter_params_.min_kept_ratio <= 1.0))
  {
    if (map_distance_filter_params_.distance_m != 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "map_distance_filter_m must be at least 0 and at most map_distance_filter_max_m, "
        "map_distance_filter_growth_m_per_s at least 0 and "
        "map_distance_filter_min_kept_ratio in [0, 1]: the map-distance filter stays off");
    }
    map_distance_filter_params_.distance_m = 0.0;
  }
  map_distance_filter_params_.warmup_accepts =
    std::max(0, map_distance_filter_params_.warmup_accepts);
  get_parameter("dynamic_objects_topic", dynamic_objects_topic_);
  get_parameter("dynamic_objects_margin_m", dynamic_objects_params_.margin_m);
  get_parameter("dynamic_objects_max_age_sec", dynamic_objects_max_age_sec_);
  get_parameter("dynamic_objects_min_score", dynamic_objects_min_score_);
  get_parameter(
    "dynamic_objects_max_excluded_ratio", dynamic_objects_params_.max_excluded_ratio);
  if (!(dynamic_objects_params_.margin_m >= 0.0) ||
    !std::isfinite(dynamic_objects_params_.margin_m) ||
    !(dynamic_objects_max_age_sec_ > 0.0) ||
    !std::isfinite(dynamic_objects_min_score_) ||
    !(dynamic_objects_params_.max_excluded_ratio >= 0.0 &&
    dynamic_objects_params_.max_excluded_ratio <= 1.0))
  {
    if (!dynamic_objects_topic_.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "dynamic_objects_margin_m must be at least 0, dynamic_objects_max_age_sec above 0, "
        "dynamic_objects_min_score finite and dynamic_objects_max_excluded_ratio in [0, 1]: "
        "detected objects are not excluded");
    }
    dynamic_objects_topic_.clear();
  }
  get_parameter("ndt_max_iterations", ndt_max_iterations_);
  get_parameter("gicp_corr_randomness", gicp_corr_randomness_);
  get_parameter("gicp_max_correspondence_distance", gicp_max_correspondence_distance_);
  get_parameter("vgicp_voxel_resolution", vgicp_voxel_resolution_);
  get_parameter("transform_epsilon", transform_epsilon_);
  get_parameter("voxel_leaf_size", voxel_leaf_size_);
  get_parameter("enable_scan_voxel_filter", enable_scan_voxel_filter_);
  get_parameter("scan_max_range", scan_max_range_);
  get_parameter("scan_min_range", scan_min_range_);
  get_parameter("scan_period", scan_period_);
  get_parameter(
    "scan_time_range_max_duration_ratio", scan_time_range_max_duration_ratio_);
  int requested_cloud_queue_depth = cloud_queue_depth_;
  get_parameter("cloud_queue_depth", requested_cloud_queue_depth);
  const auto cloud_queue_depth =
    lidar_localization::normalizePositiveIntParameter(requested_cloud_queue_depth);
  cloud_queue_depth_ = cloud_queue_depth.value;
  if (cloud_queue_depth.was_adjusted) {
    RCLCPP_WARN(
      get_logger(), "cloud_queue_depth must be positive; using %d", cloud_queue_depth_);
  }
  get_parameter("cloud_reliable_qos", cloud_reliable_qos_);
  int requested_imu_queue_depth = imu_queue_depth_;
  get_parameter("imu_queue_depth", requested_imu_queue_depth);
  const auto imu_queue_depth =
    lidar_localization::normalizePositiveIntParameter(requested_imu_queue_depth);
  imu_queue_depth_ = imu_queue_depth.value;
  if (imu_queue_depth.was_adjusted) {
    RCLCPP_WARN(
      get_logger(), "imu_queue_depth must be positive; using %d", imu_queue_depth_);
  }
  get_parameter("min_scan_interval_sec", min_scan_interval_sec_);
  get_parameter("use_pcd_map", use_pcd_map_);
  get_parameter("map_path", map_path_);
  get_parameter("set_initial_pose", set_initial_pose_);
  get_parameter("initial_pose_x", initial_pose_x_);
  get_parameter("initial_pose_y", initial_pose_y_);
  get_parameter("initial_pose_z", initial_pose_z_);
  get_parameter("initial_pose_qx", initial_pose_qx_);
  get_parameter("initial_pose_qy", initial_pose_qy_);
  get_parameter("initial_pose_qz", initial_pose_qz_);
  get_parameter("initial_pose_qw", initial_pose_qw_);
  get_parameter("use_odom", use_odom_);
  get_parameter("use_twist_prediction", use_twist_prediction_);
  get_parameter("twist_prediction_use_angular_velocity", twist_prediction_use_angular_velocity_);
  get_parameter("max_twist_prediction_dt", max_twist_prediction_dt_);
  get_parameter("use_gtsam_smoother", use_gtsam_smoother_);
  if (use_gtsam_smoother_) {
    TwistGtsamSmoother::Params gtsam_params;
    get_parameter("gtsam_odom_sigma_x", gtsam_params.odom_sigma_x);
    get_parameter("gtsam_odom_sigma_y", gtsam_params.odom_sigma_y);
    get_parameter("gtsam_odom_sigma_yaw", gtsam_params.odom_sigma_yaw);
    get_parameter("gtsam_ndt_sigma_x", gtsam_params.ndt_sigma_x);
    get_parameter("gtsam_ndt_sigma_y", gtsam_params.ndt_sigma_y);
    get_parameter("gtsam_ndt_sigma_yaw", gtsam_params.ndt_sigma_yaw);
    get_parameter("gtsam_fitness_nominal", gtsam_params.fitness_nominal);
    get_parameter("gtsam_fitness_scale_factor", gtsam_params.fitness_scale_factor);
    get_parameter("gtsam_fitness_reject", gtsam_params.fitness_reject);
    get_parameter("gtsam_huber_k", gtsam_params.huber_k);
    get_parameter("gtsam_initial_sigma_xy", gtsam_params.initial_sigma_xy);
    get_parameter("gtsam_initial_sigma_yaw", gtsam_params.initial_sigma_yaw);
    get_parameter("gtsam_z_gain", gtsam_params.z_gain);
    get_parameter("gtsam_roll_pitch_gain", gtsam_params.roll_pitch_gain);
    gtsam_smoother_.setParams(gtsam_params);
    gtsam_smoother_.reset();
  }
  loadImuPreintegrationParameters();
  loadHealthParameters();
  get_parameter("enable_debug", enable_debug_);
  get_parameter("publish_initial_map", publish_initial_map_);
  get_parameter("viz_downsample", viz_downsample_);
  get_parameter("viz_voxel_leaf_size", viz_voxel_leaf_size_);
  get_parameter("predict_pose_from_previous_delta", predict_pose_from_previous_delta_);
  get_parameter(
    "previous_delta_max_extrapolation_sec", previous_delta_max_extrapolation_sec_);
  get_parameter("enable_local_map_crop", enable_local_map_crop_);
  get_parameter("local_map_radius", local_map_radius_);
  get_parameter("local_map_update_distance", local_map_update_distance_);
  get_parameter("local_map_async_rebuild", local_map_async_rebuild_);
  int requested_min_registration_points = 0;
  get_parameter("min_registration_points", requested_min_registration_points);
  min_registration_points_ =
    static_cast<std::size_t>(std::max(0, requested_min_registration_points));
  int requested_local_map_min_points = static_cast<int>(local_map_min_points_);
  get_parameter("local_map_min_points", requested_local_map_min_points);
  const auto local_map_min_points =
    lidar_localization::normalizeLocalMapMinPoints(requested_local_map_min_points);
  local_map_min_points_ = local_map_min_points.value;
  if (local_map_min_points.was_adjusted) {
    RCLCPP_WARN(
      get_logger(), "local_map_min_points must be positive; using %zu",
      local_map_min_points_);
  }
  int requested_registration_source_cloud_keep_alive_count =
    static_cast<int>(registration_source_cloud_keep_alive_count_);
  get_parameter(
    "registration_source_cloud_keep_alive_count",
    requested_registration_source_cloud_keep_alive_count);
  const auto registration_source_cloud_keep_alive_count =
    lidar_localization::normalizeRegistrationCloudKeepAliveCount(
    requested_registration_source_cloud_keep_alive_count,
    lidar_localization::kDefaultRegistrationSourceCloudKeepAliveCount);
  registration_source_cloud_keep_alive_count_ =
    registration_source_cloud_keep_alive_count.value;
  if (registration_source_cloud_keep_alive_count.was_adjusted) {
    RCLCPP_WARN(
      get_logger(),
      "registration_source_cloud_keep_alive_count must be >= 0; using %zu",
      registration_source_cloud_keep_alive_count_);
  }
  int requested_registration_target_cloud_keep_alive_count =
    static_cast<int>(registration_target_cloud_keep_alive_count_);
  get_parameter(
    "registration_target_cloud_keep_alive_count",
    requested_registration_target_cloud_keep_alive_count);
  const auto registration_target_cloud_keep_alive_count =
    lidar_localization::normalizeRegistrationCloudKeepAliveCount(
    requested_registration_target_cloud_keep_alive_count,
    lidar_localization::kDefaultRegistrationTargetCloudKeepAliveCount);
  registration_target_cloud_keep_alive_count_ =
    registration_target_cloud_keep_alive_count.value;
  if (registration_target_cloud_keep_alive_count.was_adjusted) {
    RCLCPP_WARN(
      get_logger(),
      "registration_target_cloud_keep_alive_count must be >= 0; using %zu",
      registration_target_cloud_keep_alive_count_);
  }
  get_parameter("point_timestamp_unit", point_timestamp_unit_name_);
  if (point_timestamp_unit_name_ == "nanoseconds") {
    point_timestamp_unit_ = lidar_localization::PointTimestampUnit::kNanoseconds;
  } else if (point_timestamp_unit_name_ == "seconds") {
    point_timestamp_unit_ = lidar_localization::PointTimestampUnit::kSeconds;
  } else {
    if (point_timestamp_unit_name_ != "auto") {
      RCLCPP_WARN(get_logger(), "Unknown point_timestamp_unit '%s'; using auto",
        point_timestamp_unit_name_.c_str());
      point_timestamp_unit_name_ = "auto";
    }
    point_timestamp_unit_ = lidar_localization::PointTimestampUnit::kAuto;
  }
  RCLCPP_INFO(get_logger(), "point_timestamp_unit: %s", point_timestamp_unit_name_.c_str());
  get_parameter("reject_above_score_threshold", measurement_gate_config_.reject_above_score_threshold);
  get_parameter(
    "enable_post_reject_strict_score_threshold",
    measurement_gate_config_.enable_post_reject_strict_score_threshold);
  get_parameter("post_reject_strict_min_rejections", measurement_gate_config_.post_reject_strict_min_rejections);
  get_parameter("post_reject_strict_score_threshold", measurement_gate_config_.post_reject_strict_score_threshold);
  get_parameter(
    "enable_borderline_seed_rejection_gate",
    measurement_gate_config_.enable_borderline_seed_rejection_gate);
  get_parameter("borderline_seed_gate_score_threshold", measurement_gate_config_.borderline_seed_gate_score_threshold);
  get_parameter(
    "borderline_seed_gate_min_seed_translation_m",
    measurement_gate_config_.borderline_seed_gate_min_seed_translation_m);
  get_parameter(
    "enable_seed_correction_guard", measurement_gate_config_.enable_seed_correction_guard);
  get_parameter(
    "seed_correction_guard_translation_m",
    measurement_gate_config_.seed_correction_guard_translation_m);
  get_parameter(
    "seed_correction_guard_yaw_deg", measurement_gate_config_.seed_correction_guard_yaw_deg);
  get_parameter(
    "seed_correction_guard_release_rejections",
    measurement_gate_config_.seed_correction_guard_release_rejections);
  get_parameter(
    "seed_correction_guard_warmup_accepts",
    measurement_gate_config_.seed_correction_guard_warmup_accepts);
  get_parameter(
    "seed_correction_guard_exact_start_translation_m",
    measurement_gate_config_.seed_correction_guard_exact_start_translation_m);
  get_parameter(
    "seed_correction_guard_trusted_start_position_std_m",
    measurement_gate_config_.seed_correction_guard_trusted_start_position_std_m);
  get_parameter(
    "seed_confirmation_min_inlier_ratio",
    measurement_gate_config_.seed_confirmation_min_inlier_ratio);
  get_parameter("seed_confirmation_accepts", measurement_gate_config_.seed_confirmation_accepts);
  get_parameter(
    "enable_seed_correction_window_guard",
    measurement_gate_config_.enable_seed_correction_window_guard);
  get_parameter(
    "seed_correction_window_guard_sec",
    measurement_gate_config_.seed_correction_window_guard_sec);
  get_parameter(
    "seed_correction_window_guard_translation_m",
    measurement_gate_config_.seed_correction_window_guard_translation_m);
  get_parameter(
    "seed_correction_guard_release_agreement_scans",
    measurement_gate_config_.seed_correction_guard_release_agreement_scans);
  get_parameter(
    "seed_correction_guard_release_agreement_translation_m",
    measurement_gate_config_.seed_correction_guard_release_agreement_translation_m);
  get_parameter(
    "seed_correction_guard_release_agreement_yaw_deg",
    measurement_gate_config_.seed_correction_guard_release_agreement_yaw_deg);
  get_parameter(
    "seed_correction_guard_release_agreement_min_scans",
    measurement_gate_config_.seed_correction_guard_release_agreement_min_scans);
  get_parameter(
    "seed_correction_guard_release_agreement_rigid",
    measurement_gate_config_.seed_correction_guard_release_agreement_rigid);
  get_parameter(
    "seed_correction_guard_agreement_release_scans",
    measurement_gate_config_.seed_correction_guard_agreement_release_scans);
  get_parameter(
    "seed_correction_guard_agreement_release_translation_m",
    measurement_gate_config_.seed_correction_guard_agreement_release_translation_m);
  get_parameter(
    "seed_correction_guard_agreement_release_yaw_deg",
    measurement_gate_config_.seed_correction_guard_agreement_release_yaw_deg);
  get_parameter(
    "seed_correction_guard_agreement_release_window_sec",
    measurement_gate_config_.seed_correction_guard_agreement_release_window_sec);
  get_parameter(
    "seed_correction_guard_agreement_release_drift_sec",
    measurement_gate_config_.seed_correction_guard_agreement_release_drift_sec);
  get_parameter(
    "seed_correction_guard_agreement_release_drift_tolerance_m",
    measurement_gate_config_.seed_correction_guard_agreement_release_drift_tolerance_m);
  get_parameter(
    "seed_correction_guard_odometry_jump_release_m",
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_m);
  get_parameter(
    "seed_correction_guard_odometry_jump_release_tolerance_m",
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_tolerance_m);
  get_parameter(
    "seed_correction_guard_odometry_jump_release_window_sec",
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_window_sec);
  get_parameter(
    "seed_correction_guard_tilt_deg", measurement_gate_config_.seed_correction_guard_tilt_deg);
  get_parameter(
    "seed_correction_guard_odometry_gap_sec",
    measurement_gate_config_.seed_correction_guard_odometry_gap_sec);
  get_parameter("enable_local_reacquisition", local_reacquisition_params_.enable);
  get_parameter(
    "local_reacquisition_min_rejections", local_reacquisition_params_.min_rejections);
  get_parameter(
    "local_reacquisition_attempt_interval_scans",
    local_reacquisition_params_.attempt_interval_scans);
  get_parameter(
    "local_reacquisition_search_radius_m", local_reacquisition_params_.search_radius_m);
  get_parameter(
    "local_reacquisition_yaw_window_deg", local_reacquisition_params_.yaw_window_deg);
  get_parameter(
    "local_reacquisition_max_candidates", local_reacquisition_params_.max_candidates);
  get_parameter("enable_stale_reset_replay", stale_reset_replay_params_.enable);
  get_parameter("stale_reset_replay_min_age_sec", stale_reset_replay_params_.min_age_sec);
  get_parameter("stale_reset_replay_max_age_sec", stale_reset_replay_params_.max_age_sec);
  local_reacquisition_map_.reset();
  if (local_reacquisition_params_.enable) {
    std::string occupancy_yaml;
    get_parameter("local_reacquisition_occupancy_yaml", occupancy_yaml);
    if (!use_odom_tf_prediction_ || occupancy_yaml.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "enable_local_reacquisition requires use_odom_tf_prediction and "
        "local_reacquisition_occupancy_yaml; local re-acquisition is disabled");
      local_reacquisition_params_.enable = false;
    } else {
      try {
        local_reacquisition_map_ = lidar_localization::loadOccupancyGridMap(occupancy_yaml);
        RCLCPP_INFO(
          get_logger(), "local re-acquisition occupancy map: %s (%dx%d cells, %.3f m)",
          occupancy_yaml.c_str(), local_reacquisition_map_->grid.width,
          local_reacquisition_map_->grid.height, local_reacquisition_map_->resolution_m);
      } catch (const std::exception & error) {
        RCLCPP_WARN(
          get_logger(), "local re-acquisition disabled: %s", error.what());
        local_reacquisition_params_.enable = false;
      }
    }
  }
  get_parameter("enable_rejected_seed_update", measurement_gate_config_.enable_rejected_seed_update);
  get_parameter("rejected_seed_update_min_rejections", measurement_gate_config_.rejected_seed_update_min_rejections);
  get_parameter("rejected_seed_update_max_fitness", measurement_gate_config_.rejected_seed_update_max_fitness);
  get_parameter(
    "rejected_seed_update_max_correction_translation_m",
    measurement_gate_config_.rejected_seed_update_max_correction_translation_m);
  get_parameter(
    "rejected_seed_update_max_correction_yaw_deg",
    measurement_gate_config_.rejected_seed_update_max_correction_yaw_deg);
  get_parameter(
    "enable_recovery_retry_from_last_pose",
    recovery_retry_from_last_pose_config_.enable);
  get_parameter(
    "recovery_retry_from_last_pose_min_rejections",
    recovery_retry_from_last_pose_config_.min_rejections);
  get_parameter(
    "recovery_retry_from_last_pose_max_accepted_gap_sec",
    recovery_retry_from_last_pose_config_.max_accepted_gap_sec);
  get_parameter(
    "recovery_retry_from_last_pose_max_seed_translation_m",
    recovery_retry_from_last_pose_config_.max_seed_translation_m);
  get_parameter(
    "enable_reinitialization_request_output",
    enable_reinitialization_request_output_);
  get_parameter(
    "enable_reinitialization_request_latch",
    enable_reinitialization_request_latch_);
  get_parameter(
    "reinitialization_request_clear_ok_samples",
    reinitialization_request_clear_ok_samples_);
  reinitialization_request_clear_ok_samples_ =
    std::max(1, reinitialization_request_clear_ok_samples_);
  get_parameter(
    "reinitialization_request_clear_max_fitness",
    reinitialization_request_clear_max_fitness_);
  reinitialization_request_clear_max_fitness_ =
    std::max(0.0, reinitialization_request_clear_max_fitness_);
  get_parameter(
    "reinitialization_request_clear_max_correction_translation_m",
    reinitialization_request_clear_max_correction_translation_m_);
  reinitialization_request_clear_max_correction_translation_m_ =
    std::max(0.0, reinitialization_request_clear_max_correction_translation_m_);
  get_parameter(
    "reinitialization_trigger_threshold",
    reinitialization_trigger_config_.threshold);
  get_parameter(
    "reinitialization_trigger_gap_scale_sec",
    reinitialization_trigger_config_.gap_scale_sec);
  get_parameter(
    "reinitialization_trigger_seed_translation_scale_m",
    reinitialization_trigger_config_.seed_translation_scale_m);
  get_parameter(
    "reinitialization_trigger_reject_streak_scale",
    reinitialization_trigger_config_.reject_streak_scale);
  get_parameter(
    "reinitialization_trigger_fitness_explosion_threshold",
    reinitialization_trigger_config_.fitness_explosion_threshold);
  get_parameter(
    "reinitialization_trigger_min_inlier_ratio",
    reinitialization_trigger_config_.min_inlier_ratio);
  if (!(reinitialization_trigger_config_.min_inlier_ratio >= 0.0 &&
    reinitialization_trigger_config_.min_inlier_ratio <= 1.0))
  {
    RCLCPP_WARN(
      get_logger(),
      "reinitialization_trigger_min_inlier_ratio must be in [0, 1]; using 0 (off)");
    reinitialization_trigger_config_.min_inlier_ratio = 0.0;
  }
  get_parameter(
    "reinitialization_trigger_max_fitness", reinitialization_trigger_config_.max_fitness);
  if (!(reinitialization_trigger_config_.max_fitness >= 0.0)) {
    RCLCPP_WARN(
      get_logger(), "reinitialization_trigger_max_fitness must be 0 or more; using 0 (off)");
    reinitialization_trigger_config_.max_fitness = 0.0;
  }
  int requested_weak_overlap_min_filtered_points =
    static_cast<int>(failure_taxonomy_params_.weak_overlap_min_filtered_points);
  get_parameter(
    "diagnostics_weak_overlap_min_filtered_points",
    requested_weak_overlap_min_filtered_points);
  failure_taxonomy_params_.weak_overlap_min_filtered_points =
    static_cast<std::size_t>(std::max(0, requested_weak_overlap_min_filtered_points));
  get_parameter(
    "diagnostics_stale_prediction_min_gap_sec",
    failure_taxonomy_params_.stale_prediction_min_gap_sec);
  get_parameter(
    "diagnostics_overload_alignment_time_sec",
    failure_taxonomy_params_.overload_alignment_time_sec);
  std::string pose_covariance_mode{"error_floor"};
  get_parameter("pose_covariance_mode", pose_covariance_mode);
  use_error_floor_covariance_ = pose_covariance_mode != "fitness_scaled";
  if (use_error_floor_covariance_ && pose_covariance_mode != "error_floor") {
    RCLCPP_WARN(
      get_logger(), "Unknown pose_covariance_mode '%s'; using error_floor",
      pose_covariance_mode.c_str());
  }
  get_parameter(
    "covariance_xy_floor_std_m", error_floor_covariance_params_.xy_floor_std_m);
  get_parameter(
    "covariance_xy_std_per_fitness_m",
    error_floor_covariance_params_.xy_std_per_fitness_m);
  get_parameter(
    "covariance_xy_max_std_m", error_floor_covariance_params_.xy_max_std_m);
  get_parameter(
    "covariance_z_floor_std_m", error_floor_covariance_params_.z_floor_std_m);
  get_parameter(
    "covariance_yaw_floor_std_deg",
    error_floor_covariance_params_.yaw_floor_std_deg);
  get_parameter(
    "covariance_yaw_std_per_fitness_deg",
    error_floor_covariance_params_.yaw_std_per_fitness_deg);
  get_parameter(
    "covariance_yaw_max_std_deg", error_floor_covariance_params_.yaw_max_std_deg);
  get_parameter(
    "covariance_roll_pitch_floor_std_deg",
    error_floor_covariance_params_.roll_pitch_floor_std_deg);
  get_parameter("enable_timer_publishing", enable_timer_publishing_);
  double requested_pose_publish_frequency = pose_publish_frequency_;
  get_parameter("pose_publish_frequency", requested_pose_publish_frequency);
  const auto pose_publish_frequency =
    lidar_localization::normalizePosePublishFrequencyHz(requested_pose_publish_frequency);
  pose_publish_frequency_ = pose_publish_frequency.value;
  if (pose_publish_frequency.was_adjusted) {
    RCLCPP_WARN(
      get_logger(), "pose_publish_frequency must be finite and positive; using %lf",
      pose_publish_frequency_);
  }
  int requested_path_max_poses = static_cast<int>(lidar_localization::kDefaultPathMaxPoses);
  get_parameter("path_max_poses", requested_path_max_poses);
  const auto path_max_poses = lidar_localization::normalizePathMaxPoses(
    requested_path_max_poses, lidar_localization::kDefaultPathMaxPoses);
  path_max_poses_ = path_max_poses.value;
  if (path_max_poses.was_adjusted) {
    RCLCPP_WARN(
      get_logger(), "path_max_poses must be non-negative; using %zu", path_max_poses_);
  }

  RCLCPP_INFO(get_logger(),"global_frame_id: %s", global_frame_id_.c_str());
  RCLCPP_INFO(get_logger(),"odom_frame_id: %s", odom_frame_id_.c_str());
  RCLCPP_INFO(get_logger(),"base_frame_id: %s", base_frame_id_.c_str());
  RCLCPP_INFO(get_logger(),"enable_map_odom_tf: %d", enable_map_odom_tf_);
  RCLCPP_INFO(get_logger(), "publish_tf: %d", publish_tf_);
  RCLCPP_INFO(get_logger(),"use_odom_tf_prediction: %d", use_odom_tf_prediction_);
  RCLCPP_INFO(get_logger(), "level_map_to_odom: %d", level_map_to_odom_);
  RCLCPP_INFO(get_logger(), "level_map_to_odom_tf_only: %d", level_map_to_odom_tf_only_);
  if (level_map_to_odom_tf_only_ && !level_map_to_odom_) {
    RCLCPP_WARN(
      get_logger(),
      "level_map_to_odom_tf_only has no effect without level_map_to_odom");
  }
  RCLCPP_INFO(
    get_logger(), "odom_discontinuity: min_jump_m=%lf max_speed_mps=%lf",
    odom_discontinuity_params_.min_jump_m, odom_discontinuity_params_.max_speed_mps);
  RCLCPP_INFO(
    get_logger(),
    "odom_restart: min_gap_s=%lf origin_radius_m=%lf origin_yaw_rad=%lf min_jump_m=%lf "
    "min_jump_yaw_rad=%lf",
    odom_discontinuity_params_.restart_min_gap_s,
    odom_discontinuity_params_.restart_origin_radius_m,
    odom_discontinuity_params_.restart_origin_yaw_rad,
    odom_discontinuity_params_.restart_min_jump_m,
    odom_discontinuity_params_.restart_min_jump_yaw_rad);
  RCLCPP_INFO(get_logger(), "map_odom_tf_timer_only: %d", map_odom_tf_timer_only_);
  RCLCPP_INFO(get_logger(), "map_odom_tf_lead_s: %f", map_odom_tf_lead_s_);
  RCLCPP_INFO(
    get_logger(),"publish_bridge_pose_when_lost: %d", publish_bridge_pose_when_lost_);
  RCLCPP_INFO(get_logger(),"registration_method: %s", registration_method_.c_str());
  RCLCPP_INFO(get_logger(),"ndt_resolution: %lf", ndt_resolution_);
  RCLCPP_INFO(get_logger(),"ndt_step_size: %lf", ndt_step_size_);
  RCLCPP_INFO(get_logger(),"ndt_num_threads: %d", ndt_num_threads_);
  RCLCPP_INFO(
    get_logger(), "ndt_neighbor_search_method: %s", ndt_neighbor_search_method_.c_str());
  RCLCPP_INFO(get_logger(),"gicp_corr_randomness: %d", gicp_corr_randomness_);
  RCLCPP_INFO(get_logger(),"gicp_max_correspondence_distance: %lf", gicp_max_correspondence_distance_);
  RCLCPP_INFO(get_logger(),"vgicp_voxel_resolution: %lf", vgicp_voxel_resolution_);
  RCLCPP_INFO(get_logger(),"transform_epsilon: %lf", transform_epsilon_);
  RCLCPP_INFO(get_logger(),"voxel_leaf_size: %lf", voxel_leaf_size_);
  RCLCPP_INFO(get_logger(),"enable_scan_voxel_filter: %d", enable_scan_voxel_filter_);
  RCLCPP_INFO(get_logger(),"scan_max_range: %lf", scan_max_range_);
  RCLCPP_INFO(get_logger(),"scan_min_range: %lf", scan_min_range_);
  RCLCPP_INFO(get_logger(),"scan_period: %lf", scan_period_);
  RCLCPP_INFO(
    get_logger(), "scan_time_range_max_duration_ratio: %lf",
    scan_time_range_max_duration_ratio_);
  RCLCPP_INFO(get_logger(),"cloud_queue_depth: %d", cloud_queue_depth_);
  RCLCPP_INFO(get_logger(),"cloud_reliable_qos: %d", cloud_reliable_qos_);
  RCLCPP_INFO(get_logger(),"imu_queue_depth: %d", imu_queue_depth_);
  RCLCPP_INFO(get_logger(),"min_scan_interval_sec: %lf", min_scan_interval_sec_);
  RCLCPP_INFO(get_logger(),"use_pcd_map: %d", use_pcd_map_);
  RCLCPP_INFO(get_logger(),"map_path: %s", map_path_.c_str());
  RCLCPP_INFO(get_logger(),"set_initial_pose: %d", set_initial_pose_);
  RCLCPP_INFO(get_logger(),"use_odom: %d", use_odom_);
  RCLCPP_INFO(get_logger(),"use_twist_prediction: %d", use_twist_prediction_);
  RCLCPP_INFO(
    get_logger(), "twist_prediction_use_angular_velocity: %d",
    twist_prediction_use_angular_velocity_);
  RCLCPP_INFO(get_logger(),"max_twist_prediction_dt: %lf", max_twist_prediction_dt_);
  RCLCPP_INFO(get_logger(),"use_imu_preintegration: %d", use_imu_preintegration_);
  RCLCPP_INFO(
    get_logger(),
    "imu_seed_consistency_gate: enabled=%d translation=%.3f m rotation=%.3f deg passes=%zu",
    imu_seed_consistency_gate_enabled_,
    imu_seed_consistency_params_.max_translation_error_m,
    imu_seed_consistency_params_.max_rotation_error_deg,
    imu_seed_consistency_params_.required_consecutive_passes);
  RCLCPP_INFO(get_logger(), "imu_dual_queue_enabled: %d", imu_dual_queue_enabled_);
  RCLCPP_INFO(
    get_logger(), "imu_preintegration_use_base_frame_transform: %d",
    imu_preintegration_use_base_frame_transform_);
  RCLCPP_INFO(get_logger(), "imu_accel_scale: %.8f", imu_accel_scale_);
  RCLCPP_INFO(get_logger(), "use_continuous_time_deskew: %d", use_continuous_time_deskew_);
  RCLCPP_INFO(
    get_logger(), "continuous_time_deskew_mode: %s", continuous_time_deskew_mode_.c_str());
  RCLCPP_INFO(
    get_logger(), "continuous_time_deskew_use_twist: %d", continuous_time_deskew_use_twist_);
  RCLCPP_INFO(
    get_logger(), "continuous_time_cloud_stamp_reference: %s",
    continuous_time_cloud_stamp_reference_.c_str());
  RCLCPP_INFO(
    get_logger(), "continuous_time_deskew_reference_time_sec: %lf",
    continuous_time_deskew_reference_time_sec_);
  RCLCPP_INFO(
    get_logger(), "continuous_time_pose_history_duration_sec: %lf",
    continuous_time_pose_history_duration_sec_);
  RCLCPP_INFO(get_logger(),"use_gtsam_smoother: %d", use_gtsam_smoother_);
  RCLCPP_INFO(get_logger(),"enable_debug: %d", enable_debug_);
  RCLCPP_INFO(
    get_logger(), "predict_pose_from_previous_delta: %d", predict_pose_from_previous_delta_);
  RCLCPP_INFO(
    get_logger(), "previous_delta_max_extrapolation_sec: %lf",
    previous_delta_max_extrapolation_sec_);
  RCLCPP_INFO(get_logger(), "enable_local_map_crop: %d", enable_local_map_crop_);
  RCLCPP_INFO(get_logger(), "local_map_radius: %lf", local_map_radius_);
  RCLCPP_INFO(
    get_logger(), "local_map_min_points: %zu", local_map_min_points_);
  RCLCPP_INFO(
    get_logger(), "min_registration_points: %zu", min_registration_points_);
  RCLCPP_INFO(
    get_logger(), "local_map_update_distance: %lf", local_map_update_distance_);
  RCLCPP_INFO(get_logger(), "local_map_async_rebuild: %d", local_map_async_rebuild_);
  RCLCPP_INFO(
    get_logger(), "reject_above_score_threshold: %d", measurement_gate_config_.reject_above_score_threshold);
  RCLCPP_INFO(
    get_logger(), "enable_post_reject_strict_score_threshold: %d",
    measurement_gate_config_.enable_post_reject_strict_score_threshold);
  RCLCPP_INFO(
    get_logger(), "post_reject_strict_min_rejections: %d",
    measurement_gate_config_.post_reject_strict_min_rejections);
  RCLCPP_INFO(
    get_logger(), "post_reject_strict_score_threshold: %lf",
    measurement_gate_config_.post_reject_strict_score_threshold);
  RCLCPP_INFO(
    get_logger(), "enable_borderline_seed_rejection_gate: %d",
    measurement_gate_config_.enable_borderline_seed_rejection_gate);
  RCLCPP_INFO(
    get_logger(), "borderline_seed_gate_score_threshold: %lf",
    measurement_gate_config_.borderline_seed_gate_score_threshold);
  RCLCPP_INFO(
    get_logger(), "borderline_seed_gate_min_seed_translation_m: %lf",
    measurement_gate_config_.borderline_seed_gate_min_seed_translation_m);
  RCLCPP_INFO(get_logger(), "enable_rejected_seed_update: %d", measurement_gate_config_.enable_rejected_seed_update);
  RCLCPP_INFO(
    get_logger(), "rejected_seed_update_min_rejections: %d",
    measurement_gate_config_.rejected_seed_update_min_rejections);
  RCLCPP_INFO(
    get_logger(), "rejected_seed_update_max_fitness: %lf",
    measurement_gate_config_.rejected_seed_update_max_fitness);
  RCLCPP_INFO(
    get_logger(), "rejected_seed_update_max_correction_translation_m: %lf",
    measurement_gate_config_.rejected_seed_update_max_correction_translation_m);
  RCLCPP_INFO(
    get_logger(), "rejected_seed_update_max_correction_yaw_deg: %lf",
    measurement_gate_config_.rejected_seed_update_max_correction_yaw_deg);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard: enabled=%d translation_m=%lf yaw_deg=%lf "
    "release_rejections=%d warmup_accepts=%d exact_start_translation_m=%lf "
    "trusted_start_position_std_m=%lf",
    measurement_gate_config_.enable_seed_correction_guard,
    measurement_gate_config_.seed_correction_guard_translation_m,
    measurement_gate_config_.seed_correction_guard_yaw_deg,
    measurement_gate_config_.seed_correction_guard_release_rejections,
    measurement_gate_config_.seed_correction_guard_warmup_accepts,
    measurement_gate_config_.seed_correction_guard_exact_start_translation_m,
    measurement_gate_config_.seed_correction_guard_trusted_start_position_std_m);
  RCLCPP_INFO(
    get_logger(), "seed_confirmation: min_inlier_ratio=%lf accepts=%d",
    measurement_gate_config_.seed_confirmation_min_inlier_ratio,
    measurement_gate_config_.seed_confirmation_accepts);
  RCLCPP_INFO(
    get_logger(), "seed_correction_window_guard: enabled=%d window_sec=%lf translation_m=%lf",
    measurement_gate_config_.enable_seed_correction_window_guard,
    measurement_gate_config_.seed_correction_window_guard_sec,
    measurement_gate_config_.seed_correction_window_guard_translation_m);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard_release_agreement: scans=%d translation_m=%lf "
    "yaw_deg=%lf min_scans=%d rigid=%d",
    measurement_gate_config_.seed_correction_guard_release_agreement_scans,
    measurement_gate_config_.seed_correction_guard_release_agreement_translation_m,
    measurement_gate_config_.seed_correction_guard_release_agreement_yaw_deg,
    measurement_gate_config_.seed_correction_guard_release_agreement_min_scans,
    measurement_gate_config_.seed_correction_guard_release_agreement_rigid ? 1 : 0);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard_agreement_release: scans=%d translation_m=%lf "
    "yaw_deg=%lf window_sec=%lf drift_sec=%lf drift_tolerance_m=%lf",
    measurement_gate_config_.seed_correction_guard_agreement_release_scans,
    measurement_gate_config_.seed_correction_guard_agreement_release_translation_m,
    measurement_gate_config_.seed_correction_guard_agreement_release_yaw_deg,
    measurement_gate_config_.seed_correction_guard_agreement_release_window_sec,
    measurement_gate_config_.seed_correction_guard_agreement_release_drift_sec,
    measurement_gate_config_.seed_correction_guard_agreement_release_drift_tolerance_m);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard_odometry_jump_release: m=%lf tolerance_m=%lf "
    "window_sec=%lf",
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_m,
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_tolerance_m,
    measurement_gate_config_.seed_correction_guard_odometry_jump_release_window_sec);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard_tilt_deg: %lf",
    measurement_gate_config_.seed_correction_guard_tilt_deg);
  RCLCPP_INFO(
    get_logger(), "seed_correction_guard_odometry_gap_sec: %lf",
    measurement_gate_config_.seed_correction_guard_odometry_gap_sec);
  RCLCPP_INFO(
    get_logger(), "enable_recovery_retry_from_last_pose: %d",
    recovery_retry_from_last_pose_config_.enable);
  RCLCPP_INFO(
    get_logger(), "recovery_retry_from_last_pose_min_rejections: %d",
    recovery_retry_from_last_pose_config_.min_rejections);
  RCLCPP_INFO(
    get_logger(), "recovery_retry_from_last_pose_max_accepted_gap_sec: %lf",
    recovery_retry_from_last_pose_config_.max_accepted_gap_sec);
  RCLCPP_INFO(
    get_logger(), "recovery_retry_from_last_pose_max_seed_translation_m: %lf",
    recovery_retry_from_last_pose_config_.max_seed_translation_m);
  RCLCPP_INFO(
    get_logger(), "enable_reinitialization_request_output: %d",
    enable_reinitialization_request_output_);
  RCLCPP_INFO(
    get_logger(), "enable_reinitialization_request_latch: %d",
    enable_reinitialization_request_latch_);
  RCLCPP_INFO(
    get_logger(), "reinitialization_request_clear_ok_samples: %d",
    reinitialization_request_clear_ok_samples_);
  RCLCPP_INFO(
    get_logger(), "reinitialization_request_clear_max_fitness: %lf",
    reinitialization_request_clear_max_fitness_);
  RCLCPP_INFO(
    get_logger(), "reinitialization_request_clear_max_correction_translation_m: %lf",
    reinitialization_request_clear_max_correction_translation_m_);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_threshold: %lf",
    reinitialization_trigger_config_.threshold);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_gap_scale_sec: %lf",
    reinitialization_trigger_config_.gap_scale_sec);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_seed_translation_scale_m: %lf",
    reinitialization_trigger_config_.seed_translation_scale_m);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_reject_streak_scale: %lf",
    reinitialization_trigger_config_.reject_streak_scale);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_fitness_explosion_threshold: %lf",
    reinitialization_trigger_config_.fitness_explosion_threshold);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_min_inlier_ratio: %lf",
    reinitialization_trigger_config_.min_inlier_ratio);
  RCLCPP_INFO(
    get_logger(), "reinitialization_trigger_max_fitness: %lf",
    reinitialization_trigger_config_.max_fitness);
  RCLCPP_INFO(
    get_logger(), "imu_prediction_correction_guard_translation_m: %lf",
    imu_prediction_correction_guard_translation_m_);
  RCLCPP_INFO(
    get_logger(), "imu_prediction_correction_guard_yaw_deg: %lf",
    imu_prediction_correction_guard_yaw_deg_);
  RCLCPP_INFO(
    get_logger(), "imu_prediction_correction_guard_warmup_accepts: %d",
    imu_prediction_correction_guard_warmup_accepts_);
  RCLCPP_INFO(get_logger(),"enable_timer_publishing: %d", enable_timer_publishing_);
  RCLCPP_INFO(get_logger(),"pose_publish_frequency: %lf", pose_publish_frequency_);
  RCLCPP_INFO(
    get_logger(), "path_max_poses: %zu%s", path_max_poses_,
    path_max_poses_ == 0 ? " (unbounded)" : "");
}

