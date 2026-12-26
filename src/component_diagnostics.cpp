#include "component_internal.hpp"
void PCLLocalization::publishAlignmentStatusForAttempt(
  const builtin_interfaces::msg::Time & stamp,
  uint8_t level,
  const std::string & message,
  const lidar_localization::AlignmentAttempt & attempt,
  std::size_t filtered_point_count,
  bool imu_prediction_active,
  const std::string & registration_seed_source)
{
  status_registration_fitness_score_ = attempt.registration_fitness_score;
  status_inlier_ratio_ = attempt.inlier_ratio;
  status_correction_along_m_ = attempt.correction_along_m;
  status_correction_across_m_ = attempt.correction_across_m;
  status_correction_yaw_signed_deg_ = attempt.correction_yaw_signed_deg;
  status_transform_probability_ = attempt.transform_probability;
  status_map_distance_filter_status_ = attempt.map_distance_filter_status;
  status_map_distance_filter_m_ = attempt.map_distance_filter_m;
  status_map_distance_filter_kept_ratio_ = attempt.map_distance_filter_input_points > 0 ?
    static_cast<double>(attempt.map_distance_filter_kept_points) /
    static_cast<double>(attempt.map_distance_filter_input_points) :
    std::numeric_limits<double>::quiet_NaN();
  status_map_distance_filter_time_sec_ = attempt.map_distance_filter_input_points > 0 ?
    attempt.map_distance_filter_time_sec : std::numeric_limits<double>::quiet_NaN();
  publishAlignmentStatus(
    stamp,
    level,
    message,
    attempt.has_converged,
    attempt.fitness_score,
    attempt.alignment_time_sec,
    filtered_point_count,
    attempt.correction_translation_m,
    attempt.correction_yaw_deg,
    attempt.seed_translation_since_accept_m,
    attempt.seed_yaw_since_accept_deg,
    attempt.accepted_gap_sec,
    imu_prediction_active,
    registration_seed_source,
    attempt.registration_localizability,
    attempt.registration_iterations);
  status_registration_fitness_score_ = std::numeric_limits<double>::quiet_NaN();
  status_inlier_ratio_ = std::numeric_limits<double>::quiet_NaN();
  status_correction_along_m_ = std::numeric_limits<double>::quiet_NaN();
  status_correction_across_m_ = std::numeric_limits<double>::quiet_NaN();
  status_correction_yaw_signed_deg_ = std::numeric_limits<double>::quiet_NaN();
  status_transform_probability_ = std::numeric_limits<double>::quiet_NaN();
  status_map_distance_filter_status_ = "disabled";
  status_map_distance_filter_m_ = std::numeric_limits<double>::quiet_NaN();
  status_map_distance_filter_kept_ratio_ = std::numeric_limits<double>::quiet_NaN();
  status_map_distance_filter_time_sec_ = std::numeric_limits<double>::quiet_NaN();
}

void PCLLocalization::publishAlignmentStatus(
  const builtin_interfaces::msg::Time & stamp,
  uint8_t level,
  const std::string & message,
  bool has_converged,
  double fitness_score,
  double alignment_time_sec,
  std::size_t filtered_point_count,
  double correction_translation_m,
  double correction_yaw_deg,
  double seed_translation_since_accept_m,
  double seed_yaw_since_accept_deg,
  double accepted_gap_sec,
  bool imu_prediction_active,
  const std::string & registration_seed_source,
  const lidar_localization::RegistrationLocalizabilityMetrics & registration_localizability,
  int registration_iterations)
{
  if (!status_pub_) {return;}

  const AlignmentStatusPublishInput publish_input{
    stamp,
    level,
    message,
    has_converged,
    fitness_score,
    alignment_time_sec,
    registration_iterations,
    filtered_point_count,
    correction_translation_m,
    correction_yaw_deg,
    seed_translation_since_accept_m,
    seed_yaw_since_accept_deg,
    accepted_gap_sec,
    imu_prediction_active,
    registration_seed_source,
    registration_localizability};

  const auto evaluation = evaluateAlignmentStatus(stamp, publish_input);
  auto status = makeAlignmentDiagnosticStatus(evaluation.status_input);

  appendAlignmentDiagnosticValues(
    status,
    prepareAlignmentDiagnosticValuesInput(
      evaluation.status_input,
      evaluation.status_preparation,
      evaluation.reinitialization_request));
  publishAlignmentDiagnosticStatus(stamp, status);
  publishReinitializationRequest(stamp, evaluation.reinitialization_request);
}

lidar_localization::AlignmentStatusInput PCLLocalization::makeAlignmentStatusInput(
  const AlignmentStatusPublishInput & input) const
{
  const double stamp_sec = stamp_to_sec(input.stamp);
  auto status = lidar_localization::makeAlignmentStatusInput(
    lidar_localization::AlignmentStatusObservation{
      input.level,
      input.message,
      input.has_converged,
      input.fitness_score,
      input.alignment_time_sec,
      input.registration_iterations,
      input.filtered_point_count,
      input.correction_translation_m,
      input.correction_yaw_deg,
      input.seed_translation_since_accept_m,
      input.seed_yaw_since_accept_deg,
      input.accepted_gap_sec,
      input.imu_prediction_active,
      input.registration_seed_source,
      input.registration_localizability},
    makeAlignmentStatusRuntimeContext(stamp_sec));
  // Set while an attempt's status is published; NaN otherwise.
  status.registration_fitness_score = status_registration_fitness_score_;
  return status;
}

lidar_localization::AlignmentStatusRuntimeContext
PCLLocalization::makeAlignmentStatusRuntimeContext(double stamp_sec) const
{
  const auto fallback_seed_metrics = lidar_localization::computeAlignmentSeedMetrics(
    prediction_state_.have_last_accepted_pose,
    prediction_state_.last_accepted_pose_matrix,
    prediction_state_.predicted_pose_matrix,
    stamp_sec,
    prediction_state_.last_accepted_pose_time_sec);

  return lidar_localization::AlignmentStatusRuntimeContext{
    registration_method_,
    prediction_state_.consecutive_rejected_updates,
    prediction_state_.have_last_accepted_pose,
    stamp_sec,
    prediction_state_.last_accepted_pose_time_sec,
    fallback_seed_metrics.translation_since_accept_m,
    map_received_,
    initialpose_received_,
    measurementGateParams(),
    reinitializationTriggerParams(),
    failure_taxonomy_params_};
}

diagnostic_msgs::msg::DiagnosticStatus PCLLocalization::makeAlignmentDiagnosticStatus(
  const lidar_localization::AlignmentStatusInput & status_input) const
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = status_input.level;
  status.name = "lidar_localization_ros2/alignment";
  status.message = status_input.message;
  status.hardware_id = status_input.registration_method;
  return status;
}

PCLLocalization::AlignmentStatusEvaluation PCLLocalization::evaluateAlignmentStatus(
  const builtin_interfaces::msg::Time & stamp,
  const AlignmentStatusPublishInput & publish_input)
{
  AlignmentStatusEvaluation evaluation;
  evaluation.status_input = makeAlignmentStatusInput(publish_input);
  evaluation.status_preparation =
    lidar_localization::prepareAlignmentStatus(evaluation.status_input);
  const double stamp_sec = stamp_to_sec(stamp);
  low_inlier_streak_ = lidar_localization::updateLowInlierStreak(
    reinitialization_trigger_config_, low_inlier_streak_,
    evaluation.status_input.level == diagnostic_msgs::msg::DiagnosticStatus::OK,
    status_inlier_ratio_, stamp_sec, status_registration_fitness_score_);
  evaluation.reinitialization_request =
    applyReinitializationRequestLatch(
      stamp,
      lidar_localization::requestOnLowInlierStreak(
        reinitialization_trigger_config_, low_inlier_streak_, stamp_sec,
        evaluation.status_preparation.reinitialization_request),
      low_inlier_streak_.count == 0 &&
      evaluation.status_input.level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
      evaluation.status_input.message == "ok" &&
      std::isfinite(evaluation.status_input.fitness_score) &&
      evaluation.status_input.fitness_score <= reinitialization_request_clear_max_fitness_ &&
      std::isfinite(evaluation.status_input.correction_translation_m) &&
      evaluation.status_input.correction_translation_m <=
      reinitialization_request_clear_max_correction_translation_m_);

  const auto recovery_evaluation =
    lidar_localization::evaluateAlignmentStatusRecovery(
      evaluation.status_input,
      evaluation.reinitialization_request);
  updateRecoverySupervisorState(
    stamp,
    recovery_evaluation.state,
    recovery_evaluation.action);
  return evaluation;
}

lidar_localization::AlignmentDiagnosticValuesInput
PCLLocalization::prepareAlignmentDiagnosticValuesInput(
  const lidar_localization::AlignmentStatusInput & status_input,
  const lidar_localization::AlignmentStatusPreparation & status_preparation,
  const ReinitializationRequestDecision & reinitialization_request) const
{
  auto diagnostic_input = lidar_localization::makeAlignmentStatusDiagnosticValuesInput(
    lidar_localization::makeAlignmentStatusDiagnosticInput(
      status_input,
      status_preparation,
      reinitialization_request,
      lidar_localization::AlignmentStatusDiagnosticRuntimeContext{
        lidar_localization::recoverySupervisorStateName(recovery_supervisor_.state),
        recovery_supervisor_.action,
        recovery_supervisor_.entered_stamp_sec,
        recovery_supervisor_.transition_count,
        reinitialization_request_latch_.latched,
        reinitialization_request_latch_.stamp_sec}));
  const auto imu_diagnostics = lidar_localization::makeImuPreintegrationDiagnostics(
    makeImuPreintegrationDiagnosticsInput(status_input));
  diagnostic_input.imu_preintegration_enabled = imu_diagnostics.enabled;
  diagnostic_input.imu_preintegration_status =
    lidar_localization::imuPreintegrationDiagnosticStatusMessage(imu_diagnostics.status);
  diagnostic_input.imu_preintegration_fallback_mode = imu_diagnostics.fallback_mode;
  diagnostic_input.imu_smoother_initialized = imu_diagnostics.smoother_initialized;
  diagnostic_input.imu_has_new_samples = imu_diagnostics.has_new_samples;
  diagnostic_input.imu_received_sample_count = imu_diagnostics.received_sample_count;
  diagnostic_input.imu_integrated_sample_count = imu_diagnostics.integrated_sample_count;
  diagnostic_input.imu_skipped_sample_count = imu_diagnostics.skipped_sample_count;
  diagnostic_input.imu_transform_failure_count = imu_diagnostics.transform_failure_count;
  diagnostic_input.imu_non_finite_sample_count = imu_diagnostics.non_finite_sample_count;
  diagnostic_input.imu_invalid_dt_count = imu_diagnostics.invalid_dt_count;
  diagnostic_input.imu_last_dt_sec = imu_diagnostics.last_dt_sec;
  diagnostic_input.imu_last_sample_age_sec = imu_diagnostics.last_sample_age_sec;
  diagnostic_input.imu_integration_window_sec = imu_diagnostics.integration_window_sec;
  diagnostic_input.imu_seed_consistency_gate_enabled =
    imu_diagnostics.seed_consistency_gate_enabled;
  diagnostic_input.imu_seed_consistency_seed_allowed =
    imu_diagnostics.seed_consistency_seed_allowed;
  diagnostic_input.imu_seed_consistency_valid_comparison_count =
    imu_diagnostics.seed_consistency_valid_comparison_count;
  diagnostic_input.imu_seed_consistency_consecutive_pass_count =
    imu_diagnostics.seed_consistency_consecutive_pass_count;
  diagnostic_input.imu_seed_consistency_translation_error_m =
    imu_diagnostics.seed_consistency_translation_error_m;
  diagnostic_input.imu_seed_consistency_rotation_error_deg =
    imu_diagnostics.seed_consistency_rotation_error_deg;
  diagnostic_input.imu_seed_consistency_sample_passed =
    imu_diagnostics.seed_consistency_sample_passed;
  diagnostic_input.scan_time_status =
    lidar_localization::scanTimeRangeStatusMessage(latest_scan_time_status_);
  diagnostic_input.scan_time_field = latest_scan_time_field_;
  diagnostic_input.scan_time_duration_sec = latest_scan_time_duration_sec_;
  diagnostic_input.scan_time_valid_point_count = latest_scan_time_valid_point_count_;
  diagnostic_input.scan_time_invalid_point_count = latest_scan_time_invalid_point_count_;
  const bool gyro_pose_history_only = usesGyroPoseHistoryWithoutPreintegration();
  bool gyro_pose_history_available = false;
  if (gyro_pose_history_only) {
    std::lock_guard<std::mutex> lock(imu_preintegration_mutex_);
    gyro_pose_history_available = !continuous_time_imu_pose_history_.empty();
  }
  const auto deskew_readiness = lidar_localization::makeDeskewReadinessDiagnostics(
    lidar_localization::DeskewReadinessInput{
      latest_scan_time_status_,
      imu_diagnostics.status,
      gyro_pose_history_only,
      gyro_pose_history_available});
  diagnostic_input.deskew_ready = deskew_readiness.ready;
  diagnostic_input.deskew_readiness_status =
    lidar_localization::deskewReadinessStatusMessage(deskew_readiness.status);
  diagnostic_input.continuous_time_deskew_enabled = use_continuous_time_deskew_;
  diagnostic_input.continuous_time_deskew_applied = latest_continuous_time_deskew_applied_;
  diagnostic_input.continuous_time_deskew_status = latest_continuous_time_deskew_status_;
  diagnostic_input.continuous_time_deskew_point_count =
    latest_continuous_time_deskew_point_count_;
  diagnostic_input.continuous_time_deskew_skipped_invalid_time_count =
    latest_continuous_time_deskew_skipped_invalid_time_count_;
  diagnostic_input.continuous_time_deskew_clamped_time_count =
    latest_continuous_time_deskew_clamped_time_count_;
  diagnostic_input.continuous_time_deskew_mode = continuous_time_deskew_mode_;
  diagnostic_input.continuous_time_deskew_pose_history_coverage_ratio =
    latest_continuous_time_deskew_pose_history_coverage_ratio_;
  diagnostic_input.localizability_valid = latest_horizontal_localizability_.valid;
  diagnostic_input.horizontal_localizability_eigenvalue_ratio =
    latest_horizontal_localizability_.eigenvalue_ratio;
  diagnostic_input.path_max_poses = path_max_poses_;
  diagnostic_input.path_pose_count = path_ptr_ ? path_ptr_->poses.size() : 0;
  diagnostic_input.point_timestamp_unit = point_timestamp_unit_name_;
  diagnostic_input.registration_fitness_score = status_registration_fitness_score_;
  diagnostic_input.inlier_ratio = status_inlier_ratio_;
  diagnostic_input.correction_along_m = status_correction_along_m_;
  diagnostic_input.correction_across_m = status_correction_across_m_;
  diagnostic_input.correction_yaw_signed_deg = status_correction_yaw_signed_deg_;
  diagnostic_input.transform_probability = status_transform_probability_;
  diagnostic_input.initial_pose_generation = callback_state_coordinator_.initialPoseGeneration();
  diagnostic_input.map_distance_filter_status = status_map_distance_filter_status_;
  diagnostic_input.map_distance_filter_m = status_map_distance_filter_m_;
  diagnostic_input.map_distance_filter_kept_ratio = status_map_distance_filter_kept_ratio_;
  diagnostic_input.map_distance_filter_time_sec = status_map_distance_filter_time_sec_;
  diagnostic_input.dynamic_objects_status = latest_dynamic_objects_status_;
  diagnostic_input.dynamic_objects_boxes = latest_dynamic_objects_boxes_;
  diagnostic_input.dynamic_objects_excluded_points = latest_dynamic_objects_excluded_points_;
  diagnostic_input.dynamic_objects_age_sec = latest_dynamic_objects_age_sec_;
  if (use_imu_preintegration_) {
    std::lock_guard<std::mutex> lock(imu_preintegration_mutex_);
    if (imu_smoother_.isInitialized()) {
      const Eigen::Vector3d gyro_bias = imu_smoother_.gyroBias();
      const Eigen::Vector3d accel_bias = imu_smoother_.accelBias();
      const Eigen::Vector3d velocity = imu_smoother_.velocity();
      for (int axis = 0; axis < 3; ++axis) {
        diagnostic_input.imu_gyro_bias_rad_s[axis] = gyro_bias[axis];
        diagnostic_input.imu_accel_bias_m_s2[axis] = accel_bias[axis];
        diagnostic_input.imu_velocity_m_s[axis] = velocity[axis];
      }
    }
  }
  return diagnostic_input;
}

lidar_localization::ImuPreintegrationDiagnosticsInput
PCLLocalization::makeImuPreintegrationDiagnosticsInput(
  const lidar_localization::AlignmentStatusInput & status_input) const
{
  std::lock_guard<std::mutex> lock(imu_preintegration_mutex_);
  return lidar_localization::ImuPreintegrationDiagnosticsInput{
    use_imu_preintegration_,
    imu_preintegration_fallback_mode_,
    imu_smoother_.isInitialized(),
    last_imu_stamp_ > 0.0,
    latest_imu_seed_has_new_samples_,
    status_input.imu_prediction_active,
    latest_imu_seed_prediction_finite_,
    latest_imu_seed_samples_.received,
    latest_imu_seed_samples_.integrated,
    latest_imu_seed_samples_.skipped,
    latest_imu_seed_samples_.transform_failures,
    latest_imu_seed_samples_.non_finite,
    latest_imu_seed_samples_.invalid_dt,
    latest_imu_seed_samples_.last_dt_sec,
    latest_imu_seed_last_sample_age_sec_,
    latest_imu_seed_integration_window_sec_,
    lidar_localization::imuStaleSampleAgeThresholdSec(scan_period_),
    lidar_localization::imuMaximumIntegrationWindowSec(scan_period_),
    imu_seed_consistency_gate_enabled_,
    imu_seed_consistency_state_.seed_allowed,
    imu_seed_consistency_state_.valid_comparison_count,
    imu_seed_consistency_state_.consecutive_pass_count,
    latest_imu_seed_consistency_translation_error_m_,
    latest_imu_seed_consistency_rotation_error_deg_,
    latest_imu_seed_consistency_sample_passed_};
}

void PCLLocalization::appendAlignmentDiagnosticValues(
  diagnostic_msgs::msg::DiagnosticStatus & status,
  const lidar_localization::AlignmentDiagnosticValuesInput & diagnostic_values_input) const
{
  for (const auto & value :
    lidar_localization::makeRosAlignmentDiagnosticKeyValues(diagnostic_values_input))
  {
    status.values.push_back(value);
  }
}

diagnostic_msgs::msg::DiagnosticArray PCLLocalization::makeAlignmentDiagnosticArray(
  const builtin_interfaces::msg::Time & stamp,
  const diagnostic_msgs::msg::DiagnosticStatus & status) const
{
  diagnostic_msgs::msg::DiagnosticArray status_array;
  status_array.header.stamp = stamp;
  status_array.header.frame_id = base_frame_id_;
  status_array.status.push_back(status);
  return status_array;
}

void PCLLocalization::publishAlignmentDiagnosticStatus(
  const builtin_interfaces::msg::Time & stamp,
  const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  health_monitor_.noteAlignmentStatus(steadyNowSec(), status.level, status.message);
  status_pub_->publish(makeAlignmentDiagnosticArray(stamp, status));
}

