#ifndef LIDAR_LOCALIZATION_ALIGNMENT_PIPELINE_POLICY_HPP_
#define LIDAR_LOCALIZATION_ALIGNMENT_PIPELINE_POLICY_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>

#include <Eigen/Dense>

#include "lidar_localization/alignment_retry_policy.hpp"
#include "lidar_localization/measurement_gate_policy.hpp"
#include "lidar_localization/registration_localizability_policy.hpp"

namespace lidar_localization
{

constexpr std::uint8_t kAlignmentPipelineError = 2;

struct AlignmentAttempt
{
  bool target_ready{false};
  bool has_converged{false};
  double alignment_time_sec{0.0};
  // Final iteration count of the backend; -1 when it does not report one.
  int registration_iterations{-1};
  double transform_probability{std::numeric_limits<double>::quiet_NaN()};
  // The score the gate, the covariance, the recovery and the EKF and GTSAM backends read.
  // It is the registration's fitness, or with min_inlier_ratio the inlier ratio on the
  // same scale.
  double fitness_score{std::numeric_limits<double>::quiet_NaN()};
  // The backend's own fitness, and the inlier ratio (NaN without a target search tree).
  double registration_fitness_score{std::numeric_limits<double>::quiet_NaN()};
  double inlier_ratio{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Matrix4f init_guess{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f final_transformation{Eigen::Matrix4f::Identity()};
  double correction_translation_m{std::numeric_limits<double>::quiet_NaN()};
  double correction_yaw_deg{std::numeric_limits<double>::quiet_NaN()};
  double correction_along_m{std::numeric_limits<double>::quiet_NaN()};
  double correction_across_m{std::numeric_limits<double>::quiet_NaN()};
  double correction_yaw_signed_deg{std::numeric_limits<double>::quiet_NaN()};
  double seed_translation_since_accept_m{std::numeric_limits<double>::quiet_NaN()};
  double seed_yaw_since_accept_deg{std::numeric_limits<double>::quiet_NaN()};
  double accepted_gap_sec{std::numeric_limits<double>::quiet_NaN()};
  RegistrationLocalizabilityMetrics registration_localizability;
  // The map-distance prefilter (map_distance_filter.hpp): its status name, the distance
  // (NaN when not decided) and the points before it and within the distance.
  const char * map_distance_filter_status{"disabled"};
  double map_distance_filter_m{std::numeric_limits<double>::quiet_NaN()};
  std::size_t map_distance_filter_input_points{0};
  std::size_t map_distance_filter_kept_points{0};
  double map_distance_filter_time_sec{0.0};
  // Solution remapping (degeneracy_remapping_policy.hpp): whether the
  // correction along the Hessian's weakest direction was dropped, and how much.
  bool degeneracy_remapped{false};
  double degeneracy_dropped_m{0.0};
  // With min_horizontal_constraint: how the map's surfaces pin the scan
  // horizontally (HorizontalConstraint's eigenvalues, ascending; NaN when not
  // computed).
  Eigen::Vector2d horizontal_constraint{
    Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN())};
};

struct AlignmentPipelineInput
{
  bool have_last_accepted_pose{false};
  std::size_t consecutive_rejected_updates{0};
  double scan_stamp_sec{std::numeric_limits<double>::quiet_NaN()};
  double last_accepted_pose_time_sec{std::numeric_limits<double>::quiet_NaN()};
  RecoveryRetryFromLastPoseParams recovery_retry_params;
  bool force_retry_from_last_pose{false};
  std::string forced_retry_rejection_message{"primary_retry_from_last_pose_rejected"};
};

struct AlignmentPipelineResult
{
  AlignmentAttempt selected_attempt;
  MeasurementGateDecision gate_result;
  bool recovered_by_retry_from_last_pose{false};
  bool recovered_by_alternate_seed{false};
  bool should_continue{true};
  bool should_advance_prediction_without_measurement{false};
  std::uint8_t status_level{kMeasurementGateOk};
  std::string status_message{"ok"};
};

struct AlignmentPipelineHandlingDecision
{
  bool log_recovery_retry_success{false};
  bool publish_terminal_status{false};
  bool warn_registration_not_converged{false};
  bool advance_prediction_without_measurement{false};
  bool continue_to_backend{true};
};

inline AlignmentPipelineResult makeTerminalAlignmentPipelineResult(
  const AlignmentAttempt & attempt,
  const std::string & status_message)
{
  AlignmentPipelineResult result;
  result.selected_attempt = attempt;
  result.should_continue = false;
  result.should_advance_prediction_without_measurement = true;
  result.status_level = kAlignmentPipelineError;
  result.status_message = status_message;
  return result;
}

inline AlignmentPipelineHandlingDecision decideAlignmentPipelineHandling(
  const AlignmentPipelineResult & result)
{
  AlignmentPipelineHandlingDecision decision;
  decision.log_recovery_retry_success = result.recovered_by_retry_from_last_pose;
  decision.publish_terminal_status = !result.should_continue;
  decision.warn_registration_not_converged =
    decision.publish_terminal_status && result.status_message == "registration_not_converged";
  decision.advance_prediction_without_measurement =
    decision.publish_terminal_status && result.should_advance_prediction_without_measurement;
  decision.continue_to_backend = result.should_continue;
  return decision;
}

inline void syncPipelineStatusFromGate(AlignmentPipelineResult & result)
{
  result.status_level = result.gate_result.status_level;
  result.status_message = result.gate_result.status_message;
}

inline MeasurementGateDecision makeForcedRetryRejectedGateDecision(
  const std::string & status_message)
{
  MeasurementGateDecision gate;
  gate.status_level = kMeasurementGateWarn;
  gate.status_message = status_message;
  gate.reject_measurement = true;
  return gate;
}

inline MeasurementGateDecision makeAlternateSeedRecoveredGateDecision(
  const MeasurementGateDecision & gate)
{
  MeasurementGateDecision recovered_gate = gate;
  recovered_gate.status_level = kMeasurementGateWarn;
  recovered_gate.status_message = "alternate_seed_recovered";
  recovered_gate.reject_measurement = false;
  recovered_gate.rejected_seed_update_applied = false;
  return recovered_gate;
}

// ALTERNATE_ATTEMPT_FN returns std::optional<AlignmentAttempt>: an alignment from a
// second seed, or nothing when there is none. It runs when the primary attempt does
// not converge or is rejected, before the retry from the last accepted pose, and its
// result is taken when the gate accepts it.
template<typename AlternateAttemptFn, typename RetryAttemptFn, typename GateEvaluatorFn>
AlignmentPipelineResult runAlignmentPipeline(
  const AlignmentAttempt & primary_attempt,
  const AlignmentPipelineInput & input,
  AlternateAttemptFn alternate_attempt_fn,
  RetryAttemptFn retry_attempt_fn,
  GateEvaluatorFn evaluate_gate)
{
  AlignmentPipelineResult result;
  result.selected_attempt = primary_attempt;

  auto try_alternate_seed = [&]() {
      const std::optional<AlignmentAttempt> alternate = alternate_attempt_fn();
      if (
        !alternate || !alternate->target_ready || !alternate->has_converged ||
        !alternate->final_transformation.allFinite())
      {
        return false;
      }
      const MeasurementGateDecision alternate_gate = evaluate_gate(*alternate);
      if (alternate_gate.reject_measurement) {
        return false;
      }
      result.selected_attempt = *alternate;
      result.gate_result = makeAlternateSeedRecoveredGateDecision(alternate_gate);
      result.recovered_by_alternate_seed = true;
      syncPipelineStatusFromGate(result);
      return true;
    };

  auto try_recovery_retry = [&](bool force_retry) {
      const double fallback_accepted_gap_sec =
        computeRecoveryRetryFallbackAcceptedGapSec(
          input.have_last_accepted_pose,
          input.scan_stamp_sec,
          input.last_accepted_pose_time_sec);
      const std::size_t effective_rejected_updates =
        force_retry ?
        std::max(
          input.consecutive_rejected_updates,
          static_cast<std::size_t>(
            std::max(0, input.recovery_retry_params.min_rejections))) :
        input.consecutive_rejected_updates;
      const auto retry_decision = decideRecoveryRetryFromLastPose(
        input.recovery_retry_params,
        makeRecoveryRetryFromLastPoseInput(
          input.have_last_accepted_pose,
          effective_rejected_updates,
          result.selected_attempt.accepted_gap_sec,
          fallback_accepted_gap_sec,
          result.selected_attempt.seed_translation_since_accept_m));
      if (!retry_decision.should_retry) {
        return false;
      }

      const AlignmentAttempt retry_attempt = retry_attempt_fn();
      if (!isRecoveryRetryAlignmentUsable(
          retry_attempt.target_ready, retry_attempt.has_converged) ||
        !retry_attempt.final_transformation.allFinite())
      {
        return false;
      }

      const MeasurementGateDecision retry_gate = evaluate_gate(retry_attempt);
      if (!shouldUseRecoveryRetryResult(
          retry_attempt.target_ready,
          retry_attempt.has_converged,
          retry_gate.reject_measurement))
      {
        return false;
      }

      result.selected_attempt = retry_attempt;
      result.gate_result = makeRecoveryRetryRecoveredGateDecision(retry_gate);
      result.recovered_by_retry_from_last_pose = true;
      syncPipelineStatusFromGate(result);
      return true;
    };

  auto reject_forced_primary = [&]() {
      result.gate_result =
        makeForcedRetryRejectedGateDecision(input.forced_retry_rejection_message);
      syncPipelineStatusFromGate(result);
      return result;
    };

  if (!result.selected_attempt.target_ready) {
    if (try_recovery_retry(false)) {
      return result;
    }
    return makeTerminalAlignmentPipelineResult(
      result.selected_attempt, "local_map_crop_too_small");
  }

  if (!result.selected_attempt.has_converged) {
    if (try_alternate_seed() || try_recovery_retry(false)) {
      return result;
    }
    return makeTerminalAlignmentPipelineResult(
      result.selected_attempt, "registration_not_converged");
  }

  if (!result.selected_attempt.final_transformation.allFinite()) {
    if (try_alternate_seed() || try_recovery_retry(false)) {
      return result;
    }
    return makeTerminalAlignmentPipelineResult(
      result.selected_attempt, "registration_result_non_finite");
  }

  if (input.force_retry_from_last_pose) {
    if (try_recovery_retry(true)) {
      return result;
    }
    return reject_forced_primary();
  }

  result.gate_result = evaluate_gate(result.selected_attempt);
  syncPipelineStatusFromGate(result);
  if (result.gate_result.reject_measurement && !try_alternate_seed()) {
    (void)try_recovery_retry(false);
  }
  return result;
}

template<typename RetryAttemptFn, typename GateEvaluatorFn>
AlignmentPipelineResult runAlignmentPipeline(
  const AlignmentAttempt & primary_attempt,
  const AlignmentPipelineInput & input,
  RetryAttemptFn retry_attempt_fn,
  GateEvaluatorFn evaluate_gate)
{
  return runAlignmentPipeline(
    primary_attempt, input,
    []() {return std::optional<AlignmentAttempt>{};},
    retry_attempt_fn, evaluate_gate);
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_ALIGNMENT_PIPELINE_POLICY_HPP_
