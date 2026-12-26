#ifndef LIDAR_LOCALIZATION_RECOVERY_SUPERVISOR_HPP_
#define LIDAR_LOCALIZATION_RECOVERY_SUPERVISOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

namespace lidar_localization
{

enum class RecoverySupervisorState : uint8_t
{
  kTracking = 0,
  kDegraded = 1,
  kRecovering = 2,
  kReinitializationRequested = 3,
};

struct ReinitializationRequestDecision
{
  bool requested{false};
  std::string reason{"not_requested"};
  double score{0.0};
};

struct ReinitializationTriggerParams
{
  double threshold{0.95};
  double gap_scale_sec{30.0};
  double seed_translation_scale_m{100.0};
  double reject_streak_scale{200.0};
  double fitness_explosion_threshold{1000.0};
  // 0 = off. See updateLowInlierStreak.
  double min_inlier_ratio{0.0};
  // The same for scans that lie farther from the map than this registration fitness
  // (mean squared distance, m^2). 0 = off.
  double max_fitness{0.0};
};

// Scans since the last one that both registered and lay on the map.
struct LowInlierStreak
{
  std::size_t count{0};
  double since_stamp_sec{0.0};
  // Whether the last of them had too few points on the map (else too high a fitness).
  bool low_inlier{true};
};

struct ReinitializationTriggerInput
{
  std::string status_message;
  double fitness_score{std::numeric_limits<double>::quiet_NaN()};
  double seed_translation_since_accept_m{std::numeric_limits<double>::quiet_NaN()};
  double accepted_gap_sec{std::numeric_limits<double>::quiet_NaN()};
  std::size_t consecutive_rejected_updates{0};
};

struct RecoverySupervisorEvaluation
{
  RecoverySupervisorState state{RecoverySupervisorState::kTracking};
  std::string action{"accept_measurement"};
};

inline ReinitializationTriggerParams makeReinitializationTriggerParams(
  double threshold,
  double gap_scale_sec,
  double seed_translation_scale_m,
  double reject_streak_scale,
  double fitness_explosion_threshold)
{
  return {
    threshold,
    gap_scale_sec,
    seed_translation_scale_m,
    reject_streak_scale,
    fitness_explosion_threshold};
}

inline ReinitializationTriggerInput makeReinitializationTriggerInput(
  const std::string & status_message,
  double fitness_score,
  double seed_translation_since_accept_m,
  double accepted_gap_sec,
  std::size_t consecutive_rejected_updates)
{
  return {
    status_message,
    fitness_score,
    seed_translation_since_accept_m,
    accepted_gap_sec,
    consecutive_rejected_updates};
}

// A planar smoother backend (use_gtsam_smoother) that refused the alignment as an
// outlier: a rejected scan like one the measurement gate rejects.
inline bool isSmootherRejectedStatus(const std::string & status_message)
{
  return status_message == "gtsam_update_rejected" ||
         status_message == "smoother_update_rejected";
}

inline bool isRecoveryFailureStatus(const std::string & status_message)
{
  return status_message == "local_map_crop_too_small" ||
         status_message == "registration_not_converged" ||
         status_message == "filtered_scan_empty" ||
         status_message == "filtered_scan_too_sparse" ||
         status_message == "scan_missing_xyz_field" ||
         status_message.rfind("fitness_score_over_", 0) == 0 ||
         status_message == "imu_prediction_correction_guard_rejected" ||
         status_message == "seed_correction_guard_rejected" ||
         status_message == "seed_correction_window_guard_rejected" ||
         status_message == "seed_correction_tilt_guard_rejected" ||
         status_message == "seed_correction_guard_release_disagreed" ||
         isSmootherRejectedStatus(status_message);
}

inline bool isRejectedMeasurementStatus(const std::string & status_message)
{
  return status_message.rfind("fitness_score_over_", 0) == 0 ||
         isSmootherRejectedStatus(status_message) ||
         status_message == "imu_prediction_correction_guard_rejected" ||
         status_message == "seed_correction_guard_rejected" ||
         status_message == "seed_correction_window_guard_rejected" ||
         status_message == "seed_correction_tilt_guard_rejected" ||
         status_message == "seed_correction_guard_release_disagreed";
}

inline ReinitializationRequestDecision computeReinitializationRequest(
  const ReinitializationTriggerParams & params,
  const ReinitializationTriggerInput & input)
{
  ReinitializationRequestDecision decision;
  const bool target_unavailable = input.status_message == "local_map_crop_too_small";
  const bool not_converged = input.status_message == "registration_not_converged";
  const bool rejected_measurement = isRejectedMeasurementStatus(input.status_message);
  const bool failure = target_unavailable || not_converged || rejected_measurement;

  if (!failure) {
    decision.reason = "not_failure";
    return decision;
  }

  const double gap_component =
    std::isfinite(input.accepted_gap_sec) && params.gap_scale_sec > 0.0 ?
    std::min(1.0, input.accepted_gap_sec / params.gap_scale_sec) : 0.0;
  const double seed_component =
    std::isfinite(input.seed_translation_since_accept_m) &&
    params.seed_translation_scale_m > 0.0 ?
    std::min(1.0, input.seed_translation_since_accept_m / params.seed_translation_scale_m) : 0.0;
  const double streak_component =
    params.reject_streak_scale > 0.0 ?
    std::min(
      1.0,
      static_cast<double>(input.consecutive_rejected_updates) /
      params.reject_streak_scale) : 0.0;
  const bool fitness_exploded =
    std::isfinite(input.fitness_score) &&
    input.fitness_score >= params.fitness_explosion_threshold;

  // A scan can be "merely bad" (rejected, but never spiking past the
  // fitness_explosion_threshold, and -- especially with a well-predicted
  // seed, e.g. an odom-TF-bridged prediction -- never drifting far enough for
  // seed_component to saturate either) for far longer than gap_scale_sec
  // without a lucky spike ever recurring. Without this, the weighted score
  // can plateau under threshold forever (0.45 gap + 0.20 streak = 0.65 here,
  // both maxed, < 0.95) even though tracking has been fully lost -- zero
  // accepted matches and every recent scan rejected -- for far longer than
  // gap_scale_sec. Sustained saturation of BOTH the accepted-pose gap and the
  // reject streak is on its own unambiguous "still stuck" evidence and must
  // not depend on a fitness spike or a large seed excursion recurring, so it
  // is treated as an independent trigger alongside target_unavailable /
  // fitness_exploded rather than folded into the weighted sum.
  const bool sustained_failure = gap_component >= 1.0 && streak_component >= 1.0;

  decision.score =
    0.45 * gap_component +
    0.30 * seed_component +
    0.20 * streak_component +
    (target_unavailable ? 0.15 : 0.0) +
    (fitness_exploded ? 0.15 : 0.0);

  if (decision.score < params.threshold && !sustained_failure) {
    decision.reason = "reinit_not_requested";
    return decision;
  }

  decision.requested = true;
  decision.score = std::max(decision.score, params.threshold);
  if (target_unavailable) {
    decision.reason = "target_unavailable_reinit_requested";
  } else if (fitness_exploded) {
    decision.reason = "fitness_exploded_reinit_requested";
  } else if (sustained_failure) {
    decision.reason = "sustained_failure_reinit_requested";
  } else if (gap_component >= 1.0) {
    decision.reason = "accepted_gap_reinit_requested";
  } else if (streak_component >= 1.0) {
    decision.reason = "reject_streak_reinit_requested";
  } else {
    decision.reason = "reinit_score_exceeded";
  }
  return decision;
}

// An accepted scan with less than min_inlier_ratio of its points on the map, or with a
// registration fitness above max_fitness, can be a wrong pose that registers under score_threshold, which a standing robot holds for good: every
// scan is accepted, so computeReinitializationRequest never asks. Such scans, and the
// rejected ones between them, count here until one is accepted with enough points on the
// map. A scan without a ratio (never registered, e.g. empty) says nothing either way.
inline LowInlierStreak updateLowInlierStreak(
  const ReinitializationTriggerParams & params,
  LowInlierStreak streak,
  bool accepted,
  double inlier_ratio,
  double stamp_sec,
  double fitness = std::numeric_limits<double>::quiet_NaN())
{
  const bool low_inlier =
    params.min_inlier_ratio > 0.0 && !(inlier_ratio >= params.min_inlier_ratio);
  const bool high_fitness = params.max_fitness > 0.0 && !(fitness <= params.max_fitness);
  if (
    (params.min_inlier_ratio <= 0.0 && params.max_fitness <= 0.0) ||
    (accepted && !low_inlier && !high_fitness))
  {
    return {};
  }
  if (!std::isfinite(inlier_ratio) && !(params.max_fitness > 0.0 && std::isfinite(fitness))) {
    return streak;
  }
  streak.low_inlier = low_inlier;
  if (streak.count == 0) {
    streak.since_stamp_sec = stamp_sec;
  }
  streak.count++;
  return streak;
}

// The same bar as for scans that keep failing: gap_scale_sec and reject_streak_scale both.
inline ReinitializationRequestDecision requestOnLowInlierStreak(
  const ReinitializationTriggerParams & params,
  const LowInlierStreak & streak,
  double stamp_sec,
  ReinitializationRequestDecision decision)
{
  if (
    decision.requested || streak.count == 0 ||
    (params.min_inlier_ratio <= 0.0 && params.max_fitness <= 0.0) ||
    static_cast<double>(streak.count) < params.reject_streak_scale ||
    stamp_sec - streak.since_stamp_sec < params.gap_scale_sec)
  {
    return decision;
  }
  decision.requested = true;
  decision.score = std::max(1.0, params.threshold);
  decision.reason = streak.low_inlier || params.max_fitness <= 0.0 ?
    "low_inlier_ratio_reinit_requested" : "high_fitness_reinit_requested";
  return decision;
}

inline const char * recoverySupervisorStateName(RecoverySupervisorState state)
{
  switch (state) {
    case RecoverySupervisorState::kTracking:
      return "tracking";
    case RecoverySupervisorState::kDegraded:
      return "degraded";
    case RecoverySupervisorState::kRecovering:
      return "recovering";
    case RecoverySupervisorState::kReinitializationRequested:
      return "reinitialization_requested";
  }
  return "unknown";
}

inline RecoverySupervisorState classifyRecoverySupervisorState(
  uint8_t level,
  const std::string & status_message,
  const ReinitializationRequestDecision & reinitialization_request,
  std::size_t consecutive_rejected_updates)
{
  constexpr uint8_t kDiagnosticOk = 0;
  if (reinitialization_request.requested) {
    return RecoverySupervisorState::kReinitializationRequested;
  }
  if (
    status_message == "recovery_retry_from_last_pose_recovered" ||
    isRecoveryFailureStatus(status_message) ||
    consecutive_rejected_updates > 0)
  {
    return RecoverySupervisorState::kRecovering;
  }
  if (level != kDiagnosticOk) {
    return RecoverySupervisorState::kDegraded;
  }
  return RecoverySupervisorState::kTracking;
}

inline std::string classifyRecoverySupervisorAction(
  uint8_t level,
  const std::string & status_message,
  const ReinitializationRequestDecision & reinitialization_request,
  std::size_t consecutive_rejected_updates)
{
  constexpr uint8_t kDiagnosticOk = 0;
  if (reinitialization_request.requested) {
    return "request_reinitialization";
  }
  if (status_message == "recovery_retry_from_last_pose_recovered") {
    return "retry_from_last_pose";
  }
  if (status_message.find("_seeded") != std::string::npos) {
    return "reuse_rejected_seed_for_prediction";
  }
  if (
    status_message == "local_map_crop_too_small" ||
    status_message == "registration_not_converged" ||
    status_message == "filtered_scan_empty" ||
    status_message == "filtered_scan_too_sparse" ||
    status_message == "scan_missing_xyz_field")
  {
    return "advance_prediction_without_measurement";
  }
  if (
    isRejectedMeasurementStatus(status_message) &&
    status_message.find("_rejected") != std::string::npos)
  {
    return "reject_measurement";
  }
  if (consecutive_rejected_updates > 0) {
    return "accept_measurement_after_recovery";
  }
  if (level != kDiagnosticOk) {
    return "accept_measurement_with_warning";
  }
  return "accept_measurement";
}

inline RecoverySupervisorEvaluation evaluateRecoverySupervisor(
  uint8_t level,
  const std::string & status_message,
  const ReinitializationRequestDecision & reinitialization_request,
  std::size_t consecutive_rejected_updates)
{
  return {
    classifyRecoverySupervisorState(
      level,
      status_message,
      reinitialization_request,
      consecutive_rejected_updates),
    classifyRecoverySupervisorAction(
      level,
      status_message,
      reinitialization_request,
      consecutive_rejected_updates)};
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_RECOVERY_SUPERVISOR_HPP_
