#ifndef LIDAR_LOCALIZATION_SCAN_ADMISSION_POLICY_HPP_
#define LIDAR_LOCALIZATION_SCAN_ADMISSION_POLICY_HPP_

#include <cmath>
#include <limits>

namespace lidar_localization
{

enum class ScanAdmissionStatus
{
  kAccepted = 0,
  kShuttingDown,
  kNullScan,
  kWaitingForMapOrInitialPose,
  kPredatesInitialPose,
  kThrottledByMinScanInterval,
  kCropFailureGuard,
  // Stamped at or before the last admitted scan, by less than
  // scan_stamp_rewind_reset_sec: a duplicate or reordered message.
  kOutOfOrderStamp,
};

struct ScanAdmissionInput
{
  bool shutting_down{false};
  bool has_scan_message{false};
  bool map_received{false};
  bool initial_pose_received{false};
  double scan_stamp_sec{0.0};
  double last_initial_pose_stamp_sec{-1.0};
  double min_scan_interval_sec{0.0};
  bool has_last_process_time{false};
  double elapsed_since_last_process_sec{0.0};
  int consecutive_crop_failures{0};
  bool crop_failure_guard_active{false};
  bool have_last_accepted_pose{false};
  int crop_failure_threshold{100};
  // The stamp of the last admitted scan; NaN (or no value) when none.
  double last_admitted_scan_stamp_sec{std::numeric_limits<double>::quiet_NaN()};
  // A scan stamped this far or more before the last admitted one is a restarted
  // clock (a looped bag, a rebooted sensor): it is admitted and reported instead of
  // dropping every scan until the new clock catches up. 0 or less admits every scan
  // (no ordering check).
  double scan_stamp_rewind_reset_sec{1.0};
};

struct ScanAdmissionDecision
{
  ScanAdmissionStatus status{ScanAdmissionStatus::kAccepted};
  bool accepted{true};
  bool should_warn_null_scan{false};
  bool should_update_last_process_time{true};
  bool should_activate_crop_failure_guard{false};
  bool should_reset_prediction_to_last_accepted_pose{false};
  bool should_log_crop_failure_guard_activation{false};
  // The scan was admitted although it is stamped scan_stamp_rewind_sec before the
  // last admitted scan (a restarted clock); the caller drops the old clock's
  // initial-pose stamp so the scans after it are admitted too.
  bool scan_stamp_rewound{false};
  double scan_stamp_rewind_sec{0.0};
  // kOutOfOrderStamp: how far before the last admitted scan it is stamped.
  double out_of_order_behind_sec{0.0};
};

inline ScanAdmissionDecision rejectScanAdmission(
  ScanAdmissionStatus status,
  bool should_warn_null_scan = false,
  bool should_update_last_process_time = false)
{
  ScanAdmissionDecision decision;
  decision.status = status;
  decision.accepted = false;
  decision.should_warn_null_scan = should_warn_null_scan;
  decision.should_update_last_process_time = should_update_last_process_time;
  return decision;
}

inline ScanAdmissionDecision decideScanAdmission(const ScanAdmissionInput & input)
{
  if (input.shutting_down) {
    return rejectScanAdmission(ScanAdmissionStatus::kShuttingDown);
  }
  if (!input.has_scan_message) {
    return rejectScanAdmission(ScanAdmissionStatus::kNullScan, true);
  }
  if (!input.map_received || !input.initial_pose_received) {
    return rejectScanAdmission(ScanAdmissionStatus::kWaitingForMapOrInitialPose);
  }
  // A scan that is not newer than the last admitted one would move the estimate back
  // in time: prediction, velocity and the IMU window all assume increasing stamps.
  // A step back of scan_stamp_rewind_reset_sec or more is a restarted clock instead.
  double rewind_sec = 0.0;
  if (
    input.scan_stamp_rewind_reset_sec > 0.0 &&
    std::isfinite(input.last_admitted_scan_stamp_sec) &&
    std::isfinite(input.scan_stamp_sec) &&
    input.scan_stamp_sec <= input.last_admitted_scan_stamp_sec)
  {
    const double behind_sec = input.last_admitted_scan_stamp_sec - input.scan_stamp_sec;
    if (behind_sec < input.scan_stamp_rewind_reset_sec) {
      ScanAdmissionDecision decision = rejectScanAdmission(ScanAdmissionStatus::kOutOfOrderStamp);
      decision.out_of_order_behind_sec = behind_sec;
      return decision;
    }
    rewind_sec = behind_sec;
  }
  // An accepted /initialpose is authoritative; a scan stamped before it would re-anchor the
  // estimate to the pre-reset pose via the accepted-measurement path and undo the reset.
  // After a restarted clock (above; a scan was admitted since the reset), the reset's
  // stamp belongs to the old clock: honouring it would drop every scan until the new
  // clock caught up with it.
  if (
    rewind_sec <= 0.0 &&
    input.last_initial_pose_stamp_sec >= 0.0 &&
    input.scan_stamp_sec < input.last_initial_pose_stamp_sec)
  {
    return rejectScanAdmission(ScanAdmissionStatus::kPredatesInitialPose);
  }
  if (
    input.min_scan_interval_sec > 0.0 &&
    input.has_last_process_time &&
    // Negative: the node's clock was set back, so the last scan says nothing about the rate.
    input.elapsed_since_last_process_sec >= 0.0 &&
    input.elapsed_since_last_process_sec < input.min_scan_interval_sec)
  {
    return rejectScanAdmission(ScanAdmissionStatus::kThrottledByMinScanInterval);
  }
  if (input.consecutive_crop_failures > input.crop_failure_threshold) {
    ScanAdmissionDecision decision =
      rejectScanAdmission(ScanAdmissionStatus::kCropFailureGuard, false, true);
    decision.should_activate_crop_failure_guard = !input.crop_failure_guard_active;
    decision.should_log_crop_failure_guard_activation = decision.should_activate_crop_failure_guard;
    decision.should_reset_prediction_to_last_accepted_pose =
      decision.should_activate_crop_failure_guard && input.have_last_accepted_pose;
    return decision;
  }
  ScanAdmissionDecision accepted;
  accepted.scan_stamp_rewound = rewind_sec > 0.0;
  accepted.scan_stamp_rewind_sec = rewind_sec;
  return accepted;
}

inline bool isScanAdmissionAccepted(ScanAdmissionStatus status)
{
  return status == ScanAdmissionStatus::kAccepted;
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_SCAN_ADMISSION_POLICY_HPP_
