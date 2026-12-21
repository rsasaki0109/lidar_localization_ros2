#include "lidar_localization/scan_admission_policy.hpp"

#include <cassert>
#include <limits>

namespace ll = lidar_localization;

ll::ScanAdmissionInput ready_input()
{
  ll::ScanAdmissionInput input;
  input.has_scan_message = true;
  input.map_received = true;
  input.initial_pose_received = true;
  return input;
}

void test_shutdown_and_null_scan_do_not_update_time()
{
  auto input = ready_input();
  input.shutting_down = true;
  const auto shutting_down = ll::decideScanAdmission(input);
  assert(!shutting_down.accepted);
  assert(shutting_down.status == ll::ScanAdmissionStatus::kShuttingDown);
  assert(!shutting_down.should_update_last_process_time);

  input = ready_input();
  input.has_scan_message = false;
  const auto null_scan = ll::decideScanAdmission(input);
  assert(!null_scan.accepted);
  assert(null_scan.status == ll::ScanAdmissionStatus::kNullScan);
  assert(null_scan.should_warn_null_scan);
}

void test_waiting_for_map_or_pose_does_not_process_scan()
{
  auto input = ready_input();
  input.map_received = false;
  const auto waiting_for_map = ll::decideScanAdmission(input);
  assert(!waiting_for_map.accepted);
  assert(waiting_for_map.status == ll::ScanAdmissionStatus::kWaitingForMapOrInitialPose);
  assert(!waiting_for_map.should_update_last_process_time);

  input = ready_input();
  input.initial_pose_received = false;
  const auto waiting_for_pose = ll::decideScanAdmission(input);
  assert(!waiting_for_pose.accepted);
  assert(waiting_for_pose.status == ll::ScanAdmissionStatus::kWaitingForMapOrInitialPose);
}

void test_min_scan_interval_throttles_without_time_update()
{
  auto input = ready_input();
  input.min_scan_interval_sec = 0.1;
  input.has_last_process_time = true;
  input.elapsed_since_last_process_sec = 0.05;

  const auto decision = ll::decideScanAdmission(input);
  assert(!decision.accepted);
  assert(decision.status == ll::ScanAdmissionStatus::kThrottledByMinScanInterval);
  assert(!decision.should_update_last_process_time);

  input.elapsed_since_last_process_sec = 0.1;
  assert(ll::decideScanAdmission(input).accepted);

  // The node's clock was set back 30 s: do not drop scans until it has caught up.
  input.elapsed_since_last_process_sec = -30.0;
  const auto clock_set_back = ll::decideScanAdmission(input);
  assert(clock_set_back.accepted);
  assert(clock_set_back.should_update_last_process_time);
}

void test_crop_failure_guard_updates_time_and_only_activates_once()
{
  auto input = ready_input();
  input.consecutive_crop_failures = 101;
  input.crop_failure_guard_active = false;
  input.have_last_accepted_pose = true;

  const auto first_guard = ll::decideScanAdmission(input);
  assert(!first_guard.accepted);
  assert(first_guard.status == ll::ScanAdmissionStatus::kCropFailureGuard);
  assert(first_guard.should_update_last_process_time);
  assert(first_guard.should_activate_crop_failure_guard);
  assert(first_guard.should_reset_prediction_to_last_accepted_pose);
  assert(first_guard.should_log_crop_failure_guard_activation);

  input.crop_failure_guard_active = true;
  const auto active_guard = ll::decideScanAdmission(input);
  assert(!active_guard.accepted);
  assert(active_guard.should_update_last_process_time);
  assert(!active_guard.should_activate_crop_failure_guard);
  assert(!active_guard.should_reset_prediction_to_last_accepted_pose);
  assert(!active_guard.should_log_crop_failure_guard_activation);
}

void test_ready_scan_is_accepted_and_updates_time()
{
  const auto decision = ll::decideScanAdmission(ready_input());
  assert(decision.accepted);
  assert(ll::isScanAdmissionAccepted(decision.status));
  assert(decision.should_update_last_process_time);
}

void test_scan_predating_initial_pose_is_rejected_without_time_update()
{
  auto input = ready_input();
  input.last_initial_pose_stamp_sec = 100.0;
  input.scan_stamp_sec = 99.9;

  const auto decision = ll::decideScanAdmission(input);
  assert(!decision.accepted);
  assert(decision.status == ll::ScanAdmissionStatus::kPredatesInitialPose);
  assert(!decision.should_update_last_process_time);
}

void test_scan_at_or_after_initial_pose_stamp_is_accepted()
{
  auto input = ready_input();
  input.last_initial_pose_stamp_sec = 100.0;

  input.scan_stamp_sec = 100.0;
  assert(ll::decideScanAdmission(input).accepted);

  input.scan_stamp_sec = 100.1;
  assert(ll::decideScanAdmission(input).accepted);
}

void test_scan_accepted_when_no_initial_pose_stamp_recorded()
{
  auto input = ready_input();
  input.last_initial_pose_stamp_sec = -1.0;
  input.scan_stamp_sec = 0.0;

  const auto decision = ll::decideScanAdmission(input);
  assert(decision.accepted);
  assert(ll::isScanAdmissionAccepted(decision.status));
}

void test_out_of_order_and_duplicate_scans_are_dropped()
{
  auto input = ready_input();
  input.last_admitted_scan_stamp_sec = 100.0;
  input.scan_stamp_sec = 100.0;
  const auto duplicate = ll::decideScanAdmission(input);
  assert(!duplicate.accepted);
  assert(duplicate.status == ll::ScanAdmissionStatus::kOutOfOrderStamp);
  assert(!duplicate.should_update_last_process_time);
  assert(duplicate.out_of_order_behind_sec == 0.0);

  input.scan_stamp_sec = 99.8;
  const auto reordered = ll::decideScanAdmission(input);
  assert(!reordered.accepted);
  assert(reordered.status == ll::ScanAdmissionStatus::kOutOfOrderStamp);
  assert(reordered.out_of_order_behind_sec > 0.19 && reordered.out_of_order_behind_sec < 0.21);

  input.scan_stamp_sec = 100.1;
  const auto newer = ll::decideScanAdmission(input);
  assert(newer.accepted);
  assert(!newer.scan_stamp_rewound);
}

void test_large_rewind_is_admitted_as_a_restarted_clock()
{
  auto input = ready_input();
  input.last_admitted_scan_stamp_sec = 1000.0;
  input.scan_stamp_sec = 10.0;
  const auto decision = ll::decideScanAdmission(input);
  assert(decision.accepted);
  assert(decision.scan_stamp_rewound);
  assert(decision.scan_stamp_rewind_sec == 990.0);

  // Exactly at the threshold counts as a rewind.
  input.last_admitted_scan_stamp_sec = 11.0;
  const auto at_threshold = ll::decideScanAdmission(input);
  assert(at_threshold.accepted);
  assert(at_threshold.scan_stamp_rewound);
}

void test_restarted_clock_is_not_blocked_by_the_old_initial_pose_stamp()
{
  // A bag loop: the reset and the last scan are on the old clock, the new scan
  // 900 s earlier. Without the rewind rule it would predate the initial pose and
  // every scan would be dropped until the new clock caught up.
  auto input = ready_input();
  input.last_initial_pose_stamp_sec = 950.0;
  input.last_admitted_scan_stamp_sec = 1000.0;
  input.scan_stamp_sec = 100.0;
  const auto decision = ll::decideScanAdmission(input);
  assert(decision.accepted);
  assert(decision.scan_stamp_rewound);

  // No scan admitted since the reset: a scan before it is still dropped.
  input.last_admitted_scan_stamp_sec = std::numeric_limits<double>::quiet_NaN();
  assert(
    ll::decideScanAdmission(input).status == ll::ScanAdmissionStatus::kPredatesInitialPose);

  // A small reorder that also predates the reset is an out-of-order drop.
  input.last_admitted_scan_stamp_sec = 1000.0;
  input.scan_stamp_sec = 949.5;
  input.scan_stamp_rewind_reset_sec = 100.0;
  assert(
    ll::decideScanAdmission(input).status == ll::ScanAdmissionStatus::kOutOfOrderStamp);
}

void test_ordering_check_off_or_without_history()
{
  auto input = ready_input();
  input.scan_stamp_sec = 5.0;
  // No admitted scan yet (NaN default).
  assert(ll::decideScanAdmission(input).accepted);

  input.last_admitted_scan_stamp_sec = 5.5;
  input.scan_stamp_rewind_reset_sec = 0.0;
  const auto off = ll::decideScanAdmission(input);
  assert(off.accepted);
  assert(!off.scan_stamp_rewound);
}

void test_waiting_and_initial_pose_checks_come_before_ordering()
{
  auto input = ready_input();
  input.last_admitted_scan_stamp_sec = 100.0;
  input.scan_stamp_sec = 99.9;
  input.initial_pose_received = false;
  assert(
    ll::decideScanAdmission(input).status ==
    ll::ScanAdmissionStatus::kWaitingForMapOrInitialPose);
}

int main()
{
  test_shutdown_and_null_scan_do_not_update_time();
  test_waiting_for_map_or_pose_does_not_process_scan();
  test_min_scan_interval_throttles_without_time_update();
  test_crop_failure_guard_updates_time_and_only_activates_once();
  test_ready_scan_is_accepted_and_updates_time();
  test_scan_predating_initial_pose_is_rejected_without_time_update();
  test_scan_at_or_after_initial_pose_stamp_is_accepted();
  test_scan_accepted_when_no_initial_pose_stamp_recorded();
  test_out_of_order_and_duplicate_scans_are_dropped();
  test_large_rewind_is_admitted_as_a_restarted_clock();
  test_ordering_check_off_or_without_history();
  test_restarted_clock_is_not_blocked_by_the_old_initial_pose_stamp();
  test_waiting_and_initial_pose_checks_come_before_ordering();
  return 0;
}
