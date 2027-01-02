#include "lidar_localization/runtime_health_monitor.hpp"

#include <cassert>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace ll = lidar_localization;

namespace
{

ll::HealthReport find(const std::vector<ll::HealthReport> & reports, const std::string & name)
{
  for (const auto & report : reports) {
    if (report.name == name) {
      return report;
    }
  }
  assert(false && "missing report");
  return reports.front();
}

std::string value(const ll::HealthReport & report, const std::string & key)
{
  for (const auto & kv : report.values) {
    if (kv.first == key) {
      return kv.second;
    }
  }
  return "<missing>";
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

void setup(
  ll::RuntimeHealthMonitor & monitor,
  const ll::RuntimeHealthExpectations & expect = {},
  const ll::RuntimeHealthParams & params = {})
{
  monitor.configure(params, expect);
  monitor.start(0.0);
}

// A tracking monitor: map, initial pose, 10 Hz scans that are all accepted.
void feedTracking(ll::RuntimeHealthMonitor & monitor, double from, double to)
{
  for (double t = from; t < to; t += 0.1) {
    monitor.noteCloudReceived(t, 0.05);
    monitor.noteScanProcessingStarted(t);
    monitor.noteScanProcessingFinished(t + 0.03);
    monitor.noteScanAccepted(t + 0.03);
    monitor.noteAlignmentStatus(t + 0.03, 0, "ok");
  }
}

void test_cloud_never_received_is_an_error_after_the_timeout()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  auto reports = monitor.evaluate(0.5);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kOk);
  assert(contains(find(reports, "cloud input").message, "waiting"));

  reports = monitor.evaluate(3.0);
  const auto cloud = find(reports, "cloud input");
  assert(cloud.level == ll::HealthLevel::kError);
  assert(contains(cloud.message, "no point cloud received"));
  // Unused inputs are listed but OK.
  assert(find(reports, "imu input").level == ll::HealthLevel::kOk);
  assert(find(reports, "imu input").message == "not used");
  assert(find(reports, "odom tf").message == "not used");
}

void test_healthy_tracking_is_ok_everywhere_with_rates()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  monitor.evaluate(1.0);
  feedTracking(monitor, 1.0, 2.0);
  const auto reports = monitor.evaluate(2.0);
  for (const auto & report : reports) {
    assert(report.level == ll::HealthLevel::kOk);
  }
  const double rate = std::stod(value(find(reports, "cloud input"), "rate_hz"));
  assert(rate > 9.0 && rate < 11.0);
  assert(value(find(reports, "processing"), "max_sec") == "0.030");
  assert(ll::RuntimeHealthMonitor::worstLevel(reports) == ll::HealthLevel::kOk);
}

void test_cloud_that_stops_is_an_error_and_recovers()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  auto reports = monitor.evaluate(3.5);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "cloud input").message, "stopped"));
  // No accepted scan for > 2 s.
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  reports = monitor.evaluate(7.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kError);

  feedTracking(monitor, 7.0, 8.5);
  reports = monitor.evaluate(8.5);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kOk);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
}

void test_optional_stream_never_received_warns_but_stopped_is_error()
{
  ll::RuntimeHealthExpectations expect;
  expect.imu = true;
  expect.odom = true;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, expect);
  auto reports = monitor.evaluate(2.0);
  // IMU preintegration is on by default and works without an IMU: informational.
  assert(find(reports, "imu input").level == ll::HealthLevel::kOk);
  assert(contains(find(reports, "imu input").message, "inactive until it arrives"));
  // An explicitly enabled odometry input that never arrived is a WARN.
  assert(find(reports, "odom input").level == ll::HealthLevel::kWarn);

  for (double t = 2.0; t < 3.0; t += 0.005) {
    monitor.noteImuReceived(t);
  }
  reports = monitor.evaluate(3.0);
  assert(find(reports, "imu input").level == ll::HealthLevel::kOk);
  reports = monitor.evaluate(4.0);
  assert(find(reports, "imu input").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "imu input").message, "stopped"));
}

void test_stuck_callback_is_reported_while_it_runs()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  monitor.noteCloudReceived(0.0, 0.0);
  monitor.noteScanProcessingStarted(0.0);
  auto reports = monitor.evaluate(2.0);
  assert(find(reports, "processing").level == ll::HealthLevel::kOk);
  assert(value(find(reports, "processing"), "in_progress") == "true");
  reports = monitor.evaluate(6.0);
  assert(find(reports, "processing").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "processing").message, "stuck"));
  monitor.noteScanProcessingFinished(6.5);
  reports = monitor.evaluate(7.0);
  assert(find(reports, "processing").level != ll::HealthLevel::kError);
}

void test_slow_processing_is_an_overload_warning()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  for (double t = 0.0; t < 1.0; t += 0.2) {
    monitor.noteCloudReceived(t, 0.0);
    monitor.noteScanProcessingStarted(t);
    monitor.noteScanProcessingFinished(t + 0.18);
  }
  const auto reports = monitor.evaluate(1.0);
  assert(find(reports, "processing").level == ll::HealthLevel::kWarn);
  assert(contains(find(reports, "processing").message, "exceeds"));
}

void test_scan_latency_checks()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  for (double t = 0.0; t < 1.0; t += 0.1) {
    monitor.noteCloudReceived(t, 1.7e9);  // wall clock vs bag stamps
  }
  auto reports = monitor.evaluate(1.0);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kWarn);
  assert(contains(find(reports, "cloud input").message, "use_sim_time"));

  for (double t = 1.0; t < 2.0; t += 0.1) {
    monitor.noteCloudReceived(t, -3.0);
  }
  reports = monitor.evaluate(2.0);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kWarn);
  assert(contains(find(reports, "cloud input").message, "ahead"));

  ll::RuntimeHealthParams off;
  off.max_scan_latency_sec = 0.0;
  ll::RuntimeHealthMonitor unchecked;
  setup(unchecked, {}, off);
  unchecked.noteCloudReceived(0.1, 100.0);
  reports = unchecked.evaluate(0.5);
  assert(find(reports, "cloud input").level == ll::HealthLevel::kOk);
}

void test_clock_and_scan_rewinds_are_held_then_clear()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  assert(monitor.noteRosTime(0.0, 100.0) == 0.0);
  assert(monitor.noteRosTime(1.0, 101.0) == 0.0);
  const double rewind = monitor.noteRosTime(2.0, 5.0);
  assert(rewind > 95.9 && rewind < 96.1);
  auto reports = monitor.evaluate(3.0);
  assert(find(reports, "time").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "time").message, "ROS clock jumped back"));
  reports = monitor.evaluate(13.0);
  assert(find(reports, "time").level == ll::HealthLevel::kOk);
  assert(value(find(reports, "time"), "clock_rewind_count") == "1");

  monitor.noteScanStampRewind(14.0, 30.0);
  reports = monitor.evaluate(15.0);
  assert(find(reports, "time").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "time").message, "scan stamps jumped back"));

  monitor.noteScanOutOfOrder(30.0, 0.1);
  reports = monitor.evaluate(31.0);
  assert(find(reports, "time").level == ll::HealthLevel::kWarn);
  assert(value(find(reports, "time"), "out_of_order_scan_count") == "1");
}

void test_localization_summary_states()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  auto reports = monitor.evaluate(0.5);
  assert(find(reports, "localization").message == "waiting for the map");
  reports = monitor.evaluate(2.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kError);

  monitor.setMapLoaded(true);
  reports = monitor.evaluate(2.5);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  assert(contains(find(reports, "localization").message, "initial pose"));

  monitor.noteInitialPose(3.0);
  monitor.noteCloudReceived(3.05, 0.0);
  monitor.noteScanAccepted(3.1);
  monitor.noteAlignmentStatus(3.2, 1, "rejected: score above threshold");
  reports = monitor.evaluate(3.3);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  assert(contains(find(reports, "localization").message, "alignment: rejected"));

  monitor.clearInitialPose();
  reports = monitor.evaluate(3.4);
  assert(contains(find(reports, "localization").message, "initial pose"));
}

void test_localization_waits_for_the_first_scan()
{
  // Initial pose at activation, LiDAR starting 30 s later: not lost.
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  auto reports = monitor.evaluate(30.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
  assert(find(reports, "localization").message == "waiting for the first scan");
  assert(find(reports, "cloud input").level == ll::HealthLevel::kError);

  monitor.noteCloudReceived(30.0, 0.0);
  reports = monitor.evaluate(30.5);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
  // Scans arrive but none is accepted: counted from the first scan.
  reports = monitor.evaluate(32.5);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
}

void test_odom_tf_seeding()
{
  ll::RuntimeHealthExpectations expect;
  expect.odom_tf = true;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, expect);
  auto reports = monitor.evaluate(1.0);
  assert(find(reports, "odom tf").message == "no scan to seed");

  monitor.noteOdomTfSeedAttempt(false);
  reports = monitor.evaluate(2.0);
  assert(find(reports, "odom tf").level == ll::HealthLevel::kWarn);

  monitor.noteOdomTfSeedAttempt(true);
  monitor.noteOdomTfSeedAttempt(true);
  reports = monitor.evaluate(3.0);
  assert(find(reports, "odom tf").level == ll::HealthLevel::kOk);

  monitor.noteOdomTfSeedAttempt(true);
  monitor.noteOdomTfSeedAttempt(false);
  reports = monitor.evaluate(4.0);
  assert(find(reports, "odom tf").level == ll::HealthLevel::kWarn);

  monitor.noteOdomTfSeedAttempt(false);
  reports = monitor.evaluate(5.0);
  assert(find(reports, "odom tf").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "odom tf").message, "stopped"));
}

// Tracking at 10 Hz, then scans that fail alignment at ERROR (not accepted).
void feedAlignmentErrors(
  ll::RuntimeHealthMonitor & monitor, double from, double to,
  const std::string & message = "filtered_scan_empty")
{
  for (double t = from; t < to - 1e-9; t += 0.1) {
    monitor.noteCloudReceived(t, 0.05);
    monitor.noteScanProcessingStarted(t);
    monitor.noteScanProcessingFinished(t + 0.03);
    monitor.noteAlignmentStatus(t + 0.03, 2, message);
  }
}

ll::RuntimeHealthMonitor & trackingMonitor(
  ll::RuntimeHealthMonitor & monitor, const ll::RuntimeHealthParams & params = {})
{
  setup(monitor, {}, params);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 3.0);
  return monitor;
}

void test_single_alignment_error_is_a_warning()
{
  // One empty scan among accepted ones (the Koide outdoor_hard_02b case): the 1 Hz
  // report must not turn localization ERROR because it sampled that scan.
  ll::RuntimeHealthMonitor monitor;
  trackingMonitor(monitor);
  feedAlignmentErrors(monitor, 3.0, 3.1);
  auto reports = monitor.evaluate(3.15);
  auto localization = find(reports, "localization");
  assert(localization.level == ll::HealthLevel::kWarn);
  assert(localization.message == "alignment: filtered_scan_empty");
  assert(value(localization, "alignment_level") == "2");
  assert(value(localization, "alignment_error_run_sec") == "0.000");

  // The next scan is fine again: back to OK.
  feedTracking(monitor, 3.2, 3.3);
  reports = monitor.evaluate(3.4);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
}

void test_short_run_of_alignment_errors_stays_a_warning()
{
  ll::RuntimeHealthMonitor monitor;
  trackingMonitor(monitor);
  feedAlignmentErrors(monitor, 3.0, 3.8);  // 8 scans, 0.7 s
  auto reports = monitor.evaluate(3.85);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);

  // An accepted scan between two short runs restarts the run.
  feedTracking(monitor, 3.8, 3.9);
  feedAlignmentErrors(monitor, 3.9, 4.7);
  reports = monitor.evaluate(4.75);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  // A WARN status (rejected scan) ends a run of ERROR statuses as well.
  monitor.noteCloudReceived(4.7, 0.05);
  monitor.noteAlignmentStatus(4.73, 1, "fitness_score_over_threshold_rejected");
  feedAlignmentErrors(monitor, 4.8, 5.5);
  reports = monitor.evaluate(5.55);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
}

void test_persistent_alignment_errors_escalate_to_error()
{
  ll::RuntimeHealthMonitor monitor;
  trackingMonitor(monitor);
  feedAlignmentErrors(monitor, 3.0, 4.2);  // 1.1 s of ERROR statuses
  auto reports = monitor.evaluate(4.25);
  auto localization = find(reports, "localization");
  assert(localization.level == ll::HealthLevel::kError);
  assert(contains(localization.message, "alignment: filtered_scan_empty (every scan for 1.1 s)"));
  assert(value(localization, "alignment_error_run_sec") == "1.100");

  // Recovery: one good scan clears it.
  feedTracking(monitor, 4.2, 4.3);
  reports = monitor.evaluate(4.4);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
  assert(value(find(reports, "localization"), "alignment_error_run_sec") == "0.000");
}

void test_alignment_error_sec_parameter()
{
  // 0: every ERROR status at once (the behaviour before the debounce).
  ll::RuntimeHealthParams immediate;
  immediate.alignment_error_sec = 0.0;
  ll::RuntimeHealthMonitor monitor;
  trackingMonitor(monitor, immediate);
  feedAlignmentErrors(monitor, 3.0, 3.1);
  auto reports = monitor.evaluate(3.15);
  assert(find(reports, "localization").level == ll::HealthLevel::kError);
  assert(find(reports, "localization").message == "alignment: filtered_scan_empty");

  // A longer window holds the WARN longer.
  ll::RuntimeHealthParams slow;
  slow.alignment_error_sec = 3.0;
  ll::RuntimeHealthMonitor slow_monitor;
  trackingMonitor(slow_monitor, slow);
  feedAlignmentErrors(slow_monitor, 3.0, 4.5);
  reports = slow_monitor.evaluate(4.55);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
}

void test_rejected_scans_still_reach_error_through_the_acceptance_timeout()
{
  // The no-accepted-scan clock is independent of the alignment debounce: scans
  // that keep failing are ERROR after localization_error_sec whatever their level.
  ll::RuntimeHealthParams params;
  params.alignment_error_sec = 100.0;
  ll::RuntimeHealthMonitor monitor;
  trackingMonitor(monitor, params);
  feedAlignmentErrors(monitor, 3.0, 8.5);
  const auto reports = monitor.evaluate(8.5);
  assert(find(reports, "localization").level == ll::HealthLevel::kError);
  assert(contains(find(reports, "localization").message, "no scan accepted"));
}

void test_peek_without_a_new_window_keeps_the_window()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  monitor.evaluate(1.0);
  feedTracking(monitor, 1.0, 1.5);
  // A fast check halfway reads the window so far and leaves it running.
  auto reports = monitor.evaluate(1.5, false);
  assert(value(find(reports, "processing"), "window_scans") == "5");
  feedTracking(monitor, 1.5, 2.0);
  reports = monitor.evaluate(2.0);
  assert(value(find(reports, "processing"), "window_scans") == "10");
  const double rate = std::stod(value(find(reports, "cloud input"), "rate_hz"));
  assert(rate > 9.0 && rate < 11.0);
  reports = monitor.evaluate(2.05, false);
  assert(value(find(reports, "processing"), "window_scans") == "0");
}

void test_a_short_dropout_is_an_error_a_fast_check_catches()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 0.95);  // the last scan at 0.9 s
  auto reports = monitor.evaluate(1.0);
  assert(ll::RuntimeHealthMonitor::windowFreeErrors(reports).empty());
  // The last scan came at 0.9 s. If scans resume at 1.96 s, the 1.06 s dropout
  // lies between the publications at 1.0 and 2.0 s and neither sees it; a 0.1 s
  // check at 1.95 s does, without starting a new window.
  reports = monitor.evaluate(1.95, false);
  const auto errors = ll::RuntimeHealthMonitor::windowFreeErrors(reports);
  assert(errors.size() == 1 && errors.front() == "cloud input");
}

void test_window_free_errors_leave_out_odom_tf()
{
  ll::RuntimeHealthExpectations expect;
  expect.odom_tf = true;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, expect);
  monitor.noteOdomTfSeedAttempt(true);
  monitor.evaluate(1.0);
  monitor.noteOdomTfSeedAttempt(false);
  const auto reports = monitor.evaluate(2.0);
  assert(find(reports, "odom tf").level == ll::HealthLevel::kError);
  for (const auto & name : ll::RuntimeHealthMonitor::windowFreeErrors(reports)) {
    assert(name != "odom tf");
  }
}

void test_start_clears_counters_but_keeps_configuration()
{
  ll::RuntimeHealthExpectations expect;
  expect.imu = true;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, expect);
  monitor.noteCloudReceived(0.1, 0.0);
  monitor.noteScanOutOfOrder(0.2, 0.1);
  monitor.start(10.0);
  const auto reports = monitor.evaluate(10.5);
  assert(value(find(reports, "cloud input"), "received_count") == "0");
  assert(value(find(reports, "time"), "out_of_order_scan_count") == "0");
  assert(value(find(reports, "imu input"), "expected") == "true");
}

// Tracking at 10 Hz where every accepted scan carries the given correction.
void feedCorrections(
  ll::RuntimeHealthMonitor & monitor, double from, double to, double dx, double dy,
  double dyaw, bool alternate = false)
{
  int k = 0;
  for (double t = from; t < to; t += 0.1, ++k) {
    const double sign = alternate && (k % 2) ? -1.0 : 1.0;
    monitor.noteCloudReceived(t, 0.05);
    monitor.noteScanProcessingStarted(t);
    monitor.noteScanProcessingFinished(t + 0.03);
    monitor.noteScanAccepted(t + 0.03, sign * dx, sign * dy, sign * dyaw);
    monitor.noteAlignmentStatus(t + 0.03, 0, "ok");
  }
}

void test_pose_consistency_is_off_by_default()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedCorrections(monitor, 0.0, 5.0, 0.1, 0.0, 0.0);
  const auto report = find(monitor.evaluate(5.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kOk);
  assert(contains(report.message, "off"));
}

void test_pose_consistency_warns_on_a_one_way_slide_only()
{
  ll::RuntimeHealthParams params;
  params.pose_consistency_window_sec = 5.0;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, {}, params);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  // Noise that cancels: 0.2 m corrections back and forth.
  feedCorrections(monitor, 0.0, 10.0, 0.2, 0.0, 0.0, true);
  auto report = find(monitor.evaluate(10.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kOk);
  // A slide along y: 5 cm per scan for 3 s adds up to 1.5 m.
  feedCorrections(monitor, 10.0, 13.0, 0.0, 0.05, 0.0);
  report = find(monitor.evaluate(13.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kWarn);
  assert(contains(report.message, "sliding"));
  assert(value(report, "net_correction_y_m").substr(0, 3) == "1.5");
  // Reporting only: never an ERROR, so the safety gate's stop is unchanged.
  assert(ll::RuntimeHealthMonitor::windowFreeErrors(monitor.evaluate(13.0)).empty());
  // Once the slide has left the window, OK again.
  feedCorrections(monitor, 13.0, 19.0, 0.0, 0.0, 0.0);
  report = find(monitor.evaluate(19.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kOk);
}

void test_pose_consistency_warns_on_yaw_and_clears_on_a_new_pose()
{
  ll::RuntimeHealthParams params;
  params.pose_consistency_window_sec = 5.0;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, {}, params);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  // 0.01 rad per scan for 1 s: 5.7 deg, under the 10 deg default.
  feedCorrections(monitor, 0.0, 1.0, 0.0, 0.0, 0.01);
  auto report = find(monitor.evaluate(1.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kOk);
  // 0.01 rad per scan for 1 s more: 11.5 deg.
  feedCorrections(monitor, 1.0, 2.0, 0.0, 0.0, 0.01);
  report = find(monitor.evaluate(2.0), "pose consistency");
  assert(report.level == ll::HealthLevel::kWarn);
  // A pose set on purpose is not drift.
  monitor.noteInitialPose(2.05);
  report = find(monitor.evaluate(2.1), "pose consistency");
  assert(report.level == ll::HealthLevel::kOk);
  assert(value(report, "corrections_in_window") == "0");
}

// A wrong pose whose scans keep passing the score threshold: few points on the map.
void test_accepted_scans_with_few_points_on_the_map_do_not_count_as_localized()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto feed = [nan](ll::RuntimeHealthMonitor & m, double from, double to, double ratio) {
      for (double t = from; t < to; t += 0.1) {
        m.noteCloudReceived(t, 0.05);
        m.noteScanAccepted(t, nan, nan, nan, ratio);
        m.noteAlignmentStatus(t, 0, "ok");
      }
    };
  ll::RuntimeHealthParams params;
  params.localization_error_sec = 1.0;
  params.localization_recover_sec = 0.0;  // the threshold alone
  for (const double minimum : {0.0, 0.5}) {
    params.localization_min_inlier_ratio = minimum;
    ll::RuntimeHealthMonitor monitor;
    setup(monitor, {}, params);
    monitor.setMapLoaded(true);
    monitor.noteInitialPose(0.0);
    feed(monitor, 0.0, 3.0, 0.8);
    assert(find(monitor.evaluate(3.0), "localization").level == ll::HealthLevel::kOk);
    feed(monitor, 3.0, 5.0, 0.2);
    auto report = find(monitor.evaluate(5.0), "localization");
    if (minimum == 0.0) {
      assert(report.level == ll::HealthLevel::kOk);
      continue;
    }
    assert(report.level == ll::HealthLevel::kError);
    assert(contains(report.message, "inlier ratio 0.20, minimum 0.50"));
    assert(value(report, "low_inlier_scan_count") != "0");
    // A pose set while lost is a guess: poorly matching scans do not clear the ERROR.
    monitor.noteInitialPose(5.0);
    feed(monitor, 5.0, 6.0, 0.3);
    assert(find(monitor.evaluate(6.0), "localization").level == ll::HealthLevel::kError);
    // An unknown ratio does not count either; a good one clears it at once.
    feed(monitor, 6.0, 6.5, nan);
    assert(find(monitor.evaluate(6.5), "localization").level == ll::HealthLevel::kError);
    feed(monitor, 6.5, 6.6, 0.8);
    assert(find(monitor.evaluate(6.6), "localization").level == ll::HealthLevel::kOk);
  }
}

// 10 m along a street: most points are near the map, but not close to it.
void test_accepted_scans_with_a_high_fitness_do_not_count_as_localized()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto feed = [nan](ll::RuntimeHealthMonitor & m, double from, double to, double fitness) {
      for (double t = from; t < to; t += 0.1) {
        m.noteCloudReceived(t, 0.05);
        m.noteScanAccepted(t, nan, nan, nan, 0.7, fitness);
        m.noteAlignmentStatus(t, 0, "ok");
      }
    };
  ll::RuntimeHealthParams params;
  params.localization_error_sec = 1.0;
  params.localization_recover_sec = 0.0;  // the threshold alone
  params.localization_min_inlier_ratio = 0.5;
  for (const double maximum : {0.0, 0.5}) {
    params.localization_max_fitness = maximum;
    ll::RuntimeHealthMonitor monitor;
    setup(monitor, {}, params);
    monitor.setMapLoaded(true);
    monitor.noteInitialPose(0.0);
    feed(monitor, 0.0, 3.0, 0.1);
    assert(find(monitor.evaluate(3.0), "localization").level == ll::HealthLevel::kOk);
    feed(monitor, 3.0, 5.0, 1.6);
    auto report = find(monitor.evaluate(5.0), "localization");
    if (maximum == 0.0) {
      assert(report.level == ll::HealthLevel::kOk);
      continue;
    }
    assert(report.level == ll::HealthLevel::kError);
    assert(contains(report.message, "fitness 1.60, maximum 0.50"));
    assert(value(report, "high_fitness_scan_count") != "0");
    assert(value(report, "low_inlier_scan_count") == "0");
    feed(monitor, 5.0, 5.5, nan);
    assert(find(monitor.evaluate(5.5), "localization").level == ll::HealthLevel::kError);
    feed(monitor, 5.5, 5.6, 0.1);
    assert(find(monitor.evaluate(5.6), "localization").level == ll::HealthLevel::kOk);
  }
}

// One scan, accepted or not; the localizer notes the status first. `level`: a scan
// accepted on a retry has a WARN status.
void feedScan(
  ll::RuntimeHealthMonitor & monitor, double t, bool accepted, std::uint8_t level = 0)
{
  monitor.noteCloudReceived(t, 0.05);
  if (accepted) {
    monitor.noteAlignmentStatus(t, level, level == 0 ? "ok" : "recovered_from_last_pose");
    monitor.noteScanAccepted(t);
  } else {
    monitor.noteAlignmentStatus(t, 1, "fitness_score_over_threshold_rejected");
  }
}

// Koide outdoor_kidnap_a: the sensor was covered and carried 25 m. As it was uncovered 4 scans
// passed at the old pose, 52 m off, and none after. That opened the safety gate for seconds.
void test_a_lost_localizer_is_not_found_again_by_a_few_accepted_scans()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  assert(find(monitor.evaluate(20.0), "localization").level == ll::HealthLevel::kError);
  auto lost = [&](double t) {
      return find(monitor.evaluate(t), "localization").level == ll::HealthLevel::kError;
    };
  double t = 20.0;
  for (int i = 0; i < 4; ++i, t += 0.2) {
    feedScan(monitor, t, true);
    assert(lost(t));
  }
  assert(contains(find(monitor.evaluate(t), "localization").message, "confirm"));
  for (int i = 0; i < 40; ++i, t += 0.1) {
    feedScan(monitor, t, false);
    assert(lost(t));
  }
  // A rejected scan starts the count again.
  for (int i = 0; i < 9; ++i, t += 0.1) {feedScan(monitor, t, true);}
  feedScan(monitor, t, false);
  t += 0.1;
  for (int i = 0; i < 9; ++i, t += 0.1) {
    feedScan(monitor, t, true);
    assert(lost(t));
  }
  // So does a gap: a scan long ago and one now do not show a second of tracking.
  t += 3.0;
  feedScan(monitor, t, true);
  assert(lost(t));
  for (int i = 0; i < 12; ++i) {
    t += 0.1;
    feedScan(monitor, t, true);
  }
  assert(find(monitor.evaluate(t), "localization").level == ll::HealthLevel::kOk);
  // Not lost: single accepted scans between rejected ones count, as before.
  for (int i = 0; i < 100; ++i) {
    t += 0.1;
    feedScan(monitor, t, i % 10 == 9);
    assert(!lost(t));
  }
}

std::string confirmed(ll::RuntimeHealthMonitor & monitor, double t)
{
  const auto report = find(monitor.evaluate(t), "localization");
  for (const auto & value : report.values) {
    if (value.first == "confirmed_since_start") {return value.second;}
  }
  return "<missing>";
}

// Istanbul, 2600 s: started 3.5 m off the map, no scan matched it, and the gate opened for
// 1.5 s because localization was OK until the ERROR was due.
void test_a_start_is_confirmed_by_matching_scans_only()
{
  ll::RuntimeHealthParams params;
  params.localization_min_inlier_ratio = 0.5;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, {}, params);
  monitor.setMapLoaded(true);
  assert(confirmed(monitor, 0.0) == "false");
  monitor.noteInitialPose(0.0);
  assert(confirmed(monitor, 0.0) == "false");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto scan = [&](double t, double inlier_ratio) {
      monitor.noteCloudReceived(t, 0.05);
      monitor.noteAlignmentStatus(t, 0, "ok");
      monitor.noteScanAccepted(t, nan, nan, nan, inlier_ratio);
    };
  double t = 0.1;
  for (int i = 0; i < 20; ++i, t += 0.1) {
    scan(t, 0.2);
    assert(confirmed(monitor, t) == "false");
  }
  // A few matching scans do not do, as after a loss.
  for (int i = 0; i < 5; ++i, t += 0.1) {scan(t, 0.9);}
  scan(t, 0.2);
  t += 0.1;
  for (int i = 0; i < 9; ++i, t += 0.1) {
    scan(t, 0.9);
    assert(confirmed(monitor, t) == "false");
  }
  for (int i = 0; i < 3; ++i, t += 0.1) {scan(t, 0.9);}
  assert(confirmed(monitor, t) == "true");
  // From here on the ERROR tells when localization is lost.
  for (int i = 0; i < 100; ++i, t += 0.1) {scan(t, 0.2);}
  assert(confirmed(monitor, t) == "true");
  assert(find(monitor.evaluate(t), "localization").level == ll::HealthLevel::kError);
  monitor.start(t);
  assert(confirmed(monitor, t) == "false");
}

void test_scans_accepted_on_a_retry_find_a_lost_localizer_again()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  for (double t = 20.0; t < 21.5; t += 0.1) {feedScan(monitor, t, true, 1);}
  const auto report = find(monitor.evaluate(21.5), "localization");
  assert(report.level == ll::HealthLevel::kWarn);
  assert(contains(report.message, "recovered_from_last_pose"));
}

void test_a_lost_localizer_counts_the_first_accepted_scan_with_recovery_off()
{
  ll::RuntimeHealthParams params;
  params.localization_recover_sec = 0.0;
  ll::RuntimeHealthMonitor monitor;
  setup(monitor, {}, params);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  feedScan(monitor, 20.0, true);
  assert(find(monitor.evaluate(20.0), "localization").level == ll::HealthLevel::kOk);
}

// A covered LiDAR that keeps sending empty scans: the ERROR must not fall back to a WARN when
// localization_warn_sec is reached, which opened the safety gate while the robot was blind.
void test_failing_scans_stay_an_error_past_the_warning_time()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  for (double t = 1.0; t < 8.0; t += 0.1) {
    monitor.noteCloudReceived(t, 0.05);
    monitor.noteAlignmentStatus(t, 2, "filtered_scan_empty");
    if (t > 2.1) {
      assert(find(monitor.evaluate(t), "localization").level == ll::HealthLevel::kError);
    }
  }
}

}  // namespace

// Scans that arrive but never match, as after a kidnap or a wrong reset.
void feedRejected(ll::RuntimeHealthMonitor & monitor, double from, double to)
{
  for (double t = from; t < to - 1e-9; t += 0.1) {
    monitor.noteCloudReceived(t, 0.05);
    monitor.noteAlignmentStatus(t + 0.03, 1, "fitness_score_over_threshold_rejected");
  }
}

void test_a_pose_set_while_lost_holds_the_error_until_a_scan_matches()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  feedRejected(monitor, 1.0, 7.0);
  auto reports = monitor.evaluate(7.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kError);

  // A reset (an operator's or the recovery's) that no scan has matched yet.
  monitor.noteInitialPose(7.0);
  feedRejected(monitor, 7.0, 8.0);
  reports = monitor.evaluate(8.0);
  const auto & lost = find(reports, "localization");
  assert(lost.level == ll::HealthLevel::kError);
  assert(contains(lost.message, "a pose was set since"));
  assert(value(lost, "reset_while_lost") == "true");

  // Accepted scans end it once they have gone on for localization_recover_sec.
  feedTracking(monitor, 8.0, 8.5);
  assert(find(monitor.evaluate(8.5), "localization").level == ll::HealthLevel::kError);
  feedTracking(monitor, 8.5, 9.5);
  reports = monitor.evaluate(9.5);
  assert(find(reports, "localization").level == ll::HealthLevel::kOk);
  assert(value(find(reports, "localization"), "reset_while_lost") == "false");
}

void test_a_pose_set_while_tracking_restarts_the_clock()
{
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  monitor.setMapLoaded(true);
  monitor.noteInitialPose(0.0);
  feedTracking(monitor, 0.0, 1.0);
  feedRejected(monitor, 1.0, 4.0);
  auto reports = monitor.evaluate(4.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  // Not lost yet: the reset restarts the time without an accepted scan.
  monitor.noteInitialPose(4.0);
  feedRejected(monitor, 4.0, 8.0);
  reports = monitor.evaluate(8.0);
  assert(find(reports, "localization").level == ll::HealthLevel::kWarn);
  assert(value(find(reports, "localization"), "reset_while_lost") == "false");
}

// Scans every 0.1 s from `from` to `to`; keep(i) says which arrive.
template<typename Keep>
void feedStamps(ll::RuntimeHealthMonitor & monitor, int from, int to, Keep keep)
{
  for (int i = from; i < to; ++i) {
    if (keep(i)) {
      monitor.noteCloudReceived(0.1 * i, 0.05, 1000.0 + 0.1 * i);
    }
  }
}

double missingRatio(const ll::HealthReport & report)
{
  for (const auto & value : report.values) {
    if (value.first == "missing_scan_ratio") {
      return std::stod(value.second);
    }
  }
  assert(false);
  return 0.0;
}

void test_missing_scans_are_estimated_from_the_stamps()
{
  // 2 of 5 scans get lost on the way, in no regular pattern.
  const auto lossy = [](int i) {return i % 5 != 1 && i % 5 != 2;};
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  feedStamps(monitor, 0, 5, lossy);  // 3 scans
  assert(std::isnan(missingRatio(find(monitor.evaluate(0.5), "cloud input"))));  // too few
  feedStamps(monitor, 5, 200, lossy);
  auto cloud = find(monitor.evaluate(20.0), "cloud input");
  assert(cloud.level == ll::HealthLevel::kWarn);  // never an ERROR: the gate stays open
  assert(contains(cloud.message, "40 % of the scans are missing"));
  assert(std::abs(missingRatio(cloud) - 0.4) < 0.03);

  // The WARN clears once the last 10 s are complete.
  feedStamps(monitor, 200, 310, [](int) {return true;});
  cloud = find(monitor.evaluate(31.0), "cloud input");
  assert(cloud.level == ll::HealthLevel::kOk);
  assert(missingRatio(cloud) < 0.01);

  // 1 of 10 is below the limit; 0 turns the WARN off and still reports the share.
  ll::RuntimeHealthMonitor few;
  setup(few);
  feedStamps(few, 0, 200, [](int i) {return i % 10 != 3;});
  cloud = find(few.evaluate(20.0), "cloud input");
  assert(cloud.level == ll::HealthLevel::kOk);
  assert(std::abs(missingRatio(cloud) - 0.1) < 0.02);
  ll::RuntimeHealthParams off;
  off.max_missing_scan_ratio = 0.0;
  ll::RuntimeHealthMonitor unchecked;
  setup(unchecked, {}, off);
  feedStamps(unchecked, 0, 200, lossy);
  cloud = find(unchecked.evaluate(20.0), "cloud input");
  assert(cloud.level == ll::HealthLevel::kOk);
  assert(missingRatio(cloud) > 0.3);
}

void test_jitter_a_pause_and_a_rewind_are_not_missing_scans()
{
  // Stamps set by software, up to 10 ms early or late.
  const double jitter[] = {0.0, 1.0, -0.7, 0.3, -1.0, 0.7, -0.3};
  ll::RuntimeHealthMonitor monitor;
  setup(monitor);
  for (int i = 0; i < 100; ++i) {
    monitor.noteCloudReceived(0.1 * i, 0.05, 1000.0 + 0.1 * i + 0.01 * jitter[i % 7]);
  }
  assert(missingRatio(find(monitor.evaluate(10.0), "cloud input")) < 0.01);

  // Up to 30 ms: no period to go by, so no estimate and no WARN.
  ll::RuntimeHealthMonitor irregular;
  setup(irregular);
  for (int i = 0; i < 100; ++i) {
    irregular.noteCloudReceived(0.1 * i, 0.05, 1000.0 + 0.1 * i + 0.03 * jitter[i % 7]);
  }
  auto report = find(irregular.evaluate(10.0), "cloud input");
  assert(report.level == ll::HealthLevel::kOk);
  assert(std::isnan(missingRatio(report)));

  // A LiDAR that paused for 5 s is reported as stopped, not as missing scans.
  feedStamps(monitor, 150, 200, [](int) {return true;});
  auto cloud = find(monitor.evaluate(20.0), "cloud input");
  assert(cloud.level == ll::HealthLevel::kOk);
  assert(missingRatio(cloud) < 0.1);

  // A bag that starts over: the stamps go back, nothing is missing.
  for (int i = 0; i < 50; ++i) {
    monitor.noteCloudReceived(20.0 + 0.1 * i, 0.05, 1000.0 + 0.1 * i);
  }
  assert(missingRatio(find(monitor.evaluate(25.0), "cloud input")) < 0.01);
}

int main()
{
  test_cloud_never_received_is_an_error_after_the_timeout();
  test_healthy_tracking_is_ok_everywhere_with_rates();
  test_cloud_that_stops_is_an_error_and_recovers();
  test_optional_stream_never_received_warns_but_stopped_is_error();
  test_stuck_callback_is_reported_while_it_runs();
  test_slow_processing_is_an_overload_warning();
  test_scan_latency_checks();
  test_clock_and_scan_rewinds_are_held_then_clear();
  test_localization_summary_states();
  test_localization_waits_for_the_first_scan();
  test_odom_tf_seeding();
  test_single_alignment_error_is_a_warning();
  test_short_run_of_alignment_errors_stays_a_warning();
  test_persistent_alignment_errors_escalate_to_error();
  test_alignment_error_sec_parameter();
  test_rejected_scans_still_reach_error_through_the_acceptance_timeout();
  test_start_clears_counters_but_keeps_configuration();
  test_peek_without_a_new_window_keeps_the_window();
  test_a_short_dropout_is_an_error_a_fast_check_catches();
  test_window_free_errors_leave_out_odom_tf();
  test_a_pose_set_while_lost_holds_the_error_until_a_scan_matches();
  test_a_pose_set_while_tracking_restarts_the_clock();
  test_pose_consistency_is_off_by_default();
  test_pose_consistency_warns_on_a_one_way_slide_only();
  test_pose_consistency_warns_on_yaw_and_clears_on_a_new_pose();
  test_accepted_scans_with_few_points_on_the_map_do_not_count_as_localized();
  test_accepted_scans_with_a_high_fitness_do_not_count_as_localized();
  test_missing_scans_are_estimated_from_the_stamps();
  test_jitter_a_pause_and_a_rewind_are_not_missing_scans();
  test_a_lost_localizer_is_not_found_again_by_a_few_accepted_scans();
  test_a_start_is_confirmed_by_matching_scans_only();
  test_scans_accepted_on_a_retry_find_a_lost_localizer_again();
  test_a_lost_localizer_counts_the_first_accepted_scan_with_recovery_off();
  test_failing_scans_stay_an_error_past_the_warning_time();
  return 0;
}
