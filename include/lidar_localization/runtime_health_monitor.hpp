#ifndef LIDAR_LOCALIZATION_RUNTIME_HEALTH_MONITOR_HPP_
#define LIDAR_LOCALIZATION_RUNTIME_HEALTH_MONITOR_HPP_

// Runtime health watchdog: what the localizer receives, how long it takes, and
// whether it still localizes, evaluated on a timer of its own.
//
// /alignment_status is published once per scan, so it goes silent exactly when the
// LiDAR stops, a callback hangs, or the clock is wrong. This monitor is fed
// timestamps by the callbacks (each note* call takes a few hundred nanoseconds and
// its own mutex, never the localizer's state lock) and is evaluated from a wall
// timer in its own callback group, so it still reports while a scan callback is
// blocked. The component publishes the reports on /diagnostics, the topic that
// diagnostic_aggregator and rqt_robot_monitor read.
//
// A stream that never arrived is a configuration question; one that arrived and
// stopped is a fault. Times are seconds of a monotonic clock the caller picks
// (the component uses the steady clock, so a paused or rewound /clock does not
// hide a dead sensor); the ROS time is passed separately for the clock checks.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace lidar_localization
{

// diagnostic_msgs/DiagnosticStatus levels.
enum class HealthLevel : std::uint8_t
{
  kOk = 0,
  kWarn = 1,
  kError = 2,
  kStale = 3,
};

inline const char * healthLevelName(HealthLevel level)
{
  switch (level) {
    case HealthLevel::kOk: return "OK";
    case HealthLevel::kWarn: return "WARN";
    case HealthLevel::kError: return "ERROR";
    case HealthLevel::kStale: return "STALE";
  }
  return "UNKNOWN";
}

struct HealthReport
{
  // Short task name: "cloud input", "imu input", ... (the component prefixes the
  // node name, as diagnostic_updater does).
  std::string name;
  HealthLevel level{HealthLevel::kOk};
  std::string message;
  std::vector<std::pair<std::string, std::string>> values;
};

struct RuntimeHealthParams
{
  // A stream that arrived and then went quiet this long is an ERROR.
  double cloud_timeout_sec{1.0};
  double imu_timeout_sec{0.5};
  double odom_timeout_sec{1.0};
  // A scan callback running this long is reported as stuck (ERROR).
  double processing_stuck_sec{5.0};
  // No accepted scan (or initial pose) for this long while scans arrive.
  double localization_warn_sec{2.0};
  double localization_error_sec{5.0};
  // An accepted scan with a smaller share of its points on the map (inlier ratio, or
  // an unknown one) does not count as localized for the two times above. A wrong pose
  // can keep passing the score threshold; far fewer of its points land on the map.
  // The pose is still published and tracking does not change. 0 = every accepted scan.
  double localization_min_inlier_ratio{0.0};
  // The same for an accepted scan whose registration fitness (mean squared distance to
  // the map, m^2) is above this, or unknown. Along a street a pose 10 m off can keep
  // most of its points near the map; its fitness still stands out. 0 = off.
  double localization_max_fitness{0.0};
  // Once lost (ERROR for want of accepted scans), localization is found again only when
  // scans were accepted for this long without a rejected one or a gap of
  // kRecoverMaxGapSec between them. A few scans can pass at a wrong pose, for example
  // while a covered LiDAR is being uncovered. 0 = the first accepted scan is enough.
  double localization_recover_sec{1.0};
  // An alignment status at ERROR (the scan could not be prepared or registered)
  // turns localization ERROR only once consecutive ERROR statuses have lasted
  // this long; a shorter run is a WARN, so one empty or sparse scan does not
  // stop the robot. 0 = every ERROR status at once.
  double alignment_error_sec{1.0};
  // Mean (node clock - scan header stamp) above this, or below its negative, is a
  // WARN: use_sim_time off with a bag, an unsynchronized sensor clock, or scans
  // queued behind slow processing. 0 turns the check off.
  double max_scan_latency_sec{1.0};
  // A larger share of scans missing over the last 10 s, estimated from the gaps
  // between the header stamps, is a WARN: clouds lost on the way, or dropped because
  // processing is too slow. A LiDAR that sends at a lower rate misses none. 0 = off.
  double max_missing_scan_ratio{0.2};
  // How long a clock rewind or an out-of-order scan stays reported.
  double event_hold_sec{10.0};
  // A ROS time step back larger than this is a clock rewind.
  double clock_rewind_tolerance_sec{0.05};
  // Nominal scan period; the mean processing time above it is an overload WARN.
  double scan_period_sec{0.1};
  // Pose consistency (opt-in, reporting only): the corrections of the accepted
  // scans (registered pose minus its seed, in the map frame) summed over this
  // window. A healthy localizer's corrections are small and cancel; a slide along
  // a corridor or a lock onto the wrong place adds up in one direction. A net
  // translation above pose_consistency_warn_m or a net yaw above
  // pose_consistency_warn_yaw_deg is a WARN, never an ERROR. The thresholds are
  // site-specific. 0 turns the task off.
  double pose_consistency_window_sec{0.0};
  double pose_consistency_warn_m{1.0};
  double pose_consistency_warn_yaw_deg{10.0};
};

// Which inputs the configuration uses. Unused ones are reported as OK "not used"
// so a monitor shows the same task list on every robot.
struct RuntimeHealthExpectations
{
  bool imu{false};
  bool odom{false};
  bool twist{false};
  bool odom_tf{false};
};

namespace detail
{

inline std::string formatHealthNumber(double value, int precision = 3)
{
  if (!std::isfinite(value)) {
    return "nan";
  }
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return buffer;
}

inline bool finite(double value) {return std::isfinite(value);}

}  // namespace detail

// One input stream: receive count, last receive time, and the window rate.
struct HealthStreamState
{
  std::uint64_t received_count{0};
  std::uint64_t window_count{0};
  double last_receive_sec{std::numeric_limits<double>::quiet_NaN()};
  double first_receive_sec{std::numeric_limits<double>::quiet_NaN()};
};

struct HealthStreamEvaluationInput
{
  bool expected{true};
  // Required streams (the cloud) are an ERROR when they never arrive; optional
  // ones are reported at never_received_level.
  bool required{false};
  HealthLevel never_received_level{HealthLevel::kWarn};
  double timeout_sec{1.0};
  std::uint64_t received_count{0};
  double since_last_receive_sec{std::numeric_limits<double>::quiet_NaN()};
  double since_monitor_start_sec{0.0};
  double rate_hz{std::numeric_limits<double>::quiet_NaN()};
};

inline HealthReport evaluateHealthStream(
  const std::string & name,
  const std::string & what,
  const HealthStreamEvaluationInput & input)
{
  using detail::formatHealthNumber;
  HealthReport report;
  report.name = name;
  report.values.emplace_back("expected", input.expected ? "true" : "false");
  report.values.emplace_back("received_count", std::to_string(input.received_count));
  report.values.emplace_back("rate_hz", formatHealthNumber(input.rate_hz, 2));
  report.values.emplace_back(
    "since_last_message_sec", formatHealthNumber(input.since_last_receive_sec));
  report.values.emplace_back("timeout_sec", formatHealthNumber(input.timeout_sec));
  if (!input.expected) {
    report.message = "not used";
    return report;
  }
  const double timeout = input.timeout_sec > 0.0 ? input.timeout_sec : 1.0;
  if (input.received_count == 0) {
    if (input.since_monitor_start_sec < timeout) {
      report.message = "waiting for the first " + what;
      return report;
    }
    report.level = input.required ? HealthLevel::kError : input.never_received_level;
    report.message = "no " + what + " received in " +
      formatHealthNumber(input.since_monitor_start_sec, 1) + " s";
    if (!input.required) {
      report.message += "; what uses it stays inactive until it arrives";
    }
    return report;
  }
  if (detail::finite(input.since_last_receive_sec) && input.since_last_receive_sec > timeout) {
    report.level = HealthLevel::kError;
    report.message = what + " stopped: none for " +
      formatHealthNumber(input.since_last_receive_sec, 1) + " s (timeout " +
      formatHealthNumber(timeout, 1) + " s)";
    return report;
  }
  report.message = "ok";
  return report;
}

// The share of scans missing between the given header stamps (oldest first), and the
// scan period it is based on; NaN with too few gaps to tell, or when they are no
// multiples of one period (a LiDAR without a fixed rate, strongly jittering stamps).
struct MissingScanEstimate
{
  double ratio{std::numeric_limits<double>::quiet_NaN()};
  double period_sec{std::numeric_limits<double>::quiet_NaN()};
};

// Gaps above max_gap_sec are a stream that stopped, not single missing scans. The
// shortest gaps give the period, so a stream where every second scan is missing
// without exception looks like a complete one at half the rate.
inline MissingScanEstimate estimateMissingScans(
  const std::deque<double> & stamps, double max_gap_sec)
{
  MissingScanEstimate estimate;
  std::vector<double> gaps;
  for (std::size_t i = 1; i < stamps.size(); ++i) {
    const double gap = stamps[i] - stamps[i - 1];
    if (gap <= max_gap_sec) {
      gaps.push_back(gap);
    }
  }
  if (gaps.size() < 5) {
    return estimate;
  }
  std::sort(gaps.begin(), gaps.end());
  // The median of the gaps of one period, so that jitter does not shorten it.
  const double shortest = gaps[(gaps.size() - 1) / 10];
  const auto single_end = std::upper_bound(gaps.begin(), gaps.end(), 1.5 * shortest);
  estimate.period_sec = gaps[static_cast<std::size_t>(single_end - gaps.begin()) / 2];
  double sent = 0.0;
  double off_grid = 0.0;
  for (const double gap : gaps) {
    const double periods = std::max(1.0, std::round(gap / estimate.period_sec));
    sent += periods;
    off_grid += std::abs(gap / estimate.period_sec - periods);
  }
  if (off_grid > 0.15 * static_cast<double>(gaps.size())) {
    return MissingScanEstimate{};
  }
  estimate.ratio = 1.0 - static_cast<double>(gaps.size()) / sent;
  return estimate;
}

// Thread-safe bookkeeping plus evaluation. All note* calls are cheap.
class RuntimeHealthMonitor
{
public:
  // Accepted scans further apart do not show that a lost localizer tracks again.
  static constexpr double kRecoverMaxGapSec = 1.0;

  RuntimeHealthMonitor() = default;

  void configure(const RuntimeHealthParams & params, const RuntimeHealthExpectations & expect)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    s_.params_ = params;
    s_.expect_ = expect;
  }

  // Starts (or restarts) monitoring: counters and events are cleared.
  void start(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto params = s_.params_;
    const auto expect = s_.expect_;
    s_ = State{};
    s_.params_ = params;
    s_.expect_ = expect;
    s_.started_ = true;
    s_.start_sec_ = now_sec;
    s_.window_start_sec_ = now_sec;
  }

  // stamp_sec: the scan's header stamp, for the missing scans; NaN when unknown.
  void noteCloudReceived(
    double now_sec, double latency_sec,
    double stamp_sec = std::numeric_limits<double>::quiet_NaN())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    noteStream(s_.cloud_, now_sec);
    if (std::isfinite(stamp_sec)) {
      noteScanStampLocked(stamp_sec);
    }
    if (std::isfinite(latency_sec)) {
      s_.latency_sum_sec_ += latency_sec;
      ++s_.latency_count_;
      s_.last_latency_sec_ = latency_sec;
    }
  }
  void noteImuReceived(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    noteStream(s_.imu_, now_sec);
  }
  void noteOdomReceived(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    noteStream(s_.odom_, now_sec);
  }
  void noteTwistReceived(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    noteStream(s_.twist_, now_sec);
  }

  void noteScanProcessingStarted(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    s_.processing_in_progress_ = true;
    s_.processing_started_sec_ = now_sec;
  }
  void noteScanProcessingFinished(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!s_.processing_in_progress_) {
      return;
    }
    s_.processing_in_progress_ = false;
    const double duration = now_sec - s_.processing_started_sec_;
    if (std::isfinite(duration) && duration >= 0.0) {
      ++s_.processing_window_count_;
      s_.processing_window_sum_sec_ += duration;
      s_.processing_window_max_sec_ = std::max(s_.processing_window_max_sec_, duration);
      s_.last_processing_sec_ = duration;
    }
  }

  // An odom-TF seed was attempted for a scan (seeded: the TF was available).
  void noteOdomTfSeedAttempt(bool seeded)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++s_.odom_tf_window_attempts_;
    if (seeded) {
      ++s_.odom_tf_window_seeded_;
      ++s_.odom_tf_seeded_total_;
    }
  }

  void setMapLoaded(bool loaded)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    s_.map_loaded_ = loaded;
  }

  // An initial pose was accepted: localization restarts its "since accepted" clock,
  // unless it was lost (ERROR for no accepted scan): a pose set then, by an operator
  // or a recovery, is only a guess until a scan matches it, so the ERROR holds until
  // the next accepted scan.
  void noteInitialPose(double now_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (lostLocked(now_sec)) {
      s_.reset_while_lost_ = true;
      s_.recover_since_sec_ = std::numeric_limits<double>::quiet_NaN();
      return;
    }
    s_.initial_pose_received_ = true;
    s_.last_localized_sec_ = now_sec;
    // A pose set on purpose is not drift.
    s_.corrections_.clear();
  }
  void clearInitialPose()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    s_.initial_pose_received_ = false;
    s_.confirmed_since_start_ = false;
    s_.recover_since_sec_ = std::numeric_limits<double>::quiet_NaN();
    s_.reset_while_lost_ = false;
    s_.last_localized_sec_ = std::numeric_limits<double>::quiet_NaN();
  }
  // correction_*: the accepted pose minus its seed in the map frame (x, y in m,
  // yaw in rad), for the pose consistency task; NaN when unknown. inlier_ratio: the
  // share of the scan's points on the map, for localization_min_inlier_ratio; fitness:
  // its registration fitness, for localization_max_fitness.
  void noteScanAccepted(
    double now_sec,
    double correction_x_m = std::numeric_limits<double>::quiet_NaN(),
    double correction_y_m = std::numeric_limits<double>::quiet_NaN(),
    double correction_yaw_rad = std::numeric_limits<double>::quiet_NaN(),
    double inlier_ratio = std::numeric_limits<double>::quiet_NaN(),
    double fitness = std::numeric_limits<double>::quiet_NaN())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++s_.accepted_total_;
    s_.last_inlier_ratio_ = inlier_ratio;
    s_.last_fitness_ = fitness;
    s_.last_accepted_low_inlier_ =
      s_.params_.localization_min_inlier_ratio > 0.0 &&
      !(inlier_ratio >= s_.params_.localization_min_inlier_ratio);
    s_.last_accepted_high_fitness_ =
      s_.params_.localization_max_fitness > 0.0 &&
      !(fitness <= s_.params_.localization_max_fitness);
    if (s_.last_accepted_low_inlier_) {++s_.low_inlier_total_;}
    if (s_.last_accepted_high_fitness_) {++s_.high_fitness_total_;}
    const bool rejected_between = s_.statuses_since_accepted_ > 1;
    s_.statuses_since_accepted_ = 0;
    if (s_.last_accepted_low_inlier_ || s_.last_accepted_high_fitness_) {
      s_.recover_since_sec_ = std::numeric_limits<double>::quiet_NaN();
    } else {
      // A scan that matches shows localization at once while tracking; once lost, and
      // for the first confirmation, only when they go on for localization_recover_sec.
      const bool lost = lostLocked(now_sec);
      const bool shown =
        (!lost && s_.confirmed_since_start_) || matchingLongEnoughLocked(now_sec, rejected_between);
      if (shown) {
        s_.confirmed_since_start_ = true;
        s_.recover_since_sec_ = std::numeric_limits<double>::quiet_NaN();
      }
      if (shown || !lost) {
        s_.last_localized_sec_ = now_sec;
        s_.reset_while_lost_ = false;
      }
    }
    if (
      s_.params_.pose_consistency_window_sec > 0.0 && std::isfinite(correction_x_m) &&
      std::isfinite(correction_y_m) && std::isfinite(correction_yaw_rad))
    {
      s_.corrections_.push_back({now_sec, correction_x_m, correction_y_m, correction_yaw_rad});
      pruneCorrectionsLocked(now_sec);
    }
  }
  void noteAlignmentStatus(double now_sec, std::uint8_t level, const std::string & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    s_.last_alignment_sec_ = now_sec;
    s_.last_alignment_level_ = level;
    s_.last_alignment_message_ = message;
    ++s_.statuses_since_accepted_;
    if (level < 2) {
      s_.alignment_error_since_sec_ = std::numeric_limits<double>::quiet_NaN();
    } else if (!std::isfinite(s_.alignment_error_since_sec_)) {
      s_.alignment_error_since_sec_ = now_sec;
    }
  }

  // Scan stamps: an out-of-order or duplicate scan was dropped, or the scan time
  // jumped back far enough to be a restarted clock (rewind_sec > 0).
  void noteScanOutOfOrder(double now_sec, double behind_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++s_.out_of_order_total_;
    s_.last_out_of_order_sec_ = now_sec;
    s_.last_out_of_order_behind_sec_ = behind_sec;
  }
  void noteScanStampRewind(double now_sec, double rewind_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++s_.scan_rewind_total_;
    s_.last_scan_rewind_sec_ = now_sec;
    s_.last_scan_rewind_amount_sec_ = rewind_sec;
  }

  // Called from the evaluation timer with the node's ROS time: returns the size of
  // a rewind (> 0) when the ROS clock went back since the last call, else 0.
  double noteRosTime(double now_sec, double ros_time_sec)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    double rewind = 0.0;
    if (
      std::isfinite(s_.last_ros_time_sec_) && std::isfinite(ros_time_sec) &&
      ros_time_sec < s_.last_ros_time_sec_ - s_.params_.clock_rewind_tolerance_sec)
    {
      rewind = s_.last_ros_time_sec_ - ros_time_sec;
      ++s_.clock_rewind_total_;
      s_.last_clock_rewind_sec_ = now_sec;
      s_.last_clock_rewind_amount_sec_ = rewind;
    }
    if (std::isfinite(ros_time_sec)) {
      s_.last_ros_time_sec_ = ros_time_sec;
    }
    return rewind;
  }

  // Evaluates every task and, with new_window, starts a new rate/timing window.
  // Without it the reports read the window so far, which is how a fast check
  // between two publications looks for a new fault without cutting the window.
  std::vector<HealthReport> evaluate(double now_sec, bool new_window = true)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<HealthReport> reports;
    const double window_sec = now_sec - s_.window_start_sec_;
    const double since_start = s_.started_ ? now_sec - s_.start_sec_ : 0.0;

    const auto & params = s_.params_;
    const auto & expect = s_.expect_;
    reports.push_back(streamReport(
        "cloud input", "point cloud", s_.cloud_, true, true, params.cloud_timeout_sec,
        now_sec, since_start, window_sec));
    appendLatency(reports.back());
    appendMissingScans(reports.back());
    // IMU preintegration is on by default and falls back without an IMU, so an IMU
    // that never arrives is informational; one that stops is still an ERROR.
    reports.push_back(streamReport(
        "imu input", "IMU message", s_.imu_, expect.imu, false, params.imu_timeout_sec,
        now_sec, since_start, window_sec, HealthLevel::kOk));
    reports.push_back(streamReport(
        "odom input", "odometry message", s_.odom_, expect.odom, false,
        params.odom_timeout_sec, now_sec, since_start, window_sec));
    reports.push_back(streamReport(
        "twist input", "twist message", s_.twist_, expect.twist, false,
        params.odom_timeout_sec, now_sec, since_start, window_sec));
    reports.push_back(odomTfReport(now_sec));
    reports.push_back(processingReport(now_sec, window_sec));
    reports.push_back(timeReport(now_sec));
    reports.push_back(localizationReport(now_sec, since_start));
    reports.push_back(poseConsistencyReport(now_sec));
    if (!new_window) {
      return reports;
    }

    // New window.
    s_.window_start_sec_ = now_sec;
    s_.cloud_.window_count = 0;
    s_.imu_.window_count = 0;
    s_.odom_.window_count = 0;
    s_.twist_.window_count = 0;
    s_.processing_window_count_ = 0;
    s_.processing_window_sum_sec_ = 0.0;
    s_.processing_window_max_sec_ = 0.0;
    s_.latency_sum_sec_ = 0.0;
    s_.latency_count_ = 0;
    s_.odom_tf_window_attempts_ = 0;
    s_.odom_tf_window_seeded_ = 0;
    return reports;
  }

  // The tasks at ERROR whose ERROR does not depend on the window: every task but
  // "odom tf", which judges the whole window. A change of this set is worth
  // publishing at once; a partial window cannot fake one.
  static std::vector<std::string> windowFreeErrors(const std::vector<HealthReport> & reports)
  {
    std::vector<std::string> names;
    for (const auto & report : reports) {
      if (report.level == HealthLevel::kError && report.name != "odom tf") {
        names.push_back(report.name);
      }
    }
    return names;
  }

  // The worst level of a set of reports.
  static HealthLevel worstLevel(const std::vector<HealthReport> & reports)
  {
    HealthLevel worst = HealthLevel::kOk;
    for (const auto & report : reports) {
      if (static_cast<int>(report.level) > static_cast<int>(worst)) {
        worst = report.level;
      }
    }
    return worst;
  }

private:
  // Plain state, so start() can reset it in one assignment.
  struct State
  {
    RuntimeHealthParams params_;
    RuntimeHealthExpectations expect_;
    bool started_{false};
    double start_sec_{0.0};
    double window_start_sec_{0.0};
    HealthStreamState cloud_;
    HealthStreamState imu_;
    HealthStreamState odom_;
    HealthStreamState twist_;
    std::deque<double> scan_stamps_;  // of the last kMissingScanWindowSec
    double latency_sum_sec_{0.0};
    std::uint64_t latency_count_{0};
    double last_latency_sec_{std::numeric_limits<double>::quiet_NaN()};
    bool processing_in_progress_{false};
    double processing_started_sec_{0.0};
    std::uint64_t processing_window_count_{0};
    double processing_window_sum_sec_{0.0};
    double processing_window_max_sec_{0.0};
    double last_processing_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t odom_tf_window_attempts_{0};
    std::uint64_t odom_tf_window_seeded_{0};
    std::uint64_t odom_tf_seeded_total_{0};
    bool map_loaded_{false};
    bool initial_pose_received_{false};
    // An initial pose arrived while localization was lost and no scan has been
    // accepted since.
    bool reset_while_lost_{false};
    // Scans matched the map for localization_recover_sec at least once since the start.
    // Until then the pose is only what was given; the safety gate waits for this.
    bool confirmed_since_start_{false};
    // While lost or not confirmed yet: the first and the latest of the accepted scans in
    // a row (NaN: none).
    double recover_since_sec_{std::numeric_limits<double>::quiet_NaN()};
    double recover_last_sec_{std::numeric_limits<double>::quiet_NaN()};
    // Every scan has one alignment status, so more than one since the last accepted scan
    // means a rejected or failed one. The level does not tell: a scan accepted on a retry
    // is a WARN as well.
    std::uint64_t statuses_since_accepted_{0};
    double last_localized_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t accepted_total_{0};
    std::uint64_t low_inlier_total_{0};
    std::uint64_t high_fitness_total_{0};
    double last_inlier_ratio_{std::numeric_limits<double>::quiet_NaN()};
    double last_fitness_{std::numeric_limits<double>::quiet_NaN()};
    bool last_accepted_low_inlier_{false};
    bool last_accepted_high_fitness_{false};
    double last_alignment_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint8_t last_alignment_level_{0};
    std::string last_alignment_message_;
    // First of the current run of consecutive ERROR alignment statuses (NaN
    // when the latest status is not an ERROR).
    double alignment_error_since_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t out_of_order_total_{0};
    double last_out_of_order_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_out_of_order_behind_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t scan_rewind_total_{0};
    double last_scan_rewind_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_scan_rewind_amount_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_ros_time_sec_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t clock_rewind_total_{0};
    double last_clock_rewind_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_clock_rewind_amount_sec_{std::numeric_limits<double>::quiet_NaN()};
    struct Correction
    {
      double sec;
      double x_m;
      double y_m;
      double yaw_rad;
    };
    std::deque<Correction> corrections_;
  };

  static constexpr double kMissingScanWindowSec = 10.0;

  void noteScanStampLocked(double stamp_sec)
  {
    auto & stamps = s_.scan_stamps_;
    if (!stamps.empty() && stamp_sec <= stamps.back()) {
      if (stamps.back() - stamp_sec > 1.0) {
        stamps.assign(1, stamp_sec);  // the clock started over
      }
      return;  // out of order or a duplicate
    }
    stamps.push_back(stamp_sec);
    while (stamps.front() < stamp_sec - kMissingScanWindowSec) {
      stamps.pop_front();
    }
  }

  static void noteStream(HealthStreamState & stream, double now_sec)
  {
    if (stream.received_count == 0) {
      stream.first_receive_sec = now_sec;
    }
    ++stream.received_count;
    ++stream.window_count;
    stream.last_receive_sec = now_sec;
  }

  HealthReport streamReport(
    const std::string & name, const std::string & what, const HealthStreamState & stream,
    bool expected, bool required, double timeout_sec, double now_sec, double since_start,
    double window_sec, HealthLevel never_received_level = HealthLevel::kWarn) const
  {
    HealthStreamEvaluationInput input;
    input.expected = expected;
    input.required = required;
    input.never_received_level = never_received_level;
    input.timeout_sec = timeout_sec;
    input.received_count = stream.received_count;
    input.since_last_receive_sec = stream.received_count > 0 ?
      now_sec - stream.last_receive_sec : std::numeric_limits<double>::quiet_NaN();
    input.since_monitor_start_sec = since_start;
    input.rate_hz = window_sec > 0.0 ?
      static_cast<double>(stream.window_count) / window_sec :
      std::numeric_limits<double>::quiet_NaN();
    return evaluateHealthStream(name, what, input);
  }

  void appendLatency(HealthReport & report) const
  {
    using detail::formatHealthNumber;
    const double mean = s_.latency_count_ > 0 ?
      s_.latency_sum_sec_ / static_cast<double>(s_.latency_count_) :
      std::numeric_limits<double>::quiet_NaN();
    report.values.emplace_back("stamp_latency_mean_sec", formatHealthNumber(mean));
    report.values.emplace_back("stamp_latency_last_sec", formatHealthNumber(s_.last_latency_sec_));
    if (
      report.level != HealthLevel::kOk || s_.params_.max_scan_latency_sec <= 0.0 ||
      !std::isfinite(mean))
    {
      return;
    }
    if (mean > s_.params_.max_scan_latency_sec) {
      report.level = HealthLevel::kWarn;
      report.message = "scan stamps are " + formatHealthNumber(mean, 2) +
        " s behind the node clock: use_sim_time off while playing a bag, an "
        "unsynchronized sensor clock, or scans queued behind slow processing";
    } else if (mean < -s_.params_.max_scan_latency_sec) {
      report.level = HealthLevel::kWarn;
      report.message = "scan stamps are " + formatHealthNumber(-mean, 2) +
        " s ahead of the node clock: the sensor clock is not synchronized "
        "with this computer";
    }
  }

  void appendMissingScans(HealthReport & report) const
  {
    using detail::formatHealthNumber;
    const double timeout = s_.params_.cloud_timeout_sec > 0.0 ? s_.params_.cloud_timeout_sec : 1.0;
    const auto missing = estimateMissingScans(s_.scan_stamps_, timeout);
    report.values.emplace_back("missing_scan_ratio", formatHealthNumber(missing.ratio));
    report.values.emplace_back("scan_period_sec", formatHealthNumber(missing.period_sec));
    const double limit = s_.params_.max_missing_scan_ratio;
    if (report.level != HealthLevel::kOk || limit <= 0.0 || !(missing.ratio > limit)) {
      return;
    }
    report.level = HealthLevel::kWarn;
    report.message = "about " + formatHealthNumber(100.0 * missing.ratio, 0) +
      " % of the scans are missing (one every " + formatHealthNumber(missing.period_sec, 2) +
      " s expected): lost on the way, which reliable QoS prevents for large clouds, or "
      "dropped because the driver or this node is too slow";
  }

  HealthReport odomTfReport(double /*now_sec*/) const
  {
    HealthReport report;
    report.name = "odom tf";
    report.values.emplace_back("expected", s_.expect_.odom_tf ? "true" : "false");
    report.values.emplace_back("window_scans", std::to_string(s_.odom_tf_window_attempts_));
    report.values.emplace_back("window_seeded_scans", std::to_string(s_.odom_tf_window_seeded_));
    report.values.emplace_back("seeded_total", std::to_string(s_.odom_tf_seeded_total_));
    if (!s_.expect_.odom_tf) {
      report.message = "not used";
      return report;
    }
    if (s_.odom_tf_window_attempts_ == 0) {
      report.message = "no scan to seed";
      return report;
    }
    if (s_.odom_tf_window_seeded_ == 0) {
      // Never seen: configuration; seen before and gone: the odometry stopped.
      report.level = s_.odom_tf_seeded_total_ > 0 ? HealthLevel::kError : HealthLevel::kWarn;
      report.message = s_.odom_tf_seeded_total_ > 0 ?
        "odometry TF stopped: no scan of the last window had an odom -> base transform" :
        "no odom -> base transform for any scan yet; scans are seeded without odometry";
      return report;
    }
    if (s_.odom_tf_window_seeded_ < s_.odom_tf_window_attempts_) {
      report.level = HealthLevel::kWarn;
      report.message = std::to_string(s_.odom_tf_window_attempts_ - s_.odom_tf_window_seeded_) +
        " of " + std::to_string(s_.odom_tf_window_attempts_) +
        " scans had no odom -> base transform at their stamp";
      return report;
    }
    report.message = "ok";
    return report;
  }

  HealthReport processingReport(double now_sec, double window_sec) const
  {
    using detail::formatHealthNumber;
    HealthReport report;
    report.name = "processing";
    const double mean = s_.processing_window_count_ > 0 ?
      s_.processing_window_sum_sec_ / static_cast<double>(s_.processing_window_count_) :
      std::numeric_limits<double>::quiet_NaN();
    const double running = s_.processing_in_progress_ ?
      now_sec - s_.processing_started_sec_ : 0.0;
    report.values.emplace_back("window_scans", std::to_string(s_.processing_window_count_));
    report.values.emplace_back("window_sec", formatHealthNumber(window_sec));
    report.values.emplace_back("mean_sec", formatHealthNumber(mean));
    report.values.emplace_back(
      "max_sec", formatHealthNumber(
        s_.processing_window_count_ > 0 ? s_.processing_window_max_sec_ :
        std::numeric_limits<double>::quiet_NaN()));
    report.values.emplace_back("last_sec", formatHealthNumber(s_.last_processing_sec_));
    report.values.emplace_back("in_progress", s_.processing_in_progress_ ? "true" : "false");
    report.values.emplace_back("in_progress_sec", formatHealthNumber(running));
    report.values.emplace_back("scan_period_sec", formatHealthNumber(s_.params_.scan_period_sec));
    if (
      s_.processing_in_progress_ && s_.params_.processing_stuck_sec > 0.0 &&
      running > s_.params_.processing_stuck_sec)
    {
      report.level = HealthLevel::kError;
      report.message = "a scan callback has been running for " +
        formatHealthNumber(running, 1) + " s: processing is stuck or far too slow";
      return report;
    }
    if (
      std::isfinite(mean) && s_.params_.scan_period_sec > 0.0 &&
      mean > s_.params_.scan_period_sec)
    {
      report.level = HealthLevel::kWarn;
      report.message = "mean scan processing " + formatHealthNumber(mean * 1000.0, 0) +
        " ms exceeds the " + formatHealthNumber(s_.params_.scan_period_sec * 1000.0, 0) +
        " ms scan period: scans are being dropped";
      return report;
    }
    report.message = "ok";
    return report;
  }

  bool held(double event_sec, double now_sec) const
  {
    return std::isfinite(event_sec) && now_sec - event_sec <= s_.params_.event_hold_sec;
  }

  HealthReport timeReport(double now_sec) const
  {
    using detail::formatHealthNumber;
    HealthReport report;
    report.name = "time";
    report.values.emplace_back("clock_rewind_count", std::to_string(s_.clock_rewind_total_));
    report.values.emplace_back(
      "last_clock_rewind_sec", formatHealthNumber(s_.last_clock_rewind_amount_sec_));
    report.values.emplace_back("scan_stamp_rewind_count", std::to_string(s_.scan_rewind_total_));
    report.values.emplace_back(
      "last_scan_stamp_rewind_sec", formatHealthNumber(s_.last_scan_rewind_amount_sec_));
    report.values.emplace_back("out_of_order_scan_count", std::to_string(s_.out_of_order_total_));
    report.values.emplace_back(
      "last_out_of_order_behind_sec", formatHealthNumber(s_.last_out_of_order_behind_sec_));
    if (held(s_.last_clock_rewind_sec_, now_sec)) {
      report.level = HealthLevel::kError;
      report.message = "the ROS clock jumped back " +
        formatHealthNumber(s_.last_clock_rewind_amount_sec_, 1) +
        " s (a restarted or looped bag?): check the pose and set it again if wrong";
      return report;
    }
    if (held(s_.last_scan_rewind_sec_, now_sec)) {
      report.level = HealthLevel::kError;
      report.message = "scan stamps jumped back " +
        formatHealthNumber(s_.last_scan_rewind_amount_sec_, 1) +
        " s (a restarted sensor or bag?): check the pose and set it again if wrong";
      return report;
    }
    if (held(s_.last_out_of_order_sec_, now_sec)) {
      report.level = HealthLevel::kWarn;
      report.message = "out-of-order or duplicate scans dropped (" +
        std::to_string(s_.out_of_order_total_) + " so far): two publishers on the cloud "
        "topic, or a driver that reorders scans";
      return report;
    }
    report.message = "ok";
    return report;
  }

  // Time without an accepted scan (or initial pose), counted from the later of that
  // and the first scan: a pose set long before the LiDAR started is not "lost".
  double sinceLocalizedLocked(double now_sec) const
  {
    const double localized_reference = std::isfinite(s_.cloud_.first_receive_sec) ?
      std::max(s_.last_localized_sec_, s_.cloud_.first_receive_sec) : s_.last_localized_sec_;
    return std::isfinite(s_.last_localized_sec_) ?
           now_sec - localized_reference : std::numeric_limits<double>::quiet_NaN();
  }

  // The localization task's "no scan accepted" ERROR.
  bool lostLocked(double now_sec) const
  {
    const double since_localized = sinceLocalizedLocked(now_sec);
    return s_.map_loaded_ && s_.initial_pose_received_ && s_.cloud_.received_count > 0 &&
           s_.params_.localization_error_sec > 0.0 && std::isfinite(since_localized) &&
           since_localized >= s_.params_.localization_error_sec;
  }

  // Whether scans were accepted for localization_recover_sec, without a rejected one or
  // a gap between them. Called for each accepted one.
  bool matchingLongEnoughLocked(double now_sec, bool rejected_between)
  {
    if (
      rejected_between || !std::isfinite(s_.recover_since_sec_) ||
      now_sec - s_.recover_last_sec_ > kRecoverMaxGapSec)
    {
      s_.recover_since_sec_ = now_sec;
    }
    s_.recover_last_sec_ = now_sec;
    return now_sec - s_.recover_since_sec_ >= s_.params_.localization_recover_sec;
  }

  HealthReport localizationReport(double now_sec, double since_start) const
  {
    using detail::formatHealthNumber;
    HealthReport report;
    report.name = "localization";
    const double since_localized = sinceLocalizedLocked(now_sec);
    const double since_alignment = std::isfinite(s_.last_alignment_sec_) ?
      now_sec - s_.last_alignment_sec_ : std::numeric_limits<double>::quiet_NaN();
    report.values.emplace_back("map_loaded", s_.map_loaded_ ? "true" : "false");
    report.values.emplace_back(
      "initial_pose_received", s_.initial_pose_received_ ? "true" : "false");
    report.values.emplace_back(
      "confirmed_since_start", s_.confirmed_since_start_ ? "true" : "false");
    report.values.emplace_back("accepted_scan_count", std::to_string(s_.accepted_total_));
    report.values.emplace_back("low_inlier_scan_count", std::to_string(s_.low_inlier_total_));
    report.values.emplace_back(
      "high_fitness_scan_count", std::to_string(s_.high_fitness_total_));
    report.values.emplace_back("last_inlier_ratio", formatHealthNumber(s_.last_inlier_ratio_));
    report.values.emplace_back("last_fitness", formatHealthNumber(s_.last_fitness_));
    report.values.emplace_back("reset_while_lost", s_.reset_while_lost_ ? "true" : "false");
    report.values.emplace_back("since_last_accepted_sec", formatHealthNumber(since_localized));
    report.values.emplace_back(
      "since_last_alignment_status_sec", formatHealthNumber(since_alignment));
    report.values.emplace_back(
      "alignment_level", std::to_string(static_cast<int>(s_.last_alignment_level_)));
    report.values.emplace_back("alignment_message", s_.last_alignment_message_);
    // How long the latest alignment statuses have been ERROR in a row.
    const double alignment_error_run_sec = std::isfinite(s_.alignment_error_since_sec_) ?
      s_.last_alignment_sec_ - s_.alignment_error_since_sec_ : 0.0;
    report.values.emplace_back(
      "alignment_error_run_sec", formatHealthNumber(alignment_error_run_sec));
    if (!s_.map_loaded_) {
      report.level = since_start >= s_.params_.cloud_timeout_sec ?
        HealthLevel::kError : HealthLevel::kOk;
      report.message = report.level == HealthLevel::kOk ?
        "waiting for the map" :
        "no map loaded: check map_path or the map topic";
      return report;
    }
    if (!s_.initial_pose_received_) {
      report.level = HealthLevel::kWarn;
      report.message = "waiting for an initial pose (2D Pose Estimate or global localization)";
      return report;
    }
    // Until the first scan arrives the cloud input task reports it; the time without
    // an accepted scan starts counting at that scan.
    if (s_.cloud_.received_count == 0) {
      report.message = "waiting for the first scan";
      return report;
    }
    if (std::isfinite(since_localized)) {
      const std::string what = s_.last_accepted_low_inlier_ ?
        "no scan matched the map well (last accepted inlier ratio " +
        formatHealthNumber(s_.last_inlier_ratio_, 2) + ", minimum " +
        formatHealthNumber(s_.params_.localization_min_inlier_ratio, 2) + ") for " :
        s_.last_accepted_high_fitness_ ?
        "no scan matched the map well (last accepted fitness " +
        formatHealthNumber(s_.last_fitness_, 2) + ", maximum " +
        formatHealthNumber(s_.params_.localization_max_fitness, 2) + ") for " :
        "no scan accepted for ";
      if (
        s_.params_.localization_error_sec > 0.0 &&
        since_localized >= s_.params_.localization_error_sec)
      {
        report.level = HealthLevel::kError;
        if (
          std::isfinite(s_.recover_since_sec_) && s_.statuses_since_accepted_ <= 1 &&
          now_sec - s_.recover_last_sec_ <= kRecoverMaxGapSec)
        {
          report.message = "localization was lost for " +
            formatHealthNumber(since_localized, 1) + " s: scans are accepted again, " +
            "confirming for " +
            formatHealthNumber(s_.params_.localization_recover_sec, 1) + " s";
          return report;
        }
        report.message = what + formatHealthNumber(since_localized, 1) +
          (s_.reset_while_lost_ ?
          " s: a pose was set since, and no scan has matched it yet" :
          " s: localization is lost or carried by odometry only");
        return report;
      }
      // Failing scans (below) are an ERROR sooner; the WARN must not hide it.
      const bool failing = s_.last_alignment_level_ >= 2 &&
        alignment_error_run_sec >= s_.params_.alignment_error_sec;
      if (
        !failing && s_.params_.localization_warn_sec > 0.0 &&
        since_localized >= s_.params_.localization_warn_sec)
      {
        report.level = HealthLevel::kWarn;
        report.message = what + formatHealthNumber(since_localized, 1) + " s";
        return report;
      }
    }
    if (std::isfinite(since_alignment) && s_.last_alignment_level_ > 0) {
      report.level = HealthLevel::kWarn;
      report.message = "alignment: " + s_.last_alignment_message_;
      // One failed scan (an empty or sparse scan after filtering, a registration
      // that did not converge) is a WARN; it is an ERROR once the failures have
      // lasted alignment_error_sec. Scans that keep being rejected also reach the
      // ERROR through localization_error_sec.
      if (
        s_.last_alignment_level_ >= 2 &&
        alignment_error_run_sec >= s_.params_.alignment_error_sec)
      {
        report.level = HealthLevel::kError;
        if (s_.params_.alignment_error_sec > 0.0) {
          report.message += " (every scan for " +
            formatHealthNumber(alignment_error_run_sec, 1) + " s)";
        }
      }
      return report;
    }
    report.message = "ok";
    return report;
  }

  void pruneCorrectionsLocked(double now_sec)
  {
    const double oldest = now_sec - s_.params_.pose_consistency_window_sec;
    while (!s_.corrections_.empty() && s_.corrections_.front().sec < oldest) {
      s_.corrections_.pop_front();
    }
  }

  HealthReport poseConsistencyReport(double now_sec)
  {
    using detail::formatHealthNumber;
    HealthReport report;
    report.name = "pose consistency";
    const auto & params = s_.params_;
    if (!(params.pose_consistency_window_sec > 0.0)) {
      report.message = "off (health_pose_consistency_window_sec is 0)";
      return report;
    }
    pruneCorrectionsLocked(now_sec);
    double x = 0.0, y = 0.0, yaw = 0.0;
    for (const auto & correction : s_.corrections_) {
      x += correction.x_m;
      y += correction.y_m;
      yaw += correction.yaw_rad;
    }
    const double drift_m = std::hypot(x, y);
    const double drift_yaw_deg = std::abs(yaw) * 180.0 / M_PI;
    report.values.emplace_back("window_sec", formatHealthNumber(params.pose_consistency_window_sec));
    report.values.emplace_back("corrections_in_window", std::to_string(s_.corrections_.size()));
    report.values.emplace_back("net_correction_x_m", formatHealthNumber(x));
    report.values.emplace_back("net_correction_y_m", formatHealthNumber(y));
    report.values.emplace_back("net_correction_m", formatHealthNumber(drift_m));
    report.values.emplace_back("net_correction_yaw_deg", formatHealthNumber(yaw * 180.0 / M_PI));
    report.values.emplace_back("warn_m", formatHealthNumber(params.pose_consistency_warn_m));
    report.values.emplace_back(
      "warn_yaw_deg", formatHealthNumber(params.pose_consistency_warn_yaw_deg));
    const bool over_m = params.pose_consistency_warn_m > 0.0 &&
      drift_m > params.pose_consistency_warn_m;
    const bool over_yaw = params.pose_consistency_warn_yaw_deg > 0.0 &&
      drift_yaw_deg > params.pose_consistency_warn_yaw_deg;
    if (over_m || over_yaw) {
      report.level = HealthLevel::kWarn;
      report.message = "the corrections of the last " +
        formatHealthNumber(params.pose_consistency_window_sec, 1) + " s add up to " +
        formatHealthNumber(drift_m, 2) + " m and " + formatHealthNumber(drift_yaw_deg, 1) +
        " deg: the pose may be sliding or locked onto the wrong place";
      return report;
    }
    report.message = "ok";
    return report;
  }

  std::mutex mutex_;
  State s_;
};

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_RUNTIME_HEALTH_MONITOR_HPP_
