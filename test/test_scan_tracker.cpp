// ScanTracker's measurement gate over a sequence of scans: the agreement
// release of the seed correction guards (seed_correction_guard_agreement_release_*),
// the odometry jump release (seed_correction_guard_odometry_jump_release_*) and
// the tilt guard (seed_correction_guard_tilt_deg).
// Each scan is aligned from an odometry seed (the tracked pose moved by the
// odometry, which is right here unless a test says otherwise); the
// registration's answer is given, and the scan is accepted or rejected as the
// node's raw registration backend does.
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include <Eigen/Core>

#include "lidar_localization/scan_tracker.hpp"

namespace ll = lidar_localization;

namespace
{

Eigen::Matrix4f pose(double x, double y, double yaw = 0.0, double z = 0.0)
{
  Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
  m(0, 0) = static_cast<float>(std::cos(yaw));
  m(0, 1) = static_cast<float>(-std::sin(yaw));
  m(1, 0) = static_cast<float>(std::sin(yaw));
  m(1, 1) = static_cast<float>(std::cos(yaw));
  m(0, 3) = static_cast<float>(x);
  m(1, 3) = static_cast<float>(y);
  m(2, 3) = static_cast<float>(z);
  return m;
}

ll::MeasurementGateParamConfig gateConfig(int agreement_release_scans)
{
  ll::MeasurementGateParamConfig config;
  config.score_threshold = 2.0;
  config.enable_seed_correction_guard = true;
  config.seed_correction_guard_translation_m = 0.3;
  config.seed_correction_guard_release_rejections = 30;
  config.seed_correction_guard_warmup_accepts = 5;
  config.seed_correction_guard_agreement_release_scans = agreement_release_scans;
  config.seed_correction_guard_agreement_release_translation_m = 0.1;
  config.seed_correction_guard_agreement_release_yaw_deg = 1.0;
  config.seed_correction_guard_agreement_release_window_sec = 1.0;
  config.seed_correction_guard_agreement_release_drift_sec = 10.0;
  config.seed_correction_guard_agreement_release_drift_tolerance_m = 0.2;
  return config;
}

struct Step
{
  bool accepted;
  std::string status;
};

// The pose turned about the map's y axis (a pitch in the map frame) by deg.
Eigen::Matrix4f pitched(const Eigen::Matrix4f & m, double deg)
{
  const double a = deg * M_PI / 180.0;
  Eigen::Matrix4f r = Eigen::Matrix4f::Identity();
  r(0, 0) = static_cast<float>(std::cos(a));
  r(0, 2) = static_cast<float>(std::sin(a));
  r(2, 0) = static_cast<float>(-std::sin(a));
  r(2, 2) = static_cast<float>(std::cos(a));
  Eigen::Matrix4f out = m;
  out.block<3, 3>(0, 0) = r.block<3, 3>(0, 0) * m.block<3, 3>(0, 0);
  return out;
}

// One scan: aligned from seed, the registration answers result.
Step scan(
  ll::ScanTracker & tracker, const ll::MeasurementGateParamConfig & config, double stamp_sec,
  const Eigen::Matrix4f & seed, const Eigen::Matrix4f & result, double fitness = 0.05,
  bool odometry_seeded = true, double inlier_ratio = std::numeric_limits<double>::quiet_NaN())
{
  ll::AlignmentAttempt attempt;
  attempt.inlier_ratio = inlier_ratio;
  attempt.target_ready = true;
  attempt.has_converged = true;
  attempt.fitness_score = fitness;
  attempt.init_guess = seed;
  attempt.final_transformation = result;
  const auto correction = ll::computeAlignmentCorrectionMetrics(seed, result);
  attempt.correction_translation_m = correction.translation_m;
  attempt.correction_yaw_deg = correction.yaw_deg;
  tracker.observeSeed(seed, stamp_sec, odometry_seeded, config);
  tracker.gate_scan_stamp_sec = stamp_sec;
  tracker.fillSeedMetrics(attempt, stamp_sec);
  const auto gate = tracker.evaluateGate(attempt, config);
  tracker.recordReleaseHistory(attempt, gate, config);
  if (gate.reject_measurement) {
    tracker.rejectMeasurement(seed, stamp_sec);
  } else {
    tracker.acceptMeasurement(result, stamp_sec, config);
  }
  return {!gate.reject_measurement, gate.status_message};
}

// The scenario's clock and position: the truth is (x, 0); offset is how far
// the tracked pose is from it along y.
struct Track
{
  double stamp{0.0};
  double x{0.0};
  double offset{0.0};

  void advance(double dt = 0.1, double dx = 0.1)
  {
    stamp += dt;
    x += dx;
  }
  Eigen::Matrix4f seed() const {return pose(x, offset);}
  Eigen::Matrix4f truth() const {return pose(x, 0.0);}
};

// Tracks 10 scans along x with right seeds and answers: the guards are armed.
Track track(ll::ScanTracker & tracker, const ll::MeasurementGateParamConfig & config)
{
  Track t;
  tracker.reset(t.truth(), t.stamp);
  for (int k = 1; k <= 10; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
    assert(step.accepted && step.status == "ok");
  }
  assert(tracker.settled_accepts_since_reset >= 5);
  return t;
}

// Four degraded scans each register 0.15 m off along y, within the guard: the
// accepted pose slides 0.6 m away from the odometry.
void slide(ll::ScanTracker & tracker, const ll::MeasurementGateParamConfig & config, Track & t)
{
  for (int k = 1; k <= 4; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, t.offset + 0.15));
    assert(step.accepted && step.status == "ok");
    t.offset += 0.15;
  }
}

// After the slide the registration answers the truth again, 0.6 m back. Off,
// the guard rejects that until its release; with 4 scans, the fourth agreeing
// answer is accepted.
void test_agreeing_corrections_back_to_the_odometry_are_released()
{
  for (const int scans : {0, 4}) {
    const auto config = gateConfig(scans);
    ll::ScanTracker tracker;
    Track t = track(tracker, config);
    slide(tracker, config, t);
    const std::size_t settled = tracker.settled_accepts_since_reset;
    int released_at = 0;
    for (int k = 1; k <= 8; ++k) {
      t.advance();
      const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
      if (step.accepted) {
        assert(step.status == "seed_correction_guard_agreement_released");
        released_at = k;
        break;
      }
      assert(step.status == "seed_correction_guard_rejected");
    }
    if (scans == 0) {
      assert(released_at == 0);
      assert(tracker.prediction.consecutive_rejected_updates == 8);
      continue;
    }
    assert(released_at == 4);
    t.offset = 0.0;
    // The pose is on the truth; the guards stay armed (no new warmup) and the
    // rejected corrections are forgotten.
    assert(std::abs(tracker.prediction.last_accepted_pose_matrix(1, 3)) < 1e-5);
    assert(tracker.settled_accepts_since_reset == settled);
    assert(tracker.seed_correction_agreement_history.size() == 0);
    // Tracking goes on from there, and a jump is rejected again.
    t.advance();
    auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.02));
    assert(step.accepted && step.status == "ok");
    t.advance();
    step = scan(tracker, config, t.stamp, t.seed(), pose(t.x + 1.5, 0.0));
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
}

// The odometry jumped 0.6 m while the pose was right (or, alike, the
// registration keeps answering a place 0.6 m away): those corrections agree,
// but they move the pose away from the odometry, so they are held.
void test_corrections_away_from_the_odometry_are_held()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.6;
  for (int k = 1; k <= 8; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
  // With a looser drift tolerance it is released.
  auto loose = config;
  loose.seed_correction_guard_agreement_release_drift_tolerance_m = 1.0;
  t.advance();
  const auto step = scan(tracker, loose, t.stamp, t.seed(), t.truth());
  assert(step.accepted && step.status == "seed_correction_guard_agreement_released");
}

// The accepted drift counts only within the drift horizon.
void test_old_drift_does_not_count()
{
  auto config = gateConfig(4);
  config.seed_correction_guard_agreement_release_drift_sec = 1.0;
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  // 1 s later, the slide is beyond the horizon.
  for (int k = 1; k <= 8; ++k) {
    t.advance(0.2, 0.2);
    const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
    assert(!step.accepted);
  }
}

// An alias flickering between two places never agrees four times in a row.
void test_disagreeing_answers_are_held()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  for (int k = 1; k <= 12; ++k) {
    t.advance();
    // The truth twice, then a place 1.5 m along the room, in turn.
    const auto answer = (k % 3 == 0) ? pose(t.x + 1.5, t.offset) : t.truth();
    const auto step = scan(tracker, config, t.stamp, t.seed(), answer);
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
}

// Turned answers, and answers over the fitness threshold, do not count.
void test_turned_and_poorly_fitting_answers_are_held()
{
  {
    const auto config = gateConfig(4);
    ll::ScanTracker tracker;
    Track t = track(tracker, config);
    slide(tracker, config, t);
    for (int k = 1; k <= 8; ++k) {
      t.advance();
      // The truth, its yaw 2 degrees apart scan to scan.
      const double yaw = (k % 2 ? 1.0 : -1.0) * M_PI / 180.0;
      const auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.0, yaw));
      assert(!step.accepted);
    }
  }
  {
    const auto config = gateConfig(4);
    ll::ScanTracker tracker;
    Track t = track(tracker, config);
    slide(tracker, config, t);
    for (int k = 1; k <= 3; ++k) {
      t.advance();
      const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth(), 3.0);
      assert(!step.accepted && step.status == "seed_correction_guard_rejected");
    }
    assert(tracker.seed_correction_agreement_history.size() == 0);
    // The fourth fits well but has nothing to agree with yet.
    t.advance();
    assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  }
}

// A correction the per-scan guard rejects for its height alone is not released:
// the agreement and the drift are horizontal.
void test_vertical_corrections_are_held()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  for (int k = 1; k <= 8; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.0, 0.0, 0.5));
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
}

// Rejected corrections older than the agreement window do not count.
void test_old_rejections_expire()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  for (int k = 1; k <= 8; ++k) {
    // One scan in 0.4 s: four span 1.2 s, beyond the 1.0 s window.
    t.advance(0.4, 0.4);
    const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
    assert(!step.accepted);
  }
}

// An accepted scan near the offset pose in between moves the held corrections
// by its own: the next answers, now 0.35 m from their seeds, agree with them.
void test_accepted_scans_in_between_move_the_corrections()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  for (int k = 1; k <= 2; ++k) {
    t.advance();
    assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  }
  // Accepted 0.25 m toward the truth: the pose is now 0.35 m off.
  t.advance();
  auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.35));
  assert(step.accepted && step.status == "ok");
  t.offset = 0.35;
  t.advance();
  assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  t.advance();
  step = scan(tracker, config, t.stamp, t.seed(), t.truth());
  assert(step.accepted && step.status == "seed_correction_guard_agreement_released");
}

// A reset forgets the corrections and the drift.
void test_reset_clears_the_corrections()
{
  const auto config = gateConfig(4);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  for (int k = 1; k <= 3; ++k) {
    t.advance();
    assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  }
  assert(tracker.seed_correction_agreement_history.size() == 3);
  assert(tracker.accepted_correction_history.size() > 0);
  tracker.reset(t.truth(), t.stamp);
  assert(tracker.seed_correction_agreement_history.size() == 0);
  assert(tracker.accepted_correction_history.size() == 0);
}

// Off, none of this state is kept.
void test_off_keeps_no_state()
{
  const auto config = gateConfig(0);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  slide(tracker, config, t);
  for (int k = 1; k <= 3; ++k) {
    t.advance();
    assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  }
  assert(tracker.seed_correction_agreement_history.size() == 0);
  assert(tracker.accepted_correction_history.size() == 0);
}

ll::MeasurementGateParamConfig jumpConfig(double jump_m)
{
  auto config = gateConfig(4);
  config.seed_correction_guard_odometry_jump_release_m = jump_m;
  config.seed_correction_guard_odometry_jump_release_tolerance_m = 0.2;
  config.seed_correction_guard_odometry_jump_release_window_sec = 5.0;
  return config;
}

// The odometry jumps 0.6 m sideways between two scans while the pose was right;
// the registration keeps answering the truth. The agreement release holds that
// (it moves the pose away from the odometry); the odometry jump release accepts
// the fourth agreeing answer, which undoes the jump.
void test_agreeing_corrections_that_undo_an_odometry_jump_are_released()
{
  for (const double jump_m : {0.0, 0.3}) {
    const auto config = jumpConfig(jump_m);
    ll::ScanTracker tracker;
    Track t = track(tracker, config);
    t.offset = 0.6;
    int released_at = 0;
    for (int k = 1; k <= 8; ++k) {
      t.advance();
      const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth());
      if (step.accepted) {
        assert(step.status == "seed_correction_guard_odometry_jump_released");
        released_at = k;
        break;
      }
      assert(step.status == "seed_correction_guard_rejected");
    }
    if (jump_m == 0.0) {
      assert(released_at == 0);
      assert(tracker.odometry_jump_history.size() == 0);
      continue;
    }
    assert(released_at == 4);
    assert(std::abs(tracker.prediction.last_accepted_pose_matrix(1, 3)) < 1e-5);
    // The jump is resolved and forgotten, and the guards hold again.
    assert(tracker.odometry_jump_history.size() == 0);
    assert(tracker.seed_correction_agreement_history.size() == 0);
    t.offset = 0.0;
    t.advance();
    auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.02));
    assert(step.accepted && step.status == "ok");
    t.advance();
    step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.6));
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
}

// Without a jump of the odometry, a steady alias 0.6 m away stays rejected.
void test_a_steady_alias_without_a_jump_is_held()
{
  const auto config = jumpConfig(0.3);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  for (int k = 1; k <= 20; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x + 0.6, 0.0));
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
  assert(tracker.odometry_jump_history.size() == 0);
}

// The odometry jumped, but the registration agrees on a place that does not
// undo the jump (0.6 m along x, the jump was along y): held.
void test_corrections_that_do_not_undo_the_jump_are_held()
{
  const auto config = jumpConfig(0.3);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.6;
  for (int k = 1; k <= 12; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), pose(t.x + 0.6, t.offset));
    assert(!step.accepted && step.status == "seed_correction_guard_rejected");
  }
  assert(tracker.odometry_jump_history.size() == 1);
}

// A jump older than the window does not count: the agreeing answers that come
// later are held.
void test_old_jumps_expire()
{
  auto config = jumpConfig(0.3);
  config.seed_correction_guard_odometry_jump_release_window_sec = 0.5;
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.6;
  // Six scans in 0.6 s the registration answers far off (not agreeing with the
  // truth), then the truth.
  for (int k = 1; k <= 12; ++k) {
    t.advance();
    const auto answer = k <= 6 ? pose(t.x + 2.0 + 0.3 * k, 0.0) : t.truth();
    const auto step = scan(tracker, config, t.stamp, t.seed(), answer);
    assert(!step.accepted);
  }
}

// A drift of the odometry is not a jump: 0.03 m a scan sideways, first while
// each scan pulls the pose back to the truth, then while every scan is
// rejected (the registration answers 2 m away) and the offset grows to 0.6 m.
void test_a_drift_is_not_a_jump()
{
  const auto config = jumpConfig(0.3);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  for (int k = 1; k <= 10; ++k) {
    t.advance();
    t.offset = 0.03;
    assert(scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  }
  t.offset = 0.0;
  for (int k = 1; k <= 20; ++k) {
    t.advance();
    t.offset += 0.03;
    assert(!scan(tracker, config, t.stamp, t.seed(), pose(t.x + 2.0, 0.0)).accepted);
  }
  assert(tracker.odometry_jump_history.size() == 0);
}

// The jump detector on its own: the velocity, a jump, accepted corrections, and
// what starts it over.
void test_odometry_jump_history()
{
  ll::OdometryJumpHistory history;
  double x = 0.0;
  double stamp = 0.0;
  for (int k = 0; k < 5; ++k) {
    history.observe(stamp, x, 0.0, true, 0.3, 5.0);
    stamp += 0.1;
    x += 0.1;
  }
  assert(history.size() == 0);
  // 0.4 m sideways on top of the motion: a jump, and the velocity stays.
  history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  assert(history.size() == 1);
  assert(std::abs(history.remainingNormWith(stamp, 0.0, -0.4, 5.0)) < 1e-9);
  stamp += 0.1;
  x += 0.1;
  history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  assert(history.size() == 1);
  // An accepted correction of 0.1 m back shrinks what the jump left.
  history.accept(x, 0.3, 0.0, -0.1);
  assert(std::abs(history.remainingNormWith(stamp, 0.0, -0.3, 5.0)) < 1e-9);
  // Before the jump, after the window, and without one: nothing to undo.
  assert(std::isinf(history.remainingNormWith(stamp - 0.15, 0.0, -0.3, 5.0)));
  assert(std::isinf(history.remainingNormWith(stamp + 6.0, 0.0, -0.3, 5.0)));
  // A scan not seeded from odometry starts the velocity over: the next seed,
  // however far, is not a jump.
  history.clearJumps();
  history.observe(stamp + 0.1, x, 0.3, false, 0.3, 5.0);
  history.observe(stamp + 0.2, x + 5.0, 0.3, true, 0.3, 5.0);
  history.observe(stamp + 0.3, x + 5.1, 0.3, true, 0.3, 5.0);
  assert(history.size() == 0);
  // So does a gap of more than 0.5 s.
  history.observe(stamp + 1.0, x + 9.0, 0.3, true, 0.3, 5.0);
  history.observe(stamp + 1.1, x + 9.1, 0.3, true, 0.3, 5.0);
  assert(history.size() == 0);
}

// A jump between two odometry updates moves the scan stamped between them only
// part of the way: half of it shows on one scan, the rest on the next. The two
// count as one jump; two opposite halves (noise) do not.
void test_a_jump_over_two_scans_counts_once()
{
  ll::OdometryJumpHistory history;
  double x = 0.0;
  double stamp = 0.0;
  for (int k = 0; k < 5; ++k) {
    history.observe(stamp, x, 0.0, true, 0.3, 5.0);
    stamp += 0.1;
    x += 0.1;
  }
  history.observe(stamp, x, 0.2, true, 0.3, 5.0);
  assert(history.size() == 0);
  stamp += 0.1;
  x += 0.1;
  history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  assert(history.size() == 1);
  assert(history.remainingNormWith(stamp, 0.0, -0.4, 5.0) < 1e-9);
  // The velocity is the one before the jump: the next scan is no jump.
  stamp += 0.1;
  x += 0.1;
  history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  assert(history.size() == 1);
  history.clearJumps();
  // 0.2 m one way, then 0.2 m back: no jump, and the way back is not taken
  // for the velocity, so the scans after it are no jump either.
  stamp += 0.1;
  x += 0.1;
  history.observe(stamp, x, 0.6, true, 0.3, 5.0);
  stamp += 0.1;
  x += 0.1;
  history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  assert(history.size() == 0);
  for (int k = 0; k < 5; ++k) {
    stamp += 0.1;
    x += 0.1;
    history.observe(stamp, x, 0.4, true, 0.3, 5.0);
  }
  assert(history.size() == 0);
}

// An odometry that jumps 0.35 m twice, 0.5 s apart, left 0.7 m: a correction
// undoes the two together.
void test_jumps_in_steps_add_up()
{
  ll::OdometryJumpHistory history;
  double x = 0.0;
  double stamp = 0.0;
  double y = 0.0;
  for (int k = 0; k < 15; ++k) {
    if (k == 5 || k == 10) {
      y += 0.35;
    }
    history.observe(stamp, x, y, true, 0.3, 5.0);
    stamp += 0.1;
    x += 0.1;
  }
  assert(history.size() == 2);
  const double last = stamp - 0.1;
  assert(history.remainingNormWith(last, 0.0, -0.7, 5.0) < 1e-9);
  assert(std::abs(history.remainingNormWith(last, 0.0, -0.35, 5.0) - 0.35) < 1e-9);
  // Once the first is beyond the window, only the second counts.
  assert(history.remainingNormWith(last + 4.55, 0.0, -0.35, 5.0) < 1e-9);
}

// A reset forgets the jumps.
void test_reset_clears_the_jumps()
{
  const auto config = jumpConfig(0.3);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.6;
  t.advance();
  assert(!scan(tracker, config, t.stamp, t.seed(), t.truth()).accepted);
  assert(tracker.odometry_jump_history.size() == 1);
  tracker.reset(t.truth(), t.stamp);
  assert(tracker.odometry_jump_history.size() == 0);
}

ll::MeasurementGateParamConfig releaseAgreementConfig(int min_scans, bool rigid)
{
  auto config = gateConfig(0);
  config.seed_correction_guard_release_agreement_scans = 10;
  config.seed_correction_guard_release_agreement_translation_m = 0.3;
  config.seed_correction_guard_release_agreement_yaw_deg = 5.0;
  config.seed_correction_guard_release_agreement_min_scans = min_scans;
  config.seed_correction_guard_release_agreement_rigid = rigid;
  return config;
}

// The odometry carries the pose 0.8 m off; the registration points back to the
// truth, but every fourth answer is 1.5 m elsewhere (people in the scan). All
// ten never agree and the guards hold the odometry; with 7 of 10 the first
// right answer after the 30th rejection is released.
// Returns the scan index of the release, or -1.
int releaseAmongOutliers(int min_scans)
{
  const auto config = releaseAgreementConfig(min_scans, false);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.8;
  for (int k = 0; k < 80; ++k) {
    t.advance();
    const auto answer = (k % 4 == 3) ? pose(t.x, 1.5) : t.truth();
    const auto step = scan(tracker, config, t.stamp, t.seed(), answer);
    if (step.accepted) {
      assert(k >= 30 && k % 4 != 3);
      return k;
    }
    assert(
      step.status == (k < 30 ? "seed_correction_guard_rejected" :
      "seed_correction_guard_release_disagreed"));
  }
  return -1;
}

void test_release_agreement_majority_releases_among_outliers()
{
  assert(releaseAmongOutliers(0) == -1);
  assert(releaseAmongOutliers(10) == -1);
  const int released = releaseAmongOutliers(7);
  assert(released >= 30 && released <= 32);
}

// An alias that answers every other scan is no majority: held at 6 of 10.
void test_release_agreement_majority_holds_a_flickering_alias()
{
  const auto config = releaseAgreementConfig(6, true);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.offset = 0.8;
  for (int k = 0; k < 80; ++k) {
    t.advance();
    const auto answer = (k % 2) ? pose(t.x, 2.6) : t.truth();
    const auto step = scan(tracker, config, t.stamp, t.seed(), answer);
    assert(!step.accepted);
  }
}

// map -> odom turned by 6 degrees about the origin while the sensor walks 0.5 m
// per scan from x = 20: the right corrections back grow by 0.05 m per scan.
// All ten agree only when compared as rigid corrections.
int releaseOfATurn(bool rigid)
{
  const auto config = releaseAgreementConfig(0, rigid);
  const double turn = 6.0 * M_PI / 180.0;
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  t.x = 20.0;
  for (int k = 0; k < 60; ++k) {
    t.advance(0.1, 0.5);
    const auto seed =
      pose(std::cos(turn) * t.x, std::sin(turn) * t.x, turn);
    const auto step = scan(tracker, config, t.stamp, seed, t.truth());
    if (step.accepted) {
      return k;
    }
  }
  return -1;
}

void test_release_agreement_rigid_releases_a_turn()
{
  assert(releaseOfATurn(false) == -1);
  assert(releaseOfATurn(true) == 30);
}

}  // namespace

ll::MeasurementGateParamConfig tiltConfig(double tilt_deg)
{
  auto config = gateConfig(4);
  config.seed_correction_guard_odometry_jump_release_m = 0.3;
  config.seed_correction_guard_release_agreement_scans = 10;
  config.seed_correction_guard_release_agreement_translation_m = 0.3;
  config.seed_correction_guard_release_agreement_yaw_deg = 5.0;
  config.seed_correction_guard_tilt_deg = tilt_deg;
  return config;
}

// A registration that tilts the pose by 8 degrees is rejected; one by 3 is
// accepted, and so is the next 3, but not a third: the guard bounds the tilt
// of map -> odom from where the track was established, not each correction.
// Off, all are accepted.
void test_tilt_guard_holds_the_odometry_vertical()
{
  for (const double tilt : {0.0, 5.0}) {
    const auto config = tiltConfig(tilt);
    ll::ScanTracker tracker;
    Track t = track(tracker, config);
    assert(tilt == 0.0 || tracker.tilt_reference_valid);
    t.advance();
    auto step = scan(tracker, config, t.stamp, t.seed(), pitched(t.seed(), 8.0));
    if (tilt == 0.0) {
      assert(step.accepted);
      continue;
    }
    assert(!step.accepted && step.status == "seed_correction_tilt_guard_rejected");
    // A registration adds 3 degrees: accepted, and map -> odom carries it into
    // the next seeds; 3 more on top are not.
    t.advance();
    step = scan(tracker, config, t.stamp, t.seed(), pitched(t.seed(), 3.0));
    assert(step.accepted && step.status == "ok");
    for (int k = 1; k <= 2; ++k) {
      t.advance();
      step = scan(tracker, config, t.stamp, pitched(t.seed(), 3.0), pitched(t.seed(), 6.0));
      assert(!step.accepted && step.status == "seed_correction_tilt_guard_rejected");
    }
    // Back toward the vertical is accepted.
    t.advance();
    step = scan(tracker, config, t.stamp, pitched(t.seed(), 3.0), t.seed());
    assert(step.accepted && step.status == "ok");
    // A turn about the vertical is no tilt.
    t.advance();
    step = scan(tracker, config, t.stamp, t.seed(), pose(t.x, 0.0, 10.0 * M_PI / 180.0));
    assert(step.accepted && step.status == "ok");
  }
}

// Before the warmup first completes after an initial pose the registration may
// set the attitude; a scan not seeded by the odometry is not held to it.
void test_tilt_guard_waits_for_the_track()
{
  const auto config = tiltConfig(5.0);
  ll::ScanTracker tracker;
  Track t;
  tracker.reset(t.truth(), t.stamp);
  t.advance();
  auto step = scan(tracker, config, t.stamp, t.seed(), pitched(t.seed(), 8.0));
  assert(step.accepted);
  assert(!tracker.tilt_reference_valid);
  for (int k = 1; k <= 5; ++k) {
    t.advance();
    step = scan(tracker, config, t.stamp, pitched(t.seed(), 8.0), pitched(t.seed(), 8.0));
    assert(step.accepted);
  }
  assert(tracker.tilt_reference_valid);
  // Established at 8 degrees: that is the reference now.
  t.advance();
  step = scan(tracker, config, t.stamp, pitched(t.seed(), 8.0), pitched(t.seed(), 10.0));
  assert(step.accepted && step.status == "ok");
  t.advance();
  step = scan(tracker, config, t.stamp, pitched(t.seed(), 10.0), pitched(t.seed(), 20.0));
  assert(!step.accepted && step.status == "seed_correction_tilt_guard_rejected");
  t.advance();
  step = scan(
    tracker, config, t.stamp, pitched(t.seed(), 10.0), pitched(t.seed(), 20.0), 0.05, false);
  assert(step.accepted);
  // A reset (a new initial pose) starts over.
  tracker.reset(t.truth(), t.stamp);
  assert(!tracker.tilt_reference_valid);
}

// The node restarts the guards' warmup after an odometry seed gap; the tilt
// guard keeps its reference: the odometry kept its vertical.
void test_tilt_guard_holds_through_an_odometry_seed_gap()
{
  const auto config = tiltConfig(5.0);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  // As component_alignment.cpp on a gap.
  tracker.settled_accepts_since_reset = 0;
  tracker.seed_correction_window.clear();
  tracker.seed_correction_release_history.clear();
  tracker.seed_correction_agreement_history.clear();
  tracker.accepted_correction_history.clear();
  tracker.odometry_jump_history.clear();
  t.advance(1.5, 1.5);
  // A 0.5 m correction goes through in the warmup; a tilted one does not.
  auto step = scan(tracker, config, t.stamp, pose(t.x, 0.5), pitched(t.truth(), 12.0));
  assert(!step.accepted && step.status == "seed_correction_tilt_guard_rejected");
  t.advance();
  step = scan(tracker, config, t.stamp, pose(t.x, 0.5), t.truth());
  assert(step.accepted && step.status == "ok");
}

// When the odometry's own vertical changes, the answers the guard rejects
// agree with each other; at the guards' release one is accepted and becomes
// the reference, and the answers at that tilt pass from then on.
void test_tilt_guard_release_is_the_new_reference()
{
  const auto config = tiltConfig(5.0);
  ll::ScanTracker tracker;
  Track t = track(tracker, config);
  int released_at = -1;
  for (int k = 1; k <= 40 && released_at < 0; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), pitched(t.seed(), 10.0));
    if (step.accepted) {
      released_at = k;
    } else {
      assert(step.status == "seed_correction_tilt_guard_rejected");
    }
  }
  assert(released_at == 31);
  for (int k = 1; k <= 5; ++k) {
    t.advance();
    const auto seed = pitched(t.seed(), 10.0);
    const auto step = scan(tracker, config, t.stamp, seed, pitched(t.seed(), 11.0));
    assert(step.accepted && step.status == "ok");
  }
}


// Seed confirmation: after a reset, scans that fit poorly are rejected until
// seed_confirmation_accepts scans have been accepted; the count is the accepts
// since the pose reset, and a new reset starts it over.
void test_seed_confirmation_counts_accepts_since_the_reset()
{
  ll::MeasurementGateParamConfig config;
  config.score_threshold = 2.0;
  config.seed_confirmation_min_inlier_ratio = 0.9;
  config.seed_confirmation_accepts = 3;
  ll::ScanTracker tracker;
  Track t;
  tracker.reset(t.truth(), t.stamp);
  for (int k = 0; k < 4; ++k) {
    t.advance();
    const auto step = scan(tracker, config, t.stamp, t.seed(), t.truth(), 0.05, true, 0.6);
    assert(!step.accepted && step.status == "seed_confirmation_rejected");
  }
  for (int k = 0; k < 3; ++k) {
    t.advance();
    assert(scan(tracker, config, t.stamp, t.seed(), t.truth(), 0.05, true, 0.95).accepted);
  }
  t.advance();
  assert(scan(tracker, config, t.stamp, t.seed(), t.truth(), 0.05, true, 0.6).accepted);
  tracker.reset(t.truth(), t.stamp);
  t.advance();
  assert(!scan(tracker, config, t.stamp, t.seed(), t.truth(), 0.05, true, 0.6).accepted);
}

int main()
{
  test_seed_confirmation_counts_accepts_since_the_reset();
  test_tilt_guard_holds_the_odometry_vertical();
  test_tilt_guard_waits_for_the_track();
  test_tilt_guard_holds_through_an_odometry_seed_gap();
  test_tilt_guard_release_is_the_new_reference();
  test_agreeing_corrections_back_to_the_odometry_are_released();
  test_corrections_away_from_the_odometry_are_held();
  test_old_drift_does_not_count();
  test_disagreeing_answers_are_held();
  test_turned_and_poorly_fitting_answers_are_held();
  test_vertical_corrections_are_held();
  test_old_rejections_expire();
  test_accepted_scans_in_between_move_the_corrections();
  test_reset_clears_the_corrections();
  test_off_keeps_no_state();
  test_agreeing_corrections_that_undo_an_odometry_jump_are_released();
  test_a_steady_alias_without_a_jump_is_held();
  test_corrections_that_do_not_undo_the_jump_are_held();
  test_old_jumps_expire();
  test_a_drift_is_not_a_jump();
  test_odometry_jump_history();
  test_a_jump_over_two_scans_counts_once();
  test_jumps_in_steps_add_up();
  test_reset_clears_the_jumps();
  test_release_agreement_majority_releases_among_outliers();
  test_release_agreement_majority_holds_a_flickering_alias();
  test_release_agreement_rigid_releases_a_turn();
  std::printf("scan tracker tests passed\n");
  return 0;
}
