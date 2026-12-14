#ifndef LIDAR_LOCALIZATION_MEASUREMENT_GATE_POLICY_HPP_
#define LIDAR_LOCALIZATION_MEASUREMENT_GATE_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <cstdint>
#include <deque>
#include <string>

namespace lidar_localization
{

constexpr std::uint8_t kMeasurementGateOk = 0;
constexpr std::uint8_t kMeasurementGateWarn = 1;

struct MeasurementGateParams
{
  double score_threshold{2.0};
  bool reject_above_score_threshold{true};

  bool enable_post_reject_strict_score_threshold{false};
  int post_reject_strict_min_rejections{100};
  double post_reject_strict_score_threshold{5.5};

  bool enable_borderline_seed_rejection_gate{false};
  double borderline_seed_gate_score_threshold{5.25};
  double borderline_seed_gate_min_seed_translation_m{1.0};

  // Seed-agnostic jump guard.  Whatever produced the seed (previous delta,
  // twist, IMU, odom), a legged or wheeled robot cannot move meters between
  // two scans, so a result that lands far from the seed is an aliased
  // solution even with a good fitness.  Accepting it also poisons the
  // previous-delta prediction and the estimate runs away.  After
  // release_rejections consecutive rejections the guard stops applying so a
  // genuinely drifted seed can still re-lock.
  bool enable_seed_correction_guard{false};
  double seed_correction_guard_translation_m{0.5};
  double seed_correction_guard_yaw_deg{15.0};
  int seed_correction_guard_release_rejections{10};
  // The guard only protects an established track: it waits for this many
  // consecutive accepted updates whose corrections stayed within its limits
  // (see nextSettledAccepts). A pose from global search can be metres off,
  // and NDT must be free to pull it in before the guard holds it.
  int seed_correction_guard_warmup_accepts{5};
  // When the first accepted update after an initial pose corrects it by at
  // most this much (and within the guard's yaw limit), the pose needed no
  // pulling in, so the warmup counts as done and the guard holds from the
  // next scan. 0 disables this. Aliased corrections right after an exact
  // start, e.g. while the scene differs from the map, are then rejected.
  double seed_correction_guard_exact_start_translation_m{0.0};
  // An initial pose whose covariance claims a horizontal standard deviation of
  // at most this (and above 0) is trusted, e.g. a global localization fix the
  // startup has already registered and confirmed: when the first scan after it
  // is seeded from odometry, the guards hold from that scan instead of waiting
  // for the warmup. Right after a trusted pose the odometry is better than a
  // registration of a degraded scan (a legged robot stepping down pitches its
  // scan by 30-45 degrees). 0 disables this. A pose that is in fact off is
  // corrected only at the guards' release.
  double seed_correction_guard_trusted_start_position_std_m{0.0};

  // Tilt guard.  With an odometry seed the odometry carries the attitude: a
  // lidar-inertial odometry knows the vertical from gravity, and one scan
  // registration of a fast-turning sensor (smeared without deskew) can come
  // back tilted by 10-30 degrees with a good fitness. Accepted, that tilt goes
  // into map -> odom, and as the odometry carries the pose on, it turns the
  // distance travelled into a vertical (and horizontal) error that grows by
  // tenths of a metre per metre, until the scans no longer meet the map.
  // With tilt_deg > 0 the guard keeps the tilt of map -> odom (the map's
  // vertical turned by the rotations of the corrections accepted since the
  // track was established, see ScanTracker) within tilt_deg of where it was
  // then; an odometry-seeded scan whose correction would take it further is
  // rejected (seed_correction_tilt_guard_rejected). The reference is set when
  // the warmup first completes after an initial pose and is kept through
  // odometry seed gaps (the odometry keeps its vertical); a scan accepted at
  // the guards' release becomes the new reference. Neither early release
  // lets a tilt beyond it through. 0 disables this.
  double seed_correction_guard_tilt_deg{0.0};
  // Odometry seed gap.  The guards (all but the tilt guard) warm up again when
  // two odometry seeds are more than this many seconds apart and the localizer
  // waited about as long for the scan (see isOdomSeedGap): the odometry may
  // have stalled or jumped. A stall of the scan pipeline (a sensor swung fast
  // among people, an overloaded machine) while a lidar-inertial odometry
  // carries on unbroken looks the same, and the warmup then lets the
  // corrections of smeared scans through, each one beyond the guard keeping
  // the warmup going. A longer gap keeps the guards through such stalls; an
  // odometry that jumps within it is corrected at the guards' release.
  // Values that are not positive mean the default 1 s.
  double seed_correction_guard_odometry_gap_sec{1.0};

  // Windowed seed correction guard.  The guard above bounds one correction;
  // a run of degraded scans (occluded, or seeing things the map lacks) can
  // each pull the pose a little the same way, along a weakly constrained
  // axis, until the track has slid metres away from a seed that was right.
  // This guard bounds the horizontal map-frame sum of the corrections
  // accepted within window_sec plus the current one, i.e. how far the
  // registration moved the pose away from the prediction over the window.
  // It shares the guard's warmup and release.
  bool enable_seed_correction_window_guard{false};
  double seed_correction_window_guard_sec{1.0};
  double seed_correction_window_guard_translation_m{0.3};

  // Release agreement.  At release the guards accept whatever the registration
  // returns on that scan; if the scene briefly aliases then (another place in
  // the map that fits as well), the release locks onto it.  With
  // release_agreement_scans > 0 a released answer is accepted only when it
  // agrees with each of the last release_agreement_scans answers the guards
  // rejected (map-frame correction within release_agreement_translation_m
  // horizontally and release_agreement_yaw_deg), i.e. the registration has kept
  // pointing at the same pose; otherwise the guards keep holding the odometry
  // and report seed_correction_guard_release_disagreed.  0 releases as before.
  int seed_correction_guard_release_agreement_scans{0};
  double seed_correction_guard_release_agreement_translation_m{0.3};
  double seed_correction_guard_release_agreement_yaw_deg{5.0};
  // Robust release agreement.  Among people a correction that is right
  // scatters by tenths of a metre and a few degrees from scan to scan, with
  // the odd answer 7-10 degrees off, so all N rarely agree and the hold can
  // last for minutes while the pose follows the odometry away.  With
  // release_agreement_min_scans M (0 < M < N) a released answer needs to
  // agree with only M of the last N rejected ones; M > N / 2 keeps it the
  // answer of a majority (two answers each agreeing with a majority agree with
  // a common one).  0 (or M >= N) needs all N, as before.
  int seed_correction_guard_release_agreement_min_scans{0};
  // With release_agreement_rigid each held correction is compared as the rigid
  // map-frame correction it is (a turn about its seed plus a shift), moved to
  // this scan's seed: when map -> odom is turned by an angle, the correction
  // back grows by that angle times the distance walked, so the held ones
  // differ by tenths of a metre per metre even when every answer is right.
  // Off compares the horizontal offsets as they were, as before.
  bool seed_correction_guard_release_agreement_rigid{false};

  // Agreement release.  The guards above let go of an offset only after
  // release_rejections scans in a row were rejected; an accepted scan near the
  // offset pose starts the count over, so a pose that accepted alignments slid
  // away from the odometry can be defended for seconds while the registration
  // keeps pointing back.  With agreement_release_scans K > 0 a scan whose
  // horizontal correction from its seed is beyond the per-scan guard's
  // translation limit (and which that guard rejects) is accepted when
  // - its map-frame correction from its seed (horizontal offset and yaw) agrees
  //   within agreement_release_translation_m and agreement_release_yaw_deg with
  //   each of the last K - 1 corrections the guards rejected, none older than
  //   agreement_release_window_sec (the corrections are kept relative to the
  //   pose: an accepted scan in between moves them by its own correction, see
  //   SeedCorrectionAgreementHistory), and
  // - it takes the pose back to the odometry: added to the corrections accepted
  //   within agreement_release_drift_sec, it leaves at most
  //   agreement_release_drift_tolerance_m (horizontal norm of the map-frame sum).
  //   A consistent alias near a right pose, or an odometry jump, asks to move
  //   away from the odometry and is still rejected.
  // Only corrections that pass the fitness gate count, and the released scan
  // must pass it too.  It reports seed_correction_guard_agreement_released.
  // 0 disables this.
  int seed_correction_guard_agreement_release_scans{0};
  double seed_correction_guard_agreement_release_translation_m{0.15};
  double seed_correction_guard_agreement_release_yaw_deg{2.0};
  double seed_correction_guard_agreement_release_window_sec{1.0};
  double seed_correction_guard_agreement_release_drift_sec{5.0};
  double seed_correction_guard_agreement_release_drift_tolerance_m{0.25};
  // Odometry jump release.  The agreement release's drift condition only lets
  // go of an offset that accepted alignments made; when the odometry itself
  // jumps, the seeds move away from the map and every correction back is a
  // move away from the odometry, as an alias is.  With odometry_jump_release_m
  // > 0 (and agreement_release_scans K > 0), the odometry-seeded scans are
  // watched for a jump: the seed's horizontal motion since the previous scan
  // differs from the motion the previous interval's velocity predicts by at
  // least odometry_jump_release_m.  A scan the per-scan guard rejects for a
  // horizontal correction beyond its limit is then accepted when its
  // correction agrees with the last K - 1 corrections the guards rejected (as
  // for the agreement release) and undoes such a jump: added to the jump and
  // to the corrections accepted since, within
  // odometry_jump_release_window_sec of it, it leaves at most
  // odometry_jump_release_tolerance_m (horizontal norm, map frame).  A slow
  // drift is not a jump and is not released this way.  The released scan
  // must pass the fitness gate and reports
  // seed_correction_guard_odometry_jump_released.  0 disables this.
  double seed_correction_guard_odometry_jump_release_m{0.0};
  double seed_correction_guard_odometry_jump_release_tolerance_m{0.2};
  double seed_correction_guard_odometry_jump_release_window_sec{5.0};

  // Seed confirmation.  From a wrong initial pose a few metres off, NDT can
  // settle on a nearby look-alike with a fitness under the threshold and track
  // it as if it were right. With min_inlier_ratio > 0, until confirmation_accepts
  // scans have been accepted since the last pose reset (an initial pose, a
  // local reacquisition), a scan is accepted only when its inlier ratio is at
  // least min_inlier_ratio; otherwise it is rejected (seed_confirmation_rejected)
  // and the pose stays at the seed, carried by the prediction (with
  // enable_rejected_seed_update, at the rejected answer: NDT can then pull a
  // seed in over several scans, unpublished, until they fit). There is no
  // release: a seed that never fits stays unconfirmed until a new one arrives
  // or the rejections start a reinitialization. 0 disables this.
  double seed_confirmation_min_inlier_ratio{0.0};
  int seed_confirmation_accepts{5};

  bool enable_rejected_seed_update{false};
  int rejected_seed_update_min_rejections{0};
  double rejected_seed_update_max_fitness{10.0};
  double rejected_seed_update_max_correction_translation_m{2.0};
  double rejected_seed_update_max_correction_yaw_deg{2.0};
};

struct MeasurementGateInput
{
  double fitness_score{0.0};
  double accepted_gap_sec{0.0};
  double seed_translation_since_accept_m{0.0};
  double correction_translation_m{0.0};
  double correction_yaw_deg{0.0};
  std::size_t consecutive_rejected_updates{0};
  // Consecutive accepted updates within the seed correction guard's limits
  // since the last reset or odometry gap (see nextSettledAccepts).
  std::size_t accepted_updates_since_reset{std::numeric_limits<std::size_t>::max()};
  // Horizontal norm of the summed map-frame corrections accepted within the
  // window plus this scan's (see SeedCorrectionWindow).
  double window_correction_translation_m{0.0};
  // Whether this scan's correction agrees with the recent guard-rejected ones
  // (see SeedCorrectionReleaseHistory); read only once the guards would release.
  bool release_agreed{true};
  // Whether this scan's correction agrees with the latest guard-rejected ones
  // and takes the pose back to the odometry (the agreement release); read only
  // when a guard trips.
  bool agreement_released{false};
  // Whether this scan's correction agrees with the latest guard-rejected ones
  // and undoes a recent odometry jump (the odometry jump release); read only
  // when the per-scan guard trips.
  bool odometry_jump_released{false};
  // Tilt of map -> odom from the tilt guard's reference after this scan's
  // correction, degrees (see seed_correction_guard_tilt_deg); 0 when the guard
  // does not apply to this scan (no reference yet, or not seeded by odometry).
  double map_odom_tilt_deg{0.0};
  // This scan's inlier ratio and the accepted updates since the last pose reset
  // (not restarted by odometry gaps), for the seed confirmation.
  double inlier_ratio{std::numeric_limits<double>::quiet_NaN()};
  std::size_t accepted_updates_since_pose_reset{std::numeric_limits<std::size_t>::max()};
};

struct MeasurementGateParamConfig : MeasurementGateParams
{
};

struct EffectiveScoreThresholdDecision
{
  double effective_score_threshold{0.0};
  bool post_reject_strict_active{false};
};

struct MeasurementGateDecision
{
  std::uint8_t status_level{kMeasurementGateOk};
  std::string status_message{"ok"};
  bool reject_measurement{false};
  bool post_reject_strict_active{false};
  bool borderline_seed_gate_active{false};
  bool rejected_seed_update_applied{false};
  double effective_score_threshold{0.0};
};

inline MeasurementGateParams makeMeasurementGateParams(
  const MeasurementGateParamConfig & config)
{
  return config;
}

inline MeasurementGateInput makeMeasurementGateInput(
  double fitness_score,
  double accepted_gap_sec,
  double seed_translation_since_accept_m,
  double correction_translation_m,
  double correction_yaw_deg,
  std::size_t consecutive_rejected_updates,
  std::size_t accepted_updates_since_reset = std::numeric_limits<std::size_t>::max())
{
  return {
    fitness_score,
    accepted_gap_sec,
    seed_translation_since_accept_m,
    correction_translation_m,
    correction_yaw_deg,
    consecutive_rejected_updates,
    accepted_updates_since_reset};
}

inline EffectiveScoreThresholdDecision computeEffectiveScoreThreshold(
  const MeasurementGateParams & params,
  const MeasurementGateInput & input)
{
  EffectiveScoreThresholdDecision decision;
  decision.post_reject_strict_active =
    params.enable_post_reject_strict_score_threshold &&
    static_cast<int>(input.consecutive_rejected_updates) >=
    params.post_reject_strict_min_rejections &&
    params.post_reject_strict_score_threshold < params.score_threshold;

  decision.effective_score_threshold = params.score_threshold;
  if (
    decision.post_reject_strict_active &&
    params.post_reject_strict_score_threshold < decision.effective_score_threshold)
  {
    decision.effective_score_threshold = params.post_reject_strict_score_threshold;
  }
  return decision;
}

inline bool isBorderlineSeedGateActive(
  const MeasurementGateParams & params,
  const MeasurementGateInput & input,
  double effective_score_threshold)
{
  return params.enable_borderline_seed_rejection_gate &&
         params.borderline_seed_gate_score_threshold < effective_score_threshold &&
         input.fitness_score > params.borderline_seed_gate_score_threshold &&
         input.fitness_score <= effective_score_threshold &&
         input.seed_translation_since_accept_m >=
         params.borderline_seed_gate_min_seed_translation_m;
}

// Count of consecutive accepted updates that needed only a small correction:
// an accept that moved the pose further than the seed correction guard allows
// means the track is still converging, so the count starts over.
// first_accept_since_initial_pose marks the first accepted update after an
// initial pose; see seed_correction_guard_exact_start_translation_m.
inline std::size_t nextSettledAccepts(
  std::size_t settled_accepts,
  const MeasurementGateParams & params,
  double correction_translation_m,
  double correction_yaw_deg,
  bool first_accept_since_initial_pose = false)
{
  const bool settled =
    correction_translation_m <= params.seed_correction_guard_translation_m &&
    correction_yaw_deg <= params.seed_correction_guard_yaw_deg;
  if (!settled) {
    return 0;
  }
  if (
    first_accept_since_initial_pose &&
    params.seed_correction_guard_exact_start_translation_m > 0.0 &&
    correction_translation_m <= params.seed_correction_guard_exact_start_translation_m)
  {
    return std::max(
      settled_accepts + 1,
      static_cast<std::size_t>(std::max(0, params.seed_correction_guard_warmup_accepts)));
  }
  return settled_accepts < std::numeric_limits<std::size_t>::max() ?
         settled_accepts + 1 : settled_accepts;
}

// Whether an initial pose with this position covariance (xx, yy, m^2) is
// trusted; see seed_correction_guard_trusted_start_position_std_m.
inline bool isTrustedInitialPose(
  const MeasurementGateParams & params, double covariance_xx, double covariance_yy)
{
  const double limit_m = params.seed_correction_guard_trusted_start_position_std_m;
  if (!(limit_m > 0.0) || !std::isfinite(limit_m)) {
    return false;
  }
  // A zero or invalid covariance says nothing about the pose.
  if (
    !std::isfinite(covariance_xx) || !std::isfinite(covariance_yy) ||
    covariance_xx <= 0.0 || covariance_yy <= 0.0)
  {
    return false;
  }
  return std::max(covariance_xx, covariance_yy) <= limit_m * limit_m;
}

// Settled-accept count for the first scan after a trusted initial pose: the
// warmup counts as done when that scan is seeded from odometry.
inline std::size_t trustedStartSettledAccepts(
  std::size_t settled_accepts,
  const MeasurementGateParams & params,
  bool odometry_seeded)
{
  if (!odometry_seeded) {
    return settled_accepts;
  }
  return std::max(
    settled_accepts,
    static_cast<std::size_t>(std::max(0, params.seed_correction_guard_warmup_accepts)));
}

// Map-frame horizontal corrections (result minus seed) of accepted updates,
// kept for seed_correction_window_guard_sec.
class SeedCorrectionWindow
{
public:
  void clear() {entries_.clear();}

  void add(double stamp_sec, double dx, double dy, double window_sec)
  {
    if (!std::isfinite(stamp_sec) || !std::isfinite(dx) || !std::isfinite(dy)) {
      return;
    }
    entries_.push_back({stamp_sec, dx, dy});
    expire(stamp_sec, window_sec);
  }

  // Norm of the corrections within window_sec before stamp_sec plus (dx, dy).
  double sumNormWith(double stamp_sec, double dx, double dy, double window_sec) const
  {
    double sum_x = dx;
    double sum_y = dy;
    for (const auto & entry : entries_) {
      if (entry.stamp_sec > stamp_sec - window_sec && entry.stamp_sec <= stamp_sec) {
        sum_x += entry.dx;
        sum_y += entry.dy;
      }
    }
    return std::hypot(sum_x, sum_y);
  }

  std::size_t size() const {return entries_.size();}

private:
  struct Entry
  {
    double stamp_sec;
    double dx;
    double dy;
  };

  void expire(double stamp_sec, double window_sec)
  {
    while (!entries_.empty() && entries_.front().stamp_sec <= stamp_sec - window_sec) {
      entries_.pop_front();
    }
  }

  std::deque<Entry> entries_;
};

// Map-frame corrections (result minus seed: dx, dy, signed yaw, and the seed's
// horizontal position) of the most recent scans the seed correction guards
// rejected, for the release agreement.
class SeedCorrectionReleaseHistory
{
public:
  void clear() {entries_.clear();}

  void add(
    double dx, double dy, double dyaw_deg, std::size_t capacity, double seed_x = 0.0,
    double seed_y = 0.0)
  {
    if (capacity == 0 || !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dyaw_deg) ||
      !std::isfinite(seed_x) || !std::isfinite(seed_y))
    {
      return;
    }
    entries_.push_back({dx, dy, dyaw_deg, seed_x, seed_y});
    while (entries_.size() > capacity) {
      entries_.pop_front();
    }
  }

  // True when at least `scans` corrections are held and the latest `scans` all
  // lie within translation_m (horizontal) and yaw_deg of (dx, dy, dyaw_deg).
  bool agrees(
    double dx, double dy, double dyaw_deg, std::size_t scans,
    double translation_m, double yaw_deg) const
  {
    if (scans == 0) {
      return true;
    }
    return agreeingCount(dx, dy, dyaw_deg, scans, translation_m, yaw_deg) == scans;
  }

  // How many of the latest `scans` corrections lie within translation_m
  // (horizontal) and yaw_deg of (dx, dy, dyaw_deg); 0 when fewer are held or
  // the correction is not finite. With rigid, each held correction is first
  // moved to the seed at (seed_x, seed_y): a turn by its yaw about its own seed
  // plus its offset, it corrects that seed by its offset plus the turn of the
  // seed's displacement, (R - I) (seed - its seed).
  std::size_t agreeingCount(
    double dx, double dy, double dyaw_deg, std::size_t scans, double translation_m,
    double yaw_deg, bool rigid = false, double seed_x = 0.0, double seed_y = 0.0) const
  {
    if (scans == 0 || entries_.size() < scans || !std::isfinite(dx) || !std::isfinite(dy) ||
      !std::isfinite(dyaw_deg) || !std::isfinite(seed_x) || !std::isfinite(seed_y))
    {
      return 0;
    }
    std::size_t count = 0;
    for (auto it = entries_.end() - static_cast<std::ptrdiff_t>(scans); it != entries_.end(); ++it) {
      double held_dx = it->dx;
      double held_dy = it->dy;
      if (rigid) {
        const double yaw = it->dyaw_deg * 3.14159265358979323846 / 180.0;
        const double cos_1 = std::cos(yaw) - 1.0;
        const double sin_y = std::sin(yaw);
        const double ex = seed_x - it->seed_x;
        const double ey = seed_y - it->seed_y;
        held_dx += cos_1 * ex - sin_y * ey;
        held_dy += sin_y * ex + cos_1 * ey;
      }
      const double yaw_diff = std::abs(std::remainder(it->dyaw_deg - dyaw_deg, 360.0));
      if (std::hypot(held_dx - dx, held_dy - dy) <= translation_m && yaw_diff <= yaw_deg) {
        ++count;
      }
    }
    return count;
  }

  // Whether (dx, dy, dyaw_deg) at the seed (seed_x, seed_y) agrees with the
  // last `scans` held corrections as the release agreement parameters ask:
  // with all of them, or with min_scans of them when 0 < min_scans < scans.
  bool releaseAgrees(
    double dx, double dy, double dyaw_deg, double seed_x, double seed_y, std::size_t scans,
    std::size_t min_scans, double translation_m, double yaw_deg, bool rigid) const
  {
    if (scans == 0) {
      return true;
    }
    const std::size_t needed = (min_scans > 0 && min_scans < scans) ? min_scans : scans;
    return entries_.size() >= scans &&
           agreeingCount(dx, dy, dyaw_deg, scans, translation_m, yaw_deg, rigid, seed_x, seed_y) >=
           needed;
  }

  std::size_t size() const {return entries_.size();}

private:
  struct Entry
  {
    double dx;
    double dy;
    double dyaw_deg;
    double seed_x;
    double seed_y;
  };
  std::deque<Entry> entries_;
};

// Map-frame corrections (result minus seed: dx, dy, signed yaw) of the scans
// the seed correction guards rejected, with their stamps, for the agreement
// release. Each correction is where the registration put the pose relative to
// the odometry-propagated seed, so odometry motion between the scans is
// already removed; an accepted scan moves the pose, and with it every held
// correction, by its own correction (shift).
class SeedCorrectionAgreementHistory
{
public:
  void clear() {entries_.clear();}

  void add(
    double stamp_sec, double dx, double dy, double dyaw_deg, std::size_t capacity)
  {
    if (
      capacity == 0 || !std::isfinite(stamp_sec) || !std::isfinite(dx) ||
      !std::isfinite(dy) || !std::isfinite(dyaw_deg))
    {
      return;
    }
    entries_.push_back({stamp_sec, dx, dy, dyaw_deg});
    while (entries_.size() > capacity) {
      entries_.pop_front();
    }
  }

  // The pose moved by (dx, dy, dyaw_deg): the held corrections now point that
  // much less far.
  void shift(double dx, double dy, double dyaw_deg)
  {
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dyaw_deg)) {
      clear();
      return;
    }
    for (auto & entry : entries_) {
      entry.dx -= dx;
      entry.dy -= dy;
      entry.dyaw_deg -= dyaw_deg;
    }
  }

  // True when at least `scans` corrections are held, the latest `scans` are
  // within window_sec before stamp_sec, and each lies within translation_m
  // (horizontal) and yaw_deg of (dx, dy, dyaw_deg).
  bool agrees(
    double stamp_sec, double dx, double dy, double dyaw_deg, std::size_t scans,
    double translation_m, double yaw_deg, double window_sec) const
  {
    if (scans == 0) {
      return true;
    }
    if (
      entries_.size() < scans || !std::isfinite(stamp_sec) || !std::isfinite(dx) ||
      !std::isfinite(dy) || !std::isfinite(dyaw_deg))
    {
      return false;
    }
    for (auto it = entries_.end() - static_cast<std::ptrdiff_t>(scans); it != entries_.end();
      ++it)
    {
      if (it->stamp_sec > stamp_sec || stamp_sec - it->stamp_sec > window_sec) {
        return false;
      }
      const double yaw_diff = std::abs(std::remainder(it->dyaw_deg - dyaw_deg, 360.0));
      if (std::hypot(it->dx - dx, it->dy - dy) > translation_m || yaw_diff > yaw_deg) {
        return false;
      }
    }
    return true;
  }

  std::size_t size() const {return entries_.size();}

private:
  struct Entry
  {
    double stamp_sec;
    double dx;
    double dy;
    double dyaw_deg;
  };
  std::deque<Entry> entries_;
};

// Horizontal jumps of the odometry seeds, for the odometry jump release. The
// seed's motion since the previous scan (from the previous seed, or from the
// accepted pose when that scan was accepted: the odometry seeds move with
// it) is compared with the motion the velocity of the intervals before
// predicts. An odometry that jumps between two of its own updates moves a scan
// stamped between them only part of the way, so a jump can show over two
// scans: a residual of at least half of min_jump_m is held (the velocity is
// not updated with it) and added to the next scan's; a residual, or such a
// sum, of at least min_jump_m is a jump, kept for window_sec; a held residual
// the next one takes back is not, and neither interval updates the velocity.
// What the jumps within the window left is their sum plus the corrections
// accepted since the first of them (a jump the odometry made in steps adds
// up). A scan not seeded from odometry, or more than kMaxIntervalSec after the
// previous one, starts the velocity over.
class OdometryJumpHistory
{
public:
  static constexpr double kMaxIntervalSec = 0.5;

  void clear()
  {
    jumps_.clear();
    have_reference_ = false;
    have_velocity_ = false;
    pending_ = false;
  }

  // An odometry-seeded scan (or, with odometry_seeded false, any other scan).
  void observe(
    double stamp_sec, double seed_x, double seed_y, bool odometry_seeded, double min_jump_m,
    double window_sec)
  {
    if (
      !odometry_seeded || !std::isfinite(stamp_sec) || !std::isfinite(seed_x) ||
      !std::isfinite(seed_y))
    {
      have_reference_ = false;
      have_velocity_ = false;
      pending_ = false;
      return;
    }
    const double dt = stamp_sec - reference_stamp_sec_;
    if (have_reference_ && dt > 0.0 && dt <= kMaxIntervalSec) {
      const double dx = seed_x - reference_x_;
      const double dy = seed_y - reference_y_;
      bool update_velocity = true;
      if (have_velocity_ && min_jump_m > 0.0) {
        const double rx = dx - velocity_x_ * dt;
        const double ry = dy - velocity_y_ * dt;
        const double sum_x = pending_ ? pending_x_ + rx : rx;
        const double sum_y = pending_ ? pending_y_ + ry : ry;
        if (std::hypot(sum_x, sum_y) >= min_jump_m) {
          jumps_.push_back({stamp_sec, sum_x, sum_y, 0.0, 0.0});
          pending_ = false;
          update_velocity = false;
        } else if (!pending_ && std::hypot(rx, ry) >= 0.5 * min_jump_m) {
          pending_ = true;
          pending_x_ = rx;
          pending_y_ = ry;
          update_velocity = false;
        } else {
          // A held residual that the next one took back (a seed out and
          // back) is no jump; this interval carries the way back and is not
          // the robot's velocity either.
          if (pending_) {
            update_velocity = false;
          }
          pending_ = false;
        }
      }
      if (update_velocity) {
        velocity_x_ = dx / dt;
        velocity_y_ = dy / dt;
        have_velocity_ = true;
      }
    } else {
      have_velocity_ = false;
      pending_ = false;
    }
    reference_x_ = seed_x;
    reference_y_ = seed_y;
    reference_stamp_sec_ = stamp_sec;
    have_reference_ = true;
    while (!jumps_.empty() && stamp_sec - jumps_.front().stamp_sec > window_sec) {
      jumps_.pop_front();
    }
  }

  // The scan observed last was accepted at (pose_x, pose_y), correcting its
  // seed by (dx, dy): the next seed moves on from there, and what the jumps
  // left shrinks by the correction.
  void accept(double pose_x, double pose_y, double dx, double dy)
  {
    if (!std::isfinite(pose_x) || !std::isfinite(pose_y) || !std::isfinite(dx) ||
      !std::isfinite(dy))
    {
      clear();
      return;
    }
    if (have_reference_) {
      reference_x_ = pose_x;
      reference_y_ = pose_y;
    }
    for (auto & jump : jumps_) {
      jump.accepted_dx += dx;
      jump.accepted_dy += dy;
    }
  }

  void clearJumps() {jumps_.clear();}

  // The horizontal norm of what the jumps within window_sec before stamp_sec
  // left, plus a correction (dx, dy); infinity without a jump.
  double remainingNormWith(double stamp_sec, double dx, double dy, double window_sec) const
  {
    bool any = false;
    double sum_x = dx;
    double sum_y = dy;
    for (const auto & jump : jumps_) {
      if (jump.stamp_sec <= stamp_sec && stamp_sec - jump.stamp_sec <= window_sec) {
        if (!any) {
          sum_x += jump.accepted_dx;
          sum_y += jump.accepted_dy;
          any = true;
        }
        sum_x += jump.dx;
        sum_y += jump.dy;
      }
    }
    return any ? std::hypot(sum_x, sum_y) : std::numeric_limits<double>::infinity();
  }

  std::size_t size() const {return jumps_.size();}

private:
  struct Jump
  {
    double stamp_sec;
    double dx;
    double dy;
    // Corrections accepted since the jump.
    double accepted_dx;
    double accepted_dy;
  };
  std::deque<Jump> jumps_;
  bool have_reference_{false};
  bool have_velocity_{false};
  bool pending_{false};
  double pending_x_{0.0};
  double pending_y_{0.0};
  double reference_x_{0.0};
  double reference_y_{0.0};
  double reference_stamp_sec_{0.0};
  double velocity_x_{0.0};
  double velocity_y_{0.0};
};

inline bool isSeedCorrectionGuardRejection(const std::string & status_message)
{
  return status_message == "seed_correction_guard_rejected" ||
         status_message == "seed_correction_window_guard_rejected" ||
         status_message == "seed_correction_tilt_guard_rejected" ||
         status_message == "seed_correction_guard_release_disagreed";
}

constexpr const char * kSeedCorrectionGuardAgreementReleased =
  "seed_correction_guard_agreement_released";
constexpr const char * kSeedCorrectionGuardOdometryJumpReleased =
  "seed_correction_guard_odometry_jump_released";

// Whether a scan was accepted by the agreement release or the odometry jump
// release.
inline bool isSeedCorrectionGuardEarlyRelease(const std::string & status_message)
{
  return status_message == kSeedCorrectionGuardAgreementReleased ||
         status_message == kSeedCorrectionGuardOdometryJumpReleased;
}

// Odometry seeds more than this far apart in time bridge a gap (a stalled or
// restarted front end, a covered sensor): the seed may be far off afterwards.
constexpr double kOdomSeedGapSec = 1.0;

// The localizer's own processing is no gap. While it aligns a slow scan (1-2 s
// among people), the scans that come in are dropped by the localizer, not missed by
// the odometry. idle_sec is how long the localizer waited for this scan after it
// finished the previous one; unseeded_scan_between says whether a scan in between
// came without an odometry seed (a stalled front end, a scan that could not be
// used). Without such a scan, a gap counts only when the localizer also waited
// more than kOdomSeedGapSec. A negative or unknown idle_sec counts as a gap, and so
// do the defaults.
// gap_sec replaces kOdomSeedGapSec in both (seed_correction_guard_odometry_gap_sec;
// a value that is not positive and finite means kOdomSeedGapSec).
inline bool isOdomSeedGap(
  double previous_seed_stamp_sec, double seed_stamp_sec,
  double idle_sec = std::numeric_limits<double>::infinity(),
  bool unseeded_scan_between = true,
  double gap_sec = kOdomSeedGapSec)
{
  if (!(gap_sec > 0.0) || !std::isfinite(gap_sec)) {
    gap_sec = kOdomSeedGapSec;
  }
  if (
    !std::isfinite(previous_seed_stamp_sec) ||
    !(seed_stamp_sec - previous_seed_stamp_sec > gap_sec))
  {
    return false;
  }
  return unseeded_scan_between || !(idle_sec >= 0.0 && idle_sec <= gap_sec);
}

// A rejected scan whose answer is close and fits well enough seeds the next
// scan from that answer (enable_rejected_seed_update).
inline void applyRejectedSeedUpdate(
  const MeasurementGateParams & params, const MeasurementGateInput & input,
  MeasurementGateDecision & gate)
{
  const bool rejected_seed_update_candidate =
    params.enable_rejected_seed_update &&
    gate.reject_measurement &&
    static_cast<int>(input.consecutive_rejected_updates) >=
    params.rejected_seed_update_min_rejections &&
    input.fitness_score <= params.rejected_seed_update_max_fitness &&
    input.correction_translation_m <= params.rejected_seed_update_max_correction_translation_m &&
    input.correction_yaw_deg <= params.rejected_seed_update_max_correction_yaw_deg;
  if (rejected_seed_update_candidate) {
    gate.rejected_seed_update_applied = true;
    gate.status_message += "_seeded";
  }
}

inline MeasurementGateDecision evaluateMeasurementGate(
  const MeasurementGateParams & params,
  const MeasurementGateInput & input)
{
  MeasurementGateDecision gate;
  const auto threshold_decision = computeEffectiveScoreThreshold(params, input);
  gate.effective_score_threshold = threshold_decision.effective_score_threshold;
  gate.post_reject_strict_active = threshold_decision.post_reject_strict_active;
  if (!std::isfinite(input.fitness_score)) {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "registration_fitness_non_finite";
    gate.reject_measurement = true;
    return gate;
  }
  if (
    params.seed_confirmation_min_inlier_ratio > 0.0 &&
    input.accepted_updates_since_pose_reset <
    static_cast<std::size_t>(std::max(0, params.seed_confirmation_accepts)) &&
    !(input.inlier_ratio >= params.seed_confirmation_min_inlier_ratio))
  {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "seed_confirmation_rejected";
    gate.reject_measurement = true;
    // With enable_rejected_seed_update the registration keeps pulling the
    // unconfirmed pose in from scan to scan without publishing it.
    applyRejectedSeedUpdate(params, input, gate);
    return gate;
  }
  gate.borderline_seed_gate_active =
    isBorderlineSeedGateActive(params, input, gate.effective_score_threshold);

  const bool guard_warmed_up =
    input.accepted_updates_since_reset >=
    static_cast<std::size_t>(std::max(0, params.seed_correction_guard_warmup_accepts));
  const bool guard_released =
    static_cast<int>(input.consecutive_rejected_updates) >=
    params.seed_correction_guard_release_rejections;
  const bool per_scan_tripped =
    params.enable_seed_correction_guard && guard_warmed_up &&
    ((input.correction_translation_m > params.seed_correction_guard_translation_m) ||
    (input.correction_yaw_deg > params.seed_correction_guard_yaw_deg));
  // The tilt guard has its own reference (ScanTracker), kept through the
  // warmups after odometry seed gaps; map_odom_tilt_deg is 0 until it is set.
  const bool tilt_tripped =
    params.enable_seed_correction_guard && params.seed_correction_guard_tilt_deg > 0.0 &&
    input.map_odom_tilt_deg > params.seed_correction_guard_tilt_deg;
  const bool window_tripped =
    params.enable_seed_correction_window_guard && guard_warmed_up &&
    input.window_correction_translation_m > params.seed_correction_window_guard_translation_m;
  // The agreement release lets a correction beyond the per-scan guard through
  // (and the window guard, which it may trip as well); the fitness gate below
  // still applies. A scan only the window guard rejects stays rejected.
  const bool agreement_release =
    params.seed_correction_guard_agreement_release_scans > 0 && input.agreement_released &&
    per_scan_tripped && !tilt_tripped;
  // The odometry jump release lets such a correction through as well.
  const bool odometry_jump_release =
    !agreement_release && params.seed_correction_guard_agreement_release_scans > 0 &&
    params.seed_correction_guard_odometry_jump_release_m > 0.0 &&
    input.odometry_jump_released && per_scan_tripped && !tilt_tripped;
  const bool early_release = agreement_release || odometry_jump_release;
  if (
    !early_release &&
    guard_released && (per_scan_tripped || window_tripped || tilt_tripped) &&
    params.seed_correction_guard_release_agreement_scans > 0 && !input.release_agreed)
  {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "seed_correction_guard_release_disagreed";
    gate.reject_measurement = true;
    return gate;
  }

  if (!early_release && per_scan_tripped && !guard_released) {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "seed_correction_guard_rejected";
    gate.reject_measurement = true;
    return gate;
  }

  if (!early_release && tilt_tripped && !guard_released) {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "seed_correction_tilt_guard_rejected";
    gate.reject_measurement = true;
    return gate;
  }

  if (!early_release && window_tripped && !guard_released) {
    gate.status_level = kMeasurementGateWarn;
    gate.status_message = "seed_correction_window_guard_rejected";
    gate.reject_measurement = true;
    return gate;
  }

  const bool threshold_exceeded = input.fitness_score > gate.effective_score_threshold;
  if (!threshold_exceeded && !gate.borderline_seed_gate_active) {
    if (early_release) {
      gate.status_level = kMeasurementGateWarn;
      gate.status_message = agreement_release ?
        kSeedCorrectionGuardAgreementReleased : kSeedCorrectionGuardOdometryJumpReleased;
    }
    return gate;
  }

  gate.status_level = kMeasurementGateWarn;
  if (gate.borderline_seed_gate_active) {
    gate.status_message = params.reject_above_score_threshold ?
      "fitness_score_over_borderline_seed_gate_rejected" :
      "fitness_score_over_borderline_seed_gate";
  } else if (gate.post_reject_strict_active) {
    gate.status_message = params.reject_above_score_threshold ?
      "fitness_score_over_post_reject_strict_threshold_rejected" :
      "fitness_score_over_post_reject_strict_threshold";
  } else {
    gate.status_message = params.reject_above_score_threshold ?
      "fitness_score_over_threshold_rejected" :
      "fitness_score_over_threshold";
  }
  gate.reject_measurement = params.reject_above_score_threshold;

  applyRejectedSeedUpdate(params, input, gate);
  return gate;
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_MEASUREMENT_GATE_POLICY_HPP_
