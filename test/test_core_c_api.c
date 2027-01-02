/* lidar_localization_core's C API from C: a map of a room with a pillar, a
 * scan of it from a pose the guess is off from, and the alignment that finds
 * the pose. */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lidar_localization/core_c_api.h"

/* The room: a 20 x 14 m floor, walls 3 m high and a 1 m square pillar off
 * centre, sampled every 0.2 m. Returns the point count; xyz may be NULL. */
static size_t room(float * xyz)
{
  size_t n = 0;
  const float step = 0.2f;
#define PUT(X, Y, Z) do { if (xyz) { xyz[3 * n] = (X); xyz[3 * n + 1] = (Y); xyz[3 * n + 2] = (Z); } \
    ++n; } while (0)
  for (float x = -10.0f; x <= 10.0f; x += step) {
    for (float y = -7.0f; y <= 7.0f; y += step) {
      PUT(x, y, 0.0f);
    }
  }
  for (float z = step; z <= 3.0f; z += step) {
    for (float x = -10.0f; x <= 10.0f; x += step) {
      PUT(x, -7.0f, z);
      PUT(x, 7.0f, z);
    }
    for (float y = -7.0f; y <= 7.0f; y += step) {
      PUT(-10.0f, y, z);
      PUT(10.0f, y, z);
    }
    for (float s = 0.0f; s <= 1.0f; s += step) {
      PUT(3.0f + s, 2.0f, z);
      PUT(3.0f + s, 3.0f, z);
      PUT(3.0f, 2.0f + s, z);
      PUT(4.0f, 2.0f + s, z);
    }
  }
#undef PUT
  return n;
}

static void pose(double x, double y, double yaw, double m[16])
{
  const double c = cos(yaw), s = sin(yaw);
  const double p[16] = {c, -s, 0, x, s, c, 0, y, 0, 0, 1, 0, 0, 0, 0, 1};
  for (int k = 0; k < 16; ++k) {
    m[k] = p[k];
  }
}

/* Aligns the scan of the map seen from truth, from guess, with the method; the
 * pose must come within tolerance_m and tolerance_rad of the truth. */
static void check(
  const char * method, const float * map, const float * scan, size_t n, const double truth[16],
  const double guess[16], double tolerance_m, double tolerance_rad)
{
  lidarloc_config config = lidarloc_default_config();
  config.registration_method = method;
  config.ndt_num_threads = 2;
  /* The node's 0.01 stops NDT early on this small room. */
  config.transform_epsilon = 1e-4;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core);
  assert(lidarloc_set_map(core, map, n) == 0);
  lidarloc_result result;
  assert(lidarloc_align(core, scan, n, guess, &result) == 0);
  printf(
    "%s: converged %d after %d iterations at (%.3f, %.3f), fitness %.4f, inliers %.2f\n",
    method, result.has_converged, result.iterations, result.pose[3], result.pose[7],
    result.fitness_score, result.inlier_ratio);
  fflush(stdout);
  assert(result.target_ready && result.has_converged);
  assert(hypot(result.pose[3] - truth[3], result.pose[7] - truth[7]) < tolerance_m);
  assert(
    fabs(atan2(result.pose[4], result.pose[0]) - atan2(truth[4], truth[0])) < tolerance_rad);
  assert(result.inlier_ratio > 0.9);
  /* Only NDT_OMP reports its Hessian: symmetric, and the NDT score at its
   * maximum (negative definite: a negative diagonal). */
  assert(result.localizability_valid == (method[0] == 'N'));
  assert(result.score_hessian_valid == (method[0] == 'N'));
  if (result.score_hessian_valid) {
    for (int r = 0; r < 6; ++r) {
      assert(result.score_hessian[7 * r] < 0.0);
      for (int c = 0; c < 6; ++c) {
        assert(fabs(result.score_hessian[6 * r + c] - result.score_hessian[6 * c + r]) <=
          1e-6 * fabs(result.score_hessian[7 * r]) + 1e-9);
      }
    }
  }
  /* The room's walls pin the scan both ways: the horizontal constraint of the
   * alignment is symmetric with both eigenvalues well above 0 (a share of the
   * scan's points, so at most 1 together). */
  double information[4];
  assert(lidarloc_last_horizontal_constraint(core, information) == 0);
  const double trace = information[0] + information[3];
  const double det = information[0] * information[3] - information[1] * information[2];
  const double weakest = trace / 2.0 - sqrt(fmax(0.0, trace * trace / 4.0 - det));
  printf("%s: horizontal constraint trace %.3f, weakest %.3f\n", method, trace, weakest);
  assert(fabs(information[1] - information[2]) < 1e-12);
  assert(weakest > 0.02 && trace <= 1.0);
  lidarloc_destroy(core);
}

/* The scan of the map seen from pose m. */
static void scan_from(const float * map, size_t n, const double m[16], float * scan)
{
  for (size_t i = 0; i < n; ++i) {
    const double dx = map[3 * i] - m[3], dy = map[3 * i + 1] - m[7];
    scan[3 * i] = (float)(m[0] * dx + m[4] * dy);
    scan[3 * i + 1] = (float)(m[1] * dx + m[5] * dy);
    scan[3 * i + 2] = map[3 * i + 2];
  }
}

/* lidarloc_localize along a drive: from an initial pose, scans every 0.1 s
 * at 2 m/s turning 0.05 rad a scan, seeded by the previous delta; every scan
 * is accepted and the track stays on the truth. Without the prefilter, a seed
 * 3 m off with the seed correction guard on is then rejected and the track
 * holds; with it, the prefilter applies from the fourth scan and keeps every
 * point. With crop, the target is a 30 m crop around the guess (the scan cut
 * at 15 m) rebuilt every 0.5 m of the drive's 4 m: in the background
 * (local_map_async_rebuild) with crop 1, inside the alignment with crop 2. */
static void check_tracking(const float * map, size_t n, int filter, int crop)
{
  lidarloc_config config = lidarloc_default_config();
  config.registration_method = "GICP_OMP";
  config.ndt_num_threads = 2;
  if (crop) {
    config.enable_local_map_crop = 1;
    config.local_map_radius = 30.0;
    config.scan_max_range = 15.0;
    config.local_map_update_distance = 0.5;
    config.local_map_async_rebuild = crop == 1;
  }
  /* With filter, the map-distance prefilter from the fourth accepted scan. */
  config.map_distance_filter_m = filter ? 1.0 : 0.0;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core);
  assert(lidarloc_set_map(core, map, n) == 0);
  lidarloc_tracking tracking = lidarloc_default_tracking();
  tracking.score_threshold = 0.5;
  tracking.enable_seed_correction_guard = 1;
  tracking.seed_correction_guard_translation_m = 0.5;
  tracking.seed_correction_guard_warmup_accepts = 3;
  tracking.map_distance_filter_warmup_accepts = 3;
  assert(lidarloc_set_tracking(core, &tracking) == 0);
  float * scan = malloc(3 * n * sizeof(float));
  lidarloc_update update;
  double truth[16];
  pose(-4.0, -3.0, 0.0, truth);
  /* Nothing before the initial pose. */
  scan_from(map, n, truth, scan);
  assert(lidarloc_localize(core, scan, n, 0.0, NULL, &update) != 0);
  assert(lidarloc_set_initial_pose(core, truth, 0.0) == 0);
  double x = -4.0, y = -3.0, yaw = 0.0;
  for (int k = 1; k <= 20; ++k) {
    x += 0.2 * cos(yaw);
    y += 0.2 * sin(yaw);
    yaw += 0.05;
    pose(x, y, yaw, truth);
    scan_from(map, n, truth, scan);
    assert(lidarloc_localize(core, scan, n, 0.1 * k, NULL, &update) == 0);
    const double error_m = hypot(update.pose[3] - x, update.pose[7] - y);
    if (!update.accepted || error_m > 0.05) {
      printf("scan %d: %s, %.3f m off\n", k, update.status, error_m);
    }
    assert(update.accepted && error_m < 0.05);
    /* Every point of this scan lies on the map. */
    assert(update.alignment.map_distance_filter_applied == (filter && k > 3));
    if (filter && k > 3) {
      assert(update.alignment.map_distance_filter_kept_points == update.alignment.source_points);
    }
  }
  printf("tracked 20 scans%s: %.3f m off, %s\n",
    crop == 1 ? " (async crop)" : crop == 2 ? " (crop)" : "",
    hypot(update.pose[3] - x, update.pose[7] - y), update.status);
  /* A seed 3 m off: the guard rejects the 3 m correction and the track holds.
   * (Not with the prefilter, which needs a guess within about its distance:
   * from 3 m along the room the long walls and the floor still fit.) */
  if (filter) {
    lidarloc_destroy(core);
    free(scan);
    return;
  }
  double off[16];
  pose(x + 3.0, y, yaw, off);
  assert(lidarloc_localize(core, scan, n, 2.1, off, &update) == 0);
  printf("seed 3 m off: accepted %d, %s\n", update.accepted, update.status);
  assert(!update.accepted && update.consecutive_rejected_updates == 1);
  assert(hypot(update.pose[3] - x, update.pose[7] - y) < 0.05);
  lidarloc_destroy(core);
  free(scan);
}

/* Local re-acquisition after an odometry-bridged outage: tracking with
 * odometry seeds, the odometry then 4 m off. The guard rejects the scans;
 * after three, the search around the bridged seed proposes the true pose, and
 * the next scan, seeded from it, is accepted there. */
static void check_reacquisition(const float * map, size_t n)
{
  lidarloc_config config = lidarloc_default_config();
  config.registration_method = "GICP_OMP";
  config.ndt_num_threads = 2;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core);
  lidarloc_reacquisition reacquisition = lidarloc_default_reacquisition();
  assert(!reacquisition.enable);
  reacquisition.enable = 1;
  reacquisition.min_rejections = 3;
  reacquisition.attempt_interval_scans = 1;
  reacquisition.search_radius_m = 6.0;
  assert(lidarloc_set_reacquisition(core, &reacquisition) == 0);
  /* The occupancy grid is built when the map is set. */
  assert(lidarloc_set_map(core, map, n) == 0);
  lidarloc_tracking tracking = lidarloc_default_tracking();
  tracking.score_threshold = 0.5;
  tracking.enable_seed_correction_guard = 1;
  tracking.seed_correction_guard_translation_m = 0.5;
  tracking.seed_correction_guard_warmup_accepts = 3;
  assert(lidarloc_set_tracking(core, &tracking) == 0);
  float * scan = malloc(3 * n * sizeof(float));
  lidarloc_update update;
  double truth[16], seed[16];
  double x = -5.0, y = -3.0;
  pose(x, y, 0.0, truth);
  assert(lidarloc_set_initial_pose(core, truth, 0.0) == 0);
  int k = 1;
  for (; k <= 6; ++k) {
    x += 0.2;
    pose(x, y, 0.0, truth);
    scan_from(map, n, truth, scan);
    assert(lidarloc_localize(core, scan, n, 0.1 * k, truth, &update) == 0);
    assert(update.accepted && !update.reacquisition_attempted);
  }
  int proposed_at = 0;
  for (; k <= 12; ++k) {
    x += 0.2;
    pose(x, y, 0.0, truth);
    pose(x + 4.0, y + 1.0, 0.0, seed);
    scan_from(map, n, truth, scan);
    assert(lidarloc_localize(core, scan, n, 0.1 * k, seed, &update) == 0);
    printf(
      "bridged scan %d: accepted %d (%s), seeded from re-acquisition %d, attempted %d: %s\n",
      k, update.accepted, update.status, update.seeded_from_reacquisition,
      update.reacquisition_attempted, update.reacquisition_reason);
    if (update.seeded_from_reacquisition) {
      assert(update.accepted);
      assert(hypot(update.pose[3] - x, update.pose[7] - y) < 0.05);
      break;
    }
    assert(!update.accepted);
    if (update.reacquisition_proposed) {
      assert(hypot(update.reacquisition_pose[3] - x, update.reacquisition_pose[7] - y) < 0.1);
      proposed_at = k;
    }
  }
  assert(proposed_at == 9 && k == 10);
  lidarloc_destroy(core);
  free(scan);
}

/* The agreement release. Tracking with odometry seeds (the tracked pose moved
 * by the odometry's motion), then four scans that register 0.15 m off each
 * (a scene the map lacks): each is accepted and the pose slides 0.6 m away
 * from the odometry. The next scans register on the truth again; the guard
 * rejects the 0.6 m corrections back. With
 * seed_correction_guard_agreement_release_scans 3 the third agreeing one is
 * accepted, since it takes the pose back to the odometry; off (0), the guard
 * holds. An odometry that jumped 0.6 m instead (drift 1) is held: that
 * correction moves the pose away from the odometry; with the odometry jump
 * release (jump 1: seed_correction_guard_odometry_jump_release_m 0.3) the
 * third agreeing correction is accepted, since it undoes the jump. */
static void check_agreement_release(
  const float * map, size_t n, int scans, int drift, int jump)
{
  lidarloc_config config = lidarloc_default_config();
  config.registration_method = "GICP_OMP";
  config.ndt_num_threads = 2;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core);
  assert(lidarloc_set_map(core, map, n) == 0);
  lidarloc_tracking tracking = lidarloc_default_tracking();
  assert(tracking.seed_correction_guard_agreement_release_scans == 0);
  tracking.score_threshold = 0.5;
  tracking.enable_seed_correction_guard = 1;
  tracking.seed_correction_guard_translation_m = 0.3;
  tracking.seed_correction_guard_warmup_accepts = 3;
  tracking.seed_correction_guard_agreement_release_scans = scans;
  /* The drift horizon covers the slide but not the first scans, which the NDT
   * initializer refines a few centimetres off. */
  tracking.seed_correction_guard_agreement_release_drift_sec = 0.75;
  assert(tracking.seed_correction_guard_odometry_jump_release_m == 0.0);
  assert(tracking.seed_correction_guard_tilt_deg == 0.0);
  assert(tracking.seed_confirmation_min_inlier_ratio == 0.0);
  assert(tracking.seed_confirmation_accepts == 5);
  assert(tracking.enable_rejected_seed_update == 0);
  if (jump) {
    tracking.seed_correction_guard_odometry_jump_release_m = 0.3;
  }
  assert(lidarloc_set_tracking(core, &tracking) == 0);
  float * scan = malloc(3 * n * sizeof(float));
  lidarloc_update update;
  double truth[16], seen[16], seed[16];
  double x = -5.0;
  const double y = -3.0;
  pose(x, y, 0.0, truth);
  assert(lidarloc_set_initial_pose(core, truth, 0.0) == 0);
  /* The offset of the tracked pose from the truth. */
  double offset = 0.0;
  int k = 1;
  for (; k <= 10; ++k) {
    x += 0.2;
    pose(x, y, 0.0, truth);
    const double scan_offset = (k > 6 && !drift) ? offset + 0.15 : 0.0;
    pose(x, y + scan_offset, 0.0, seen);
    pose(x, y + offset, 0.0, seed);
    scan_from(map, n, seen, scan);
    assert(lidarloc_localize(core, scan, n, 0.1 * k, seed, &update) == 0);
    assert(update.accepted);
    offset = update.pose[7] - y;
  }
  if (drift) {
    /* The odometry jumps 0.6 m at once. */
    offset = 0.6;
  }
  assert(fabs(offset - 0.6) < 0.05);
  int released_at = 0;
  for (; k <= 16; ++k) {
    x += 0.2;
    pose(x, y, 0.0, truth);
    pose(x, y + offset, 0.0, seed);
    scan_from(map, n, truth, scan);
    assert(lidarloc_localize(core, scan, n, 0.1 * k, seed, &update) == 0);
    printf(
      "offset scan %d (release after %d, drift %d, jump %d): accepted %d, %s\n", k, scans,
      drift, jump, update.accepted, update.status);
    if (update.accepted) {
      assert(
        strcmp(
          update.status, drift ? "seed_correction_guard_odometry_jump_released" :
          "seed_correction_guard_agreement_released") == 0);
      assert(hypot(update.pose[3] - x, update.pose[7] - y) < 0.05);
      released_at = k;
      break;
    }
    assert(strcmp(update.status, "seed_correction_guard_rejected") == 0);
  }
  assert(released_at == (scans > 0 && (!drift || jump) ? 10 + scans : 0));
  lidarloc_destroy(core);
  free(scan);
}

/* Global localization: a scan of the room from (2, -3) turned 2.0 rad, no
 * prior. The search over the whole room finds it; a scan with no points in
 * range is refused. */
static void check_global(const float * map, size_t n)
{
  lidarloc_config config = lidarloc_default_config();
  config.registration_method = "GICP_OMP";
  config.ndt_num_threads = 2;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core);
  lidarloc_global_config global = lidarloc_default_global_config();
  global.num_threads = 2;
  lidarloc_global_result result;
  float * scan = malloc(3 * n * sizeof(float));
  double truth[16];
  pose(2.0, -3.0, 2.0, truth);
  scan_from(map, n, truth, scan);
  /* No map, no search. */
  assert(lidarloc_global_localize(core, scan, n, &global, &result) != 0);
  assert(lidarloc_set_map(core, map, n) == 0);
  lidarloc_tracking tracking = lidarloc_default_tracking();
  tracking.score_threshold = 0.5;
  assert(lidarloc_set_tracking(core, &tracking) == 0);
  assert(lidarloc_global_localize(core, scan, n, &global, &result) == 0);
  printf(
    "global: found %d (%s) at (%.3f, %.3f, yaw %.3f), fitness %.4f, %zu candidates, "
    "second %.4f, voxel maps %.0f ms, search %.0f ms, total %.0f ms\n",
    result.found, result.reason, result.pose[3], result.pose[7],
    atan2(result.pose[4], result.pose[0]), result.fitness, result.candidates,
    result.second_fitness, result.voxelmap_build_ms, result.search_ms, result.total_ms);
  assert(result.found);
  assert(hypot(result.pose[3] - 2.0, result.pose[7] + 3.0) < 0.05);
  assert(fabs(atan2(result.pose[4], result.pose[0]) - 2.0) < 0.02);
  assert(result.candidates >= 1);
  /* The voxel maps are kept: a second search builds nothing. */
  assert(lidarloc_global_localize(core, scan, n, &global, &result) == 0);
  assert(result.voxelmap_build_ms == 0.0 && result.found);
  /* Every point beyond the search's range. */
  global.scan_max_range_m = 0.5;
  assert(lidarloc_global_localize(core, scan, n, &global, &result) != 0);
  assert(!result.found);
  lidarloc_destroy(core);
  free(scan);
}

/* Solution remapping in a corridor: 40 m of floor and two walls 4 m apart,
 * nothing across the corridor. NDT_OMP from a seed 0.3 m along the corridor and
 * 0.2 m across: the Hessian is weakest along it, and with remapping the pose
 * keeps the seed's x while y comes back to the truth. */
static void check_remapping(void)
{
  size_t n = 0;
  float * map = malloc(3 * 200000 * sizeof(float));
#define PUT(X, Y, Z) do { map[3 * n] = (X); map[3 * n + 1] = (Y); map[3 * n + 2] = (Z); ++n; } \
  while (0)
  for (int i = 0; i <= 400; ++i) {
    const float x = -20.0f + 0.1f * (float)i;
    for (int j = 0; j <= 20; ++j) {
      const float y = -2.0f + 0.2f * (float)j;
      PUT(x, y + 0.013f * (float)(i % 7), 0.0f);
    }
    for (int k = 1; k <= 15; ++k) {
      PUT(x, -2.0f, 0.2f * (float)k);
      PUT(x, 2.0f, 0.2f * (float)k);
    }
  }
#undef PUT
  float * scan = malloc(3 * n * sizeof(float));
  double truth[16], seed[16];
  pose(0.0, 0.0, 0.0, truth);
  scan_from(map, n, truth, scan);
  pose(0.3, 0.2, 0.0, seed);
  for (int remap = 0; remap <= 2; ++remap) {
    lidarloc_config config = lidarloc_default_config();
    config.ndt_num_threads = 2;
    char error[256];
    lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
    assert(core && lidarloc_set_map(core, map, n) == 0);
    lidarloc_tracking tracking = lidarloc_default_tracking();
    assert(!tracking.enable_degeneracy_remapping);
    tracking.enable_degeneracy_remapping = remap > 0;
    /* 2: by the map's surfaces under the scan as well. */
    tracking.degeneracy_remapping_min_horizontal_constraint = remap == 2 ? 0.02 : 0.0;
    assert(lidarloc_set_tracking(core, &tracking) == 0);
    assert(lidarloc_set_initial_pose(core, truth, 0.0) == 0);
    lidarloc_update update;
    assert(lidarloc_localize(core, scan, n, 0.1, seed, &update) == 0);
    printf(
      "corridor, remapping %d: accepted %d at (%.3f, %.3f), weak ratio %.4f, remapped %d "
      "(%.3f m dropped), horizontal constraint %.4f %.4f\n",
      remap, update.accepted, update.pose[3], update.pose[7], update.alignment.weak_ratio,
      update.alignment.degeneracy_remapped, update.alignment.degeneracy_dropped_m,
      update.alignment.horizontal_constraint[0], update.alignment.horizontal_constraint[1]);
    assert(update.accepted);
    assert(fabs(update.pose[7]) < 0.05);
    assert(update.alignment.degeneracy_remapped == (remap > 0));
    if (remap) {
      assert(fabs(update.pose[3] - 0.3) < 1e-3);
    }
    if (remap == 2) {
      /* Nothing faces along the corridor; the walls face across it. */
      assert(update.alignment.horizontal_constraint[0] < 0.01);
      assert(update.alignment.horizontal_constraint[1] > 0.05);
    }
    lidarloc_destroy(core);
  }
  free(scan);
  free(map);
}

/* Bare ground: a floor and nothing else in reach. NDT's Hessian is not weak
 * there (its cells pin the scan to their lattice), but no surface faces
 * sideways: with the horizontal constraint the pose keeps the seed's x and y. */
static void check_bare_ground(void)
{
  size_t n = 0;
  float * map = malloc(3 * 100000 * sizeof(float));
  for (int i = 0; i <= 300; ++i) {
    for (int j = 0; j <= 300; ++j) {
      map[3 * n] = -15.0f + 0.1f * (float)i;
      map[3 * n + 1] = -15.0f + 0.1f * (float)j;
      map[3 * n + 2] = 0.0f;
      ++n;
    }
  }
  float * scan = malloc(3 * n * sizeof(float));
  double truth[16], seed[16];
  pose(0.0, 0.0, 0.0, truth);
  scan_from(map, n, truth, scan);
  pose(0.27, -0.33, 0.0, seed);
  lidarloc_config config = lidarloc_default_config();
  config.ndt_num_threads = 2;
  char error[256];
  lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
  assert(core && lidarloc_set_map(core, map, n) == 0);
  lidarloc_tracking tracking = lidarloc_default_tracking();
  tracking.enable_degeneracy_remapping = 1;
  tracking.degeneracy_remapping_min_horizontal_constraint = 0.02;
  assert(lidarloc_set_tracking(core, &tracking) == 0);
  assert(lidarloc_set_initial_pose(core, truth, 0.0) == 0);
  lidarloc_update update;
  assert(lidarloc_localize(core, scan, n, 0.1, seed, &update) == 0);
  printf(
    "bare ground: accepted %d at (%.3f, %.3f), weak ratio %.4f, horizontal constraint %.4f "
    "%.4f, %.3f m dropped\n",
    update.accepted, update.pose[3], update.pose[7], update.alignment.weak_ratio,
    update.alignment.horizontal_constraint[0], update.alignment.horizontal_constraint[1],
    update.alignment.degeneracy_dropped_m);
  assert(update.alignment.horizontal_constraint[1] < 0.01);
  if (update.accepted) {
    assert(fabs(update.pose[3] - 0.27) < 1e-3 && fabs(update.pose[7] + 0.33) < 1e-3);
  }
  lidarloc_destroy(core);
  free(scan);
  free(map);
}

/* Points that are not finite change nothing (PCL's search trees ended the process on
 * one), and poses that are not finite are refused. */
static void check_non_finite(
  const char * method, const float * map, const float * scan, size_t n, const double guess[16])
{
  const float bad[9] = {NAN, 0.0f, 0.0f, 0.0f, INFINITY, 0.0f, NAN, NAN, NAN};
  float * bad_map = malloc(3 * (n + 3) * sizeof(float));
  float * bad_scan = malloc(3 * (n + 3) * sizeof(float));
  memcpy(bad_map, bad, sizeof bad);
  memcpy(bad_map + 9, map, 3 * n * sizeof(float));
  memcpy(bad_scan, scan, 3 * n * sizeof(float));
  memcpy(bad_scan + 3 * n, bad, sizeof bad);

  lidarloc_config config = lidarloc_default_config();
  config.registration_method = method;
  config.ndt_num_threads = 2;
  lidarloc_result clean, result;
  lidarloc_update update;
  char error[256];
  for (int filter = 0; filter < 2; ++filter) {
    config.filter_scan = filter;
    lidarloc_core * core = lidarloc_create(&config, error, sizeof error);
    assert(core);
    assert(lidarloc_set_map(core, bad, 3) != 0);
    assert(lidarloc_align(core, scan, n, guess, &result) != 0);  /* still no map */
    assert(lidarloc_set_map(core, map, n) == 0);
    assert(lidarloc_align(core, scan, n, guess, &clean) == 0);
    assert(lidarloc_set_map(core, bad_map, n + 3) == 0);
    assert(lidarloc_align(core, bad_scan, n + 3, guess, &result) == 0);
    assert(result.source_points == clean.source_points);
    for (int k = 0; k < 16; ++k) {
      assert(fabs(result.pose[k] - clean.pose[k]) < 1e-4);
    }
    assert(lidarloc_align(core, bad, 3, guess, &result) != 0);

    double bad_pose[16];
    memcpy(bad_pose, guess, sizeof bad_pose);
    bad_pose[3] = NAN;
    assert(lidarloc_align(core, scan, n, bad_pose, &result) != 0);
    assert(lidarloc_set_initial_pose(core, bad_pose, 0.0) != 0);
    assert(lidarloc_localize(core, scan, n, 0.0, NULL, &update) != 0);  /* still no pose */
    assert(lidarloc_set_initial_pose(core, guess, 0.0) == 0);
    assert(lidarloc_localize(core, scan, n, 0.1, bad_pose, &update) != 0);
    assert(lidarloc_localize(core, bad_scan, n + 3, 0.1, guess, &update) == 0);
    assert(update.accepted);
    lidarloc_destroy(core);
  }
  free(bad_map);
  free(bad_scan);
}

int main(void)
{
  const size_t n = room(NULL);
  float * map = malloc(3 * n * sizeof(float));
  room(map);

  /* The sensor at (1.0, -0.5), turned 0.1 rad: the scan is the map in its
   * frame. */
  double truth[16];
  pose(1.0, -0.5, 0.1, truth);
  float * scan = malloc(3 * n * sizeof(float));
  for (size_t i = 0; i < n; ++i) {
    const double dx = map[3 * i] - truth[3], dy = map[3 * i + 1] - truth[7];
    scan[3 * i] = (float)(truth[0] * dx + truth[4] * dy);
    scan[3 * i + 1] = (float)(truth[1] * dx + truth[5] * dy);
    scan[3 * i + 2] = map[3 * i + 2];
  }
  double guess[16];
  pose(0.6, -0.2, 0.05, guess);
  /* GICP finds the pose exactly. NDT's 1 m cells average this room's regular
   * 0.2 m samples, and it stops a few centimetres off. */
  check("GICP_OMP", map, scan, n, truth, guess, 0.02, 0.005);
  check("NDT_OMP", map, scan, n, truth, guess, 0.1, 0.02);
  check_non_finite("NDT", map, scan, n, guess);
  check_non_finite("GICP_OMP", map, scan, n, guess);
  check_non_finite("NDT_OMP", map, scan, n, guess);
  check_tracking(map, n, 0, 0);
  check_tracking(map, n, 1, 0);
  check_tracking(map, n, 0, 2);
  check_tracking(map, n, 0, 1);
  check_reacquisition(map, n);
  check_agreement_release(map, n, 0, 0, 0);
  check_agreement_release(map, n, 3, 0, 0);
  check_agreement_release(map, n, 3, 1, 0);
  check_agreement_release(map, n, 3, 0, 1);
  check_agreement_release(map, n, 3, 1, 1);
  check_agreement_release(map, n, 0, 1, 1);
  check_global(map, n);
  check_remapping();
  check_bare_ground();

  lidarloc_config config = lidarloc_default_config();
  char error[256];
  lidarloc_result result;
  /* The map-distance prefilter keeps this scan of the map whole: every point lies on
   * the map at a guess 0.4 m off. */
  config.map_distance_filter_m = 1.0;
  config.ndt_num_threads = 2;
  lidarloc_core * filtering = lidarloc_create(&config, error, sizeof error);
  assert(filtering);
  assert(lidarloc_set_map(filtering, map, n) == 0);
  assert(lidarloc_align(filtering, scan, n, guess, &result) == 0);
  printf(
    "filtered: applied %d, kept %zu of %zu\n", result.map_distance_filter_applied,
    result.map_distance_filter_kept_points, result.source_points);
  assert(result.map_distance_filter_applied == 1);
  assert(result.map_distance_filter_kept_points == result.source_points);
  lidarloc_destroy(filtering);
  config = lidarloc_default_config();

  /* No map, no alignment. */
  lidarloc_core * empty = lidarloc_create(&config, error, sizeof error);
  assert(empty);
  assert(lidarloc_align(empty, scan, n, guess, &result) != 0);
  double information[4];
  assert(lidarloc_last_horizontal_constraint(empty, information) != 0);
  lidarloc_destroy(empty);

  /* An unknown method is refused with a reason. */
  config.registration_method = "NOT_A_METHOD";
  assert(lidarloc_create(&config, error, sizeof error) == NULL);
  printf("refused: %s\n", error);

  free(scan);
  free(map);
  return 0;
}
