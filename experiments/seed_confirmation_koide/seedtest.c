/* seedtest MAP.bin SCANS.bin GT.bin TRIALS.txt OUT.csv MODE CONFIRM_MIN CONFIRM_ACCEPTS SEEDED_UPDATE
 * One process, many seed trials through lidarloc_localize (the node's per-scan flow, no ROS).
 * TRIALS.txt lines: name start_index dx dy dyaw_deg n_scans  (offset applied to the ground truth at
 * start_index in the map frame, yaw turned about the sensor position).
 * MODE 0: each scan seeded by the tracked pose moved by the ground-truth motion (an exact odometry);
 * MODE 1: no caller seed (the core's own prediction).
 * Built with -DOLD_API against an install without the seed confirmation fields (upstream baseline).
 * Per trial: accepted scans, index of the first accepted scan after the seed, error (m) at the first
 * accept, error at the end, whether the last scan was accepted, the last status. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lidar_localization/core_c_api.h"

static void mul(const double a[16], const double b[16], double out[16])
{
  double r[16];
  for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) {
      double s = 0.0;
      for (int k = 0; k < 4; ++k) s += a[4 * i + k] * b[4 * k + j];
      r[4 * i + j] = s;
    }
  memcpy(out, r, sizeof(r));
}
static void inv(const double a[16], double out[16])
{
  double r[16] = {0};
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r[4 * i + j] = a[4 * j + i];
  for (int i = 0; i < 3; ++i) r[4 * i + 3] = -(r[4 * i + 0] * a[3] + r[4 * i + 1] * a[7] + r[4 * i + 2] * a[11]);
  r[15] = 1.0;
  memcpy(out, r, sizeof(r));
}
static void * read_file(const char * path, size_t * size)
{
  FILE * f = fopen(path, "rb");
  if (!f) {perror(path); exit(1);}
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
  void * data = malloc((size_t)n);
  if (fread(data, 1, (size_t)n, f) != (size_t)n) {fprintf(stderr, "short read %s\n", path); exit(1);}
  fclose(f); *size = (size_t)n; return data;
}
static double err(const double a[16], const double b[16])
{
  return sqrt(pow(a[3] - b[3], 2) + pow(a[7] - b[7], 2) + pow(a[11] - b[11], 2));
}
static double yaw_err_deg(const double a[16], const double b[16])
{
  double d = atan2(a[4], a[0]) - atan2(b[4], b[0]);
  while (d > M_PI) d -= 2 * M_PI;
  while (d < -M_PI) d += 2 * M_PI;
  return fabs(d) * 180.0 / M_PI;
}

int main(int argc, char ** argv)
{
  if (argc < 10) {fprintf(stderr, "usage: see header\n"); return 2;}
  size_t map_size, scans_size, gt_size;
  unsigned char * map = read_file(argv[1], &map_size);
  unsigned char * scans = read_file(argv[2], &scans_size);
  double * gt = read_file(argv[3], &gt_size);
  FILE * trials = fopen(argv[4], "r");
  FILE * out = fopen(argv[5], "w");
  const int mode = atoi(argv[6]);
  const size_t gt_count = gt_size / (17 * sizeof(double));
  /* Index the scans. */
  size_t * offs = malloc(gt_count * sizeof(size_t));
  size_t offset = 0, count = 0;
  while (offset + 12 <= scans_size && count < gt_count) {
    uint32_t n; memcpy(&n, scans + offset + 8, 4);
    offs[count++] = offset; offset += 12 + (size_t)n * 12;
  }
  lidarloc_config config = lidarloc_default_config();
  config.ndt_resolution = 1.0;
  config.voxel_leaf_size = 0.1;
  config.filter_scan = 1;
  config.enable_local_map_crop = 1;
  config.local_map_radius = 50.0;
  config.local_map_update_distance = 10.0;
  config.ndt_num_threads = 1;
  config.scan_max_range = 40.0;
  char error[256] = {0};
  lidarloc_core * core = lidarloc_create(&config, error, sizeof(error));
  if (!core) {fprintf(stderr, "create: %s\n", error); return 1;}
  uint64_t map_points; memcpy(&map_points, map, 8);
  if (lidarloc_set_map(core, (const float *)(map + 8), (size_t)map_points) != 0) {fprintf(stderr, "map\n"); return 1;}
  lidarloc_tracking tracking = lidarloc_default_tracking();
  /* As quickstart with an odometry seed. */
  tracking.enable_seed_correction_guard = 1;
  tracking.seed_correction_guard_translation_m = 0.5;
  tracking.enable_seed_correction_window_guard = 1;
  tracking.seed_correction_window_guard_sec = 2.0;
  tracking.seed_correction_window_guard_translation_m = 0.3;
  tracking.scan_period_sec = 0.1;
#ifndef OLD_API
  tracking.seed_confirmation_min_inlier_ratio = atof(argv[7]);
  tracking.seed_confirmation_accepts = atoi(argv[8]);
  tracking.enable_rejected_seed_update = atoi(argv[9]);
#endif
  lidarloc_set_tracking(core, &tracking);
  fprintf(out, "name,start,dx,dy,dyaw,scans,accepted,first_accept_idx,first_accept_err,end_err,end_yaw_err,end_accepted,accepted_last20,max_inlier,status,accepted_over_1m,max_err_accepted,first_ok_idx\n");
  char name[64]; long start; double dx, dy, dyaw; long nscan;
  while (fscanf(trials, "%63s %ld %lf %lf %lf %ld", name, &start, &dx, &dy, &dyaw, &nscan) == 6) {
    if (start < 1 || (size_t)(start + nscan) >= count) {fprintf(stderr, "skip %s\n", name); continue;}
    const double * t0 = gt + 17 * start + 1;
    double rot[16] = {0}, shifted[16], tracked[16];
    const double a = dyaw * M_PI / 180.0;
    rot[0] = cos(a); rot[1] = -sin(a); rot[4] = sin(a); rot[5] = cos(a); rot[10] = 1; rot[15] = 1;
    mul(rot, t0, shifted);  /* turn about the map origin, then put the position back */
    shifted[3] = t0[3] + dx; shifted[7] = t0[7] + dy; shifted[11] = t0[11];
    double stamp0; memcpy(&stamp0, scans + offs[start], 8);
    lidarloc_set_initial_pose(core, shifted, stamp0);
    memcpy(tracked, shifted, sizeof(tracked));
    long accepted = 0, first = -1, last20 = 0, bad = 0, ok_after = -1; double bad_max = 0.0; double first_err = NAN, max_inl = 0.0; int last_acc = 0;
    char status[64] = "";
    for (long k = start + 1; k <= start + nscan; ++k) {
      const double * truth = gt + 17 * k + 1;
      double stamp; uint32_t n;
      memcpy(&stamp, scans + offs[k], 8); memcpy(&n, scans + offs[k] + 8, 4);
      const float * xyz = (const float *)(scans + offs[k] + 12);
      double pinv[16], motion[16], seed[16];
      inv(gt + 17 * (k - 1) + 1, pinv); mul(pinv, truth, motion); mul(tracked, motion, seed);
      lidarloc_update u;
      if (lidarloc_localize(core, xyz, n, stamp, mode == 0 ? seed : NULL, &u) != 0) {
        memcpy(tracked, seed, sizeof(tracked)); last_acc = 0; continue;
      }
      memcpy(tracked, u.accepted ? u.pose : (mode == 0 ? seed : u.pose), sizeof(tracked));
      last_acc = u.accepted;
      if (u.accepted) {
        ++accepted;
        if (first < 0) {first = k - start; first_err = err(u.pose, truth);}
        if (k > start + nscan - 20) ++last20;
        const double e = err(u.pose, truth);
        if (e > 1.0) {++bad; if (e > bad_max) bad_max = e;}
        else if (ok_after < 0) ok_after = k - start;
      }
      if (u.alignment.inlier_ratio > max_inl) max_inl = u.alignment.inlier_ratio;
      strncpy(status, u.status, sizeof(status) - 1);
    }
    const double * tend = gt + 17 * (start + nscan) + 1;
    fprintf(out, "%s,%ld,%.2f,%.2f,%.1f,%ld,%ld,%ld,%.3f,%.3f,%.1f,%d,%ld,%.3f,%s,%ld,%.2f,%ld\n", name, start, dx, dy, dyaw, nscan,
      accepted, first, first_err, err(tracked, tend), yaw_err_deg(tracked, tend), last_acc, last20, max_inl, status, bad, bad_max, ok_after);
    fflush(out);
  }
  fclose(out);
  lidarloc_destroy(core);
  return 0;
}
