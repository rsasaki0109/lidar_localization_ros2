/* Per scan: does the scan constrain the direction remapping would drop?
 *
 *   probe MAP.bin SCANS.bin GT.bin OUT.csv
 *
 * Files as for replay.c. Every STRIDE-th scan (5 by default) on its own, with
 * lidarloc_align (stateless, remapping off):
 *   A: from the ground truth: weak_ratio and the weakest eigenvector there;
 *      the scan "fires" with remapping's defaults (weak_ratio < 0.05 and a
 *      horizontal share of 0.7 or more);
 *   B: from the truth moved OFFSET_M (0.3 by default) along the horizontal
 *      part of the weakest eigenvector;
 *   C: the same across it (a control);
 *   D: the same along the weak axis of the score Hessian's xy block.
 *
 * Writes per scan: stamp, weak_ratio, horizontal share, fires, residual along
 * (B), residual across (C), xy-block eigenvalue ratio, residual along its weak
 * axis (D), the scan's RMS range (m), then the 36 score Hessian values. A
 * residual is the signed distance left along the offset: 0 when NDT pulled the
 * seed back to the truth, OFFSET_M when it did not move it. NDT_RES sets the
 * NDT resolution (0.5 by default). probe_an.py reads the CSV. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lidar_localization/core_c_api.h"

static void * read_file(const char * path, size_t * size)
{
  FILE * f = fopen(path, "rb");
  if (!f) {
    perror(path);
    exit(1);
  }
  fseek(f, 0, SEEK_END);
  long n = ftell(f);
  fseek(f, 0, SEEK_SET);
  void * data = malloc((size_t)n);
  if (fread(data, 1, (size_t)n, f) != (size_t)n) {
    fprintf(stderr, "short read: %s\n", path);
    exit(1);
  }
  fclose(f);
  *size = (size_t)n;
  return data;
}

/* lidarloc_align from the truth moved `offset` along (dx, dy); returns the
 * signed residual along that direction, NAN if the alignment failed. */
static double residual_along(
  lidarloc_core * core, const float * xyz, uint32_t n, const double truth[16], double offset,
  double dx, double dy)
{
  double seed[16];
  memcpy(seed, truth, sizeof(seed));
  seed[3] += offset * dx;
  seed[7] += offset * dy;
  lidarloc_result result;
  if (lidarloc_align(core, xyz, n, seed, &result) != 0) {
    return NAN;
  }
  return (result.pose[3] - truth[3]) * dx + (result.pose[7] - truth[7]) * dy;
}

int main(int argc, char ** argv)
{
  if (argc < 5) {
    fprintf(stderr, "usage: probe MAP.bin SCANS.bin GT.bin OUT.csv\n");
    return 2;
  }
  size_t map_size, scans_size, gt_size;
  unsigned char * map = read_file(argv[1], &map_size);
  unsigned char * scans = read_file(argv[2], &scans_size);
  double * gt = read_file(argv[3], &gt_size);
  FILE * out = fopen(argv[4], "w");
  if (!out) {
    perror(argv[4]);
    return 1;
  }
  const size_t gt_count = gt_size / (17 * sizeof(double));
  const double offset_m = getenv("OFFSET_M") ? atof(getenv("OFFSET_M")) : 0.3;
  const int stride = getenv("STRIDE") ? atoi(getenv("STRIDE")) : 5;

  lidarloc_config config = lidarloc_default_config();
  config.ndt_resolution = getenv("NDT_RES") ? atof(getenv("NDT_RES")) : 0.5;
  config.voxel_leaf_size = 0.1;
  config.filter_scan = 1;
  config.enable_local_map_crop = 0;
  config.ndt_num_threads = 1;
  char error[256] = {0};
  lidarloc_core * core = lidarloc_create(&config, error, sizeof(error));
  if (!core) {
    fprintf(stderr, "create: %s\n", error);
    return 1;
  }
  uint64_t map_points;
  memcpy(&map_points, map, sizeof(map_points));
  if (lidarloc_set_map(core, (const float *)(map + 8), (size_t)map_points) != 0) {
    fprintf(stderr, "set_map failed\n");
    return 1;
  }

  size_t offset = 0;
  for (size_t k = 0; offset + 12 <= scans_size && k < gt_count; ++k) {
    double stamp;
    uint32_t n;
    memcpy(&stamp, scans + offset, 8);
    memcpy(&n, scans + offset + 8, 4);
    const float * xyz = (const float *)(scans + offset + 12);
    offset += 12 + (size_t)n * 12;
    const double * truth = gt + 17 * k + 1;
    if (k % (size_t)stride != 0) {
      continue;
    }
    lidarloc_result a;
    if (lidarloc_align(core, xyz, n, truth, &a) != 0 || !a.localizability_valid) {
      continue;
    }
    const double * v = a.weakest_eigenvector;
    double norm = 0.0;
    for (int i = 0; i < 6; ++i) {
      norm += v[i] * v[i];
    }
    norm = sqrt(norm);
    const double h = hypot(v[0], v[1]);
    if (h < 1e-9) {
      continue;
    }
    const double share = h / norm;
    const int fires = a.weak_ratio < 0.05 && share >= 0.7;
    const double ux = v[0] / h, uy = v[1] / h;
    const double along = residual_along(core, xyz, n, truth, offset_m, ux, uy);
    const double across = residual_along(core, xyz, n, truth, offset_m, -uy, ux);

    /* The xy block of the score Hessian, sign-flipped to its positive form:
     * its eigenvalue ratio and the eigenvector of the smaller eigenvalue. */
    double xy_ratio = NAN, xy_along = NAN;
    if (a.score_hessian_valid) {
      const double sg = a.score_hessian[0] < 0 ? -1.0 : 1.0;
      const double hxx = sg * a.score_hessian[0], hxy = sg * a.score_hessian[1];
      const double hyy = sg * a.score_hessian[7];
      const double tr = hxx + hyy, det = hxx * hyy - hxy * hxy;
      const double disc = sqrt(fmax(0.0, tr * tr / 4 - det));
      const double l1 = tr / 2 - disc, l2 = tr / 2 + disc;
      xy_ratio = l2 > 0 ? l1 / l2 : NAN;
      double wx = hxy, wy = l1 - hxx;
      if (fabs(wx) + fabs(wy) < 1e-12) {
        wx = hxx <= hyy ? 1.0 : 0.0;
        wy = hxx <= hyy ? 0.0 : 1.0;
      }
      const double wn = hypot(wx, wy);
      xy_along = residual_along(core, xyz, n, truth, offset_m, wx / wn, wy / wn);
    }

    double sum_sq = 0.0;
    for (uint32_t i = 0; i < n; ++i) {
      sum_sq += xyz[3 * i] * xyz[3 * i] + xyz[3 * i + 1] * xyz[3 * i + 1] +
        xyz[3 * i + 2] * xyz[3 * i + 2];
    }
    const double rms_range = n ? sqrt(sum_sq / n) : NAN;

    fprintf(
      out, "%.6f,%.6g,%.3f,%d,%.4f,%.4f,%.6g,%.4f,%.3f", stamp, a.weak_ratio, share, fires,
      along, across, xy_ratio, xy_along, rms_range);
    for (int i = 0; i < 36; ++i) {
      fprintf(out, ",%.6g", a.score_hessian[i]);
    }
    fprintf(out, "\n");
  }
  fclose(out);
  lidarloc_destroy(core);
  return 0;
}
