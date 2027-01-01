#ifndef BBS_BRANCH_AND_BOUND_HPP_
#define BBS_BRANCH_AND_BOUND_HPP_

// Pure C++ branch-and-bound (BBS_2D) global-localization search, a bit-exact
// port of branch_and_bound_candidates in scripts/make_bbs_relocalization_attempts.py.
//
// Why a port (docs/dev/g2_bbs_speedup.md): profiling the Python search on the real
// Koide map showed ~61% of the time is the cold-path per-node gather -- 250k
// numpy calls each paying interpreter/per-call overhead on a tiny offset array --
// not arithmetic. The Python code works around that with an adaptive FFT hit map;
// in C++ the direct gather is a tight integer loop with no per-call overhead, so
// the FFT machinery is unnecessary and is dropped. The result is identical
// candidates (the FFT path was proven bit-exact to the direct gather) at a
// fraction of the time.
//
// On a city-sized grid (Istanbul, 5750 x 9750 cells at 0.2 m) a query visits about
// 16 million nodes. Two changes keep the pop order, and so the candidates, exactly:
// a FIFO queue per hit count replaces the binary heap (14 million entries), and
// with num_threads > 1 the hits of the top-level blocks and of each batch of
// popped nodes are gathered in parallel and applied in pop order.
// Most of the time is the gathering: the four children of a node are counted in one
// pass over the scan (SearchPyramid), and a level-0 node, queued by its exact hits,
// is not counted again.
//
// This header is pure C++/STL (no ROS, no PCL, no FFT), so it compiles and is
// bit-exactly verifiable against the Python fixtures standalone:
//
//   g++ -std=c++17 -I include test/test_bbs_branch_and_bound.cpp -o /tmp/t && /tmp/t

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lidar_localization {
namespace bbs {

// Row-major boolean grid (height rows, width columns). cell(y, x) is occupied.
struct Grid
{
  int height = 0;
  int width = 0;
  std::vector<uint8_t> data;  // height*width, 0/1

  Grid() = default;
  Grid(int h, int w) : height(h), width(w), data(static_cast<size_t>(h) * w, 0) {}

  inline uint8_t at(int y, int x) const { return data[static_cast<size_t>(y) * width + x]; }
  inline void set(int y, int x, uint8_t v) { data[static_cast<size_t>(y) * width + x] = v; }
};

struct BbsGridCandidate
{
  int tx_cell = 0;
  int ty_cell = 0;
  int yaw_index = 0;
  double yaw_rad = 0.0;
  double score = 0.0;
  int hit_count = 0;
  int point_count = 0;
};

// --- helpers, each mirroring the Python implementation exactly -----------------

// Python uses ((angle + pi) % (2*pi)) - pi with Python's floored modulo, which is
// always non-negative. std::fmod can return a negative remainder, so fix it up.
inline double py_normalize_angle_rad(double angle)
{
  const double two_pi = 2.0 * M_PI;
  double m = std::fmod(angle + M_PI, two_pi);
  if (m < 0.0) m += two_pi;
  return m - M_PI;
}

// _max_pool_2x2: pad to even dims with false, then max over 2x2 blocks.
inline Grid max_pool_2x2(const Grid & grid)
{
  const int ph = (grid.height + 1) / 2;
  const int pw = (grid.width + 1) / 2;
  Grid out(ph, pw);
  for (int by = 0; by < ph; ++by) {
    for (int bx = 0; bx < pw; ++bx) {
      uint8_t v = 0;
      for (int dy = 0; dy < 2; ++dy) {
        const int y = by * 2 + dy;
        if (y >= grid.height) continue;
        for (int dx = 0; dx < 2; ++dx) {
          const int x = bx * 2 + dx;
          if (x >= grid.width) continue;
          v |= grid.at(y, x);
        }
      }
      out.set(by, bx, v);
    }
  }
  return out;
}

// _dilate_one_cell: 3x3 dilation (OR of all 9 shifts, zero-padded border).
inline Grid dilate_one_cell(const Grid & grid)
{
  Grid out(grid.height, grid.width);
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      uint8_t v = 0;
      for (int dy = -1; dy <= 1 && !v; ++dy) {
        const int ny = y + dy;
        if (ny < 0 || ny >= grid.height) continue;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          if (nx < 0 || nx >= grid.width) continue;
          if (grid.at(ny, nx)) { v = 1; break; }
        }
      }
      out.set(y, x, v);
    }
  }
  return out;
}

inline std::vector<Grid> build_occupancy_pyramid(const Grid & occupancy, int depth)
{
  std::vector<Grid> levels;
  levels.push_back(occupancy);
  for (int i = 0; i < depth; ++i) {
    const Grid & prev = levels.back();
    if (prev.height == 1 && prev.width == 1) break;
    levels.push_back(max_pool_2x2(prev));
  }
  return levels;
}

// Cell (y, x) of a level above 0 is at (y + 1, x + 1): a point whose coarse cell is
// computed as -1 may fall into cell 0, so the bound needs that row and column. Without
// them it is too low at the low edges of the map.
inline std::vector<Grid> build_upper_bound_pyramid(const std::vector<Grid> & pyramid)
{
  std::vector<Grid> levels;
  levels.push_back(pyramid[0]);  // level 0 is the exact occupancy (no dilation)
  for (size_t i = 1; i < pyramid.size(); ++i) {
    Grid padded(pyramid[i].height + 1, pyramid[i].width + 1);
    for (int y = 0; y < pyramid[i].height; ++y) {
      for (int x = 0; x < pyramid[i].width; ++x) {
        padded.set(y + 1, x + 1, pyramid[i].at(y, x));
      }
    }
    levels.push_back(dilate_one_cell(padded));
  }
  return levels;
}

// The part of a search that depends only on the map; a caller that searches one map
// repeatedly keeps it. blocks[level] holds the upper-bound level in 2x2 blocks:
// at(y + 1, x + 1) has a bit for each occupied cell of (y, x), (y, x + 1),
// (y + 1, x), (y + 1, x + 1), lowest bit first, for y and x from -1. The four
// children of a node are such a block, so one pass over the scan counts all four.
struct SearchPyramid
{
  int height = 0;
  int width = 0;
  std::vector<Grid> blocks;
};

inline Grid pack_blocks_2x2(const Grid & grid)
{
  Grid out(grid.height + 1, grid.width + 1);
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      if (!grid.at(y, x)) continue;
      const size_t below = static_cast<size_t>(y + 1) * out.width + x + 1;
      const size_t above = below - out.width;
      out.data[below] |= 1;
      out.data[below - 1] |= 2;
      out.data[above] |= 4;
      out.data[above - 1] |= 8;
    }
  }
  return out;
}

inline SearchPyramid build_search_pyramid(const Grid & occupancy, int pyramid_depth)
{
  SearchPyramid out;
  out.height = occupancy.height;
  out.width = occupancy.width;
  for (const Grid & level :
    build_upper_bound_pyramid(build_occupancy_pyramid(occupancy, pyramid_depth)))
  {
    out.blocks.push_back(pack_blocks_2x2(level));
  }
  return out;
}

// _yaw_samples: count = max(1, ceil(2pi/ares)); step = 2pi/count; normalized.
inline std::vector<double> yaw_samples(double angular_resolution_rad)
{
  const double two_pi = 2.0 * M_PI;
  int count = static_cast<int>(std::ceil(two_pi / angular_resolution_rad));
  if (count < 1) count = 1;
  const double step = two_pi / static_cast<double>(count);
  std::vector<double> yaws;
  yaws.reserve(count);
  for (int i = 0; i < count; ++i) {
    yaws.push_back(py_normalize_angle_rad(i * step));
  }
  return yaws;
}

// Deduplicated rotated-scan cell offsets for one (yaw, level): qy/qx are the
// floored cell offsets, count is how many scan points landed in that cell.
struct OffsetCell
{
  int qy;
  int qx;
  int count;
};

// --- the search ----------------------------------------------------------------

namespace detail {

struct HeapNode
{
  int level;
  int tx_cell;
  int ty_cell;
  int yaw_index;
};

// Python pops heapq entries (-bound, seq) smallest first: the highest bound, and
// among equal bounds the one pushed first. A bound is hit / n_points with an
// integer hit in [0, n_points], so a queue per hit count, each first in first
// out, pops in exactly that order: push and pop cost O(1) instead of O(log n) on
// a heap that holds every top-level block of every yaw (millions on a city map).
class HitBucketQueue
{
public:
  explicit HitBucketQueue(int max_hit)
  : buckets_(static_cast<size_t>(max_hit) + 1), heads_(buckets_.size(), 0) {}

  void push(int hit, const HeapNode & node)
  {
    buckets_[hit].push_back(node);
    top_ = std::max(top_, hit);
    ++size_;
  }

  bool empty() const {return size_ == 0;}

  // The hit count of the next node; the queue must not be empty.
  int top_hit()
  {
    while (heads_[top_] == buckets_[top_].size()) {
      buckets_[top_].clear();
      buckets_[top_].shrink_to_fit();
      heads_[top_] = 0;
      --top_;
    }
    return top_;
  }

  HeapNode pop()
  {
    const int hit = top_hit();
    --size_;
    return buckets_[hit][heads_[hit]++];
  }

  // Pops up to max_count nodes of the top hit count (the next nodes in pop
  // order while nothing is pushed above them); returns that hit count.
  int pop_batch(size_t max_count, std::vector<HeapNode> & batch)
  {
    const int hit = top_hit();
    auto & bucket = buckets_[hit];
    const size_t count = std::min(max_count, bucket.size() - heads_[hit]);
    batch.assign(
      bucket.begin() + static_cast<std::ptrdiff_t>(heads_[hit]),
      bucket.begin() + static_cast<std::ptrdiff_t>(heads_[hit] + count));
    heads_[hit] += count;
    size_ -= count;
    return hit;
  }

  // Puts the last count nodes of a pop_batch of this hit count back in front.
  void unpop(int hit, size_t count)
  {
    heads_[hit] -= count;
    size_ += count;
    top_ = std::max(top_, hit);
  }

private:
  std::vector<std::vector<HeapNode>> buckets_;
  std::vector<size_t> heads_;
  int top_ = 0;
  size_t size_ = 0;
};

inline bool candidate_less(const BbsGridCandidate & a, const BbsGridCandidate & b)
{
  // _candidate_sort_key = (-score, yaw_index, ty_cell, tx_cell), ascending.
  if (a.score != b.score) return a.score > b.score;
  if (a.yaw_index != b.yaw_index) return a.yaw_index < b.yaw_index;
  if (a.ty_cell != b.ty_cell) return a.ty_cell < b.ty_cell;
  return a.tx_cell < b.tx_cell;
}

// Direct integer gather: for the four cells (tx, ty) + {0, 1} of a level, the sum of
// counts over the offset cells that are in bounds and occupied there. blocks is the
// level's pack_blocks_2x2; the order is (0, 0), (0, 1), (1, 0), (1, 1) in (y, x).
// Each sum is identical to the Python gather of that cell.
inline std::array<int, 4> gather_block_hits(
  const Grid & blocks, const std::vector<OffsetCell> & offsets, int base_y, int base_x,
  int n_points)
{
  const unsigned height = static_cast<unsigned>(blocks.height);
  const unsigned width = static_cast<unsigned>(blocks.width);
  const uint8_t * data = blocks.data.data();
  if (n_points > 0xffff) {
    std::array<int, 4> hits{0, 0, 0, 0};
    for (const auto & o : offsets) {
      const unsigned iy = static_cast<unsigned>(o.qy + base_y + 1);
      const unsigned ix = static_cast<unsigned>(o.qx + base_x + 1);
      if (iy >= height || ix >= width) continue;
      const int bits = data[static_cast<size_t>(iy) * width + ix];
      for (int k = 0; k < 4; ++k) hits[k] += ((bits >> k) & 1) * o.count;
    }
    return hits;
  }
  // The four sums side by side in 16 bits each: none exceeds n_points.
  static constexpr uint64_t kSpread[16] = {
    0x0000000000000000ULL, 0x0000000000000001ULL, 0x0000000000010000ULL, 0x0000000000010001ULL,
    0x0000000100000000ULL, 0x0000000100000001ULL, 0x0000000100010000ULL, 0x0000000100010001ULL,
    0x0001000000000000ULL, 0x0001000000000001ULL, 0x0001000000010000ULL, 0x0001000000010001ULL,
    0x0001000100000000ULL, 0x0001000100000001ULL, 0x0001000100010000ULL, 0x0001000100010001ULL};
  uint64_t sums = 0;
  for (const auto & o : offsets) {
    const unsigned iy = static_cast<unsigned>(o.qy + base_y + 1);
    const unsigned ix = static_cast<unsigned>(o.qx + base_x + 1);
    if (iy >= height || ix >= width) continue;
    sums += kSpread[data[static_cast<size_t>(iy) * width + ix]] * static_cast<uint64_t>(o.count);
  }
  return {
    static_cast<int>(sums & 0xffff), static_cast<int>((sums >> 16) & 0xffff),
    static_cast<int>((sums >> 32) & 0xffff), static_cast<int>(sums >> 48)};
}

}  // namespace detail

// Bit-exact port of branch_and_bound_candidates (the FFT path omitted, see file
// header). occupancy is the boolean map; scan_xy_m is the sensor-frame scan in
// metres; resolution_m maps metres to cells; the rest mirror the Python args.
// yaw_center_rad / yaw_half_window_rad (C++ only) restrict the search to yaw
// samples within the window; the default searches every yaw, as in Python.
// Yaw indices keep their full-circle numbering.
// This overload takes the map as build_search_pyramid's result; it only reads it.
inline std::vector<BbsGridCandidate> branch_and_bound_candidates(
  const SearchPyramid & map,
  const std::vector<std::array<double, 2>> & scan_xy_m,
  double resolution_m,
  double angular_resolution_rad,
  int max_candidates,
  int nms_radius_cells = 0,
  double yaw_center_rad = 0.0,
  double yaw_half_window_rad = M_PI,
  int num_threads = 1)
{
  const int threads = std::max(1, num_threads);
  if (max_candidates <= 0) return {};
  if (resolution_m <= 0.0) throw std::invalid_argument("resolution_m must be positive");
  if (angular_resolution_rad <= 0.0)
    throw std::invalid_argument("angular_resolution_rad must be positive");
  if (map.blocks.empty()) throw std::invalid_argument("the search pyramid must have a level");
  if (scan_xy_m.empty()) return {};

  const int height = map.height;
  const int width = map.width;
  const int n_points = static_cast<int>(scan_xy_m.size());

  // scan in grid units.
  std::vector<std::array<double, 2>> scan_grid(scan_xy_m.size());
  for (size_t i = 0; i < scan_xy_m.size(); ++i) {
    scan_grid[i] = {scan_xy_m[i][0] / resolution_m, scan_xy_m[i][1] / resolution_m};
  }

  const int start_level = static_cast<int>(map.blocks.size()) - 1;
  const std::vector<double> yaws = yaw_samples(angular_resolution_rad);
  const int n_yaws = static_cast<int>(yaws.size());
  const int n_levels = static_cast<int>(map.blocks.size());
  std::vector<bool> searched(n_yaws, true);
  if (yaw_half_window_rad < M_PI) {
    for (int yi = 0; yi < n_yaws; ++yi) {
      searched[yi] =
        std::abs(py_normalize_angle_rad(yaws[yi] - yaw_center_rad)) <= yaw_half_window_rad;
    }
  }

  // offset_cache[yaw][level] -> deduplicated (qy, qx, count). Dedup order does
  // not affect the gathered sum, so any stable container is fine.
  std::vector<std::vector<std::vector<OffsetCell>>> offset_cache(n_yaws);
  for (int yi = 0; yi < n_yaws; ++yi) {
    if (!searched[yi]) continue;
    const double c = std::cos(yaws[yi]);
    const double s = std::sin(yaws[yi]);
    offset_cache[yi].resize(n_levels);
    std::vector<double> rx(n_points), ry(n_points);
    for (int p = 0; p < n_points; ++p) {
      rx[p] = c * scan_grid[p][0] - s * scan_grid[p][1];
      ry[p] = s * scan_grid[p][0] + c * scan_grid[p][1];
    }
    for (int level = 0; level < n_levels; ++level) {
      const double factor = static_cast<double>(1 << level);
      const int first = level > 0 ? 1 : 0;  // build_upper_bound_pyramid
      std::map<std::pair<int, int>, int> dedup;  // (qy, qx) -> count
      for (int p = 0; p < n_points; ++p) {
        const int qx = static_cast<int>(std::floor((0.5 + rx[p]) / factor)) + first;
        const int qy = static_cast<int>(std::floor((0.5 + ry[p]) / factor)) + first;
        ++dedup[{qy, qx}];
      }
      auto & cells = offset_cache[yi][level];
      cells.reserve(dedup.size());
      for (const auto & kv : dedup) {
        cells.push_back({kv.first.first, kv.first.second, kv.second});
      }
    }
  }

  const int initial_step = 1 << start_level;

  // Seed the queue: every top-level block of every yaw, pushed in yaw-major,
  // then ty, then tx order (the Python sequence order). The bounds are
  // independent of each other, so they are gathered in parallel first.
  const int seed_rows = (height + initial_step - 1) / initial_step;
  const int seed_cols = (width + initial_step - 1) / initial_step;
  const size_t seeds_per_yaw = static_cast<size_t>(seed_rows) * static_cast<size_t>(seed_cols);
  std::vector<int> searched_yaws;
  for (int yi = 0; yi < n_yaws; ++yi) {
    if (searched[yi]) searched_yaws.push_back(yi);
  }
  std::vector<int> seed_hits(searched_yaws.size() * seeds_per_yaw);
  const long seed_count = static_cast<long>(seed_hits.size());
#ifdef _OPENMP
#pragma omp parallel for num_threads(threads) schedule(static) if (threads > 1)
#endif
  for (long i = 0; i < seed_count; ++i) {
    const size_t index = static_cast<size_t>(i);
    const int yi = searched_yaws[index / seeds_per_yaw];
    const size_t cell = index % seeds_per_yaw;
    const int ty = static_cast<int>(cell / static_cast<size_t>(seed_cols)) * initial_step;
    const int tx = static_cast<int>(cell % static_cast<size_t>(seed_cols)) * initial_step;
    seed_hits[index] = detail::gather_block_hits(
      map.blocks[start_level], offset_cache[yi][start_level], ty >> start_level,
      tx >> start_level, n_points)[0];
  }
  detail::HitBucketQueue queue(n_points);
  for (size_t index = 0; index < seed_hits.size(); ++index) {
    const int yi = searched_yaws[index / seeds_per_yaw];
    const size_t cell = index % seeds_per_yaw;
    const int ty = static_cast<int>(cell / static_cast<size_t>(seed_cols)) * initial_step;
    const int tx = static_cast<int>(cell % static_cast<size_t>(seed_cols)) * initial_step;
    queue.push(seed_hits[index], {start_level, tx, ty, yi});
  }
  seed_hits.clear();
  seed_hits.shrink_to_fit();

  std::vector<BbsGridCandidate> best;
  double kth_score = -std::numeric_limits<double>::infinity();
  const double eps = 1.0e-12;

  // The search pops nodes in batches of one hit count and gathers the hits of
  // the children in parallel (a level-0 node was queued by its own exact hits),
  // then applies them one node at a time in pop order, exactly as a node-by-node
  // search would: a batch ends early, its rest put back, where a child is
  // pushed above the batch's hit count and so would be popped next.
  const size_t max_batch = threads > 1 ? 1024 : 1;
  std::vector<detail::HeapNode> batch;
  std::vector<std::array<int, 4>> batch_hits;
  bool done = false;
  while (!done && !queue.empty()) {
    const int batch_hit = queue.pop_batch(max_batch, batch);
    const long batch_size = static_cast<long>(batch.size());
    batch_hits.resize(batch.size());
#ifdef _OPENMP
#pragma omp parallel for num_threads(threads) schedule(dynamic, 8) if (batch_size > 1)
#endif
    for (long b = 0; b < batch_size; ++b) {
      const detail::HeapNode & node = batch[static_cast<size_t>(b)];
      auto & hits = batch_hits[static_cast<size_t>(b)];
      if (node.level == 0) continue;
      const int child_level = node.level - 1;
      const int child_step = 1 << child_level;
      hits = detail::gather_block_hits(
        map.blocks[child_level], offset_cache[node.yaw_index][child_level],
        node.ty_cell >> child_level, node.tx_cell >> child_level, n_points);
      const bool outside_y = node.ty_cell + child_step >= height;
      const bool outside_x = node.tx_cell + child_step >= width;
      if (outside_x) hits[1] = hits[3] = -1;
      if (outside_y) hits[2] = hits[3] = -1;
    }

    const double bound = static_cast<double>(batch_hit) / static_cast<double>(n_points);
    for (size_t b = 0; b < batch.size(); ++b) {
      if (static_cast<int>(best.size()) >= max_candidates && bound <= kth_score + eps) {
        done = true;
        break;
      }
      const detail::HeapNode & node = batch[b];
      const auto & hits = batch_hits[b];
      const int yi = node.yaw_index;

      if (node.level == 0) {
        const int hit = batch_hit;
        BbsGridCandidate cand;
        cand.tx_cell = node.tx_cell;
        cand.ty_cell = node.ty_cell;
        cand.yaw_index = yi;
        cand.yaw_rad = yaws[yi];
        cand.score = static_cast<double>(hit) / static_cast<double>(n_points);
        cand.hit_count = hit;
        cand.point_count = n_points;

        if (nms_radius_cells > 0) {
          bool suppressed = false;
          for (size_t i = 0; i < best.size(); ++i) {
            if (std::abs(best[i].tx_cell - cand.tx_cell) <= nms_radius_cells &&
                std::abs(best[i].ty_cell - cand.ty_cell) <= nms_radius_cells) {
              if (cand.score > best[i].score) best[i] = cand;
              suppressed = true;
              break;
            }
          }
          if (!suppressed) best.push_back(cand);
        } else {
          best.push_back(cand);
        }
        std::stable_sort(best.begin(), best.end(), detail::candidate_less);
        if (static_cast<int>(best.size()) > max_candidates) best.resize(max_candidates);
        if (static_cast<int>(best.size()) >= max_candidates) kth_score = best.back().score;
        continue;
      }

      const int child_level = node.level - 1;
      const int child_step = 1 << child_level;  // >= 1, so dy/dx iterate {0, child_step}
      bool pushed_above = false;
      int child = 0;
      for (int dy = 0; dy <= child_step; dy += child_step) {
        for (int dx = 0; dx <= child_step; dx += child_step, ++child) {
          const int hit = hits[child];
          if (hit < 0) continue;
          const double child_bound = static_cast<double>(hit) / static_cast<double>(n_points);
          if (static_cast<int>(best.size()) >= max_candidates && child_bound < kth_score - eps)
            continue;
          queue.push(hit, {child_level, node.tx_cell + dx, node.ty_cell + dy, yi});
          pushed_above = pushed_above || hit > batch_hit;
        }
      }
      if (pushed_above) {
        queue.unpop(batch_hit, batch.size() - b - 1);
        break;
      }
    }
  }

  std::stable_sort(best.begin(), best.end(), detail::candidate_less);
  if (static_cast<int>(best.size()) > max_candidates) best.resize(max_candidates);
  return best;
}

// The same search on a map searched once: builds the pyramid and drops it.
inline std::vector<BbsGridCandidate> branch_and_bound_candidates(
  const Grid & occupancy,
  const std::vector<std::array<double, 2>> & scan_xy_m,
  double resolution_m,
  double angular_resolution_rad,
  int pyramid_depth,
  int max_candidates,
  int nms_radius_cells = 0,
  double yaw_center_rad = 0.0,
  double yaw_half_window_rad = M_PI,
  int num_threads = 1)
{
  if (max_candidates <= 0) return {};
  if (resolution_m <= 0.0) throw std::invalid_argument("resolution_m must be positive");
  if (angular_resolution_rad <= 0.0)
    throw std::invalid_argument("angular_resolution_rad must be positive");
  if (scan_xy_m.empty()) return {};
  return branch_and_bound_candidates(
    build_search_pyramid(occupancy, pyramid_depth), scan_xy_m, resolution_m,
    angular_resolution_rad, max_candidates, nms_radius_cells, yaw_center_rad,
    yaw_half_window_rad, num_threads);
}

}  // namespace bbs
}  // namespace lidar_localization

#endif  // BBS_BRANCH_AND_BOUND_HPP_
