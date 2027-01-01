// Bit-exact verification of the C++ BBS port (bbs_branch_and_bound.hpp) against
// the Python reference (scripts/make_bbs_relocalization_attempts.py).
//
// The golden fixtures in bbs_golden_fixtures.inc are the frozen output of the
// Python search (regenerate with scripts/generate_bbs_golden_fixtures.py). This
// test runs the C++ port on the same inputs and asserts every candidate tuple
// (tx, ty, yaw_index, hit_count) matches -- proving the port is bit-exact without
// needing an idle machine (docs/dev/g2_bbs_speedup.md). Pure C++/STL, so:
//
//   g++ -std=c++17 -I include test/test_bbs_branch_and_bound.cpp -o /tmp/t && /tmp/t

#include "lidar_localization/bbs_branch_and_bound.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "bbs_golden_fixtures.inc"

namespace bbs = lidar_localization::bbs;

namespace {

bbs::Grid grid_from_string(int height, int width, const std::string & flat)
{
  bbs::Grid g(height, width);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      g.set(y, x, flat[static_cast<size_t>(y) * width + x] == '1' ? 1 : 0);
    }
  }
  return g;
}

// num_threads > 1 takes the batched search (in parallel where OpenMP is on),
// which must return the node-by-node search's candidates exactly.
void check_fixture(const GoldenFixture & gf, int num_threads)
{
  const bbs::Grid occ = grid_from_string(gf.height, gf.width, gf.occ);
  const auto got = bbs::branch_and_bound_candidates(
    occ, gf.scan, gf.resolution_m, gf.ares_rad, gf.depth, gf.max_c, gf.nms,
    0.0, M_PI, num_threads);

  if (got.size() != gf.expected.size()) {
    std::fprintf(stderr, "[%s] candidate count %zu != expected %zu\n",
                 gf.name, got.size(), gf.expected.size());
    assert(false);
  }
  for (size_t i = 0; i < got.size(); ++i) {
    const auto & g = got[i];
    const auto & e = gf.expected[i];
    const bool ok = g.tx_cell == e.tx && g.ty_cell == e.ty &&
                    g.yaw_index == e.yaw_index && g.hit_count == e.hit;
    if (!ok) {
      std::fprintf(stderr,
        "[%s] candidate %zu mismatch: got (tx=%d ty=%d yaw=%d hit=%d) "
        "expected (tx=%d ty=%d yaw=%d hit=%d)\n",
        gf.name, i, g.tx_cell, g.ty_cell, g.yaw_index, g.hit_count,
        e.tx, e.ty, e.yaw_index, e.hit);
      assert(false);
    }
    // Score must be the exact integer ratio the Python candidate carried.
    const double expect_score =
      static_cast<double>(e.hit) / static_cast<double>(gf.scan.size());
    assert(g.score == expect_score);
    assert(g.point_count == static_cast<int>(gf.scan.size()));
  }
  std::printf("  [%s] %zu candidates match (%d threads)\n", gf.name, got.size(), num_threads);
}

// A couple of direct invariants on the helpers, independent of the golden.
void test_yaw_samples_count()
{
  // 5 degrees -> ceil(2pi / (5 deg)) = 72 yaw samples, first is 0.
  const auto yaws = bbs::yaw_samples(M_PI / 36.0);
  assert(yaws.size() == 72);
  assert(std::abs(yaws[0]) < 1e-12);
}

void test_upper_bound_level0_is_exact_occupancy()
{
  bbs::Grid occ(4, 4);
  occ.set(1, 1, 1);
  const auto pyr = bbs::build_occupancy_pyramid(occ, 2);
  const auto ub = bbs::build_upper_bound_pyramid(pyr);
  // Level 0 of the upper-bound pyramid must equal the occupancy (no dilation),
  // which is what lets the search score the exact map at level 0.
  assert(ub[0].data == occ.data);
}

// A yaw-windowed search must return exactly the in-window prefix of a full search
// deep enough to contain it (nms off, so candidates do not suppress each other).
void test_yaw_window_matches_filtered_full_search(const GoldenFixture & gf)
{
  const bbs::Grid occ = grid_from_string(gf.height, gf.width, gf.occ);
  const double center = 0.3;
  const double half_window = M_PI / 6.0;
  const int k = 4;
  const auto windowed = bbs::branch_and_bound_candidates(
    occ, gf.scan, gf.resolution_m, gf.ares_rad, gf.depth, k, 0, center, half_window);
  const auto full = bbs::branch_and_bound_candidates(
    occ, gf.scan, gf.resolution_m, gf.ares_rad, gf.depth, 100000, 0);
  std::vector<bbs::BbsGridCandidate> expected;
  for (const auto & c : full) {
    if (std::abs(bbs::py_normalize_angle_rad(c.yaw_rad - center)) <= half_window &&
      static_cast<int>(expected.size()) < k)
    {
      expected.push_back(c);
    }
  }
  assert(!expected.empty());
  assert(expected.size() < full.size());  // the window must exclude some yaws
  assert(windowed.size() == expected.size());
  for (size_t i = 0; i < windowed.size(); ++i) {
    assert(windowed[i].tx_cell == expected[i].tx_cell);
    assert(windowed[i].ty_cell == expected[i].ty_cell);
    assert(windowed[i].yaw_index == expected[i].yaw_index);
    assert(windowed[i].hit_count == expected[i].hit_count);
  }
  std::printf("  [%s] yaw window matches the filtered full search\n", gf.name);
}

// The four sums of a block gather must be the four one-cell gathers, off the grid
// too, and in both variants (the packed one holds up to 65535 points).
void test_block_gather_matches_one_cell_gathers()
{
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> percent(0, 99), offset(-9, 9), count(1, 5), base(-6, 14);
  for (int round = 0; round < 200; ++round) {
    bbs::Grid grid(7, 10);
    for (auto & cell : grid.data) cell = percent(rng) < 40 ? 1 : 0;
    const bbs::Grid blocks = bbs::pack_blocks_2x2(grid);
    std::vector<bbs::OffsetCell> offsets;
    int points = 0;
    for (int i = 0; i < 40; ++i) {
      offsets.push_back({offset(rng), offset(rng), count(rng)});
      points += offsets.back().count;
    }
    const int y0 = base(rng), x0 = base(rng);
    const auto packed = bbs::detail::gather_block_hits(blocks, offsets, y0, x0, points);
    const auto plain = bbs::detail::gather_block_hits(blocks, offsets, y0, x0, 1 << 16);
    for (int k = 0; k < 4; ++k) {
      int expected = 0;
      for (const auto & o : offsets) {
        const int y = o.qy + y0 + k / 2, x = o.qx + x0 + k % 2;
        if (y < 0 || x < 0 || y >= grid.height || x >= grid.width) continue;
        if (grid.at(y, x)) expected += o.count;
      }
      assert(packed[k] == expected);
      assert(plain[k] == expected);
    }
  }
}

// Every point repeated: past 65535 points the same places win, with larger counts.
void test_more_points_than_a_packed_sum_holds(const GoldenFixture & gf)
{
  const bbs::Grid occ = grid_from_string(gf.height, gf.width, gf.occ);
  const int repeats = 65536 / static_cast<int>(gf.scan.size()) + 1;
  std::vector<std::array<double, 2>> scan;
  for (int i = 0; i < repeats; ++i) scan.insert(scan.end(), gf.scan.begin(), gf.scan.end());
  const auto got = bbs::branch_and_bound_candidates(
    occ, scan, gf.resolution_m, gf.ares_rad, gf.depth, gf.max_c, gf.nms);
  assert(got.size() == gf.expected.size());
  for (size_t i = 0; i < got.size(); ++i) {
    assert(got[i].tx_cell == gf.expected[i].tx);
    assert(got[i].ty_cell == gf.expected[i].ty);
    assert(got[i].yaw_index == gf.expected[i].yaw_index);
    assert(got[i].hit_count == gf.expected[i].hit * repeats);
  }
}

// A pyramid kept between searches must give each scan the candidates of a search
// that builds its own: whatever was searched before, and with any thread count.
void test_kept_pyramid_matches_one_shot_searches(const GoldenFixture & gf)
{
  const bbs::Grid occ = grid_from_string(gf.height, gf.width, gf.occ);
  const auto kept = bbs::build_search_pyramid(occ, gf.depth);
  auto shorter = gf.scan;
  shorter.resize((shorter.size() + 1) / 2);
  for (const auto & scan : {gf.scan, shorter, gf.scan}) {
    for (const int threads : {1, 4}) {
      const auto expected = bbs::branch_and_bound_candidates(
        occ, scan, gf.resolution_m, gf.ares_rad, gf.depth, gf.max_c, gf.nms);
      const auto got = bbs::branch_and_bound_candidates(
        kept, scan, gf.resolution_m, gf.ares_rad, gf.max_c, gf.nms, 0.0, M_PI, threads);
      assert(!got.empty());
      assert(got.size() == expected.size());
      for (size_t i = 0; i < got.size(); ++i) {
        assert(got[i].tx_cell == expected[i].tx_cell);
        assert(got[i].ty_cell == expected[i].ty_cell);
        assert(got[i].yaw_index == expected[i].yaw_index);
        assert(got[i].hit_count == expected[i].hit_count);
        assert(got[i].score == expected[i].score);
      }
    }
  }
  std::printf("  [%s] a kept pyramid matches one-shot searches\n", gf.name);
}

// A room whose walls are the first and last cells of the map: the search must find as many
// hits as trying every pose does. The bound was too low at the low edges, which lost it.
void test_walls_on_the_map_edge_match_an_exhaustive_search()
{
  std::mt19937 rng(3);
  for (int round = 0; round < 10; ++round) {
    const int height = 50 + static_cast<int>(rng() % 20), width = 50 + static_cast<int>(rng() % 20);
    bbs::Grid grid(height, width);
    for (int y = 0; y < height; ++y) {grid.set(y, 0, 1); grid.set(y, width - 1, 1);}
    for (int x = 0; x < width; ++x) {grid.set(0, x, 1); grid.set(height - 1, x, 1);}
    for (int i = 0; i < 12; ++i) {grid.set(rng() % height, rng() % width, 1);}
    const int ty = 5 + static_cast<int>(rng() % (height - 10));
    const int tx = 5 + static_cast<int>(rng() % (width - 10));
    std::vector<std::array<double, 2>> scan;
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        if (grid.at(y, x) && rng() % 4 == 0) {
          scan.push_back({static_cast<double>(x - tx), static_cast<double>(y - ty)});
        }
      }
    }
    const auto found = bbs::branch_and_bound_candidates(grid, scan, 1.0, M_PI / 2.0, 4, 1);
    assert(found.size() == 1);
    assert(found[0].hit_count == static_cast<int>(scan.size()));  // all, at (tx, ty)
  }
}

}  // namespace

int main()
{
  test_yaw_samples_count();
  test_upper_bound_level0_is_exact_occupancy();
  const auto fixtures = golden_fixtures();
  assert(!fixtures.empty());
  for (const auto & gf : fixtures) {
    check_fixture(gf, 1);
    check_fixture(gf, 4);
    test_kept_pyramid_matches_one_shot_searches(gf);
  }
  std::printf("all %zu golden fixtures bit-exact\n", fixtures.size());
  test_block_gather_matches_one_cell_gathers();
  test_walls_on_the_map_edge_match_an_exhaustive_search();
  test_more_points_than_a_packed_sum_holds(fixtures.back());
  test_yaw_window_matches_filtered_full_search(fixtures.back());  // 12 yaws
  return 0;
}
