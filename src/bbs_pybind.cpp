// pybind11 binding that exposes the bit-exact C++ branch-and-bound search
// (include/lidar_localization/bbs_branch_and_bound.hpp) to Python as the module
// `bbs_cpp`, so the runtime global-localization node can opt into the fast C++
// backend while keeping the pure-Python path as the default fallback.
//
// The module is OPTIONAL: it is only built when pybind11 is found at configure
// time (CMakeLists.txt gates it behind find_package(pybind11 QUIET)), and the
// engine imports it lazily and falls back to Python on ImportError. So nothing
// here is on the critical path of a default build.
//
// The returned BbsGridCandidate mirrors the dataclass field-for-field
// (scripts/make_bbs_relocalization_attempts.py:BbsGridCandidate) so
// GlobalLocalizationEngine.query() can consume either backend unchanged.
//
// Correctness is established offline: the C++ core is proven bit-exact against
// the Python reference by test/test_bbs_branch_and_bound.cpp (golden fixtures),
// and test/test_bbs_cpp_backend_parity.py re-checks this binding's numpy<->struct
// plumbing wherever the compiled module is importable.

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "lidar_localization/bbs_branch_and_bound.hpp"

namespace py = pybind11;
namespace bbs = lidar_localization::bbs;

namespace {

using OccupancyArray = py::array_t<uint8_t, py::array::c_style | py::array::forcecast>;
using ScanArray = py::array_t<double, py::array::c_style | py::array::forcecast>;

// occupancy: 2D boolean/uint8 grid (row-major).
bbs::Grid grid_from_array(const OccupancyArray & occupancy)
{
  const auto info = occupancy.request();
  if (info.ndim != 2) {
    throw std::invalid_argument("occupancy must be a 2D array");
  }
  bbs::Grid grid(static_cast<int>(info.shape[0]), static_cast<int>(info.shape[1]));
  const auto * cells = static_cast<const uint8_t *>(info.ptr);
  for (size_t i = 0; i < grid.data.size(); ++i) {
    grid.data[i] = cells[i] ? 1 : 0;
  }
  return grid;
}

// scan_xy_m: (N, 2) float64 in the sensor frame, metres.
std::vector<std::array<double, 2>> scan_from_array(const ScanArray & scan_xy_m)
{
  const auto info = scan_xy_m.request();
  if (info.ndim != 2 || info.shape[1] != 2) {
    throw std::invalid_argument("scan_xy_m must have shape (N, 2)");
  }
  std::vector<std::array<double, 2>> scan(static_cast<size_t>(info.shape[0]));
  const auto * values = static_cast<const double *>(info.ptr);
  for (size_t i = 0; i < scan.size(); ++i) {
    scan[i] = {values[2 * i], values[2 * i + 1]};
  }
  return scan;
}

// The remaining args mirror the Python signature exactly.
std::vector<bbs::BbsGridCandidate> branch_and_bound_candidates_py(
  const OccupancyArray & occupancy,
  const ScanArray & scan_xy_m,
  double resolution_m,
  double angular_resolution_rad,
  int pyramid_depth,
  int max_candidates,
  int nms_radius_cells,
  int num_threads)
{
  const bbs::Grid grid = grid_from_array(occupancy);
  const auto scan = scan_from_array(scan_xy_m);
  // Release the GIL for the search itself; no Python objects are touched here.
  py::gil_scoped_release release;
  return bbs::branch_and_bound_candidates(
    grid, scan, resolution_m, angular_resolution_rad, pyramid_depth,
    max_candidates, nms_radius_cells, 0.0, M_PI, num_threads);
}

// One map, searched repeatedly: its pyramid is built once, here.
class BbsMapSearcher
{
public:
  BbsMapSearcher(const OccupancyArray & occupancy, int pyramid_depth)
  : pyramid_(bbs::build_search_pyramid(grid_from_array(occupancy), pyramid_depth)) {}

  std::vector<bbs::BbsGridCandidate> search(
    const ScanArray & scan_xy_m, double resolution_m, double angular_resolution_rad,
    int max_candidates, int nms_radius_cells, int num_threads) const
  {
    const auto scan = scan_from_array(scan_xy_m);
    py::gil_scoped_release release;
    return bbs::branch_and_bound_candidates(
      pyramid_, scan, resolution_m, angular_resolution_rad, max_candidates,
      nms_radius_cells, 0.0, M_PI, num_threads);
  }

private:
  bbs::SearchPyramid pyramid_;
};

}  // namespace

PYBIND11_MODULE(bbs_cpp, m)
{
  m.doc() =
    "C++ branch-and-bound (BBS_2D) global-localization search, a bit-exact "
    "port of branch_and_bound_candidates in make_bbs_relocalization_attempts.py.";

  py::class_<bbs::BbsGridCandidate>(m, "BbsGridCandidate")
    .def_readonly("tx_cell", &bbs::BbsGridCandidate::tx_cell)
    .def_readonly("ty_cell", &bbs::BbsGridCandidate::ty_cell)
    .def_readonly("yaw_index", &bbs::BbsGridCandidate::yaw_index)
    .def_readonly("yaw_rad", &bbs::BbsGridCandidate::yaw_rad)
    .def_readonly("score", &bbs::BbsGridCandidate::score)
    .def_readonly("hit_count", &bbs::BbsGridCandidate::hit_count)
    .def_readonly("point_count", &bbs::BbsGridCandidate::point_count)
    .def("__repr__", [](const bbs::BbsGridCandidate & c) {
      return "<bbs_cpp.BbsGridCandidate tx=" + std::to_string(c.tx_cell) +
             " ty=" + std::to_string(c.ty_cell) +
             " yaw_index=" + std::to_string(c.yaw_index) +
             " hit=" + std::to_string(c.hit_count) + ">";
    });

  m.def(
    "branch_and_bound_candidates", &branch_and_bound_candidates_py,
    py::arg("occupancy"), py::arg("scan_xy_m"), py::arg("resolution_m"),
    py::arg("angular_resolution_rad"), py::arg("pyramid_depth"),
    py::arg("max_candidates"), py::arg("nms_radius_cells") = 0,
    py::arg("num_threads") = 1,
    "Run the BBS_2D search and return ranked BbsGridCandidate objects "
    "identical to the Python reference; num_threads > 1 gathers the bounds in "
    "parallel and returns the same candidates.");

  py::class_<BbsMapSearcher>(
    m, "BbsMapSearcher",
    "The same search for a map that is searched repeatedly: what depends only on the "
    "map is built once, by the constructor.")
    .def(
      py::init<const OccupancyArray &, int>(), py::arg("occupancy"), py::arg("pyramid_depth"))
    .def(
      "search", &BbsMapSearcher::search, py::arg("scan_xy_m"), py::arg("resolution_m"),
      py::arg("angular_resolution_rad"), py::arg("max_candidates"),
      py::arg("nms_radius_cells") = 0, py::arg("num_threads") = 1,
      "The candidates branch_and_bound_candidates returns for this map.");
}
