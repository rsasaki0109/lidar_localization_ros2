// lidarloc_align_batch: align many (scan, guess) pairs to one map with the
// node's registration (lidar_localization_core's C API, docs/core.md) and
// write one CSV row per pair. No ROS. scripts/check_map_for_localization.py
// drives it to check whether a map is fit for localization
// (docs/map_check.md); the policy (which guesses, what passes) lives there.
//
// usage: lidarloc_align_batch --map MAP [--map MAP ...] --jobs JOBS --out OUT.csv
//          [--method NDT_OMP] [--ndt-resolution M] [--ndt-step-size S]
//          [--ndt-max-iterations N] [--transform-epsilon E] [--voxel-leaf-size M]
//          [--scan-max-range M] [--local-map-radius M] [--inlier-distance M]
//          [--threads N]
//
// MAP: a PCD or PLY file, or a directory of them (an Autoware pointcloud_map/).
// JOBS: one job per line, "ID SCAN.pcd g00 g01 ... g15", the guess a 4x4
// row-major map <- scan-frame pose. Consecutive jobs on the same scan load it
// once. Every alignment is independent: the GICP backends' NDT initializer is
// off (ndt_init_scans_required 0), so a result does not depend on the order.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "lidar_localization/core_c_api.h"
#include "lidar_localization/float32_coordinates.hpp"

namespace
{

namespace fs = std::filesystem;

struct Options
{
  std::vector<std::string> maps;
  std::string jobs;
  std::string out;
  std::string method{"NDT_OMP"};
  lidarloc_config config{};
};

bool hasExtension(const fs::path & path, const char * extension)
{
  std::string ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return ext == extension;
}

// Appends the finite x, y, z of a PCD or PLY file; false when it cannot be read.
bool appendCloud(const fs::path & path, std::vector<float> & xyz)
{
  pcl::PCLPointCloud2 raw;
  int status = -1;
  if (hasExtension(path, ".pcd")) {
    status = pcl::io::loadPCDFile(path.string(), raw);
  } else if (hasExtension(path, ".ply")) {
    status = pcl::io::loadPLYFile(path.string(), raw);
  }
  if (status < 0) {
    return false;
  }
  lidar_localization::narrowCoordinatesToFloat32(raw);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromPCLPointCloud2(raw, cloud);
  xyz.reserve(xyz.size() + 3 * cloud.size());
  for (const auto & p : cloud) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      xyz.push_back(p.x);
      xyz.push_back(p.y);
      xyz.push_back(p.z);
    }
  }
  return true;
}

bool loadMap(const std::vector<std::string> & paths, std::vector<float> & xyz)
{
  for (const auto & entry : paths) {
    const fs::path path(entry);
    if (fs::is_directory(path)) {
      std::vector<fs::path> files;
      for (const auto & file : fs::directory_iterator(path)) {
        if (hasExtension(file.path(), ".pcd") || hasExtension(file.path(), ".ply")) {
          files.push_back(file.path());
        }
      }
      std::sort(files.begin(), files.end());
      if (files.empty()) {
        std::cerr << "no .pcd or .ply in " << entry << "\n";
        return false;
      }
      for (const auto & file : files) {
        if (!appendCloud(file, xyz)) {
          std::cerr << "cannot read " << file << "\n";
          return false;
        }
      }
    } else if (!appendCloud(path, xyz)) {
      std::cerr << "cannot read " << entry << "\n";
      return false;
    }
  }
  return !xyz.empty();
}

bool parseDouble(const char * text, double & value)
{
  char * end = nullptr;
  value = std::strtod(text, &end);
  return end != text && *end == '\0' && std::isfinite(value);
}

int usage(const char * message)
{
  if (message) {
    std::cerr << message << "\n";
  }
  std::cerr <<
    "usage: lidarloc_align_batch --map MAP [--map MAP ...] --jobs JOBS --out OUT.csv\n"
    "  [--method NDT_OMP] [--ndt-resolution M] [--ndt-step-size S] [--ndt-max-iterations N]\n"
    "  [--transform-epsilon E] [--voxel-leaf-size M] [--scan-max-range M]\n"
    "  [--local-map-radius M] [--inlier-distance M] [--threads N]\n";
  return 2;
}

// Sets the numeric option FLAG; false for an unknown flag.
bool setNumber(const std::string & flag, double number, lidarloc_config & config)
{
  if (flag == "--ndt-resolution") {
    config.ndt_resolution = number;
  } else if (flag == "--ndt-step-size") {
    config.ndt_step_size = number;
  } else if (flag == "--ndt-max-iterations") {
    config.ndt_max_iterations = static_cast<int>(number);
  } else if (flag == "--transform-epsilon") {
    config.transform_epsilon = number;
  } else if (flag == "--voxel-leaf-size") {
    config.voxel_leaf_size = number;
  } else if (flag == "--scan-max-range") {
    config.scan_max_range = number;
  } else if (flag == "--local-map-radius") {
    // Above 0: crop the target to this radius around the guess, as
    // enable_local_map_crop with local_map_radius.
    config.enable_local_map_crop = number > 0.0 ? 1 : 0;
    config.local_map_radius = number > 0.0 ? number : config.local_map_radius;
  } else if (flag == "--inlier-distance") {
    config.inlier_ratio_distance_m = number;
  } else if (flag == "--threads") {
    config.ndt_num_threads = static_cast<int>(number);
  } else {
    return false;
  }
  return true;
}

bool parseOptions(int argc, char ** argv, Options & options)
{
  options.config = lidarloc_default_config();
  options.config.ndt_init_scans_required = 0;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string flag = argv[i];
    const char * value = argv[i + 1];
    double number = 0.0;
    if (flag == "--map") {
      options.maps.emplace_back(value);
    } else if (flag == "--jobs") {
      options.jobs = value;
    } else if (flag == "--out") {
      options.out = value;
    } else if (flag == "--method") {
      options.method = value;
    } else if (!parseDouble(value, number) || !setNumber(flag, number, options.config)) {
      return false;
    }
  }
  if (argc % 2 == 0) {
    return false;  // a flag without its value
  }
  options.config.registration_method = options.method.c_str();
  return !options.maps.empty() && !options.jobs.empty() && !options.out.empty();
}

void writeHeader(std::ostream & out)
{
  out << "id,ok,target_ready,converged,iterations,fitness,inlier_ratio,source_points,"
    "localizability_valid,weak_ratio";
  for (int k = 0; k < 6; ++k) {
    out << ",eigenvalue" << k;
  }
  for (int k = 0; k < 6; ++k) {
    out << ",weakest" << k;
  }
  for (int k = 0; k < 16; ++k) {
    out << ",pose" << k;
  }
  out << ",score_hessian_valid";
  for (int k = 0; k < 36; ++k) {
    out << ",score_hessian" << k;
  }
  out << ",horizontal_constraint_valid";
  for (int k = 0; k < 4; ++k) {
    out << ",horizontal_constraint" << k;
  }
  out << ",time_sec\n";
}

void writeRow(
  std::ostream & out, const std::string & id, int status, const lidarloc_result & r,
  bool constraint_valid, const double (&constraint)[4])
{
  out << id << ',' << (status == 0 ? 1 : 0) << ',' << r.target_ready << ',' <<
    r.has_converged << ',' << r.iterations << ',' << r.fitness_score << ',' <<
    r.inlier_ratio << ',' << r.source_points << ',' << r.localizability_valid << ',' <<
    r.weak_ratio;
  for (double v : r.eigenvalues) {
    out << ',' << v;
  }
  for (double v : r.weakest_eigenvector) {
    out << ',' << v;
  }
  for (double v : r.pose) {
    out << ',' << v;
  }
  out << ',' << r.score_hessian_valid;
  for (double v : r.score_hessian) {
    out << ',' << v;
  }
  out << ',' << (constraint_valid ? 1 : 0);
  for (double v : constraint) {
    out << ',' << v;
  }
  out << ',' << r.alignment_time_sec << '\n';
}

}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  if (!parseOptions(argc, argv, options)) {
    return usage("invalid arguments");
  }
  std::vector<float> map;
  if (!loadMap(options.maps, map)) {
    return usage("the map could not be loaded");
  }
  char error[256] = {0};
  lidarloc_core * core = lidarloc_create(&options.config, error, sizeof error);
  if (!core) {
    std::cerr << "lidarloc_create: " << error << "\n";
    return 1;
  }
  if (lidarloc_set_map(core, map.data(), map.size() / 3) != 0) {
    std::cerr << "lidarloc_set_map failed\n";
    lidarloc_destroy(core);
    return 1;
  }
  std::cerr << "map: " << map.size() / 3 << " points\n";
  std::ifstream jobs(options.jobs);
  std::ofstream out(options.out);
  if (!jobs || !out) {
    lidarloc_destroy(core);
    return usage("cannot open --jobs or --out");
  }
  out.precision(std::numeric_limits<double>::max_digits10);
  writeHeader(out);
  std::string line;
  std::string loaded_scan;
  std::vector<float> scan;
  std::size_t count = 0;
  while (std::getline(jobs, line)) {
    std::istringstream fields(line);
    std::string id;
    std::string scan_path;
    if (!(fields >> id >> scan_path)) {
      continue;
    }
    double guess[16];
    for (double & g : guess) {
      if (!(fields >> g)) {
        std::cerr << "job " << id << ": expected 16 guess values\n";
        lidarloc_destroy(core);
        return 2;
      }
    }
    if (scan_path != loaded_scan) {
      scan.clear();
      if (!appendCloud(scan_path, scan)) {
        std::cerr << "cannot read scan " << scan_path << "\n";
      }
      loaded_scan = scan_path;
    }
    lidarloc_result result{};
    int status = 1;
    double constraint[4] = {0.0, 0.0, 0.0, 0.0};
    bool constraint_valid = false;
    if (!scan.empty()) {
      status = lidarloc_align(core, scan.data(), scan.size() / 3, guess, &result);
      constraint_valid = status == 0 && result.has_converged &&
        lidarloc_last_horizontal_constraint(core, constraint) == 0;
    } else {
      for (int k = 0; k < 16; ++k) {
        result.pose[k] = guess[k];
      }
    }
    writeRow(out, id, status, result, constraint_valid, constraint);
    ++count;
  }
  lidarloc_destroy(core);
  std::cerr << "aligned " << count << " jobs\n";
  return 0;
}
