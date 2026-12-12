// ndt_neighbor_search_method reaches NDT_OMP: configure() refuses an unknown name,
// each of the four searches aligns a room scan from a seed 0.3 m and 3 deg off, and
// KDTREE gives the same answer on 1 and 4 threads (docs/dev notes doubted it was
// thread-safe; each thread has its own neighbour buffers and the tree search is const).
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include <pcl/common/transforms.h>

#include "lidar_localization/registration_engine.hpp"

namespace ll = lidar_localization;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;

namespace
{

void add(Cloud & cloud, float x, float y, float z)
{
  pcl::PointXYZI p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = 1.0f;
  cloud.push_back(p);
}

// A 20 x 14 m room: floor, 3 m walls and a 1 m pillar, every 0.2 m.
Cloud::Ptr room()
{
  Cloud::Ptr map(new Cloud());
  const float step = 0.2f;
  for (float x = -10.0f; x <= 10.0f; x += step) {
    for (float y = -7.0f; y <= 7.0f; y += step) {
      add(*map, x, y, 0.0f);
    }
  }
  for (float z = step; z <= 3.0f; z += step) {
    for (float x = -10.0f; x <= 10.0f; x += step) {
      add(*map, x, -7.0f, z);
      add(*map, x, 7.0f, z);
    }
    for (float y = -7.0f; y <= 7.0f; y += step) {
      add(*map, -10.0f, y, z);
      add(*map, 10.0f, y, z);
    }
    for (float s = 0.0f; s <= 1.0f; s += step) {
      add(*map, 3.0f + s, 2.0f, z);
      add(*map, 3.0f + s, 3.0f, z);
      add(*map, 3.0f, 2.0f + s, z);
      add(*map, 4.0f, 2.0f + s, z);
    }
  }
  return map;
}

Eigen::Matrix4f pose(float x, float y, float yaw)
{
  Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
  m(0, 0) = std::cos(yaw);
  m(0, 1) = -std::sin(yaw);
  m(1, 0) = std::sin(yaw);
  m(1, 1) = std::cos(yaw);
  m(0, 3) = x;
  m(1, 3) = y;
  return m;
}

ll::RegistrationEngineConfig ndtOmp(const char * search, int threads = 2)
{
  ll::RegistrationEngineConfig config;
  config.registration_method = "NDT_OMP";
  config.ndt_num_threads = threads;
  config.transform_epsilon = 1e-4;
  config.ndt_neighbor_search_method = search;
  return config;
}

}  // namespace

int main()
{
  {
    ll::RegistrationEngine engine;
    assert(!engine.configure(ndtOmp("DIRECT5")));
    assert(!engine.configure(ndtOmp("kdtree")));
  }

  const Cloud::Ptr map = room();
  const Eigen::Matrix4f truth = pose(1.0f, -0.5f, 0.1f);
  Cloud::Ptr scan(new Cloud());
  pcl::transformPointCloud(*map, *scan, Eigen::Matrix4f(truth.inverse()));
  const Eigen::Matrix4f seed = pose(1.25f, -0.35f, 0.1f + 0.05f);

  auto align = [&](const char * search, int threads) {
      ll::RegistrationEngine engine;
      assert(engine.configure(ndtOmp(search, threads)));
      engine.setMap(map, ll::computeMapBounds(*map));
      assert(engine.setTargetForPose(seed));
      engine.setSource(scan);
      const auto aligned = engine.align(seed);
      assert(aligned.has_converged);
      return Eigen::Matrix4f(aligned.final_transformation);
    };
  auto error_m = [&](const Eigen::Matrix4f & t) {
      return std::hypot(t(0, 3) - truth(0, 3), t(1, 3) - truth(1, 3));
    };

  // The seed is 0.3 m off. KDTREE, DIRECT26 and DIRECT7 bring it well inside that.
  // DIRECT1 scores each point against its own voxel only, so it loses the gradient
  // across voxel borders and needs a closer seed: here it only has to run.
  for (const char * search : {"KDTREE", "DIRECT26", "DIRECT7", "DIRECT1"}) {
    const double e = error_m(align(search, 2));
    std::printf("%s: error %.3f m\n", search, e);
    std::fflush(stdout);
    assert(std::isfinite(e));
    if (std::string(search) != "DIRECT1") {
      assert(e < 0.15);
    }
  }

  // KDTREE on 1 and 4 threads, five times each: the same answer every time.
  const Eigen::Matrix4f one = align("KDTREE", 1);
  for (int i = 0; i < 5; ++i) {
    for (int threads : {1, 4}) {
      const Eigen::Matrix4f t = align("KDTREE", threads);
      const double diff = (t.block<3, 1>(0, 3) - one.block<3, 1>(0, 3)).norm();
      assert(diff < 1e-4);
    }
  }
  std::printf("KDTREE 1 vs 4 threads: same answer (error %.3f m)\n", error_m(one));
  std::printf("ok\n");
  return 0;
}
