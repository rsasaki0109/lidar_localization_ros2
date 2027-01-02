// A map too sparse for the NDT grid: no 1 m cell has the 6 points NDT needs. PCL before
// 1.14 (Foxy, Humble) then searched a tree it had not built, which ended the process, and
// NDT_OMP reported the guess as converged.
#undef NDEBUG
#include "lidar_localization/registration_engine.hpp"
#include <cassert>
#include <string>

namespace ll = lidar_localization;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;

namespace
{

Cloud::Ptr makeFloor(float spacing)
{
  Cloud::Ptr map(new Cloud());
  const int n = static_cast<int>(10.0f / spacing);
  pcl::PointXYZI p;
  p.intensity = 1.0f;
  for (int i = -n; i < n; ++i) {
    for (int j = -n; j < n; ++j) {
      p.x = spacing * static_cast<float>(i);
      p.y = spacing * static_cast<float>(j);
      p.z = (i % 5 == 0) ? 0.5f : 0.0f;
      map->push_back(p);
    }
  }
  return map;
}

void check(const std::string & method, bool crop, const std::string & search = "DIRECT7")
{
  ll::RegistrationEngineConfig config;
  config.registration_method = method;
  config.ndt_resolution = 1.0;
  config.ndt_num_threads = 1;
  config.ndt_neighbor_search_method = search;
  config.enable_local_map_crop = crop;
  ll::RegistrationEngine engine;
  assert(engine.configure(config));

  const auto sparse = makeFloor(0.5f);
  const auto dense = makeFloor(0.2f);
  Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
  guess(0, 3) = 0.25f;
  const auto converged = [&]() {
      assert(engine.setTargetForPose(guess));
      engine.setSource(dense);
      const auto result = engine.align(guess);
      if (!result.has_converged && method == "NDT_OMP") {
        assert(result.transform_probability == 0.0);
      }
      return result.has_converged;
    };
  // From a file and from the topic, each replaced by a dense map, which works again.
  engine.setMap(sparse, ll::computeMapBounds(*sparse));
  assert(!converged());
  engine.setMap(dense, ll::computeMapBounds(*dense));
  assert(converged());
  engine.setMapFromTopic(sparse);
  assert(!converged());
  engine.setMapFromTopic(dense);
  assert(converged());
}

}  // namespace

int main()
{
  for (const bool crop : {false, true}) {
    check("NDT", crop);
    for (const std::string search : {"KDTREE", "DIRECT26", "DIRECT7", "DIRECT1"}) {
      check("NDT_OMP", crop, search);
    }
  }
}
