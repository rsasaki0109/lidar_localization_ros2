// A map from a topic replaces a map loaded from a file for every backend: no crop of the
// file's map and no NDT initializer built on it may come back (no ROS).
#undef NDEBUG
#include "lidar_localization/registration_engine.hpp"
#include "lidar_localization/local_map_target_policy.hpp"
#include <pcl/filters/voxel_grid.h>
#include <cassert>
#include <cmath>
#include <string>

namespace ll = lidar_localization;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;

namespace
{

constexpr double kRadius = 15.0;

// A 60 x 60 m floor with a 3 m wall every 10 m along x, centred on (center_x, 0).
Cloud::Ptr makeMap(float center_x)
{
  Cloud::Ptr map(new Cloud());
  pcl::PointXYZI p;
  p.intensity = 1.0f;
  for (int i = -60; i <= 60; ++i) {
    for (int j = -60; j <= 60; ++j) {
      p.x = center_x + 0.5f * static_cast<float>(i);
      p.y = 0.5f * static_cast<float>(j);
      for (int k = 0; k <= (i % 20 == 0 ? 6 : 0); ++k) {
        p.z = 0.5f * static_cast<float>(k);
        map->push_back(p);
      }
    }
  }
  return map;
}

Eigen::Matrix4f poseAt(float x)
{
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
  pose(0, 3) = x;
  return pose;
}

std::size_t targetSize(const Cloud::Ptr & cloud, const std::string & method)
{
  if (!ll::usesFilteredTarget(method)) {
    return cloud->size();
  }
  Cloud filtered;
  pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setLeafSize(1.0f, 1.0f, 1.0f);
  grid.setInputCloud(cloud);
  grid.filter(filtered);
  return filtered.size();
}

void checkBackend(const std::string & method, bool crop, bool async)
{
  ll::RegistrationEngineConfig config;
  config.registration_method = method;
  config.enable_local_map_crop = crop;
  config.local_map_radius = kRadius;
  config.local_map_update_distance = 2.0;
  config.local_map_async_rebuild = async;
  config.scan_max_range = 10.0;
  config.voxel_leaf_size = 1.0;
  config.ndt_num_threads = 1;
  ll::RegistrationEngine engine;
  assert(engine.configure(config));

  const auto file_map = makeMap(0.0f);
  const auto topic_map = makeMap(8.0f);
  const auto expect_whole_topic_map = [&](float x) {
      assert(engine.setTargetForPose(poseAt(x)));
      assert(!engine.usesLocalMapCrop());
      assert(!engine.localMapRebuildPending());
      assert(engine.registration()->getInputTarget()->size() == targetSize(topic_map, method));
      // The initializer would move the seed towards the file's map.
      engine.setSource(topic_map);
      assert(engine.refineSeedWithNdtInitializer(topic_map, poseAt(x)) == poseAt(x));
    };

  // The file's map, then the topic's, at poses inside and outside the file's map.
  engine.setMap(file_map, ll::computeMapBounds(*file_map));
  assert(engine.setTargetForPose(poseAt(0.0f)));
  engine.setTargetForPose(poseAt(3.0f));  // With async: a rebuild is under way.
  engine.setMapFromTopic(topic_map);
  for (float x : {3.0f, 8.0f, 200.0f}) {
    expect_whole_topic_map(x);
  }
  assert(engine.consecutiveCropFailures() == 0);

  // The file's map again (map_switch): cropped again, if the configuration crops.
  engine.setMap(file_map, ll::computeMapBounds(*file_map));
  assert(engine.usesLocalMapCrop() == (crop || ll::usesFilteredTarget(method)));
  assert(engine.setTargetForPose(poseAt(0.0f)));
  const auto expected = engine.usesLocalMapCrop()
    ? ll::cropLocalMapByRadius(*file_map, 0.0f, 0.0f, kRadius) : file_map;
  assert(engine.registration()->getInputTarget()->size() == targetSize(expected, method));

  // The topic's map only.
  ll::RegistrationEngine topic_only;
  assert(topic_only.configure(config));
  topic_only.setMapFromTopic(topic_map);
  assert(topic_only.setTargetForPose(poseAt(3.0f)));
  assert(
    topic_only.registration()->getInputTarget()->size() == targetSize(topic_map, method));
}

}  // namespace

int main()
{
  for (const std::string method : {"NDT", "NDT_OMP", "GICP", "GICP_OMP",
#ifdef LIDAR_LOCALIZATION_HAVE_SMALL_GICP
      "SMALL_GICP", "SMALL_VGICP",
#endif
    })
  {
    for (bool crop : {false, true}) {
      for (bool async : {false, true}) {
        checkBackend(method, crop, async);
      }
    }
  }
}
