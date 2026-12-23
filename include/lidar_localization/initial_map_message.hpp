#ifndef LIDAR_LOCALIZATION_INITIAL_MAP_MESSAGE_HPP_
#define LIDAR_LOCALIZATION_INITIAL_MAP_MESSAGE_HPP_

// The map as the node publishes it once loaded (the ROS side of
// map_initialization_policy.hpp, which stays free of ROS for the core).

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_set>
#include <utility>

#include <pcl/PCLPointCloud2.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace lidar_localization
{

// The map with the first point of each voxel, when the map's bounding box holds more
// voxels than pcl::VoxelGrid can index (2^31: a city at 0.5 m), which then returns the map
// as it is. False, with OUTPUT unchanged, when it does not, or the map is not float x, y, z.
inline bool downsampleMapBeyondVoxelGrid(
  const pcl::PCLPointCloud2 & map, double leaf_size, pcl::PCLPointCloud2 & output)
{
  int offsets[3] = {-1, -1, -1};
  for (const auto & field : map.fields) {
    const int axis = field.name == "x" ? 0 : field.name == "y" ? 1 : field.name == "z" ? 2 : -1;
    if (axis >= 0 && field.datatype == pcl::PCLPointField::FLOAT32) {
      offsets[axis] = static_cast<int>(field.offset);
    }
  }
  const std::size_t count = static_cast<std::size_t>(map.width) * map.height;
  const std::size_t step = map.point_step;
  if (!(leaf_size > 0.0) || offsets[0] < 0 || offsets[1] < 0 || offsets[2] < 0 ||
    count == 0 || map.data.size() < count * step ||
    (map.height > 1 && map.row_step != map.width * map.point_step))
  {
    return false;
  }
  // False for a point that is not finite.
  const auto read = [&](std::size_t i, float (& xyz)[3]) {
      for (int axis = 0; axis < 3; ++axis) {
        std::memcpy(&xyz[axis], &map.data[i * step + offsets[axis]], sizeof(float));
        if (!std::isfinite(xyz[axis])) {
          return false;
        }
      }
      return true;
    };
  double low[3], high[3];
  for (int axis = 0; axis < 3; ++axis) {
    low[axis] = std::numeric_limits<double>::infinity();
    high[axis] = -low[axis];
  }
  float xyz[3];
  for (std::size_t i = 0; i < count; ++i) {
    if (read(i, xyz)) {
      for (int axis = 0; axis < 3; ++axis) {
        low[axis] = std::fmin(low[axis], xyz[axis]);
        high[axis] = std::fmax(high[axis], xyz[axis]);
      }
    }
  }
  constexpr double kMaxCellsPerAxis = 2097152.0;  // 21 bits of the 64-bit key each
  double cells = 1.0;
  for (int axis = 0; axis < 3; ++axis) {
    const double axis_cells = std::floor((high[axis] - low[axis]) / leaf_size) + 1.0;
    if (!(axis_cells <= kMaxCellsPerAxis)) {
      return false;
    }
    cells *= axis_cells;
  }
  // A margin of one part in 100 for pcl::VoxelGrid's own rounding of the box.
  if (cells * 1.01 < static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
    return false;
  }
  std::unordered_set<std::uint64_t> occupied;
  pcl::PCLPointCloud2 kept;
  for (std::size_t i = 0; i < count; ++i) {
    if (!read(i, xyz)) {
      continue;
    }
    std::uint64_t key = 0;
    for (int axis = 0; axis < 3; ++axis) {
      key = (key << 21) | static_cast<std::uint64_t>((xyz[axis] - low[axis]) / leaf_size);
    }
    if (occupied.insert(key).second) {
      const auto * point = map.data.data() + i * step;
      kept.data.insert(kept.data.end(), point, point + step);
    }
  }
  kept.data.shrink_to_fit();
  kept.header = map.header;
  kept.fields = map.fields;
  kept.is_bigendian = map.is_bigendian;
  kept.point_step = map.point_step;
  kept.width = static_cast<std::uint32_t>(occupied.size());
  kept.height = 1;
  kept.row_step = kept.width * kept.point_step;
  kept.is_dense = true;
  output = std::move(kept);
  return true;
}

inline sensor_msgs::msg::PointCloud2 makeInitialMapMessage(
  pcl::PCLPointCloud2 & raw_map_cloud,
  const std::string & frame_id,
  bool downsample,
  double voxel_leaf_size)
{
  sensor_msgs::msg::PointCloud2 map_msg;
  if (downsample) {
    pcl::PCLPointCloud2 filtered_map_cloud;
    if (!downsampleMapBeyondVoxelGrid(raw_map_cloud, voxel_leaf_size, filtered_map_cloud)) {
      pcl::VoxelGrid<pcl::PCLPointCloud2> voxel_filter;
      // The filter only reads the map: hand it over without a copy.
      voxel_filter.setInputCloud(
        pcl::PCLPointCloud2::ConstPtr(&raw_map_cloud, [](const pcl::PCLPointCloud2 *) {}));
      voxel_filter.setLeafSize(voxel_leaf_size, voxel_leaf_size, voxel_leaf_size);
      voxel_filter.filter(filtered_map_cloud);
    }
    pcl_conversions::moveFromPCL(filtered_map_cloud, map_msg);
  } else {
    pcl_conversions::moveFromPCL(raw_map_cloud, map_msg);
  }
  map_msg.header.frame_id = frame_id;
  return map_msg;
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_INITIAL_MAP_MESSAGE_HPP_
