#ifndef LIDAR_LOCALIZATION_FLOAT32_COORDINATES_HPP_
#define LIDAR_LOCALIZATION_FLOAT32_COORDINATES_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>

#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>

namespace lidar_localization
{

// Rewrites float64 x, y and z as float32 in place, at the same offsets. PCL reads only
// float32 coordinates: it leaves others at 0 or takes their bytes for floats (Open3D
// writes float64 PLY files). Call it on a file as read, before any PCL conversion or filter.
inline void narrowCoordinatesToFloat32(pcl::PCLPointCloud2 & cloud)
{
  for (auto & field : cloud.fields) {
    if (
      (field.name != "x" && field.name != "y" && field.name != "z") ||
      field.datatype != pcl::PCLPointField::FLOAT64)
    {
      continue;
    }
    for (std::size_t row = 0; row < cloud.height; ++row) {
      for (std::size_t column = 0; column < cloud.width; ++column) {
        std::uint8_t * value =
          cloud.data.data() + row * cloud.row_step + column * cloud.point_step + field.offset;
        double wide;
        std::memcpy(&wide, value, sizeof(wide));
        const float narrow = static_cast<float>(wide);
        std::memcpy(value, &narrow, sizeof(narrow));
      }
    }
    field.datatype = pcl::PCLPointField::FLOAT32;
  }
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_FLOAT32_COORDINATES_HPP_
