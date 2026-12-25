#ifndef LIDAR_LOCALIZATION_TILED_MAP_HPP_
#define LIDAR_LOCALIZATION_TILED_MAP_HPP_

// The full map as local map cropping keeps it: x, y and z only (12 bytes a point against
// PointXYZI's 32), grouped by horizontal tile, so a crop reads the tiles it touches
// instead of every point of the map.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_localization
{

class TiledMap
{
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;

  // A multiple of the usual voxel sizes: the voxels that NDT_OMP and the voxel filter
  // align to multiples of their size then lie within one tile, and get their points in
  // the order of the map.
  static constexpr double kTileSizeM = 20.0;

  // MAP: a pcl cloud of points with x, y and z. Points that are not finite are left out:
  // no crop contains them.
  template<typename PointT>
  explicit TiledMap(const pcl::PointCloud<PointT> & map)
  {
    std::unordered_map<std::uint64_t, std::size_t> tile_of_key;
    std::uint64_t last_key = 0;
    std::size_t last_tile = 0;
    bool have_last = false;
    // Neighbours in the map mostly share a tile: look it up only when it changes.
    const auto tile_of = [&](const PointT & point) {
        const std::int32_t ix = tileIndex(point.x);
        const std::int32_t iy = tileIndex(point.y);
        const std::uint64_t key =
          (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
          static_cast<std::uint32_t>(iy);
        if (!have_last || key != last_key) {
          const auto inserted = tile_of_key.emplace(key, tiles_.size());
          if (inserted.second) {
            tiles_.push_back(Tile{ix, iy, 0, 0});
          }
          last_key = key;
          last_tile = inserted.first->second;
          have_last = true;
        }
        return last_tile;
      };
    for (const auto & point : map.points) {
      if (isFinite(point)) {
        ++tiles_[tile_of(point)].count;
      }
    }
    std::size_t begin = 0;
    for (auto & tile : tiles_) {
      tile.begin = begin;
      begin += tile.count;
      tile.count = 0;
    }
    points_.resize(begin);
    for (const auto & point : map.points) {
      if (isFinite(point)) {
        Tile & tile = tiles_[tile_of(point)];
        points_[tile.begin + tile.count++] = Point{point.x, point.y, point.z};
      }
    }
  }

  std::size_t size() const {return points_.size();}
  std::size_t tileCount() const {return tiles_.size();}

  // The points within radius_m of the center horizontally, with zero intensity. They are
  // counted before they are copied: grown point by point, a crop of the dense Boreas map
  // (up to 1.4 million points) kept 2.5 million points' worth of memory.
  Cloud::Ptr cropByRadius(float center_x, float center_y, double radius_m) const
  {
    const float radius_squared = static_cast<float>(radius_m * radius_m);
    const auto inside = [&](const Point & point) {
        const float dx = point.x - center_x;
        const float dy = point.y - center_y;
        return dx * dx + dy * dy <= radius_squared;
      };
    std::vector<const Tile *> touched;
    std::size_t count = 0;
    for (const auto & tile : tiles_) {
      if (!touches(tile, center_x, center_y, radius_m)) {
        continue;
      }
      touched.push_back(&tile);
      for (std::size_t i = tile.begin; i < tile.begin + tile.count; ++i) {
        count += inside(points_[i]) ? 1 : 0;
      }
    }
    Cloud::Ptr crop(new Cloud());
    crop->reserve(count);
    pcl::PointXYZI out;
    out.intensity = 0.0f;
    for (const Tile * tile : touched) {
      for (std::size_t i = tile->begin; i < tile->begin + tile->count; ++i) {
        const Point & point = points_[i];
        if (inside(point)) {
          out.x = point.x;
          out.y = point.y;
          out.z = point.z;
          crop->push_back(out);
        }
      }
    }
    return crop;
  }

private:
  struct Point
  {
    float x;
    float y;
    float z;
  };
  struct Tile
  {
    std::int32_t ix;
    std::int32_t iy;
    std::size_t begin;
    std::size_t count;
  };

  template<typename PointT>
  static bool isFinite(const PointT & point)
  {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
  }

  // Clamped to a range the tile keys hold; touches() does not skip the outermost tiles.
  static constexpr double kMaxTileIndex = 1.0e9;
  static std::int32_t tileIndex(float value)
  {
    const double index = std::floor(static_cast<double>(value) / kTileSizeM);
    return static_cast<std::int32_t>(std::fmin(std::fmax(index, -kMaxTileIndex), kMaxTileIndex));
  }

  // Whether the tile can hold a point of the crop, with a margin for the crop's
  // single-precision distances.
  static bool touches(const Tile & tile, double center_x, double center_y, double radius_m)
  {
    const auto beyond = [](std::int32_t index, double center) {
        if (std::fabs(static_cast<double>(index)) >= kMaxTileIndex) {
          return 0.0;
        }
        const double low = index * kTileSizeM;
        return std::fmax(0.0, std::fmax(low - center, center - (low + kTileSizeM)));
      };
    const double margin = 1.0 + 1.0e-6 * radius_m;
    return std::hypot(beyond(tile.ix, center_x), beyond(tile.iy, center_y)) <= radius_m + margin;
  }

  std::vector<Point> points_;
  std::vector<Tile> tiles_;
};

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_TILED_MAP_HPP_
