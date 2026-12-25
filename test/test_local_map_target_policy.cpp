#include "lidar_localization/local_map_target_policy.hpp"
#include "lidar_localization/tiled_map.hpp"

#include <pcl/common/io.h>
#include <array>
#include <cmath>
#include <map>
#include <random>
#include <vector>

#include <cassert>
#include <chrono>
#include <limits>

namespace ll = lidar_localization;

pcl::PointXYZI make_point(float x, float y, float z = 0.0f)
{
  pcl::PointXYZI point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = 1.0f;
  return point;
}

void test_crop_bounds_are_optional_and_radius_expanded()
{
  ll::LocalMapCropRequest request;
  request.center_x = 1000.0f;
  request.center_y = 0.0f;
  request.radius_m = 10.0;
  request.bounds.valid = false;
  assert(!ll::isCropCenterOutsideLocalMapBounds(request));

  request.bounds = {true, 0.0f, 100.0f, -50.0f, 50.0f};
  request.center_x = 110.0f;
  assert(!ll::isCropCenterOutsideLocalMapBounds(request));
  request.center_x = 110.1f;
  assert(ll::isCropCenterOutsideLocalMapBounds(request));
  request.center_x = -10.0f;
  assert(!ll::isCropCenterOutsideLocalMapBounds(request));
  request.center_x = -10.1f;
  assert(ll::isCropCenterOutsideLocalMapBounds(request));

  request.center_x = 50.0f;
  request.center_y = 60.1f;
  assert(ll::isCropCenterOutsideLocalMapBounds(request));
}

void test_crop_local_map_by_horizontal_radius()
{
  pcl::PointCloud<pcl::PointXYZI> full_map;
  full_map.push_back(make_point(0.0f, 0.0f));
  full_map.push_back(make_point(3.0f, 4.0f, 100.0f));
  full_map.push_back(make_point(5.1f, 0.0f));
  full_map.push_back(make_point(-3.0f, -4.0f));

  const auto local_map = ll::cropLocalMapByRadius(full_map, 0.0f, 0.0f, 5.0);
  assert(local_map->size() == 3);
  assert(local_map->points.capacity() == 3);
  assert(local_map->width == 3 && local_map->height == 1);
  assert(local_map->points[1].z == 100.0f);
}

void test_min_points_and_target_choice()
{
  assert(ll::isLocalMapCropTooSmall(9, 10));
  assert(!ll::isLocalMapCropTooSmall(10, 10));

  assert(ll::chooseLocalMapTargetCloud(10, 10) == ll::LocalMapTargetCloud::kFilteredLocalMap);
  assert(ll::chooseLocalMapTargetCloud(9, 10) == ll::LocalMapTargetCloud::kRawLocalMap);

  const auto too_small = ll::chooseTargetAfterLocalMapCrop(9, 9, 10, true);
  assert(!too_small.target_ready);
  assert(too_small.failure == ll::LocalMapTargetFailure::kCropTooSmall);
  assert(!ll::validateLocalMapCropSize(9, 10).target_ready);
  assert(ll::validateLocalMapCropSize(10, 10).target_ready);

  const auto filtered_ready = ll::chooseTargetAfterLocalMapCrop(20, 10, 10, true);
  assert(filtered_ready.target_ready);
  assert(filtered_ready.target_cloud == ll::LocalMapTargetCloud::kFilteredLocalMap);

  const auto raw_fallback = ll::chooseTargetAfterLocalMapCrop(20, 9, 10, true);
  assert(raw_fallback.target_ready);
  assert(raw_fallback.target_cloud == ll::LocalMapTargetCloud::kRawLocalMap);

  // NDT registers against the unfiltered full map, so its crop stays unfiltered.
  const auto ndt_raw = ll::chooseTargetAfterLocalMapCrop(20, 10, 10, false);
  assert(ndt_raw.target_ready);
  assert(ndt_raw.target_cloud == ll::LocalMapTargetCloud::kRawLocalMap);
  assert(!ll::chooseTargetAfterLocalMapCrop(9, 9, 10, false).target_ready);
}

void test_crop_request_validation()
{
  ll::LocalMapCropRequest request;
  request.center_x = 100.0f;
  request.center_y = 0.0f;
  request.radius_m = 10.0;
  request.bounds = {true, 0.0f, 50.0f, -10.0f, 10.0f};

  const auto invalid = ll::validateLocalMapCropRequest(request);
  assert(!invalid.can_crop);
  assert(invalid.failure == ll::LocalMapTargetFailure::kCropCenterOutsideBounds);

  request.center_x = 60.0f;
  const auto valid = ll::validateLocalMapCropRequest(request);
  assert(valid.can_crop);
  assert(valid.failure == ll::LocalMapTargetFailure::kNone);
}

void test_map_subscription_target_choice()
{
  assert(
    ll::chooseMapSubscriptionTargetCloud(true) == ll::LocalMapTargetCloud::kFilteredLocalMap);
  assert(ll::chooseMapSubscriptionTargetCloud(false) == ll::LocalMapTargetCloud::kRawLocalMap);
}

void test_crop_failure_count_and_log_throttles()
{
  assert(ll::incrementCropFailureCount(0) == 1);
  assert(
    ll::incrementCropFailureCount(std::numeric_limits<int>::max()) ==
    std::numeric_limits<int>::max());

  assert(!ll::shouldLogCropFailureStreak(100, false, std::chrono::seconds(0)));
  assert(ll::shouldLogCropFailureStreak(101, false, std::chrono::seconds(0)));
  assert(!ll::shouldLogCropFailureStreak(101, true, std::chrono::seconds(4)));
  assert(ll::shouldLogCropFailureStreak(101, true, std::chrono::seconds(5)));

  assert(ll::shouldLogCropOutOfBounds(false, std::chrono::seconds(0)));
  assert(!ll::shouldLogCropOutOfBounds(true, std::chrono::seconds(4)));
  assert(ll::shouldLogCropOutOfBounds(true, std::chrono::seconds(5)));
}

void test_target_failure_handling_decision()
{
  ll::LocalMapTargetFailureHandlingInput input;
  input.failure = ll::LocalMapTargetFailure::kCropTooSmall;
  input.consecutive_crop_failures = 100;
  input.has_last_failure_streak_log = false;
  input.has_last_out_of_bounds_log = false;

  const auto too_small = ll::handleLocalMapTargetFailure(input);
  assert(too_small.consecutive_crop_failures == 101);
  assert(too_small.should_log_failure_streak);
  assert(!too_small.should_log_out_of_bounds);

  input.failure = ll::LocalMapTargetFailure::kCropCenterOutsideBounds;
  input.consecutive_crop_failures = 1;
  input.has_last_failure_streak_log = true;
  input.elapsed_since_failure_streak_log = std::chrono::seconds(1);
  input.has_last_out_of_bounds_log = true;
  input.elapsed_since_out_of_bounds_log = std::chrono::seconds(5);

  const auto out_of_bounds = ll::handleLocalMapTargetFailure(input);
  assert(out_of_bounds.consecutive_crop_failures == 2);
  assert(!out_of_bounds.should_log_failure_streak);
  assert(out_of_bounds.should_log_out_of_bounds);

  input.failure = ll::LocalMapTargetFailure::kNone;
  input.consecutive_crop_failures = 7;
  const auto no_failure = ll::handleLocalMapTargetFailure(input);
  assert(no_failure.consecutive_crop_failures == 7);
  assert(!no_failure.should_log_failure_streak);
  assert(!no_failure.should_log_out_of_bounds);
}

void test_target_success_resets_runtime_guard_state()
{
  const auto success = ll::handleLocalMapTargetSuccess();
  assert(success.consecutive_crop_failures == 0);
  assert(!success.crop_failure_guard_active);
}

void test_local_map_target_reuse_distance()
{
  // Disabled (non-positive distance): re-crop whenever the center moves.
  assert(!ll::shouldReuseLocalMapTarget(true, 0.0f, 0.0f, 0.01f, 0.0f, 0.0));
  assert(!ll::shouldReuseLocalMapTarget(true, 0.0f, 0.0f, 0.0f, 0.01f, -1.0));
  // The identical center would rebuild the same target, so it is always reused.
  assert(ll::shouldReuseLocalMapTarget(true, 1.5f, -2.5f, 1.5f, -2.5f, 0.0));
  // No cached target: always crop.
  assert(!ll::shouldReuseLocalMapTarget(false, 0.0f, 0.0f, 0.0f, 0.0f, 5.0));
  // Reused strictly inside the horizontal update distance.
  assert(ll::shouldReuseLocalMapTarget(true, 1.0f, 2.0f, 4.0f, 5.0f, 5.0));
  assert(!ll::shouldReuseLocalMapTarget(true, 0.0f, 0.0f, 3.0f, 4.0f, 5.0));
  assert(!ll::shouldReuseLocalMapTarget(true, 0.0f, 0.0f, 10.0f, 0.0f, 5.0));
}

void test_local_map_async_rebuild_plan()
{
  using Step = ll::LocalMapAsyncRebuildStep;
  // A 150 m crop with a 100 m scan covers every scan point for 50 m.
  assert(ll::localMapAsyncReuseLimit(150.0, 100.0, 10.0) == 50.0);
  // A crop no larger than the scan range falls back to the update distance.
  assert(ll::localMapAsyncReuseLimit(80.0, 100.0, 10.0) == 10.0);

  // Moved past the update distance: keep aligning, build the next one meanwhile.
  assert(ll::planLocalMapAsyncRebuild(true, 12.0, 50.0, false, false) ==
    Step::kReuseAndStartRebuild);
  assert(ll::planLocalMapAsyncRebuild(true, 30.0, 50.0, true, true) == Step::kReuse);
  // Past the reuse limit: wait for a rebuild around here, else build now.
  assert(ll::planLocalMapAsyncRebuild(true, 50.0, 50.0, true, true) == Step::kWaitForRebuild);
  assert(ll::planLocalMapAsyncRebuild(true, 60.0, 50.0, true, false) == Step::kBuildNow);
  assert(ll::planLocalMapAsyncRebuild(true, 60.0, 50.0, false, false) == Step::kBuildNow);
  // Nothing cached (start, map switch, /initialpose).
  assert(ll::planLocalMapAsyncRebuild(false, 0.0, 50.0, false, false) == Step::kBuildNow);
  assert(ll::planLocalMapAsyncRebuild(false, 0.0, 50.0, true, true) == Step::kWaitForRebuild);

  assert(ll::planarDistance(0.0f, 0.0f, 3.0f, 4.0f) == 5.0);
}

// The tiled map crops the points the scan of the whole map does; within a 20 m tile, and so
// within a voxel, they keep the order of the map.
void test_tiled_map_crops_the_same_points_in_the_same_order_per_voxel()
{
  using Xyz = std::array<float, 3>;
  using Voxels = std::map<std::array<int, 3>, std::vector<Xyz>>;
  const auto voxels = [](const pcl::PointCloud<pcl::PointXYZI> & cloud) {
      Voxels result;
      for (const auto & p : cloud.points) {
        result[{static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)),
            static_cast<int>(std::floor(p.z))}].push_back({p.x, p.y, p.z});
      }
      return result;
    };
  // Around the origin (negative coordinates) and at map coordinates in the 10 km range.
  for (const float origin : {0.0f, 77000.0f}) {
    std::mt19937 random(7);
    std::uniform_real_distribution<float> xy(-120.0f, 120.0f);
    std::uniform_real_distribution<float> z(-3.0f, 9.0f);
    pcl::PointCloud<pcl::PointXYZI> map;
    for (int i = 0; i < 60000; ++i) {
      pcl::PointXYZI p;
      p.x = origin + xy(random);
      p.y = xy(random) - origin / 2.0f;
      p.z = z(random);
      p.intensity = 3.0f;
      map.push_back(p);
    }
    pcl::PointXYZI bad = map.points.front();
    bad.x = std::numeric_limits<float>::quiet_NaN();
    map.push_back(bad);
    bad.x = std::numeric_limits<float>::infinity();
    map.push_back(bad);

    const ll::TiledMap tiled(map);
    // G2 loads its map without intensities.
    pcl::PointCloud<pcl::PointXYZ> map_xyz;
    pcl::copyPointCloud(map, map_xyz);
    const ll::TiledMap tiled_xyz(map_xyz);
    assert(tiled_xyz.size() == 60000);
    assert(tiled.size() == 60000);
    assert(tiled.tileCount() > 100);
    for (const double radius : {0.5, 19.0, 45.0, 400.0}) {
      for (const float x : {0.0f, 20.0f, -33.3f, 119.0f, 150.0f}) {
        const auto expected =
          ll::cropLocalMapByRadius(map, origin + x, 5.0f - origin / 2.0f, radius);
        const auto crop = tiled.cropByRadius(origin + x, 5.0f - origin / 2.0f, radius);
        assert(crop->size() == expected->size());
        assert(voxels(*crop) == voxels(*expected));
        const auto crop_xyz =
          tiled_xyz.cropByRadius(origin + x, 5.0f - origin / 2.0f, radius);
        assert(voxels(*crop_xyz) == voxels(*expected));
      }
    }
  }
  assert(ll::TiledMap(pcl::PointCloud<pcl::PointXYZI>()).cropByRadius(0.0f, 0.0f, 9.0)->empty());
}

int main()
{
  test_crop_bounds_are_optional_and_radius_expanded();
  test_crop_local_map_by_horizontal_radius();
  test_tiled_map_crops_the_same_points_in_the_same_order_per_voxel();
  test_min_points_and_target_choice();
  test_crop_request_validation();
  test_local_map_target_reuse_distance();
  test_map_subscription_target_choice();
  test_crop_failure_count_and_log_throttles();
  test_target_failure_handling_decision();
  test_target_success_resets_runtime_guard_state();
  test_local_map_async_rebuild_plan();
  return 0;
}
