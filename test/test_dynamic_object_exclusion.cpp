// The exclusion of detected objects from registration (dynamic_object_exclusion.hpp),
// without ROS: which detection a scan uses (stale ones none), boxes moved into the
// scan's frame, oriented boxes with their margin, and the cap that aligns a scan whole
// when a detector would remove too much of it.
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include <pcl/point_types.h>

#include "lidar_localization/dynamic_object_exclusion.hpp"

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

bool near(float a, float b, float tolerance = 1e-4f)
{
  return std::abs(a - b) <= tolerance;
}

ll::ExclusionBox box(
  float x, float y, float z, float yaw_rad, float length, float width, float height)
{
  ll::ExclusionBox b;
  b.center = Eigen::Vector3f(x, y, z);
  b.orientation = Eigen::Quaternionf(Eigen::AngleAxisf(yaw_rad, Eigen::Vector3f::UnitZ()));
  b.size = Eigen::Vector3f(length, width, height);
  return b;
}

ll::DynamicObjectExclusionParams params(double margin_m, double max_ratio = 1.0)
{
  ll::DynamicObjectExclusionParams p;
  p.margin_m = margin_m;
  p.max_excluded_ratio = max_ratio;
  return p;
}

void test_detection_selection()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  assert(!ll::selectDetectionForScan({}, 10.0, 0.5));
  // The detection of the scan itself, else the nearest within the age either way.
  assert(*ll::selectDetectionForScan({9.8, 9.9, 10.0}, 10.0, 0.5) == 2);
  assert(*ll::selectDetectionForScan({9.7, 9.9}, 10.0, 0.5) == 1);
  assert(*ll::selectDetectionForScan({9.7, 10.05}, 10.0, 0.5) == 1);
  // Stale: every detection older (or newer) than the age is ignored.
  assert(!ll::selectDetectionForScan({9.0, 9.4}, 10.0, 0.5));
  assert(!ll::selectDetectionForScan({10.6}, 10.0, 0.5));
  assert(*ll::selectDetectionForScan({9.0, 9.6}, 10.0, 0.5) == 1);
  // A tie goes to the later detection; a non-finite stamp is never used.
  assert(*ll::selectDetectionForScan({9.9, 10.1}, 10.0, 0.5) == 1);
  assert(!ll::selectDetectionForScan({nan}, 10.0, 0.5));
}

void test_transform_box()
{
  // A box 10 m ahead in the map; the sensor at (10, 0) facing +y: the box moves into
  // the sensor's frame through the inverse of that pose.
  Eigen::Isometry3f sensor_in_map = Eigen::Isometry3f::Identity();
  sensor_in_map.translate(Eigen::Vector3f(10.0f, 0.0f, 0.0f));
  sensor_in_map.rotate(Eigen::AngleAxisf(static_cast<float>(M_PI / 2), Eigen::Vector3f::UnitZ()));
  const ll::ExclusionBox in_map = box(10.0f, 5.0f, 1.0f, 0.0f, 2.0f, 1.0f, 1.8f);
  const ll::ExclusionBox in_sensor = ll::transformBox(sensor_in_map.inverse(), in_map);
  assert(near(in_sensor.center.x(), 5.0f));
  assert(near(in_sensor.center.y(), 0.0f));
  assert(near(in_sensor.center.z(), 1.0f));
  // The box's long axis (map x) is the sensor's -y.
  const Eigen::Vector3f axis = in_sensor.orientation * Eigen::Vector3f::UnitX();
  assert(near(axis.x(), 0.0f) && near(axis.y(), -1.0f));
  assert(in_sensor.size == in_map.size);
}

void test_oriented_box_and_margin()
{
  // A 4 x 1 x 2 m box at the origin turned 45 degrees: a point along its long axis is
  // inside, one as far out across it is not.
  const float d = 1.5f / std::sqrt(2.0f);
  Cloud cloud;
  add(cloud, d, d, 0.5f);     // 1.5 m along the long axis: inside
  add(cloud, d, -d, 0.5f);    // 1.5 m across it: outside (half width 0.5)
  add(cloud, 0.0f, 0.0f, 1.5f);  // above the top (half height 1): outside
  add(cloud, 10.0f, 0.0f, 0.0f);
  const std::vector<ll::ExclusionBox> boxes{
    box(0.0f, 0.0f, 0.0f, static_cast<float>(M_PI / 4), 4.0f, 1.0f, 2.0f)};
  Cloud kept;
  auto result = ll::excludePointsInBoxes(cloud, boxes, params(0.0), kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kApplied);
  assert(result.boxes_used == 1);
  assert(result.input_points == 4);
  assert(result.excluded_points == 1);
  assert(kept.size() == 3);
  // Points keep their order.
  assert(near(kept[0].x, d) && near(kept[0].y, -d));
  assert(near(kept[2].x, 10.0f));

  // A 0.6 m margin takes the point above the top too, but not the one 1.5 m across
  // (half width 0.5 + 0.6 = 1.1).
  result = ll::excludePointsInBoxes(cloud, boxes, params(0.6), kept);
  assert(result.excluded_points == 2);
  assert(kept.size() == 2);
  // 1.1 m does.
  result = ll::excludePointsInBoxes(cloud, boxes, params(1.1), kept);
  assert(result.excluded_points == 3);
}

void test_nothing_inside_and_unusable_boxes()
{
  Cloud cloud;
  add(cloud, 5.0f, 5.0f, 0.0f);
  Cloud kept;
  auto result = ll::excludePointsInBoxes(
    cloud, {box(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f)}, params(0.3), kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kNothingInside);
  assert(kept.empty());

  ll::ExclusionBox bad = box(5.0f, 5.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);
  bad.size.x() = std::numeric_limits<float>::quiet_NaN();
  ll::ExclusionBox negative = box(5.0f, 5.0f, 0.0f, 0.0f, -1.0f, 1.0f, 1.0f);
  ll::ExclusionBox zero_rotation = box(5.0f, 5.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);
  zero_rotation.orientation.coeffs().setZero();
  result = ll::excludePointsInBoxes(cloud, {bad, negative, zero_rotation}, params(0.3), kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kNoBoxes);
  assert(result.boxes_used == 0);

  // An unnormalised quaternion is normalised.
  ll::ExclusionBox scaled = box(5.0f, 5.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);
  scaled.orientation.coeffs() *= 3.0f;
  result = ll::excludePointsInBoxes(cloud, {scaled}, params(0.0), kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kTooManyExcluded ||
    result.status == ll::DynamicObjectExclusionStatus::kApplied);
  assert(result.excluded_points == 1);
}

void test_cap()
{
  // 10 points on a line, 6 of them in a box: past a 50% cap the scan is aligned whole.
  Cloud cloud;
  for (int i = 0; i < 10; ++i) {
    add(cloud, static_cast<float>(i), 0.0f, 0.0f);
  }
  const std::vector<ll::ExclusionBox> boxes{box(2.5f, 0.0f, 0.0f, 0.0f, 5.2f, 1.0f, 1.0f)};
  Cloud kept;
  auto result = ll::excludePointsInBoxes(cloud, boxes, params(0.0, 0.5), kept);
  assert(result.excluded_points == 6);
  assert(result.status == ll::DynamicObjectExclusionStatus::kTooManyExcluded);
  assert(kept.empty());
  result = ll::excludePointsInBoxes(cloud, boxes, params(0.0, 0.6), kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kApplied);
  assert(kept.size() == 4);
  // Nor below the points registration needs.
  auto p = params(0.0, 1.0);
  p.min_kept_points = 5;
  result = ll::excludePointsInBoxes(cloud, boxes, p, kept);
  assert(result.status == ll::DynamicObjectExclusionStatus::kTooManyExcluded);
}

void test_status_names()
{
  assert(std::string(ll::dynamicObjectExclusionStatusName(
    ll::DynamicObjectExclusionStatus::kApplied)) == "applied");
  assert(std::string(ll::dynamicObjectExclusionStatusName(
    ll::DynamicObjectExclusionStatus::kStale)) == "stale");
  assert(std::string(ll::dynamicObjectExclusionStatusName(
    ll::DynamicObjectExclusionStatus::kTooManyExcluded)) == "too_many_excluded");
}

}  // namespace

int main()
{
  test_detection_selection();
  test_transform_box();
  test_oriented_box_and_margin();
  test_nothing_inside_and_unusable_boxes();
  test_cap();
  test_status_names();
  std::puts("dynamic object exclusion: ok");
  return 0;
}
