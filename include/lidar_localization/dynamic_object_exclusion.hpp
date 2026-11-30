// Excluding detected objects from registration: a perception stack (a detector, a
// tracker, a map-difference detector) reports the people and vehicles it sees as
// oriented boxes, and the scan points inside them, inflated by a margin, are left out
// of the alignment, as the map-distance prefilter (map_distance_filter.hpp) leaves out
// the points far from the map.
//
// Plain boxes, without ROS: the node converts vision_msgs/Detection3DArray to them,
// moves them into the scan's frame (through the registration seed for boxes in the map
// frame) and calls excludePointsInBoxes() on the prepared scan before registration. A
// detector that reports too much (a box around a wall, a box at a wrong pose) must not
// starve the alignment: a scan that would lose more than max_excluded_ratio of its
// points is aligned whole.
#ifndef LIDAR_LOCALIZATION_DYNAMIC_OBJECT_EXCLUSION_HPP_
#define LIDAR_LOCALIZATION_DYNAMIC_OBJECT_EXCLUSION_HPP_

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace lidar_localization
{

// An oriented box: its centre, its rotation (the box's axes in the frame) and its full
// extent along its own axes.
struct ExclusionBox
{
  Eigen::Vector3f center{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf orientation{Eigen::Quaternionf::Identity()};
  Eigen::Vector3f size{Eigen::Vector3f::Zero()};
};

struct DynamicObjectExclusionParams
{
  // Every box grows by this much on each side (the detector's box is tight, the
  // object moves between the detection and the scan, and the pose that moves the box
  // into the scan is a prediction).
  double margin_m{0.3};
  // A scan that would lose more than this share of its points is aligned whole.
  double max_excluded_ratio{0.5};
  // Nor may it keep fewer points than this (the node's min_registration_points).
  std::size_t min_kept_points{0};
};

enum class DynamicObjectExclusionStatus
{
  kDisabled,
  kNoDetections,
  kStale,
  kNoTransform,
  kNoBoxes,
  kNothingInside,
  kTooManyExcluded,
  kApplied,
};

inline const char * dynamicObjectExclusionStatusName(DynamicObjectExclusionStatus status)
{
  switch (status) {
    case DynamicObjectExclusionStatus::kDisabled:
      return "disabled";
    case DynamicObjectExclusionStatus::kNoDetections:
      return "no_detections";
    case DynamicObjectExclusionStatus::kStale:
      return "stale";
    case DynamicObjectExclusionStatus::kNoTransform:
      return "no_transform";
    case DynamicObjectExclusionStatus::kNoBoxes:
      return "no_boxes";
    case DynamicObjectExclusionStatus::kNothingInside:
      return "nothing_inside";
    case DynamicObjectExclusionStatus::kTooManyExcluded:
      return "too_many_excluded";
    case DynamicObjectExclusionStatus::kApplied:
      return "applied";
  }
  return "unknown";
}

// Of detections stamped STAMPS_SEC (the scans they were made from), the one for the
// scan at SCAN_STAMP_SEC: the nearest in time, if within MAX_AGE_SEC either way (a
// detection of the scan itself, or of an earlier one while the detector lags; a later
// one when the localizer lags). Ties go to the later detection.
inline std::optional<std::size_t> selectDetectionForScan(
  const std::vector<double> & stamps_sec, double scan_stamp_sec, double max_age_sec)
{
  std::optional<std::size_t> best;
  double best_age = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < stamps_sec.size(); ++i) {
    const double age = std::abs(scan_stamp_sec - stamps_sec[i]);
    if (!std::isfinite(age) || age > max_age_sec) {
      continue;
    }
    if (age < best_age || (age == best_age && best && stamps_sec[i] > stamps_sec[*best])) {
      best = i;
      best_age = age;
    }
  }
  return best;
}

// BOX moved by TRANSFORM (box frame -> target frame).
inline ExclusionBox transformBox(const Eigen::Isometry3f & transform, const ExclusionBox & box)
{
  ExclusionBox moved = box;
  moved.center = transform * box.center;
  moved.orientation = Eigen::Quaternionf(transform.linear() * box.orientation.toRotationMatrix());
  moved.orientation.normalize();
  return moved;
}

// Whether a box can be used: finite, a unit-normalisable rotation and a non-negative
// size.
inline bool isUsableBox(const ExclusionBox & box)
{
  return box.center.allFinite() && box.size.allFinite() && box.orientation.coeffs().allFinite() &&
         box.orientation.norm() > 1e-6f && (box.size.array() >= 0.0f).all();
}

struct DynamicObjectExclusionResult
{
  DynamicObjectExclusionStatus status{DynamicObjectExclusionStatus::kNoBoxes};
  std::size_t boxes_used{0};
  std::size_t input_points{0};
  // Points inside the inflated boxes, removed when the status is kApplied.
  std::size_t excluded_points{0};
};

// The points of SOURCE outside every box of BOXES (in SOURCE's frame) grown by
// PARAMS.margin_m, into KEPT (points keep their order). When none is inside, or too
// many are (PARAMS.max_excluded_ratio, PARAMS.min_kept_points), KEPT is left empty and
// the caller aligns SOURCE whole.
template<typename PointT>
DynamicObjectExclusionResult excludePointsInBoxes(
  const pcl::PointCloud<PointT> & source,
  const std::vector<ExclusionBox> & boxes,
  const DynamicObjectExclusionParams & params,
  pcl::PointCloud<PointT> & kept)
{
  DynamicObjectExclusionResult result;
  result.input_points = source.size();
  kept.clear();
  struct Prepared
  {
    Eigen::Matrix3f to_box;
    Eigen::Vector3f center;
    Eigen::Vector3f half;
    float radius_sq;
  };
  const float margin = static_cast<float>(std::max(0.0, params.margin_m));
  std::vector<Prepared> prepared;
  prepared.reserve(boxes.size());
  for (const auto & box : boxes) {
    if (!isUsableBox(box)) {
      continue;
    }
    Prepared p;
    p.to_box = box.orientation.normalized().toRotationMatrix().transpose();
    p.center = box.center;
    p.half = box.size * 0.5f + Eigen::Vector3f::Constant(margin);
    p.radius_sq = p.half.squaredNorm();
    prepared.push_back(p);
  }
  result.boxes_used = prepared.size();
  if (prepared.empty()) {
    result.status = DynamicObjectExclusionStatus::kNoBoxes;
    return result;
  }
  std::vector<char> inside(source.size(), 0);
  for (std::size_t i = 0; i < source.size(); ++i) {
    const Eigen::Vector3f point(source[i].x, source[i].y, source[i].z);
    if (!point.allFinite()) {
      continue;
    }
    for (const auto & p : prepared) {
      const Eigen::Vector3f offset = point - p.center;
      if (offset.squaredNorm() > p.radius_sq) {
        continue;
      }
      const Eigen::Vector3f local = p.to_box * offset;
      if ((local.cwiseAbs().array() <= p.half.array()).all()) {
        inside[i] = 1;
        ++result.excluded_points;
        break;
      }
    }
  }
  if (result.excluded_points == 0) {
    result.status = DynamicObjectExclusionStatus::kNothingInside;
    return result;
  }
  const std::size_t kept_points = source.size() - result.excluded_points;
  const double ratio =
    static_cast<double>(result.excluded_points) / static_cast<double>(source.size());
  if (ratio > params.max_excluded_ratio || kept_points < params.min_kept_points) {
    result.status = DynamicObjectExclusionStatus::kTooManyExcluded;
    return result;
  }
  kept.reserve(kept_points);
  for (std::size_t i = 0; i < source.size(); ++i) {
    if (!inside[i]) {
      kept.push_back(source[i]);
    }
  }
  kept.header = source.header;
  result.status = DynamicObjectExclusionStatus::kApplied;
  return result;
}

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_DYNAMIC_OBJECT_EXCLUSION_HPP_
