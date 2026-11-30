// Excluding detected dynamic objects from registration (dynamic_object_exclusion.hpp):
// the dynamic_objects_topic subscription and the per-scan exclusion.
#include "component_internal.hpp"

#ifdef LIDAR_LOCALIZATION_HAVE_VISION_MSGS
#include <vision_msgs/msg/detection3_d_array.hpp>
#endif

#include <type_traits>
#include <utility>

namespace
{

// results[].hypothesis.score arrived with vision_msgs 3 (Galactic); Foxy's 2.x
// keeps the score in results[].score. Detect the member rather than a header:
// Foxy also ships object_hypothesis.hpp.
template<typename T, typename = void>
struct HasHypothesisMember : std::false_type {};
template<typename T>
struct HasHypothesisMember<T, std::void_t<decltype(std::declval<const T &>().hypothesis)>>
  : std::true_type {};

template<typename Result>
double hypothesisScore(const Result & result)
{
  if constexpr (HasHypothesisMember<Result>::value) {
    return static_cast<double>(result.hypothesis.score);
  } else {
    return static_cast<double>(result.score);
  }
}

// How many arrays are kept to pick the one for a scan (at 10 Hz, 2 s).
constexpr std::size_t kDynamicObjectsHistoryDepth = 20;

}  // namespace

void PCLLocalization::initializeDynamicObjectsSubscription()
{
  if (dynamic_objects_topic_.empty()) {
    return;
  }
#ifdef LIDAR_LOCALIZATION_HAVE_VISION_MSGS
  rclcpp::SubscriptionOptions options;
  dynamic_objects_callback_group_ =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  options.callback_group = dynamic_objects_callback_group_;
  dynamic_objects_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
    dynamic_objects_topic_, rclcpp::SensorDataQoS().keep_last(10),
    [this](const vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) {
      DynamicObjectDetections detections;
      detections.stamp = msg->header.stamp;
      detections.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
      detections.frame_id = msg->header.frame_id;
      detections.boxes.reserve(msg->detections.size());
      for (const auto & detection : msg->detections) {
        if (dynamic_objects_min_score_ > 0.0 && !detection.results.empty()) {
          double score = -std::numeric_limits<double>::infinity();
          for (const auto & result : detection.results) {
            score = std::max(score, hypothesisScore(result));
          }
          if (score < dynamic_objects_min_score_) {
            continue;
          }
        }
        const auto & center = detection.bbox.center;
        lidar_localization::ExclusionBox box;
        box.center = Eigen::Vector3f(
          static_cast<float>(center.position.x), static_cast<float>(center.position.y),
          static_cast<float>(center.position.z));
        box.orientation = Eigen::Quaternionf(
          static_cast<float>(center.orientation.w), static_cast<float>(center.orientation.x),
          static_cast<float>(center.orientation.y), static_cast<float>(center.orientation.z));
        box.size = Eigen::Vector3f(
          static_cast<float>(detection.bbox.size.x), static_cast<float>(detection.bbox.size.y),
          static_cast<float>(detection.bbox.size.z));
        if (lidar_localization::isUsableBox(box)) {
          box.orientation.normalize();
          detections.boxes.push_back(box);
        }
      }
      storeDynamicObjects(std::move(detections));
    },
    options);
  RCLCPP_INFO(
    get_logger(), "Excluding the points of the detected objects on %s from registration",
    dynamic_objects_sub_->get_topic_name());
#else
  RCLCPP_WARN(
    get_logger(),
    "dynamic_objects_topic is set but this build has no vision_msgs: detected objects "
    "are not excluded");
#endif
}

void PCLLocalization::storeDynamicObjects(DynamicObjectDetections detections)
{
  std::lock_guard<std::mutex> lock(dynamic_objects_mutex_);
  dynamic_objects_history_.push_back(std::move(detections));
  while (dynamic_objects_history_.size() > kDynamicObjectsHistoryDepth) {
    dynamic_objects_history_.pop_front();
  }
}

pcl::PointCloud<pcl::PointXYZI>::Ptr PCLLocalization::excludeDynamicObjects(
  const pcl::PointCloud<pcl::PointXYZI>::Ptr & cloud,
  const Eigen::Matrix4f & seed,
  const builtin_interfaces::msg::Time & stamp,
  double scan_stamp_sec)
{
  using lidar_localization::DynamicObjectExclusionStatus;
  latest_dynamic_objects_boxes_ = 0;
  latest_dynamic_objects_excluded_points_ = 0;
  latest_dynamic_objects_age_sec_ = std::numeric_limits<double>::quiet_NaN();
  if (!dynamic_objects_sub_ || !cloud) {
    latest_dynamic_objects_status_ = lidar_localization::dynamicObjectExclusionStatusName(
      DynamicObjectExclusionStatus::kDisabled);
    return cloud;
  }
  const auto set_status = [this](DynamicObjectExclusionStatus status) {
      latest_dynamic_objects_status_ =
        lidar_localization::dynamicObjectExclusionStatusName(status);
    };
  DynamicObjectDetections detections;
  {
    std::lock_guard<std::mutex> lock(dynamic_objects_mutex_);
    if (dynamic_objects_history_.empty()) {
      set_status(DynamicObjectExclusionStatus::kNoDetections);
      return cloud;
    }
    std::vector<double> stamps;
    stamps.reserve(dynamic_objects_history_.size());
    for (const auto & entry : dynamic_objects_history_) {
      stamps.push_back(entry.stamp_sec);
    }
    const auto index = lidar_localization::selectDetectionForScan(
      stamps, scan_stamp_sec, dynamic_objects_max_age_sec_);
    if (!index) {
      set_status(DynamicObjectExclusionStatus::kStale);
      return cloud;
    }
    detections = dynamic_objects_history_[*index];
  }
  latest_dynamic_objects_age_sec_ = scan_stamp_sec - detections.stamp_sec;
  if (detections.boxes.empty()) {
    set_status(DynamicObjectExclusionStatus::kNoBoxes);
    return cloud;
  }

  // Boxes in the map frame move with the seed; boxes in any other frame (the sensor's,
  // odom) go through TF, from the detection's stamp to the scan's across the odometry
  // frame when there is one.
  Eigen::Isometry3f box_to_base = Eigen::Isometry3f::Identity();
  if (detections.frame_id.empty() || detections.frame_id == global_frame_id_) {
    box_to_base.matrix() = seed;
    box_to_base = box_to_base.inverse();
  } else {
    try {
      const geometry_msgs::msg::TransformStamped transform =
        use_odom_tf_prediction_ && !odom_frame_id_.empty() ?
        tfbuffer_.lookupTransform(
        base_frame_id_, rclcpp::Time(stamp), detections.frame_id,
        rclcpp::Time(detections.stamp), odom_frame_id_) :
        tfbuffer_.lookupTransform(
        base_frame_id_, detections.frame_id, rclcpp::Time(detections.stamp));
      box_to_base = tf2::transformToEigen(transform.transform).cast<float>();
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Detected objects in %s not excluded: %s", detections.frame_id.c_str(), ex.what());
      set_status(DynamicObjectExclusionStatus::kNoTransform);
      return cloud;
    }
  }
  if (!box_to_base.matrix().allFinite()) {
    set_status(DynamicObjectExclusionStatus::kNoTransform);
    return cloud;
  }
  std::vector<lidar_localization::ExclusionBox> boxes;
  boxes.reserve(detections.boxes.size());
  for (const auto & box : detections.boxes) {
    boxes.push_back(lidar_localization::transformBox(box_to_base, box));
  }
  lidar_localization::DynamicObjectExclusionParams params = dynamic_objects_params_;
  params.min_kept_points = min_registration_points_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr kept(new pcl::PointCloud<pcl::PointXYZI>());
  const auto result = lidar_localization::excludePointsInBoxes(*cloud, boxes, params, *kept);
  set_status(result.status);
  latest_dynamic_objects_boxes_ = result.boxes_used;
  latest_dynamic_objects_excluded_points_ = result.excluded_points;
  if (result.status != DynamicObjectExclusionStatus::kApplied) {
    if (result.status == DynamicObjectExclusionStatus::kTooManyExcluded) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Detected objects cover %zu of %zu scan points: the scan is aligned whole",
        result.excluded_points, result.input_points);
    }
    return cloud;
  }
  return kept;
}
