// relative_motion deskew: the integrated IMU motion runs from the last accepted scan, so it
// must be scaled to the sweep. After eight rejected scans it used to turn a sweep by eight
// sweeps' motion, and right after an accepted scan (dual queue) by none, reported as applied.
#include <lidar_localization/lidar_localization_component.hpp>

#include <cassert>
#include <cmath>
#include <memory>
#include <string>

namespace
{

constexpr double kYawRate = M_PI / 6.0;  // 3 deg per 0.1 s sweep

builtin_interfaces::msg::Time stamp(double sec)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(sec * 1e9)));
}

void feed_gyro(PCLLocalization & node, int & next_sample, double to_sec)
{
  for (; next_sample * 0.005 <= to_sec + 1e-9; ++next_sample) {
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->header.frame_id = node.base_frame_id_;
    msg->header.stamp = stamp(next_sample * 0.005);
    msg->angular_velocity.z = kYawRate;
    msg->linear_acceleration.z = 9.81;
    node.imuReceived(msg);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  PCLLocalization node{rclcpp::NodeOptions()};
  node.scan_period_ = 0.1;
  node.use_imu_preintegration_ = true;
  node.use_continuous_time_deskew_ = true;
  node.current_pose_with_cov_stamped_ptr_ =
    std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
  node.current_pose_with_cov_stamped_ptr_->pose.pose.orientation.w = 1.0;
  assert(node.continuous_time_deskew_mode_ == "relative_motion" && node.imu_dual_queue_enabled_);
  int next_sample = 2000;  // 10 s
  node.resetPredictionState(Eigen::Matrix4f::Identity(), 10.0);

  // Scans 0-4 accepted, 5-12 rejected. A cloud arrives at the end of its sweep.
  for (int scan = 0; scan <= 13; ++scan) {
    const double sec = 10.0 + 0.1 * scan;
    feed_gyro(node, next_sample, sec + 0.1);
    PCLLocalization::PreparedScanCloud prepared;
    prepared.cloud.reset(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointXYZI point;
    point.x = 20.0f;
    point.y = point.z = point.intensity = 0.0f;
    prepared.cloud->push_back(point);
    prepared.relative_times_sec = {0.1};
    prepared.relative_times_aligned_with_cloud = true;
    node.latest_scan_time_status_ = lidar_localization::ScanTimeRangeStatus::kReady;
    node.latest_scan_time_duration_sec_ = 0.1;
    const bool applied = node.applyContinuousTimeDeskewIfEnabled(prepared, sec);
    const double turned_deg =
      std::atan2(prepared.cloud->front().y, prepared.cloud->front().x) * 180.0 / M_PI;
    // The last point of the sweep: turned by the sweep's 3 deg, or left alone and said so.
    assert(std::abs(turned_deg - (applied ? 3.0 : 0.0)) < 0.1);
    assert(applied == (scan >= 6));
    // Right after an accepted scan that is no IMU problem, and the status says so.
    if (scan >= 1 && scan < 6) {
      assert(node.latest_continuous_time_deskew_status_ ==
        "continuous_time_deskew_nothing_integrated");
    }

    node.selectRegistrationSeed(stamp(sec), sec);
    if (scan < 5) {
      Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
      pose.block<3, 3>(0, 0) = Eigen::AngleAxisf(
        static_cast<float>(kYawRate * 0.1 * scan), Eigen::Vector3f::UnitZ()).toRotationMatrix();
      lidar_localization::AlignmentAttempt attempt;
      attempt.has_converged = true;
      attempt.fitness_score = 0.1;
      attempt.correction_translation_m = 0.0;
      attempt.correction_yaw_deg = 0.0;
      node.updateImuPreintegrationBackend(
        lidar_localization::makeRegistrationObservation(pose), attempt, sec, true);
      node.updatePredictionState(pose, sec);
    } else {
      node.advancePredictionWithoutMeasurement(sec);
    }
  }
  rclcpp::shutdown();
  return 0;
}
