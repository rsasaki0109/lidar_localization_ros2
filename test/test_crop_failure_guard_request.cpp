// A lost pose that left the map: after 100 failed crops the crop failure guard drops
// every scan until a new initial pose arrives. No later scan can raise
// /reinitialization_requested then, so the guard itself has to ask for that pose.
#include <lidar_localization/lidar_localization_component.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <unistd.h>

#include <cassert>
#include <cstdio>
#include <memory>
#include <string>

namespace
{
constexpr int kFirstScanSec = 100;

sensor_msgs::msg::PointCloud2::SharedPtr scan(const pcl::PointCloud<pcl::PointXYZI> & cloud, int i)
{
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "base_link";
  msg->header.stamp.sec = kFirstScanSec + i / 10;
  msg->header.stamp.nanosec = (i % 10) * 100000000u;
  return msg;
}

std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped> pose_at(double x)
{
  auto pose = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
  pose->header.frame_id = "map";
  pose->header.stamp.sec = kFirstScanSec;
  pose->pose.pose.orientation.w = 1.0;
  pose->pose.pose.position.x = x;
  return pose;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  pcl::PointCloud<pcl::PointXYZI> cloud;
  for (int i = -20; i <= 20; ++i) {
    for (int j = -20; j <= 20; ++j) {
      pcl::PointXYZI point;
      point.x = 0.5f * i;
      point.y = 0.5f * j;
      point.z = (i % 5 == 0) ? 1.0f : 0.0f;
      cloud.push_back(point);
    }
  }
  const std::string map_path =
    "/tmp/crop_failure_guard_request_" + std::to_string(getpid()) + ".pcd";
  assert(pcl::io::savePCDFileBinary(map_path, cloud) == 0);

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("use_pcd_map", true),
    rclcpp::Parameter("map_path", map_path),
    rclcpp::Parameter("enable_local_map_crop", true),
    rclcpp::Parameter("local_map_radius", 50.0),
    rclcpp::Parameter("local_map_min_points", 100)});
  auto node = std::make_shared<PCLLocalization>(options);
  node->configure();
  node->activate();
  std::remove(map_path.c_str());
  assert(node->map_received_);

  // The pose is 1 km from the map. At 10 Hz the guard comes after 10 s: too soon for
  // the default request (30 s without an accepted scan and 200 rejected ones).
  node->initialPoseReceived(pose_at(1000.0));
  for (int i = 1; i <= 101; ++i) {
    node->cloudReceived(scan(cloud, i));
  }
  assert(node->registration_engine_.consecutiveCropFailures() == 101);
  assert(!node->registration_engine_.cropFailureGuardActive());
  assert(!node->reinitialization_request_.requested);

  // The next scan activates the guard, which asks for a new pose.
  node->cloudReceived(scan(cloud, 102));
  assert(node->registration_engine_.cropFailureGuardActive());
  assert(node->reinitialization_request_.requested);
  assert(node->reinitialization_request_.reason == "crop_failure_guard_reinit_requested");
  node->cloudReceived(scan(cloud, 103));
  assert(node->reinitialization_request_.requested);

  // That pose clears both.
  node->initialPoseReceived(pose_at(0.0));
  assert(!node->registration_engine_.cropFailureGuardActive());
  assert(!node->reinitialization_request_.requested);

  node->deactivate();
  node->cleanup();
  rclcpp::shutdown();
  return 0;
}
