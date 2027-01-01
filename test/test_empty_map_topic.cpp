// A cloud without points on the map topic must not replace the map.
#include <lidar_localization/lidar_localization_component.hpp>
#include <cassert>
#include <limits>
#include <memory>

namespace
{
sensor_msgs::msg::PointCloud2::SharedPtr message(const pcl::PointCloud<pcl::PointXYZI> & cloud)
{
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "map";
  return msg;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  pcl::PointCloud<pcl::PointXYZI> map, empty, not_finite;
  // NDT needs 6 points per cell; PCL 1.12 crashes on a map without any usable cell.
  for (int i = 0; i < 1600; ++i) {
    pcl::PointXYZI point;
    point.x = 0.25f * (i % 40);
    point.y = 0.25f * (i / 40);
    point.z = (i % 5 == 0) ? 1.0f : 0.0f;
    map.push_back(point);
  }
  pcl::PointXYZI point;
  point.x = point.y = point.z = std::numeric_limits<float>::quiet_NaN();
  not_finite.push_back(point);

  auto node = std::make_shared<PCLLocalization>(rclcpp::NodeOptions());
  node->configure();
  node->activate();
  for (const auto & cloud : {empty, not_finite}) {
    node->mapReceived(message(cloud));
    assert(!node->map_received_);
  }
  node->mapReceived(message(map));
  assert(node->map_received_);
  const auto target = node->registration_engine_.registration()->getInputTarget();
  assert(target && !target->empty());
  for (const auto & cloud : {empty, not_finite}) {
    node->mapReceived(message(cloud));
    assert(node->registration_engine_.registration()->getInputTarget() == target);
  }
  node->deactivate();
  node->cleanup();
  rclcpp::shutdown();
}
