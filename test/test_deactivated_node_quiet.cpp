// A deactivated node must not register scans, accept /initialpose or broadcast
// map -> odom. Its subscriptions and pose timer are created in on_configure and
// keep firing after on_deactivate, so they have to check the lifecycle state.
#include <lidar_localization/lidar_localization_component.hpp>
#include <cassert>
#include <chrono>
#include <memory>
#include <thread>

#include <tf2_ros/qos.hpp>

namespace
{
// Frame names no other test uses: tests that run in parallel (ctest -j) share /tf,
// and their own map -> odom must not count here.
const char kMap[] = "map_deactivated_node_quiet";
const char kOdom[] = "odom_deactivated_node_quiet";
int g_map_to_odom = 0;

void drain(const rclcpp::Node::SharedPtr & listener)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped> pose_at(
  const std::string & frame, double x)
{
  auto pose = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
  pose->header.frame_id = frame;
  pose->header.stamp.sec = 1;
  pose->pose.pose.orientation.w = 1;
  pose->pose.pose.position.x = x;
  return pose;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto listener = std::make_shared<rclcpp::Node>("deactivated_node_quiet_listener");
  auto sub = listener->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", tf2_ros::DynamicListenerQoS(),
    [](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
      for (const auto & t : msg->transforms) {
        if (t.header.frame_id == kMap && t.child_frame_id == kOdom) {++g_map_to_odom;}
      }
    });

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("enable_map_odom_tf", true),
    rclcpp::Parameter("use_odom_tf_prediction", true),
    rclcpp::Parameter("enable_timer_publishing", true),
    rclcpp::Parameter("global_frame_id", kMap),
    rclcpp::Parameter("odom_frame_id", kOdom)});
  auto node = std::make_shared<PCLLocalization>(options);
  node->configure();
  node->activate();
  node->tfbuffer_.setUsingDedicatedThread(true);
  geometry_msgs::msg::TransformStamped odom_to_base;
  odom_to_base.header.frame_id = node->odom_frame_id_;
  odom_to_base.child_frame_id = node->base_frame_id_;
  odom_to_base.header.stamp.sec = 1;
  odom_to_base.transform.rotation.w = 1;
  assert(node->tfbuffer_.setTransform(odom_to_base, "fixture", true));
  const auto wait_end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (listener->count_publishers("/tf") < 1 && std::chrono::steady_clock::now() < wait_end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Active: /initialpose is accepted and map -> odom is broadcast.
  node->initialPoseReceived(pose_at(node->global_frame_id_, 1.0));
  drain(listener);
  assert(node->currentPoseMatrix()(0, 3) == 1.0f);
  assert(g_map_to_odom > 0);

  // Inactive: the same callbacks change nothing and broadcast nothing.
  node->deactivate();
  drain(listener);
  g_map_to_odom = 0;
  node->initialPoseReceived(pose_at(node->global_frame_id_, 5.0));
  node->timerPublishPose();
  drain(listener);
  assert(node->currentPoseMatrix()(0, 3) == 1.0f);
  assert(g_map_to_odom == 0);

  // Active again: accepted again.
  node->activate();
  node->initialPoseReceived(pose_at(node->global_frame_id_, 5.0));
  drain(listener);
  assert(node->currentPoseMatrix()(0, 3) == 5.0f);
  assert(g_map_to_odom > 0);

  node->deactivate();
  node->cleanup();
  rclcpp::shutdown();
  return 0;
}
