// With map_odom_tf_timer_only (and enable_timer_publishing) the pose timer is the only
// writer of map -> odom on /tf, and it re-stamps the accepted edge instead of composing
// the last scan's pose with odom at now().
#include <lidar_localization/lidar_localization_component.hpp>
#include <cassert>
#include <chrono>
#include <cmath>
#include <vector>

#include <tf2_ros/qos.hpp>

namespace
{
// Frame names no other test uses: tests that run in parallel (ctest -j) share /tf,
// and their own map -> odom must not count here.
const char kMap[] = "map_timer_only";
const char kOdom[] = "odom_timer_only";
std::vector<geometry_msgs::msg::TransformStamped> g_received;

void drain(const rclcpp::Node::SharedPtr & listener)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

void exercise(
  bool timer_only, bool timer_on, const rclcpp::Node::SharedPtr & listener,
  double lead_s = 0.0)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("enable_map_odom_tf", true),
    rclcpp::Parameter("use_odom_tf_prediction", true),
    rclcpp::Parameter("enable_timer_publishing", timer_on),
    rclcpp::Parameter("map_odom_tf_timer_only", timer_only),
    rclcpp::Parameter("map_odom_tf_lead_s", lead_s),
    rclcpp::Parameter("global_frame_id", kMap),
    rclcpp::Parameter("odom_frame_id", kOdom)});
  PCLLocalization node(options);
  node.configure();
  node.pose_pub_->on_activate();
  // The callbacks are ignored while inactive; this fixture skips on_activate
  // (no map to load), so mark the node active the way on_activate does.
  node.is_active_.store(true, std::memory_order_release);
  node.tfbuffer_.setUsingDedicatedThread(true);
  const auto wait_end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (listener->count_publishers("/tf") < 1 && std::chrono::steady_clock::now() < wait_end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  drain(listener);
  g_received.clear();

  // Robot at odom x = 0 at t = 1 s, then x = 5 m a moment after now().
  geometry_msgs::msg::TransformStamped odom;
  odom.header.frame_id = node.odom_frame_id_;
  odom.child_frame_id = node.base_frame_id_;
  odom.header.stamp.sec = 1;
  odom.transform.rotation.w = 1;
  assert(node.tfbuffer_.setTransform(odom, "fixture", false));

  // Accepted pose at t = 1 s: map x = 1, so map -> odom x = 1.
  auto pose = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
  pose->header.frame_id = node.global_frame_id_;
  pose->header.stamp.sec = 1;
  pose->pose.pose.orientation.w = 1;
  pose->pose.pose.position.x = 1;
  node.initialPoseReceived(pose);
  assert(node.has_last_good_map_to_odom_);
  drain(listener);
  const bool owned = timer_only && timer_on;
  assert(g_received.size() == (owned ? 0u : 1u));   // scan-path write
  g_received.clear();

  // Frozen rebroadcast on an admitted scan: also a scan-path write.
  builtin_interfaces::msg::Time scan_stamp;
  scan_stamp.sec = 1;
  scan_stamp.nanosec = 500000000;
  node.republishFrozenMapToOdomTransform(scan_stamp);
  drain(listener);
  assert(g_received.size() == (owned ? 0u : 1u));
  g_received.clear();

  if (timer_on) {
    // Two samples around now(): Foxy's tf2 drops the t = 1 s one (older than its
    // 10 s cache), and a single sample cannot be interpolated at now().
    odom.transform.translation.x = 5.0;
    odom.header.stamp = rclcpp::Time(node.now().nanoseconds() - 1000000000LL, RCL_ROS_TIME);
    assert(node.tfbuffer_.setTransform(odom, "fixture", false));
    odom.header.stamp = rclcpp::Time(node.now().nanoseconds() + 1000000000LL, RCL_ROS_TIME);
    assert(node.tfbuffer_.setTransform(odom, "fixture", false));
    // The node's own listener has received its map -> odom, stamped at most 1.5 s.
    // Foxy's tf2 bounds an odom -> base_link lookup at now() by that edge too
    // ("extrapolation into the future"), so give it a sample after now() as well.
    // It does not change the odom -> base_link the timer composes with.
    geometry_msgs::msg::TransformStamped map_to_odom_sample;
    map_to_odom_sample.header.frame_id = node.global_frame_id_;
    map_to_odom_sample.child_frame_id = node.odom_frame_id_;
    map_to_odom_sample.transform.translation.x = 1.0;
    map_to_odom_sample.transform.rotation.w = 1;
    map_to_odom_sample.header.stamp =
      rclcpp::Time(node.now().nanoseconds() - 1000000000LL, RCL_ROS_TIME);
    assert(node.tfbuffer_.setTransform(map_to_odom_sample, "fixture", false));
    map_to_odom_sample.header.stamp = odom.header.stamp;
    assert(node.tfbuffer_.setTransform(map_to_odom_sample, "fixture", false));
    const rclcpp::Time before = node.now();
    node.timerPublishPose();
    const rclcpp::Time after = node.now();
    drain(listener);
    assert(g_received.size() == 1u);
    const auto & edge = g_received.front();
    // Timer-only mode stamps the edge lead_s ahead; otherwise the scan path writes the
    // same edge with scan stamps, so the timer must not lead it.
    const int64_t lead_ns = timer_only ? static_cast<int64_t>(lead_s * 1e9) : 0;
    const int64_t stamp_ns = rclcpp::Time(edge.header.stamp, RCL_ROS_TIME).nanoseconds();
    assert(stamp_ns >= before.nanoseconds() + lead_ns);
    assert(stamp_ns <= after.nanoseconds() + lead_ns);
    if (timer_only) {
      // The accepted map -> odom, re-stamped: map -> base_link = 1 + 5 follows the odometry.
      assert(std::abs(edge.transform.translation.x - 1.0) < 1e-6);
    } else {
      // Without the flag: last pose x odom(now)^-1 = 1 - 5, which holds the robot at its
      // last accepted pose in the map while it drives on.
      assert(std::abs(edge.transform.translation.x + 4.0) < 0.05);
    }
    g_received.clear();

    // No accepted anchor: timer-only mode must not invent an edge.
    if (timer_only) {
      node.has_last_good_map_to_odom_ = false;
      node.timerPublishPose();
      drain(listener);
      assert(g_received.empty());
    }
  }
  node.pose_pub_->on_deactivate();
  node.cleanup();
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto listener = std::make_shared<rclcpp::Node>("test_map_odom_tf_listener");
  auto sub = listener->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", tf2_ros::DynamicListenerQoS(),
    [](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
      for (const auto & t : msg->transforms) {
        if (t.header.frame_id == kMap && t.child_frame_id == kOdom) {
          g_received.push_back(t);
        }
      }
    });
  exercise(false, true, listener);    // default: the timer composes, documents why the flag exists
  exercise(true, true, listener);     // timer-only
  exercise(true, false, listener);    // no timer: the scan path must keep writing, or nothing would
  exercise(true, true, listener, 0.1);   // timer-only with a lead: the timer's stamp leads now()
  exercise(false, true, listener, 0.1);  // lead without timer-only: ignored, stamps stay now()
  rclcpp::shutdown();
  return 0;
}
