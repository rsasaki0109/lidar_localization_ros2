#ifndef LIDAR_LOCALIZATION_TRANSFORM_LISTENER_COMPAT_HPP_
#define LIDAR_LOCALIZATION_TRANSFORM_LISTENER_COMPAT_HPP_

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <sstream>
#include <thread>

#include <rclcpp/rclcpp.hpp>

namespace lidar_localization
{

// Foxy's tf2_ros::TransformListener(buffer) destroys its internal node before it
// stops the thread spinning that node, and can cancel the spin before it starts:
// a node constructed and destroyed repeatedly then crashes in a parameter-event
// callback or hangs on join a few percent of the time. This listener owns the
// same kind of internal node and stops its thread before anything is destroyed.
// Jazzy's class (rclcpp 28) still hangs on join when it is destroyed before
// its thread enters spin(): spin() discards a cancel() issued before it starts
// (ros2/rclcpp#3172, fixed in Rolling only). The stop flag here is checked before
// every spin_once, so it is never lost; the class is therefore used on every distro.
class TransformListener
{
public:
  explicit TransformListener(tf2_ros::Buffer & buffer)
  : node_(makeNode(this)), listener_(buffer, node_, false)
  {
    executor_.add_node(node_);
    thread_ = std::thread([this]() {
        while (!stop_.load() && rclcpp::ok()) {
          executor_.spin_once(std::chrono::milliseconds(100));
        }
      });
    buffer.setUsingDedicatedThread(true);
  }

  ~TransformListener()
  {
    stop_.store(true);
    thread_.join();
    executor_.remove_node(node_);
  }

  TransformListener(const TransformListener &) = delete;
  TransformListener & operator=(const TransformListener &) = delete;

private:
  static rclcpp::Node::SharedPtr makeNode(const void * owner)
  {
    std::ostringstream name;
    name << "transform_listener_impl_" << std::hex << reinterpret_cast<std::uintptr_t>(owner);
    // A local __node remap, as tf2_ros uses: a launch's global one (Node(name=...))
    // would otherwise give this node the localizer's name.
    return rclcpp::Node::make_shared(
      name.str(),
      rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false)
      .arguments({"--ros-args", "-r", "__node:=" + name.str()}));
  }

  rclcpp::Node::SharedPtr node_;
  tf2_ros::TransformListener listener_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_TRANSFORM_LISTENER_COMPAT_HPP_
