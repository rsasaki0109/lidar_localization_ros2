// A TransformListener destroyed right after its construction must return.
// tf2_ros's own listener cancels its executor and joins its spin thread in the destructor,
// and on Jazzy (rclcpp 28) a cancel() issued before that thread enters spin() is lost:
// spin() sets its flag back and waits forever (ros2/rclcpp#3172, fixed in Rolling only).
// With every thread on one CPU the destructor nearly always runs first, so with
// tf2_ros's listener this test hangs until the CTest timeout instead of a few percent
// of node teardowns hanging elsewhere.
#include <lidar_localization/transform_listener_compat.hpp>

#include <sched.h>

#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  cpu_set_t one_cpu;
  CPU_ZERO(&one_cpu);
  CPU_SET(sched_getcpu(), &one_cpu);
  // Before rclcpp::init, so every thread the listener starts inherits the one CPU.
  sched_setaffinity(0, sizeof(one_cpu), &one_cpu);

  rclcpp::init(argc, argv);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  for (int i = 0; i < 20; ++i) {
    tf2_ros::Buffer buffer(clock);
    lidar_localization::TransformListener listener(buffer);
  }
  rclcpp::shutdown();
  return 0;
}
