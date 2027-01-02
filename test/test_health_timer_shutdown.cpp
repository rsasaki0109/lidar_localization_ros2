// The health timer has its own callback group, so a report can be half done when another
// thread shuts the node down. Teardown must wait for it before the publisher goes away.
#include <lidar_localization/lidar_localization_component.hpp>
#include <atomic>
#include <cassert>
#include <chrono>
#include <memory>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("health_diagnostics_topic", "/diagnostics_health_timer_shutdown")});
  for (int round = 0; round < 20; ++round) {
    auto node = std::make_shared<PCLLocalization>(options);
    node->configure();
    node->activate();
    assert(node->health_pub_);
    std::atomic<bool> stop{false};
    std::atomic<int> reports{0};
    std::thread timer([&] {
      while (!stop) {
        node->health_next_publish_sec_ = 0.0;  // every call publishes
        node->onRuntimeHealthTimer();
        ++reports;
      }
    });
    while (reports < 5) {std::this_thread::yield();}
    node->shutdown();
    assert(!node->health_pub_);
    stop = true;
    timer.join();
  }
  rclcpp::shutdown();
}
