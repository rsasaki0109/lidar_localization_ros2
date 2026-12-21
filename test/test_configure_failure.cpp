// A registration setting the engine refuses fails the configure transition: the process
// goes on, nothing is subscribed, and configure works once the setting is corrected.
#undef NDEBUG
#include <lidar_localization/lidar_localization_component.hpp>

#include <lifecycle_msgs/msg/state.hpp>

#include <cassert>
#include <memory>
#include <string>

using lifecycle_msgs::msg::State;

namespace
{

void checkRefused(const std::string & parameter, const std::string & bad, const std::string & good)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter(parameter, bad)});
  auto node = std::make_shared<PCLLocalization>(options);
  for (int attempt = 0; attempt < 2; ++attempt) {
    assert(node->configure().id() == State::PRIMARY_STATE_UNCONFIGURED);
    assert(node->count_subscribers("cloud") == 0);
  }
  node->set_parameter(rclcpp::Parameter(parameter, good));
  assert(node->configure().id() == State::PRIMARY_STATE_INACTIVE);

  // The same after a cleanup.
  assert(node->cleanup().id() == State::PRIMARY_STATE_UNCONFIGURED);
  node->set_parameter(rclcpp::Parameter(parameter, bad));
  assert(node->configure().id() == State::PRIMARY_STATE_UNCONFIGURED);
  node->set_parameter(rclcpp::Parameter(parameter, good));
  assert(node->configure().id() == State::PRIMARY_STATE_INACTIVE);
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  checkRefused("registration_method", "NDT_OPM", "NDT_OMP");
  checkRefused("ndt_neighbor_search_method", "DIRECT5", "DIRECT7");
#ifndef LIDAR_LOCALIZATION_HAVE_SMALL_GICP
  checkRefused("registration_method", "SMALL_GICP", "NDT_OMP");
#endif
  rclcpp::shutdown();
  return 0;
}
