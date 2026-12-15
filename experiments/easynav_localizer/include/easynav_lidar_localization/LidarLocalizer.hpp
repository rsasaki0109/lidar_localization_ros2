#ifndef EASYNAV_LIDAR_LOCALIZATION__LIDARLOCALIZER_HPP_
#define EASYNAV_LIDAR_LOCALIZATION__LIDARLOCALIZER_HPP_

#include <array>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "Eigen/Geometry"

#include "easynav_common/types/NavState.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

struct lidarloc_core;
struct lidarloc_update;
struct lidarloc_global_config;

namespace easynav
{
namespace lidar_localization
{

/**
 * EasyNav localizer: lidar_localization_ros2's scan-to-map registration on a point-cloud map.
 *
 * - update() (non real-time, `<plugin>.freq`): the newest point perception, moved into the
 *   robot footprint frame, goes through lidarloc_localize (lidar_localization_core): the seed
 *   from odometry, the registration, the retry from the last pose and the measurement gate.
 *   An accepted scan moves map -> odom.
 * - update_rt() (real time, `<plugin>.rt_freq`): the pose between scans, map -> odom composed
 *   with the latest odom -> footprint, written to "robot_pose" and broadcast as map -> odom.
 *
 * The map is a PCD or PLY file the plugin loads itself (`<plugin>.map_path`): EasyNav has no
 * point-cloud maps manager.
 */
class LidarLocalizer : public LocalizerMethodBase
{
public:
  LidarLocalizer();
  ~LidarLocalizer() override;

  void on_initialize() override;

  /// Whether a pose is being tracked (an initial pose was given).
  bool is_localized() const;
  /// Whether a global localization search is running.
  bool is_searching() const;
  /// The last global localization search's reason ("proposed", "ambiguous", ...); empty before.
  std::string last_global_reason() const;
  /// The last scan's update: accepted or not, and its status ("ok", "...rejected").
  bool last_scan_accepted() const;
  std::string last_status() const;
  /// map -> robot footprint frame as of the last update() or update_rt().
  Eigen::Isometry3d current_pose() const;

  /// Starts (or restarts) tracking at a pose of the robot footprint in the map frame.
  void set_initial_pose(const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp);

protected:
  void update_rt(NavState & nav_state) override;
  void update(NavState & nav_state) override;
  void on_last_known_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & pose) override;

private:
  struct ScanInput
  {
    std::vector<float> xyz;
    rclcpp::Time stamp;
    std::string frame_id;
  };

  void declare_and_read_parameters();
  bool load_map(const std::string & path);
  std::optional<ScanInput> take_new_scan(const NavState & nav_state);
  std::optional<Eigen::Isometry3d> lookup(
    const std::string & target, const std::string & source, const rclcpp::Time & stamp) const;
  nav_msgs::msg::Odometry make_robot_pose(
    const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp) const;
  void publish_alignment_status(const ::lidarloc_update & result, const rclcpp::Time & stamp);
  void broadcast_map_to_odom(const Eigen::Isometry3d & map_to_odom, const rclcpp::Time & stamp);
  void initial_pose_callback(geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg);
  void apply_pending_initial_pose();
  /// Without a pose: starts a search on the scan, or takes a finished one's result.
  void global_localization_step(const ScanInput * scan);

  struct GlobalSearchResult
  {
    bool found {false};
    std::string reason;
    Eigen::Isometry3d pose {Eigen::Isometry3d::Identity()};
    rclcpp::Time stamp;
    double fitness {0.0};
    double total_ms {0.0};
  };

  struct CoreDeleter
  {
    void operator()(lidarloc_core * core) const;
  };
  std::unique_ptr<lidarloc_core, CoreDeleter> core_;

  // Parameters
  std::string sensor_;
  std::string base_frame_;
  bool use_odom_ {true};
  bool publish_tf_ {true};
  double transform_tolerance_ {0.1};
  double scan_min_range_ {1.0};
  double scan_max_range_ {100.0};
  std::array<double, 6> pose_covariance_diagonal_ {0.05, 0.05, 0.05, 0.01, 0.01, 0.01};
  bool global_localization_ {false};
  double global_retry_interval_sec_ {2.0};
  std::shared_ptr<lidarloc_global_config> global_config_;

  // Tracking state, shared by update() and update_rt()
  mutable std::mutex state_mutex_;
  bool localized_ {false};
  bool have_odom_anchor_ {false};
  Eigen::Isometry3d map_to_odom_ {Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d map_to_base_ {Eigen::Isometry3d::Identity()};
  rclcpp::Time pose_stamp_;
  bool last_accepted_ {false};
  std::string last_status_;

  // update() only. In nanoseconds: perceptions may carry another clock type than a default
  // rclcpp::Time, which rclcpp refuses to compare.
  int64_t last_scan_ns_ {0};

  // The global search, on its own thread: the core is not touched elsewhere meanwhile.
  std::future<GlobalSearchResult> global_search_;
  int64_t last_global_attempt_ns_ {0};
  std::string last_global_reason_;

  // From /initialpose, applied by update() (the core is not thread-safe)
  std::mutex pending_mutex_;
  std::optional<std::pair<Eigen::Isometry3d, rclcpp::Time>> pending_initial_pose_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr alignment_status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_sub_;
};

}  // namespace lidar_localization
}  // namespace easynav

#endif  // EASYNAV_LIDAR_LOCALIZATION__LIDARLOCALIZER_HPP_
