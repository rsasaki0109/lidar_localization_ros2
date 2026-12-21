// End-to-end tests of the EasyNav plugin on a synthetic map: the plugin is initialized on a
// lifecycle node as LocalizerNode would, a scan is put in NavState as SensorsNode would, and the
// pose it writes to "robot_pose" (and map -> odom) is checked against the truth.
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "pcl/io/pcd_io.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_lidar_localization/LidarLocalizer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace
{

using easynav::lidar_localization::LidarLocalizer;

// Exposes the protected cycles, which LocalizerNode runs through internal_update*().
class TestableLocalizer : public LidarLocalizer
{
public:
  using LidarLocalizer::update;
  using LidarLocalizer::update_rt;
};

// A 30 m x 20 m hall (floor at z = 0.41): floor, four walls, and boxes and pillars that pin every direction.
pcl::PointCloud<pcl::PointXYZ> makeScene()
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const float step = 0.1f;
  // Off the 1 m NDT grid: a plane exactly on a voxel boundary splits between two voxels.
  auto add = [&](float x, float y, float z) {
      cloud.push_back(pcl::PointXYZ(x + 0.37f, y + 0.23f, z + 0.41f));
    };
  for (float x = -15; x <= 15; x += step) {
    for (float z = 0; z <= 3; z += step) {
      add(x, -10, z);
      add(x, 10, z);
    }
  }
  for (float y = -10; y <= 10; y += step) {
    for (float z = 0; z <= 3; z += step) {
      add(-15, y, z);
      add(15, y, z);
    }
  }
  for (float x = -15; x <= 15; x += 0.25f) {
    for (float y = -10; y <= 10; y += 0.25f) {
      add(x, y, 0);
    }
  }
  const std::vector<std::array<float, 4>> boxes = {  // x, y, half size, height
    {{4, 3, 0.8f, 1.5f}}, {{-6, -4, 1.0f, 2.0f}}, {{8, -6, 0.5f, 2.5f}}, {{-3, 6, 0.6f, 1.2f}},
    {{0, -7, 1.2f, 0.8f}}, {{-10, 2, 0.4f, 2.8f}}};
  for (const auto & b : boxes) {
    for (float u = -b[2]; u <= b[2]; u += step) {
      for (float z = 0; z <= b[3]; z += step) {
        add(b[0] + u, b[1] - b[2], z);
        add(b[0] + u, b[1] + b[2], z);
        add(b[0] - b[2], b[1] + u, z);
        add(b[0] + b[2], b[1] + u, z);
      }
    }
  }
  return cloud;
}

Eigen::Isometry3d planarPose(double x, double y, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, 0.0);
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

double yawOf(const Eigen::Isometry3d & pose)
{
  const Eigen::Matrix3d r = pose.linear();
  return std::atan2(r(1, 0), r(0, 0));
}

class LidarLocalizerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
    map_dir_ = std::filesystem::temp_directory_path() / "easynav_lidar_localization_test";
    std::filesystem::create_directories(map_dir_);
    scene_ = makeScene();
    pcl::io::savePCDFileBinary((map_dir_ / "map.pcd").string(), scene_);
  }

  static void TearDownTestSuite()
  {
    std::filesystem::remove_all(map_dir_);
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    easynav::RTTFBuffer::removeInstance();
  }

  void TearDown() override
  {
    localizer_.reset();
    node_.reset();
    easynav::RTTFBuffer::removeInstance();
  }

  void makeLocalizer(const std::vector<rclcpp::Parameter> & extra)
  {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("lidarloc.map_path", (map_dir_ / "map.pcd").string()),
      rclcpp::Parameter("lidarloc.registration_method", "NDT_OMP"),
      rclcpp::Parameter("lidarloc.ndt_resolution", 1.0),
      rclcpp::Parameter("lidarloc.voxel_leaf_size", 0.2),
      rclcpp::Parameter("lidarloc.score_threshold", 2.0),
      rclcpp::Parameter("lidarloc.scan_min_range", 0.3),
      rclcpp::Parameter("lidarloc.scan_max_range", 30.0),
    };
    params.insert(params.end(), extra.begin(), extra.end());
    options.parameter_overrides(params);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("localizer_node", options);

    auto * tf = easynav::RTTFBuffer::getInstance(node_->get_clock());
    tf->set_tf_info(easynav::TFInfo{});
    // The lidar 0.6 m above the footprint, yawed 90 degrees.
    Eigen::Isometry3d mount = planarPose(0.2, 0.0, M_PI / 2);
    mount.translation().z() = 0.6;
    mount_ = mount;
    auto msg = tf2::eigenToTransform(mount);
    msg.header.frame_id = "base_footprint";
    msg.child_frame_id = "lidar";
    tf->setTransform(msg, "test", true);

    localizer_ = std::make_shared<TestableLocalizer>();
    localizer_->initialize(node_, "lidarloc");
  }

  void setOdom(const Eigen::Isometry3d & odom_to_base, const rclcpp::Time & stamp)
  {
    auto msg = tf2::eigenToTransform(odom_to_base);
    msg.header.frame_id = "odom";
    msg.header.stamp = stamp;
    msg.child_frame_id = "base_footprint";
    easynav::RTTFBuffer::getInstance()->setTransform(msg, "test", false);
  }

  // The scene as the lidar sees it with the footprint at map_to_base, in NavState.
  void putScan(const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp)
  {
    const Eigen::Isometry3f sensor_from_map = (map_to_base * mount_).inverse().cast<float>();
    auto perception = std::make_shared<easynav::PointPerception>();
    std::mt19937 rng(7);
    std::normal_distribution<float> noise(0.0f, 0.01f);
    for (const auto & pt : scene_) {
      const Eigen::Vector3f p = sensor_from_map * Eigen::Vector3f(pt.x, pt.y, pt.z);
      if (p.norm() < 25.0f) {
        perception->data.push_back(
          pcl::PointXYZ(p.x() + noise(rng), p.y() + noise(rng), p.z() + noise(rng)));
      }
    }
    perception->frame_id = "lidar";
    perception->stamp = stamp;
    perception->valid = true;
    perception->new_data = true;
    nav_state_.set("lidar", perception);
  }

  Eigen::Isometry3d robotPose()
  {
    const auto odom = nav_state_.get<nav_msgs::msg::Odometry>("robot_pose");
    EXPECT_EQ(odom.header.frame_id, "map");
    EXPECT_EQ(odom.child_frame_id, "base_footprint");
    Eigen::Isometry3d pose;
    tf2::fromMsg(odom.pose.pose, pose);
    return pose;
  }

  static inline std::filesystem::path map_dir_;
  static inline pcl::PointCloud<pcl::PointXYZ> scene_;
  Eigen::Isometry3d mount_ {Eigen::Isometry3d::Identity()};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<TestableLocalizer> localizer_;
  easynav::NavState nav_state_;
};

TEST_F(LidarLocalizerTest, WaitsForAnInitialPose)
{
  makeLocalizer({rclcpp::Parameter("lidarloc.use_odom", false)});
  putScan(planarPose(1, 1, 0), rclcpp::Time(1, 0, RCL_ROS_TIME));
  localizer_->update(nav_state_);
  EXPECT_FALSE(localizer_->is_localized());
  EXPECT_FALSE(nav_state_.has("robot_pose"));
}

TEST_F(LidarLocalizerTest, ConvergesFromAnOffsetInitialPoseWithoutOdometry)
{
  const Eigen::Isometry3d truth = planarPose(2.0, 1.0, 0.3);
  makeLocalizer({
      rclcpp::Parameter("lidarloc.use_odom", false),
      rclcpp::Parameter("lidarloc.set_initial_pose", true),
      rclcpp::Parameter("lidarloc.initial_pose_x", 2.4),
      rclcpp::Parameter("lidarloc.initial_pose_y", 0.7),
      rclcpp::Parameter("lidarloc.initial_pose_qz", std::sin(0.25 / 2)),
      rclcpp::Parameter("lidarloc.initial_pose_qw", std::cos(0.25 / 2)),
    });
  // A standing robot: a few scans from the same place, each aligned from the last pose.
  for (int i = 1; i <= 3; ++i) {
    putScan(truth, rclcpp::Time(i, 0, RCL_ROS_TIME));
    localizer_->update(nav_state_);
    ASSERT_TRUE(localizer_->is_localized());
    EXPECT_TRUE(localizer_->last_scan_accepted()) << localizer_->last_status();
  }
  const Eigen::Isometry3d pose = robotPose();
  EXPECT_NEAR(pose.translation().x(), truth.translation().x(), 0.02);
  EXPECT_NEAR(pose.translation().y(), truth.translation().y(), 0.02);
  EXPECT_NEAR(pose.translation().z(), truth.translation().z(), 0.02);
  EXPECT_NEAR(yawOf(pose), 0.3, 0.01);

  // The same scan again is not aligned twice.
  localizer_->update(nav_state_);
  EXPECT_EQ(localizer_->last_status(), "ok");
  EXPECT_NEAR(robotPose().translation().x(), truth.translation().x(), 0.02);
}

TEST_F(LidarLocalizerTest, TracksWithOdometryAndAnchorsMapToOdom)
{
  makeLocalizer({});
  // Odometry starts at its own origin and drifts: it reports 0.9 of the motion.
  const Eigen::Isometry3d start = planarPose(-4.0, -1.0, 0.0);
  rclcpp::Time t(10, 0, RCL_ROS_TIME);
  setOdom(Eigen::Isometry3d::Identity(), t);
  localizer_->set_initial_pose(start, t);

  Eigen::Isometry3d truth = start;
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  for (int i = 1; i <= 20; ++i) {
    const Eigen::Isometry3d step = planarPose(0.3, 0.0, 0.03);
    const Eigen::Isometry3d odom_step = planarPose(0.27, 0.0, 0.027);
    truth = truth * step;
    odom = odom * odom_step;
    t = t + rclcpp::Duration::from_seconds(0.1);
    setOdom(odom, t);
    putScan(truth, t);
    localizer_->update(nav_state_);
    ASSERT_TRUE(localizer_->last_scan_accepted()) << "scan " << i << ": " <<
      localizer_->last_status();
  }
  const Eigen::Isometry3d pose = robotPose();
  EXPECT_NEAR(pose.translation().x(), truth.translation().x(), 0.02);
  EXPECT_NEAR(pose.translation().y(), truth.translation().y(), 0.02);
  EXPECT_NEAR(yawOf(pose), yawOf(truth), 0.01);

  // Between scans the RT cycle moves the pose with odometry and keeps map -> odom.
  odom = odom * planarPose(0.1, 0.0, 0.0);
  setOdom(odom, t + rclcpp::Duration::from_seconds(0.05));
  localizer_->update_rt(nav_state_);
  const Eigen::Isometry3d map_to_odom = tf2::transformToEigen(
    easynav::RTTFBuffer::getInstance()->lookupTransform("map", "odom", tf2::TimePointZero));
  const Eigen::Isometry3d rt_pose = robotPose();
  EXPECT_TRUE(rt_pose.isApprox(map_to_odom * odom, 1e-6));
  EXPECT_NEAR((rt_pose.translation() - pose.translation()).norm(), 0.1, 0.01);
}

TEST_F(LidarLocalizerTest, GlobalLocalizationFindsThePoseWithoutAnInitialPose)
{
  const Eigen::Isometry3d truth = planarPose(-5.0, 3.5, 2.2);
  makeLocalizer({
      rclcpp::Parameter("lidarloc.use_odom", false),
      rclcpp::Parameter("lidarloc.global_localization.enable", true),
      rclcpp::Parameter("lidarloc.global_localization.num_threads", 2),
      rclcpp::Parameter("lidarloc.global_localization.retry_interval_sec", 0.5),
    });
  // The search runs in the background: update() starts it, later calls take its result.
  rclcpp::Time t(1, 0, RCL_ROS_TIME);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (!localizer_->is_localized() && std::chrono::steady_clock::now() < deadline) {
    t = t + rclcpp::Duration::from_seconds(0.1);
    putScan(truth, t);
    localizer_->update(nav_state_);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(localizer_->is_localized()) << localizer_->last_global_reason();
  EXPECT_EQ(localizer_->last_global_reason(), "proposed");
  // Tracking from the pose found: the next scans are accepted on the truth.
  for (int i = 0; i < 3; ++i) {
    t = t + rclcpp::Duration::from_seconds(0.1);
    putScan(truth, t);
    localizer_->update(nav_state_);
    EXPECT_TRUE(localizer_->last_scan_accepted()) << localizer_->last_status();
  }
  const Eigen::Isometry3d pose = robotPose();
  EXPECT_NEAR(pose.translation().x(), truth.translation().x(), 0.05);
  EXPECT_NEAR(pose.translation().y(), truth.translation().y(), 0.05);
  EXPECT_NEAR(yawOf(pose), 2.2, 0.02);
}

TEST_F(LidarLocalizerTest, InitialPoseTopicInAnotherFrameIsIgnored)
{
  makeLocalizer({rclcpp::Parameter("lidarloc.use_odom", false)});
  auto helper = std::make_shared<rclcpp::Node>("initial_pose_publisher");
  auto pub = helper->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10);
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = "odom";
  msg.pose.pose.orientation.w = 1.0;
  for (int i = 0; i < 20; ++i) {  // discovery, then delivery
    pub->publish(msg);
    rclcpp::spin_some(node_->get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  putScan(planarPose(0, 0, 0), rclcpp::Time(1, 0, RCL_ROS_TIME));
  localizer_->update(nav_state_);
  EXPECT_FALSE(localizer_->is_localized());

  msg.header.frame_id = "map";
  msg.pose.pose.position.x = 0.2;
  pub->publish(msg);
  for (int i = 0; i < 20 && !localizer_->is_localized(); ++i) {
    pub->publish(msg);
    rclcpp::spin_some(node_->get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    putScan(planarPose(0, 0, 0), rclcpp::Time(2 + i, 0, RCL_ROS_TIME));
    localizer_->update(nav_state_);
  }
  ASSERT_TRUE(localizer_->is_localized());
  EXPECT_TRUE(localizer_->last_scan_accepted()) << localizer_->last_status();
  EXPECT_NEAR(robotPose().translation().x(), 0.0, 0.02);
}

}  // namespace
