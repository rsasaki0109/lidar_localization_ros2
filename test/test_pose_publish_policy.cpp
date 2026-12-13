#include "lidar_localization/pose_publish_policy.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <string>

namespace ll = lidar_localization;

builtin_interfaces::msg::Time stamp(int32_t sec, uint32_t nanosec = 0)
{
  builtin_interfaces::msg::Time time;
  time.sec = sec;
  time.nanosec = nanosec;
  return time;
}

geometry_msgs::msg::Pose pose_xyz(double x, double y, double z)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

bool near(double lhs, double rhs)
{
  return std::abs(lhs - rhs) < 1.0e-9;
}

void test_accepted_pose_publication_policy()
{
  assert(ll::shouldPublishAcceptedPoseImmediately(false, false));
  assert(ll::shouldPublishAcceptedPoseImmediately(false, true));
  assert(!ll::shouldPublishAcceptedPoseImmediately(true, false));
  assert(ll::shouldPublishAcceptedPoseImmediately(true, true));
}

void test_constant_body_motion_extrapolation()
{
  geometry_msgs::msg::TransformStamped previous;
  previous.header.stamp = stamp(1);
  previous.header.frame_id = "odom";
  previous.child_frame_id = "base_link";
  previous.transform.rotation.w = 1.0;

  geometry_msgs::msg::TransformStamped latest = previous;
  latest.header.stamp = stamp(2);
  latest.transform.translation.x = 2.0;

  const auto predicted = ll::extrapolateTransformConstantBodyMotion(
    previous, latest, stamp(3), 2.0);
  assert(predicted.has_value());
  assert(predicted->header.stamp.sec == 3);
  assert(near(predicted->transform.translation.x, 4.0));

  const auto too_far = ll::extrapolateTransformConstantBodyMotion(
    previous, latest, stamp(5), 2.0);
  assert(!too_far.has_value());
}

void test_pose_from_matrix()
{
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix(0, 3) = 1.0f;
  matrix(1, 3) = 2.0f;
  matrix(2, 3) = 3.0f;

  const auto pose = ll::poseFromMatrix(matrix);
  assert(near(pose.position.x, 1.0));
  assert(near(pose.position.y, 2.0));
  assert(near(pose.position.z, 3.0));
  assert(near(pose.orientation.w, 1.0));
}

void test_pose_stamped_and_path_append()
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  const auto pose = pose_xyz(1.0, 2.0, 3.0);
  const auto pose_stamped = ll::makePoseStamped(stamp(10, 20), "map", pose);

  assert(pose_stamped.header.stamp.sec == 10);
  assert(pose_stamped.header.stamp.nanosec == 20);
  assert(pose_stamped.header.frame_id == "map");
  assert(near(pose_stamped.pose.position.y, 2.0));

  ll::appendPoseToPath(path, pose_stamped);
  assert(path.poses.size() == 1);
  assert(path.poses[0].header.stamp.sec == 10);
}

void test_path_append_is_bounded_by_default()
{
  nav_msgs::msg::Path path;
  const std::size_t appended = ll::kDefaultPathMaxPoses + 32;
  for (std::size_t i = 0; i < appended; ++i) {
    ll::appendPoseToPath(
      path,
      ll::makePoseStamped(stamp(static_cast<int32_t>(i)), "map", pose_xyz(0.0, 0.0, 0.0)));
  }

  assert(path.poses.size() == ll::kDefaultPathMaxPoses);
  assert(path.poses.back().header.stamp.sec == static_cast<int32_t>(appended - 1));
}

void test_path_append_zero_bound_keeps_full_history()
{
  nav_msgs::msg::Path path;
  for (int32_t i = 0; i < 64; ++i) {
    ll::appendPoseToPath(path, ll::makePoseStamped(stamp(i), "map", pose_xyz(i, 0.0, 0.0)), 0);
  }

  assert(path.poses.size() == 64);
  assert(path.poses.front().header.stamp.sec == 0);
  assert(path.poses.back().header.stamp.sec == 63);
}

void test_normalize_path_max_poses()
{
  const auto kept = ll::normalizePathMaxPoses(500, ll::kDefaultPathMaxPoses);
  assert(kept.value == 500);
  assert(!kept.was_adjusted);

  const auto unbounded = ll::normalizePathMaxPoses(0, ll::kDefaultPathMaxPoses);
  assert(unbounded.value == 0);
  assert(!unbounded.was_adjusted);

  const auto negative = ll::normalizePathMaxPoses(-1, ll::kDefaultPathMaxPoses);
  assert(negative.value == ll::kDefaultPathMaxPoses);
  assert(negative.was_adjusted);
}

void test_path_append_keeps_newest_poses_within_bound()
{
  nav_msgs::msg::Path path;
  const std::size_t max_poses = 8;
  for (int32_t i = 0; i < 64; ++i) {
    ll::appendPoseToPath(
      path, ll::makePoseStamped(stamp(i), "map", pose_xyz(i, 0.0, 0.0)), max_poses);
    assert(path.poses.size() <= max_poses);
  }

  // The bound keeps the newest samples and drops the oldest ones.
  assert(path.poses.size() == max_poses);
  assert(path.poses.front().header.stamp.sec == 56);
  assert(path.poses.back().header.stamp.sec == 63);
  assert(near(path.poses.back().pose.position.x, 63.0));
}

void test_path_append_bound_larger_than_history_keeps_all()
{
  nav_msgs::msg::Path path;
  for (int32_t i = 0; i < 3; ++i) {
    ll::appendPoseToPath(path, ll::makePoseStamped(stamp(i), "map", pose_xyz(i, 0.0, 0.0)), 10);
  }

  assert(path.poses.size() == 3);
  assert(path.poses.front().header.stamp.sec == 0);
}

void test_lead_stamp()
{
  const auto same = ll::leadStamp(stamp(5, 950000000), 0.0);
  assert(same.sec == 5 && same.nanosec == 950000000);
  // The lead carries into the seconds.
  const auto led = ll::leadStamp(stamp(5, 950000000), 0.1);
  assert(led.sec == 6 && led.nanosec == 50000000);
}

void test_stamp_pose_with_covariance()
{
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp.sec = 1;
  pose.pose.pose = pose_xyz(1.0, 2.0, 3.0);

  const auto stamped = ll::stampPoseWithCovariance(pose, stamp(5));
  assert(stamped.header.frame_id == "map");
  assert(stamped.header.stamp.sec == 5);
  assert(near(stamped.pose.pose.position.x, 1.0));
}

void test_map_to_base_transform()
{
  const auto transform = ll::makeMapToBaseTransform(
    stamp(2), "map", "base_link", pose_xyz(4.0, 5.0, 6.0));

  assert(transform.header.stamp.sec == 2);
  assert(transform.header.frame_id == "map");
  assert(transform.child_frame_id == "base_link");
  assert(near(transform.transform.translation.x, 4.0));
  assert(near(transform.transform.rotation.w, 1.0));
}

void test_compose_map_to_odom_transform()
{
  const auto map_to_base = ll::makeMapToBaseTransform(
    stamp(3), "map", "base_link", pose_xyz(10.0, 0.0, 0.0));
  const auto odom_to_base = ll::makeMapToBaseTransform(
    stamp(3), "odom", "base_link", pose_xyz(4.0, 0.0, 0.0));

  const auto map_to_odom = ll::composeMapToOdomTransform(
    stamp(3), "map", "odom", map_to_base, odom_to_base);
  assert(map_to_odom.header.frame_id == "map");
  assert(map_to_odom.child_frame_id == "odom");
  assert(near(map_to_odom.transform.translation.x, 6.0));
  assert(near(map_to_odom.transform.rotation.w, 1.0));
}

void test_level_map_to_odom_keeps_only_yaw()
{
  // The registration came out tilted 10 deg in roll; odometry is level.
  geometry_msgs::msg::Pose tilted = pose_xyz(10.0, 2.0, 1.0);
  tf2::Quaternion q;
  q.setRPY(0.17, 0.0, 0.5);
  tilted.orientation = tf2::toMsg(q);
  const auto map_to_base = ll::makeMapToBaseTransform(stamp(3), "map", "base_link", tilted);
  const auto odom_to_base = ll::makeMapToBaseTransform(
    stamp(3), "odom", "base_link", pose_xyz(4.0, 1.0, 0.5));

  const auto leveled = ll::composeMapToOdomTransform(
    stamp(3), "map", "odom", map_to_base, odom_to_base, true);
  tf2::Quaternion r;
  tf2::fromMsg(leveled.transform.rotation, r);
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(r).getRPY(roll, pitch, yaw);
  assert(near(roll, 0.0) && near(pitch, 0.0) && near(yaw, 0.5));

  // The base position at this stamp is unchanged.
  tf2::Transform m2o, o2b;
  tf2::fromMsg(leveled.transform, m2o);
  tf2::fromMsg(odom_to_base.transform, o2b);
  const tf2::Vector3 base = (m2o * o2b).getOrigin();
  assert(near(base.x(), 10.0) && near(base.y(), 2.0) && near(base.z(), 1.0));

  // Without `level` the tilt is kept.
  const auto raw = ll::composeMapToOdomTransform(stamp(3), "map", "odom", map_to_base, odom_to_base);
  tf2::fromMsg(raw.transform.rotation, r);
  tf2::Matrix3x3(r).getRPY(roll, pitch, yaw);
  assert(near(roll, 0.17));
}

void test_level_map_to_odom_tf_only_keeps_tilt_in_the_anchor()
{
  // A registration on a ramp: pitch 0.15 rad; a planar odometry reports level.
  geometry_msgs::msg::Pose on_ramp = pose_xyz(10.0, 2.0, 1.0);
  tf2::Quaternion q;
  q.setRPY(0.0, 0.15, 0.5);
  on_ramp.orientation = tf2::toMsg(q);
  const auto map_to_base = ll::makeMapToBaseTransform(stamp(3), "map", "base_link", on_ramp);
  const auto odom_to_base = ll::makeMapToBaseTransform(
    stamp(3), "odom", "base_link", pose_xyz(4.0, 1.0, 0.0));

  const auto pitch_of = [](const geometry_msgs::msg::TransformStamped & t) {
      tf2::Quaternion r;
      tf2::fromMsg(t.transform.rotation, r);
      double roll = 0.0, pitch = 0.0, yaw = 0.0;
      tf2::Matrix3x3(r).getRPY(roll, pitch, yaw);
      return pitch;
    };
  const auto base_of = [&](const geometry_msgs::msg::TransformStamped & t) {
      tf2::Transform m2o, o2b;
      tf2::fromMsg(t.transform, m2o);
      tf2::fromMsg(odom_to_base.transform, o2b);
      return m2o * o2b;
    };

  const auto split = ll::composeMapToOdomEdges(
    stamp(3), "map", "odom", map_to_base, odom_to_base, true, true);
  assert(near(pitch_of(split.tf), 0.0));
  assert(near(pitch_of(split.anchor), 0.15));
  // The anchor reproduces the registered pose, attitude included: the seed is tilted.
  const tf2::Transform seeded = base_of(split.anchor);
  assert(near(seeded.getOrigin().x(), 10.0) && near(seeded.getOrigin().z(), 1.0));
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(seeded.getRotation()).getRPY(roll, pitch, yaw);
  assert(near(pitch, 0.15) && near(yaw, 0.5));
  // Both forms place the base at the same position at this stamp.
  const tf2::Vector3 levelled_base = base_of(split.tf).getOrigin();
  assert(near(levelled_base.x(), 10.0) && near(levelled_base.y(), 2.0));
  assert(near(levelled_base.z(), 1.0));
  assert(split.anchor.header.frame_id == "map" && split.anchor.child_frame_id == "odom");

  // Without tf_only the anchor is the levelled edge, as before.
  const auto levelled = ll::composeMapToOdomEdges(
    stamp(3), "map", "odom", map_to_base, odom_to_base, true, false);
  assert(near(pitch_of(levelled.anchor), 0.0));
  assert(near(pitch_of(levelled.tf), 0.0));
  // tf_only without level changes nothing: both keep the tilt.
  const auto raw = ll::composeMapToOdomEdges(
    stamp(3), "map", "odom", map_to_base, odom_to_base, false, true);
  assert(near(pitch_of(raw.tf), 0.15) && near(pitch_of(raw.anchor), 0.15));
}

void test_odom_continuity_detects_a_front_end_restart()
{
  using V = ll::OdomContinuityVerdict;
  ll::OdomDiscontinuityParams params;
  params.min_jump_m = 0.5;
  params.max_speed_mps = 3.0;
  const ll::OdomContinuitySample far{10.0, Eigen::Vector3d(40.0, -12.0, 0.5)};

  // The first sample is the reference.
  assert(ll::checkOdomContinuity(params, std::nullopt, far) == V::kContinuous);
  // Normal motion: 0.2 m in 0.1 s.
  assert(
    ll::checkOdomContinuity(
      params, far, {10.1, Eigen::Vector3d(40.2, -12.0, 0.5)}) == V::kContinuous);
  // A respawned front end starts again near identity 2 s later: 42 m.
  assert(
    ll::checkOdomContinuity(
      params, far, {12.0, Eigen::Vector3d(0.01, 0.0, 0.0)}) == V::kDiscontinuity);
  // A long pause explains the same distance at max_speed (42 m in 20 s < 60 m).
  assert(
    ll::checkOdomContinuity(
      params, far, {30.0, Eigen::Vector3d(0.01, 0.0, 0.0)}) == V::kContinuous);
  // Jumps below min_jump_m never count, however fast.
  assert(
    ll::checkOdomContinuity(
      params, far, {10.01, Eigen::Vector3d(40.4, -12.0, 0.5)}) == V::kContinuous);
  // Out-of-order or repeated samples are ignored.
  assert(
    ll::checkOdomContinuity(
      params, far, {10.0, Eigen::Vector3d::Zero()}) == V::kNotNewer);
  assert(
    ll::checkOdomContinuity(
      params, far, {9.5, Eigen::Vector3d::Zero()}) == V::kNotNewer);
  // Off by default.
  assert(
    ll::checkOdomContinuity(
      ll::OdomDiscontinuityParams{}, far, {12.0, Eigen::Vector3d::Zero()}) == V::kContinuous);
}

void test_odom_restart_near_origin()
{
  using V = ll::OdomContinuityVerdict;
  const double deg = M_PI / 180.0;
  ll::OdomDiscontinuityParams params;  // the jump check as shipped
  params.min_jump_m = 0.5;
  params.max_speed_mps = 3.0;
  ll::OdomDiscontinuityParams with_rule = params;
  with_rule.restart_min_gap_s = 1.0;  // the other restart_* defaults are the measured values

  // The two restarts the jump check missed in the #384 replays (recorded odom -> base_link).
  // Indoor: last sample (-0.30, 0.29, -58 deg), back at the identity 2.22 s later.
  const ll::OdomContinuitySample indoor_prev{
    100.0, Eigen::Vector3d(-0.30, 0.29, 0.0), -58 * deg};
  const ll::OdomContinuitySample indoor_new{102.22, Eigen::Vector3d::Zero(), 0.0};
  assert(ll::checkOdomContinuity(params, indoor_prev, indoor_new) == V::kContinuous);
  assert(
    ll::checkOdomContinuity(with_rule, indoor_prev, indoor_new) == V::kRestartNearOrigin);

  // Outdoor: last sample (-1.45, -0.37, -160 deg), back at (1.06, 0.00, -1 deg) 3.90 s later.
  const ll::OdomContinuitySample outdoor_prev{
    200.0, Eigen::Vector3d(-1.45, -0.37, 0.0), -160 * deg};
  const ll::OdomContinuitySample outdoor_new{
    203.9, Eigen::Vector3d(1.06, 0.0, 0.0), -1 * deg};
  assert(ll::checkOdomContinuity(params, outdoor_prev, outdoor_new) == V::kContinuous);
  assert(
    ll::checkOdomContinuity(with_rule, outdoor_prev, outdoor_new) == V::kRestartNearOrigin);

  // A gap that does not come back near the identity (a stalled front end resuming
  // where it was, far from its origin) is not a restart.
  const ll::OdomContinuitySample far_prev{300.0, Eigen::Vector3d(25.0, -4.0, 0.0), 90 * deg};
  assert(
    ll::checkOdomContinuity(
      with_rule, far_prev, {303.0, Eigen::Vector3d(25.4, -4.0, 0.0), 95 * deg}) ==
    V::kContinuous);
  // ... nor one that comes back near the identity where it already was.
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{104.0, Eigen::Vector3d(0.1, 0.0, 0.0), 2 * deg},
      {106.0, Eigen::Vector3d(0.2, 0.0, 0.0), 4 * deg}) ==
    V::kContinuous);
  // Back near the identity without a gap is ordinary driving past the origin.
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{100.0, Eigen::Vector3d(0.5, 0.9, 0.0), 30 * deg},
      {100.1, Eigen::Vector3d(0.45, 0.8, 0.0), 5 * deg}) == V::kContinuous);
  // Yaw wraps: 359 deg is near the identity, and 179 -> -179 deg is a 2 deg turn.
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{400.0, Eigen::Vector3d(0.3, 0.2, 0.0), 300 * deg},
      {402.0, Eigen::Vector3d(0.0, 0.0, 0.0), 359 * deg}) == V::kRestartNearOrigin);
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{500.0, Eigen::Vector3d(0.5, 0.0, 0.0), 179 * deg},
      {502.0, Eigen::Vector3d(0.6, 0.0, 0.0), -179 * deg}) == V::kContinuous);
  // A restart during a turn: the restarted odometry has already integrated part of the
  // turn by its first sample (0.91 m and -35.6 deg in a replay).
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{600.0, Eigen::Vector3d(-0.21, 0.30, 0.0), 20 * deg},
      {604.35, Eigen::Vector3d(0.87, -0.28, 0.0), -35.6 * deg}) == V::kRestartNearOrigin);
  // Beyond the identity's yaw tolerance it is not taken for a restart.
  assert(
    ll::checkOdomContinuity(
      with_rule, ll::OdomContinuitySample{700.0, Eigen::Vector3d(0.5, 0.0, 0.0), 120 * deg},
      {702.0, Eigen::Vector3d(0.6, 0.0, 0.0), 60 * deg}) == V::kContinuous);
  // Works without the jump check, and stays off by default.
  ll::OdomDiscontinuityParams rule_only;
  rule_only.restart_min_gap_s = 1.0;
  assert(
    ll::checkOdomContinuity(rule_only, indoor_prev, indoor_new) == V::kRestartNearOrigin);
  assert(
    ll::checkOdomContinuity(
      ll::OdomDiscontinuityParams{}, indoor_prev, indoor_new) == V::kContinuous);
}

int main()
{
  test_accepted_pose_publication_policy();
  test_constant_body_motion_extrapolation();
  test_pose_from_matrix();
  test_pose_stamped_and_path_append();
  test_path_append_is_bounded_by_default();
  test_path_append_zero_bound_keeps_full_history();
  test_path_append_keeps_newest_poses_within_bound();
  test_path_append_bound_larger_than_history_keeps_all();
  test_normalize_path_max_poses();
  test_stamp_pose_with_covariance();
  test_lead_stamp();
  test_map_to_base_transform();
  test_compose_map_to_odom_transform();
  test_level_map_to_odom_keeps_only_yaw();
  test_level_map_to_odom_tf_only_keeps_tilt_in_the_anchor();
  test_odom_continuity_detects_a_front_end_restart();
  test_odom_restart_near_origin();
  return 0;
}
