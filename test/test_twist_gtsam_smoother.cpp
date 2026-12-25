#include "lidar_localization/twist_gtsam_smoother.hpp"

#include <cassert>
#include <cmath>

namespace
{

constexpr double kDt = 0.01;

bool near(double a, double b, double tol = 1e-6)
{
  return std::abs(a - b) < tol;
}

double x_of(const Eigen::Matrix4f & pose) {return pose(0, 3);}
double y_of(const Eigen::Matrix4f & pose) {return pose(1, 3);}
double yaw_of(const Eigen::Matrix4f & pose) {return std::atan2(pose(1, 0), pose(0, 0));}

double deg(double d)
{
  return d * M_PI / 180.0;
}

// Feeds 100 Hz twist stamped (first, last] at a constant velocity and attitude.
// Scans below are stamped between twist stamps, so no step sits on a scan stamp.
void drive(
  TwistGtsamSmoother & smoother, double vx, double wz, double first, double last,
  double roll = 0.0, double pitch = 0.0)
{
  for (int step = static_cast<int>(std::lround(first / kDt)) + 1;
    step <= static_cast<int>(std::lround(last / kDt)); ++step)
  {
    smoother.predict(vx, wz, step * kDt, roll, pitch);
  }
}

// A scan stamped 1.005 s is aligned while the twist runs on to 1.5 s: the NDT
// pose is the pose at the scan, and the 5 m driven since must stay in the
// prediction.
void test_late_update_keeps_the_motion_after_the_scan()
{
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  drive(smoother, 10.0, 0.0, 0.0, 1.5);
  assert(near(x_of(smoother.predictedPoseMatrix(0, 0)), 15.0, 1e-3));
  assert(near(x_of(smoother.predictedPoseMatrixAt(0, 0, 1.005)), 10.0, 1e-3));

  assert(smoother.update(10.0, 0.0, 0.0, 0.0, 0.5, 1.005));
  assert(near(smoother.px(), 10.0, 1e-3));
  assert(near(x_of(smoother.predictedPoseMatrix(0, 0)), 15.0, 1e-3));
  assert(near(x_of(smoother.predictedPoseMatrixAt(0, 0, 1.205)), 12.0, 1e-3));
}

// While turning, an update that agrees with the twist leaves the prediction
// where it would be without the update: the steps after the scan are carried
// over to the new node in its own frame.
void test_consistent_update_does_not_move_the_prediction()
{
  TwistGtsamSmoother updated;
  TwistGtsamSmoother reference;
  updated.initialize(1.0, 2.0, 0.0, 0.3, 0.0);
  reference.initialize(1.0, 2.0, 0.0, 0.3, 0.0);
  drive(updated, 8.0, 0.4, 0.0, 1.6);
  drive(reference, 8.0, 0.4, 0.0, 1.6);

  const Eigen::Matrix4f at_scan = updated.predictedPoseMatrixAt(0, 0, 1.005);
  assert(updated.update(x_of(at_scan), y_of(at_scan), 0.0, yaw_of(at_scan), 0.5, 1.005));
  assert(near(updated.px(), x_of(at_scan), 1e-4));
  assert(near(updated.py(), y_of(at_scan), 1e-4));

  const Eigen::Matrix4f expected = reference.predictedPoseMatrix(0, 0);
  const Eigen::Matrix4f predicted = updated.predictedPoseMatrix(0, 0);
  assert(near(x_of(predicted), x_of(expected), 1e-4));
  assert(near(y_of(predicted), y_of(expected), 1e-4));
  assert(near(yaw_of(predicted), yaw_of(expected), 1e-5));
}

// Each scan is aligned 0.3 s after its stamp: the twist received meanwhile
// counts toward the next scan, so the nodes follow the scan stamps.
void test_scan_updates_in_sequence_track_a_constant_velocity()
{
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  double fed = 0.0;
  for (int scan = 1; scan <= 20; ++scan) {
    const double scan_stamp = 0.1 * scan + 0.005;
    const double driven = 0.1 * scan;
    drive(smoother, 10.0, 0.0, fed, 0.1 * scan + 0.3);
    fed = 0.1 * scan + 0.3;
    assert(near(x_of(smoother.predictedPoseMatrixAt(0, 0, scan_stamp)), 10.0 * driven, 1e-3));
    assert(smoother.update(10.0 * driven, 0.0, 0.0, 0.0, 0.5, scan_stamp));
  }
  assert(near(smoother.px(), 20.0, 1e-3));
  assert(near(x_of(smoother.predictedPoseMatrix(0, 0)), 23.0, 1e-3));
}

// Without scan updates the pending twist is folded, not dropped.
void test_long_prediction_without_updates_keeps_all_motion()
{
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  drive(smoother, 2.0, 0.0, 0.0, 60.0);
  assert(near(x_of(smoother.predictedPoseMatrix(0, 0)), 120.0, 1e-2));
  assert(near(x_of(smoother.predictedPoseMatrixAt(0, 0, 60.0)), 120.0, 1e-2));
}

void test_level_prediction_keeps_the_ndt_z()
{
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 1.5, 0.3, 0.0);
  drive(smoother, 1.0, 0.0, 0.0, 1.0);
  const Eigen::Matrix4f predicted = smoother.predictedPoseMatrix(0, 0);
  assert(near(x_of(predicted), std::cos(0.3), 1e-5));
  assert(near(y_of(predicted), std::sin(0.3), 1e-5));
  assert(predicted(2, 3) == 1.5f);
}

// Negative pitch tilts the nose up: the seed climbs with the twist.
void test_climbing_moves_the_predicted_seed_up()
{
  const double pitch = deg(-10.0);
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 1.0, 0.0, 0.0);
  drive(smoother, 1.0, 0.0, 0.0, 2.0, 0.0, pitch);
  const Eigen::Matrix4f predicted = smoother.predictedPoseMatrix(0.0f, static_cast<float>(pitch));
  assert(near(x_of(predicted), 2.0 * std::cos(pitch), 1e-5));
  assert(near(y_of(predicted), 0.0, 1e-5));
  assert(near(predicted(2, 3), 1.0 + 2.0 * std::sin(-pitch), 1e-5));
}

// An update takes z from NDT at the scan stamp; the climb received after the
// scan stays in the seed.
void test_update_takes_z_from_ndt_and_keeps_the_later_climb()
{
  const double pitch = deg(-10.0);
  TwistGtsamSmoother smoother;
  smoother.initialize(0.0, 0.0, 1.0, 0.0, 0.0);
  drive(smoother, 1.0, 0.0, 0.0, 3.0, 0.0, pitch);
  const double x = 2.0 * std::cos(pitch);
  const double z = 1.0 + 2.0 * std::sin(-pitch);
  assert(smoother.update(x, 0.0, z, 0.0, 0.5, 2.005));
  assert(near(smoother.px(), x, 1e-4));
  assert(near(smoother.pz(), z));
  const Eigen::Matrix4f predicted = smoother.predictedPoseMatrix(0.0f, static_cast<float>(pitch));
  assert(near(x_of(predicted), 3.0 * std::cos(pitch), 1e-4));
  assert(near(predicted(2, 3), 1.0 + 3.0 * std::sin(-pitch), 1e-4));
  const Eigen::Matrix4f at_scan = smoother.predictedPoseMatrixAt(0.0f, 0.0f, 2.005);
  assert(near(at_scan(2, 3), z, 1e-5));
}

void test_roll_and_pitch_scale_the_heading_rate()
{
  TwistGtsamSmoother rolled;
  rolled.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  drive(rolled, 0.0, 0.1, 0.0, 1.0, deg(20.0), 0.0);
  assert(near(yaw_of(rolled.predictedPoseMatrix(0, 0)), 0.1 * std::cos(deg(20.0)), 1e-5));

  TwistGtsamSmoother pitched;
  pitched.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  drive(pitched, 0.0, 0.1, 0.0, 1.0, 0.0, deg(30.0));
  assert(near(yaw_of(pitched.predictedPoseMatrix(0, 0)), 0.1 / std::cos(deg(30.0)), 1e-5));
}

// The start pose can be off (a /initialpose, a G2 reset). Held as exact, it bends the
// whole window; with a start sigma the measurements correct it within a second.
void test_a_wrong_start_is_corrected_only_with_a_start_sigma()
{
  const double start_yaw = deg(3.0);
  double error_exact = 0.0;
  double error_uncertain = 0.0;
  for (const bool uncertain : {false, true}) {
    TwistGtsamSmoother::Params params;
    params.ndt_sigma_x = params.ndt_sigma_y = 0.3;
    params.fitness_scale_factor = 0.0;
    if (uncertain) {
      params.initial_sigma_xy = 1.0;
      params.initial_sigma_yaw = 0.1;
    }
    TwistGtsamSmoother smoother;
    smoother.setParams(params);
    smoother.initialize(-1.0, 0.5, 0.0, start_yaw, 0.0);
    for (int scan = 1; scan <= 10; ++scan) {
      drive(smoother, 20.0, 0.0, 0.1 * (scan - 1), 0.1 * scan);
      assert(smoother.update(2.0 * scan, 0.0, 0.0, 0.0, 0.2, 0.1 * scan + 0.005));
    }
    const double error = std::hypot(smoother.px() - 20.0, smoother.py()) +
      20.0 * std::abs(smoother.yaw());
    (uncertain ? error_uncertain : error_exact) = error;
  }
  assert(error_uncertain < 0.2);
  assert(error_exact > 2.0 * error_uncertain);
}

// The start sigma leaves one odd measurement a small say, as before.
void test_an_odd_measurement_hardly_moves_an_uncertain_start_later()
{
  TwistGtsamSmoother::Params params;
  params.odom_sigma_x = 0.02;
  params.ndt_sigma_x = params.ndt_sigma_y = 0.3;
  params.fitness_scale_factor = 0.0;
  params.initial_sigma_xy = 1.0;
  params.initial_sigma_yaw = 0.1;
  TwistGtsamSmoother smoother;
  smoother.setParams(params);
  smoother.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  for (int scan = 1; scan <= 60; ++scan) {
    drive(smoother, 20.0, 0.0, 0.1 * (scan - 1), 0.1 * scan);
    const double off = scan == 60 ? 1.3 : 0.0;
    assert(smoother.update(2.0 * scan + off, 0.0, 0.0, 0.0, 0.2, 0.1 * scan + 0.005));
  }
  assert(std::abs(smoother.px() - 120.0) < 0.3);
}

// With gains below 1 one odd z, roll or pitch moves the track by its share only, a badly
// fitting one by less, and the slope of the twist motion carries z between measurements.
void test_gains_hold_z_and_attitude_against_an_odd_measurement()
{
  const double pitch = deg(-5.0);  // nose up: climbing
  const double climb = 2.0 * std::tan(-pitch);
  double moved_z[2];
  double moved_roll[2];
  for (const bool bad_fit : {false, true}) {
    TwistGtsamSmoother::Params params;
    params.z_gain = 0.2;
    params.roll_pitch_gain = 0.2;
    params.fitness_nominal = 0.2;
    TwistGtsamSmoother smoother;
    smoother.setParams(params);
    smoother.initialize(0.0, 0.0, 5.0, 0.0, 0.0);
    float roll = static_cast<float>(deg(4.0));
    float level = 0.0F;
    for (int scan = 1; scan <= 60; ++scan) {
      drive(smoother, 20.0 / std::cos(pitch), 0.0, 0.1 * (scan - 1), 0.1 * scan, 0.0, pitch);
      smoother.updateAttitude(roll, level, deg(1.0), 0.0, 0.2);
      assert(smoother.update(2.0 * scan, 0.0, climb * scan, 0.0, 0.2, 0.1 * scan + 0.005));
      if (scan == 1) {  // the first measurement is taken as it is, whatever the start said
        assert(near(smoother.pz(), climb, 1e-6));
        assert(near(roll, deg(1.0), 1e-6));
      }
    }
    assert(near(smoother.pz(), climb * 60, 1e-3));
    drive(smoother, 20.0 / std::cos(pitch), 0.0, 6.0, 6.1, 0.0, pitch);
    const double fitness = bad_fit ? 2.0 : 0.2;
    smoother.updateAttitude(roll, level, deg(6.0), 0.0, fitness);
    assert(smoother.update(122.0, 0.0, climb * 61 - 1.0, 0.0, fitness, 6.105));
    moved_z[bad_fit] = climb * 61 - smoother.pz();
    moved_roll[bad_fit] = roll - deg(1.0);
  }
  assert(near(moved_z[0], 0.2, 5e-3));
  assert(near(moved_roll[0], deg(1.0), deg(0.03)));
  assert(moved_z[1] > 0.0 && moved_z[1] < 0.25 * moved_z[0]);
  assert(moved_roll[1] > 0.0 && moved_roll[1] < 0.25 * moved_roll[0]);
}

// A body that points 1 deg below its way must not sink while no scan can be trusted.
void test_the_slope_offset_of_the_body_is_learned()
{
  TwistGtsamSmoother::Params params;
  params.z_gain = 0.2;
  params.fitness_nominal = 0.2;
  TwistGtsamSmoother smoother;
  smoother.setParams(params);
  smoother.initialize(0.0, 0.0, 0.0, 0.0, 0.0);
  const double pitch = deg(1.0);
  for (int scan = 1; scan <= 400; ++scan) {
    drive(smoother, 20.0, 0.0, 0.1 * (scan - 1), 0.1 * scan, 0.0, pitch);
    assert(smoother.update(2.0 * scan, 0.0, 0.0, 0.0, 0.2, 0.1 * scan + 0.005));
  }
  assert(std::abs(smoother.pz()) < 0.01);
  // 5 s without a scan: 1.7 m down without the offset.
  drive(smoother, 20.0, 0.0, 40.0, 45.0, 0.0, pitch);
  assert(std::abs(smoother.predictedPoseMatrix(0, 0)(2, 3)) < 0.1);
}

// A reset 2.5 m off, held at a standstill by scans that agree with it (one scene, seen 60
// times, is one measurement): once the vehicle
// drives and the scans say otherwise, the track must follow within about a second.
void test_a_track_that_settled_wrong_follows_the_scans()
{
  TwistGtsamSmoother::Params params;
  params.odom_sigma_x = 0.01;
  params.ndt_sigma_x = 0.5;
  params.ndt_sigma_y = 0.3;
  params.fitness_nominal = 0.2;
  params.initial_sigma_xy = 1.0;
  params.initial_sigma_yaw = 0.1;
  TwistGtsamSmoother smoother;
  smoother.setParams(params);
  smoother.initialize(-2.5, 0.0, 0.0, 0.0, 0.0);
  for (int scan = 1; scan <= 60; ++scan) {
    drive(smoother, 0.0, 0.0, 0.1 * (scan - 1), 0.1 * scan);
    assert(smoother.update(-2.5, 0.0, 0.0, 0.0, 0.38, 0.1 * scan + 0.005));
  }
  for (int scan = 61; scan <= 72; ++scan) {
    drive(smoother, 10.0, 0.0, 0.1 * (scan - 1), 0.1 * scan);
    const double x = 1.0 * (scan - 60);
    // One bad scan in between hardly counts.
    const bool bad = scan == 65;
    assert(smoother.update(x + (bad ? 4.0 : 0.0), 0.0, 0.0, 0.0, bad ? 3.0 : 0.1,
      0.1 * scan + 0.005));
  }
  assert(std::abs(smoother.px() - 12.0) < 0.2);
  // The twist received after the scan is kept over the new start.
  drive(smoother, 10.0, 0.0, 7.2, 7.5);
  assert(std::abs(x_of(smoother.predictedPoseMatrix(0, 0)) - 15.0) < 0.2);
}

}  // namespace

int main()
{
  test_late_update_keeps_the_motion_after_the_scan();
  test_consistent_update_does_not_move_the_prediction();
  test_scan_updates_in_sequence_track_a_constant_velocity();
  test_long_prediction_without_updates_keeps_all_motion();
  test_level_prediction_keeps_the_ndt_z();
  test_climbing_moves_the_predicted_seed_up();
  test_update_takes_z_from_ndt_and_keeps_the_later_climb();
  test_roll_and_pitch_scale_the_heading_rate();
  test_a_wrong_start_is_corrected_only_with_a_start_sigma();
  test_an_odd_measurement_hardly_moves_an_uncertain_start_later();
  test_gains_hold_z_and_attitude_against_an_odd_measurement();
  test_the_slope_offset_of_the_body_is_learned();
  test_a_track_that_settled_wrong_follows_the_scans();
  return 0;
}
