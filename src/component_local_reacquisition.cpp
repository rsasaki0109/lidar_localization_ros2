#include "component_internal.hpp"

#include "lidar_localization/local_reacquisition.hpp"

void PCLLocalization::finishLocalReacquisitionConfirmation(bool accepted)
{
  if (!local_reacquisition_confirmation_scan_) {
    return;
  }
  local_reacquisition_confirmation_scan_ = false;
  if (accepted) {
    scans_since_local_reacquisition_attempt_ = 0;
    RCLCPP_INFO(get_logger(), "local re-acquisition confirmed by the measurement gate");
  } else {
    RCLCPP_WARN(
      get_logger(), "local re-acquisition proposal rejected by the measurement gate");
  }
}

void PCLLocalization::maybeRunLocalReacquisition(
  const pcl::PointCloud<pcl::PointXYZI>::Ptr & source_cloud,
  const SelectedRegistrationSeed & selected_seed,
  double scan_stamp_sec,
  lidar_localization::CallbackStateCoordinator::StateLock & state_lock,
  std::uint64_t seed_generation)
{
  ++scans_since_local_reacquisition_attempt_;
  const bool should_attempt = lidar_localization::shouldAttemptLocalReacquisition(
    local_reacquisition_params_,
    lidar_localization::LocalReacquisitionTriggerInput{
      selected_seed.source == lidar_localization::RegistrationSeedSource::kOdomTfPrediction,
      local_reacquisition_map_.has_value(),
      pending_reacquisition_map_to_odom_.has_value(),
      prediction_state_.consecutive_rejected_updates,
      scans_since_local_reacquisition_attempt_});
  if (!should_attempt || scan_seeded_from_reacquisition_ || !source_cloud ||
    !has_last_good_map_to_odom_ || !local_reacquisition_map_)
  {
    return;
  }
  scans_since_local_reacquisition_attempt_ = 0;

  const Eigen::Matrix4f bridged = selected_seed.init_guess;
  std::vector<std::array<double, 3>> points;
  points.reserve(source_cloud->size());
  for (const auto & point : source_cloud->points) {
    points.push_back({point.x, point.y, point.z});
  }
  // Candidates lie within search_radius_m of the bridged pose, so the target
  // this scan already cropped around it serves all of them without a re-crop.
  const auto proposal = lidar_localization::proposeLocalReacquisition(
    *local_reacquisition_map_, points, bridged, local_reacquisition_params_,
    measurement_gate_config_.score_threshold,
    [&](const Eigen::Matrix4f & guess)
    -> std::optional<lidar_localization::LocalReacquisitionRefinement> {
      const auto attempt =
      runAlignmentAttempt(guess, bridged, scan_stamp_sec, state_lock, seed_generation);
      if (!callback_state_coordinator_.initialPoseGenerationMatches(seed_generation)) {
        return std::nullopt;
      }
      return lidar_localization::LocalReacquisitionRefinement{
        attempt.target_ready && attempt.has_converged, attempt.fitness_score,
        attempt.final_transformation};
    });
  if (proposal.interrupted || proposal.reason == "empty_scan_or_window") {
    return;
  }
  if (!proposal.propose) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "local re-acquisition: %zu BBS / %zu heading-consistent candidates, no proposal (%s)",
      proposal.bbs_candidates, proposal.heading_candidates, proposal.reason.c_str());
    return;
  }
  const Eigen::Matrix4f frozen_map_to_odom =
    tf2::transformToEigen(last_good_map_to_odom_anchor_.transform).matrix().cast<float>();
  // New map -> odom such that (map -> odom) x (odom -> base at this scan) equals
  // the refined pose; odom -> base = frozen^-1 x bridged.
  pending_reacquisition_map_to_odom_ =
    proposal.pose * bridged.inverse() * frozen_map_to_odom;
  const Eigen::Matrix4f & proposed = proposal.pose;
  RCLCPP_INFO(
    get_logger(),
    "local re-acquisition proposed (%.2f, %.2f) fitness %.3f, %.2f m from the bridged pose, "
    "after %zu rejections; confirming on the next scan",
    proposed(0, 3), proposed(1, 3), proposal.fitness,
    std::hypot(proposed(0, 3) - bridged(0, 3), proposed(1, 3) - bridged(1, 3)),
    prediction_state_.consecutive_rejected_updates);
}

void PCLLocalization::keepScanForStaleReset(
  double scan_stamp_sec, const pcl::PointCloud<pcl::PointXYZI>::Ptr & cloud)
{
  if (!stale_reset_replay_params_.enable || !cloud) {
    return;
  }
  stale_reset_scans_.emplace_back(scan_stamp_sec, cloud);
  while (
    !stale_reset_scans_.empty() &&
    stale_reset_scans_.front().first <
    scan_stamp_sec - stale_reset_replay_params_.max_age_sec - 1.0)
  {
    stale_reset_scans_.pop_front();
  }
}

bool PCLLocalization::advanceStaleResetReplay(
  const builtin_interfaces::msg::Time & stamp,
  double scan_stamp_sec,
  const pcl::PointCloud<pcl::PointXYZI>::Ptr & cloud,
  lidar_localization::CallbackStateCoordinator::StateLock & state_lock,
  std::uint64_t seed_generation)
{
  const auto & params = stale_reset_replay_params_;
  const auto now = std::chrono::steady_clock::now();
  if (stale_reset_replay_pending_) {
    stale_reset_replay_pending_ = false;
    const double reset_stamp_sec = last_initial_pose_stamp_sec_;
    double first_kept_sec = std::numeric_limits<double>::quiet_NaN();
    for (const auto & kept : stale_reset_scans_) {
      if (kept.first >= reset_stamp_sec) {
        first_kept_sec = kept.first;
        break;
      }
    }
    const auto plan = lidar_localization::planStaleResetReplay(
      params, reset_stamp_sec, scan_stamp_sec, first_kept_sec);
    if (!plan.replay || !current_pose_with_cov_stamped_ptr_) {
      if (plan.reason != "fresh" && plan.reason != "disabled") {
        RCLCPP_WARN(
          get_logger(), "reset %.1f s older than the scan applied as it is (%s)",
          scan_stamp_sec - reset_stamp_sec, plan.reason.c_str());
      }
      return false;
    }
    StaleResetReplay replay;
    replay.track = lidar_localization::resetPredictionState(currentPoseMatrix(), reset_stamp_sec);
    replay.reset_stamp_sec = reset_stamp_sec;
    replay.last_replayed_sec = std::nextafter(reset_stamp_sec, -1.0);
    replay.started = now;
    stale_reset_replay_ = replay;
  }
  if (!stale_reset_replay_) {
    return false;
  }
  auto & replay = *stale_reset_replay_;
  const auto give_up = [&](const std::string & why) {
      if (moveStaleResetFromPartialReplay(stamp, scan_stamp_sec, replay, why)) {
        return true;
      }
      RCLCPP_WARN(
        get_logger(),
        "reset %.1f s older than the scan applied as it is: replay %s "
        "(%d of %d scans accepted) in %.2f s",
        scan_stamp_sec - replay.reset_stamp_sec, why.c_str(), replay.progress.accepted,
        replay.progress.steps,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - replay.started).count());
      stale_reset_replay_.reset();
      setRegistrationSourceCloud(cloud);
      return false;
    };
  if (lidar_localization::staleResetReplayFallenBehind(
      params, replay.last_replayed_sec, scan_stamp_sec))
  {
    return give_up("fell behind");
  }

  std::vector<double> stamps_sec;
  stamps_sec.reserve(stale_reset_scans_.size());
  for (const auto & kept : stale_reset_scans_) {
    stamps_sec.push_back(kept.first);
  }
  for (int next = lidar_localization::nextStaleResetReplayScan(
      params, stamps_sec, replay.last_replayed_sec, replay.progress.steps);
    next >= 0;
    next = lidar_localization::nextStaleResetReplayScan(
      params, stamps_sec, replay.last_replayed_sec, replay.progress.steps))
  {
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - now).count() >
      params.budget_sec)
    {
      // Go on with the next scan, which keeps its own scan for the replay.
      return true;
    }
    const auto & [replay_stamp_sec, replay_cloud] =
      stale_reset_scans_[static_cast<std::size_t>(next)];
    // With twist prediction, each step is seeded with the twist of its own scan, as
    // in tracking. The motion tracked so far starts at zero after the reset, so at
    // 18 m/s on the Istanbul bag the first steps were seeded 1.8 m per scan behind
    // and the replay lost track.
    std::optional<lidar_localization::TimestampedTwist> replay_twist;
    if (use_twist_prediction_) {
      std::lock_guard<std::mutex> history_lock(twist_history_mutex_);
      replay_twist = twist_history_.atOrBefore(replay_stamp_sec);
    }
    Eigen::Matrix4f seed;
    if (replay_twist) {
      seed = applyTwistPrediction(
        replay.track.predicted_pose_matrix,
        lidar_localization::clampPredictionDt(
          replay_stamp_sec, replay.track.predicted_pose_time_sec, max_twist_prediction_dt_),
        *replay_twist);
    } else {
      seed = replay.track.predicted_pose_matrix *
        lidar_localization::previousDeltaMotionAt(
        replay.track, replay_stamp_sec, previous_delta_max_extrapolation_sec_);
    }
    setRegistrationSourceCloud(replay_cloud);
    const auto attempt =
      runAlignmentAttempt(seed, seed, replay_stamp_sec, state_lock, seed_generation);
    if (!callback_state_coordinator_.initialPoseGenerationMatches(seed_generation)) {
      stale_reset_replay_.reset();
      return true;
    }
    const bool accepted = lidar_localization::staleResetReplayStepAccepted(
      attempt.target_ready && attempt.has_converged,
      attempt.final_transformation.allFinite(), attempt.fitness_score,
      measurement_gate_config_.score_threshold);
    replay.progress = lidar_localization::recordStaleResetReplayStep(replay.progress, accepted);
    replay.last_replayed_sec = replay_stamp_sec;
    if (accepted) {
      replay.track = lidar_localization::updatePredictionStateFromAcceptedMeasurement(
        replay.track, attempt.final_transformation, replay_stamp_sec, false);
    } else if (replay_twist) {
      replay.track = lidar_localization::advancePredictionWithoutMeasurement(
        replay.track, replay_stamp_sec, lidar_localization::PredictionAdvanceMode::kTwistPrediction,
        seed);
    } else {
      replay.track = lidar_localization::advancePredictionWithoutMeasurement(
        replay.track, replay_stamp_sec, lidar_localization::PredictionAdvanceMode::kPreviousDelta,
        Eigen::Matrix4f::Identity(),
        lidar_localization::previousDeltaMotionAt(
          replay.track, replay_stamp_sec, previous_delta_max_extrapolation_sec_));
    }
    if (lidar_localization::staleResetReplayLost(params, replay.progress)) {
      return give_up("lost_track");
    }
  }
  const std::string failure = lidar_localization::staleResetReplayFailure(params, replay.progress);
  if (!failure.empty()) {
    return give_up(failure);
  }

  const auto & track = replay.track;
  const Eigen::Matrix4f & pose = track.last_accepted_pose_matrix;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  if (track.last_relative_motion_spans_scans && track.last_relative_motion_duration_sec > 0.0) {
    // The last scan-to-scan motion, from the scan before into the map frame.
    const Eigen::Matrix4f before = pose * track.last_relative_motion_matrix.inverse();
    velocity = (pose.block<3, 1>(0, 3) - before.block<3, 1>(0, 3)).cast<double>() /
      track.last_relative_motion_duration_sec;
  }
  RCLCPP_WARN(
    get_logger(),
    "reset %.1f s older than the scan replayed through %d scans (%d accepted) in %.2f s: "
    "moved %.2f m to (%.2f, %.2f) at %.1f m/s",
    scan_stamp_sec - replay.reset_stamp_sec, replay.progress.steps, replay.progress.accepted,
    std::chrono::duration<double>(std::chrono::steady_clock::now() - replay.started).count(),
    (pose.block<3, 1>(0, 3) - currentPoseMatrix().block<3, 1>(0, 3)).norm(), pose(0, 3),
    pose(1, 3), velocity.norm());
  auto moved = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(
    *current_pose_with_cov_stamped_ptr_);
  moved->header.stamp = stamp;
  moved->pose.pose = tf2::toMsg(Eigen::Affine3d(pose.cast<double>()));
  const auto moved_track = track;
  stale_reset_replay_.reset();
  applyInitialPose(moved, false, velocity);
  // Keep the motion tracked on the way, so the next scan is seeded with it.
  prediction_state_ = moved_track;
  return true;
}

bool PCLLocalization::moveStaleResetFromPartialReplay(
  const builtin_interfaces::msg::Time & stamp,
  double scan_stamp_sec,
  const StaleResetReplay & replay,
  const std::string & why)
{
  // Only a twist carries the reset over the scans the replay did not track.
  if (!use_twist_prediction_ || !current_pose_with_cov_stamped_ptr_) {
    return false;
  }
  const auto & track = replay.track;
  if (!lidar_localization::staleResetReplayPartialUsable(
      stale_reset_replay_params_, replay.progress, track.last_accepted_pose_time_sec,
      scan_stamp_sec))
  {
    return false;
  }
  // From the last tracked pose, by the twist of each kept scan after it, then of
  // this scan.
  Eigen::Matrix4f pose = track.last_accepted_pose_matrix;
  double pose_sec = track.last_accepted_pose_time_sec;
  std::optional<lidar_localization::TimestampedTwist> last_twist;
  std::vector<double> steps_sec;
  for (const auto & kept : stale_reset_scans_) {
    if (kept.first > pose_sec && kept.first < scan_stamp_sec) {
      steps_sec.push_back(kept.first);
    }
  }
  steps_sec.push_back(scan_stamp_sec);
  for (const double step_sec : steps_sec) {
    std::optional<lidar_localization::TimestampedTwist> twist;
    {
      std::lock_guard<std::mutex> history_lock(twist_history_mutex_);
      twist = twist_history_.atOrBefore(step_sec);
    }
    if (!twist) {
      return false;
    }
    pose = applyTwistPrediction(
      pose,
      lidar_localization::clampPredictionDt(step_sec, pose_sec, max_twist_prediction_dt_),
      *twist);
    pose_sec = step_sec;
    last_twist = twist;
  }
  const Eigen::Vector3d velocity =
    pose.block<3, 3>(0, 0).cast<double>() * last_twist->linear;
  RCLCPP_WARN(
    get_logger(),
    "reset %.1f s older than the scan: replay %s (%d of %d scans accepted), moved on "
    "%.1f s by the twist from the last tracked scan: %.2f m to (%.2f, %.2f)",
    scan_stamp_sec - replay.reset_stamp_sec, why.c_str(), replay.progress.accepted,
    replay.progress.steps, scan_stamp_sec - track.last_accepted_pose_time_sec,
    (pose.block<3, 1>(0, 3) - currentPoseMatrix().block<3, 1>(0, 3)).norm(), pose(0, 3),
    pose(1, 3));
  auto moved = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(
    *current_pose_with_cov_stamped_ptr_);
  moved->header.stamp = stamp;
  moved->pose.pose = tf2::toMsg(Eigen::Affine3d(pose.cast<double>()));
  stale_reset_replay_.reset();
  applyInitialPose(moved, false, velocity);
  return true;
}
