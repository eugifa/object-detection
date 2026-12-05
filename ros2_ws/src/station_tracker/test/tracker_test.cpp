#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "station_tracker/measurement_queue.hpp"

namespace {

using geometry_msgs::msg::Pose;
using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::PoseStamped;
using station_tracker::MeasurementQueue;
using station_tracker::Tracker;

Pose pose(double x = 0, double y = 0, double yaw = 0) {
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.z = std::sin(yaw / 2);
  p.orientation.w = std::cos(yaw / 2);
  return p;
}

builtin_interfaces::msg::Time stamp(std::int64_t ns) {
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(ns / 1'000'000'000);
  result.nanosec = static_cast<std::uint32_t>(ns % 1'000'000'000);
  return result;
}

PoseArray batch(std::int64_t ns, std::initializer_list<Pose> detections) {
  PoseArray msg;
  msg.header.frame_id = "base_link";
  msg.header.stamp = stamp(ns);
  msg.poses = detections;
  return msg;
}

PoseStamped robot(std::int64_t ns, double x) {
  PoseStamped p;
  p.header.frame_id = "world";
  p.header.stamp = stamp(ns);
  p.pose = pose(x);
  return p;
}

TEST(Tracker, OnlyUpdatesUnambiguousPairsFromTheWholeBatch) {
  Tracker tracker;
  ASSERT_TRUE(tracker.update(batch(0, {pose(0), pose(0.25)}), pose()).tracks.empty());
  const auto confirmed = tracker.update(batch(1, {pose(0.25), pose(0)}), pose());
  ASSERT_EQ(confirmed.tracks.size(), 2u);
  const auto left = confirmed.tracks[0].station_id;
  const auto right = confirmed.tracks[1].station_id;
  EXPECT_NE(left, right);
  EXPECT_EQ(confirmed.tracks[0].detection_index, 1);
  EXPECT_EQ(confirmed.tracks[1].detection_index, 0);
  auto expected_held = confirmed.tracks;
  for (auto& track : expected_held) {
    track.detection_index = -1;
  }
  for (const auto& points : {batch(2, {pose(0.125)}), batch(3, {pose(-0.02), pose(-0.03)}),
                             batch(4, {pose(-0.03), pose(-0.02)})}) {
    const auto held = tracker.update(points, pose());
    EXPECT_EQ(held.tracks, expected_held);
  }
}

TEST(Tracker, RequiresTwoDistinctBatchesWithinOneSecondToConfirm) {
  Tracker tracker;
  EXPECT_TRUE(tracker.update(batch(0, {pose(), pose()}), pose()).tracks.empty());
  EXPECT_TRUE(tracker.update(batch(1, {pose()}), pose()).tracks.empty());
  EXPECT_TRUE(tracker.update(batch(1'000'000'002, {pose(0.125)}), pose()).tracks.empty());
  const auto confirmed = tracker.update(batch(2'000'000'002, {pose(0.1875)}), pose());
  ASSERT_EQ(confirmed.tracks.size(), 1u);
  EXPECT_DOUBLE_EQ(confirmed.tracks.front().pose.position.x, 0.15625);
}

TEST(Tracker, RejectsAMatchAtTheExactDistanceThreshold) {
  Tracker tracker;
  int i = 0;
  for (double x : {0.0, 0.0, 0.0, 0.125, 0.125}) {
    tracker.update(batch(i++, {pose(x)}), pose());
  }
  const auto result = tracker.update(batch(i, {pose(0.25)}), pose());
  ASSERT_EQ(result.tracks.size(), 1u);
  EXPECT_DOUBLE_EQ(result.tracks.front().pose.position.x, 0.05);
  EXPECT_EQ(result.tracks.front().detection_index, -1);
}

TEST(Tracker, DropsOldestOfElevenMeasurementsAndRoundsInputsToFloat32) {
  Tracker tracker;
  tracker.update(batch(0, {pose(0)}), pose());
  interfaces::msg::TrackArray result;
  for (int i = 1; i <= 10; ++i) {
    result = tracker.update(batch(i, {pose(0.123456789)}), pose());
  }
  ASSERT_EQ(result.tracks.size(), 1u);
  EXPECT_DOUBLE_EQ(result.tracks.front().pose.position.x, static_cast<float>(0.123456789));
}

double heading(const interfaces::msg::Track& track) {
  const auto& q = track.pose.orientation;
  return std::atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z);
}

TEST(Tracker, SkipsNonFiniteObservationsAndKeepsTheOriginalDetectionIndex) {
  Tracker tracker;
  const auto good = pose(2, 0, 0.4);
  auto bad_yaw = good;
  bad_yaw.orientation.z = std::numeric_limits<double>::quiet_NaN();
  auto bad_position = good;
  bad_position.position.y = std::numeric_limits<double>::infinity();

  tracker.update(batch(0, {good}), pose());
  const auto confirmed = tracker.update(batch(1, {good}), pose()).tracks.at(0);
  const auto held = tracker.update(batch(2, {bad_yaw}), pose()).tracks.at(0);
  EXPECT_EQ(held.pose, confirmed.pose);
  EXPECT_EQ(held.detection_index, -1);

  for (int i = 3; i < 23; ++i) {
    const auto result = tracker.update(batch(i, {bad_position, bad_yaw, good}), pose());
    ASSERT_EQ(result.tracks.size(), 1u);
    const auto& track = result.tracks.front();
    EXPECT_EQ(track.station_id, confirmed.station_id);
    EXPECT_EQ(track.detection_index, 2);
    EXPECT_NEAR(heading(track), 0.4, 1e-6);
  }
}

TEST(Tracker, KeepsAStationSteadyWhenWorldYawStartsNearMinusOneTurn) {
  Tracker tracker;
  const double rad = std::acos(-1.0) / 180;
  const auto robot_pose = pose(0, 0, -179.6 * rad);
  for (int i = 0; i < 15; ++i) {
    const double local_yaw = (i % 2 == 0 ? -179.6 : 0.4) * rad;
    const auto result = tracker.update(batch(i, {pose(0, 0, local_yaw)}), robot_pose);
    if (i == 0) {
      EXPECT_TRUE(result.tracks.empty());
      continue;
    }
    ASSERT_EQ(result.tracks.size(), 1u);
    EXPECT_NEAR(heading(result.tracks.front()), 0.8 * rad, 1e-6);
  }
}

TEST(Tracker, AveragesAcrossTheWrapSeamOnTheOriginalDirectedBranch) {
  Tracker tracker;
  const double pi = std::acos(-1.0);
  tracker.update(batch(0, {pose(0, 0, 179 * pi / 180)}), pose());
  const auto result = tracker.update(batch(1, {pose(0, 0, -179 * pi / 180)}), pose());
  ASSERT_EQ(result.tracks.size(), 1u);
  EXPECT_NEAR(std::abs(heading(result.tracks.front())), pi, 1e-6);
}

TEST(Tracker, PublishesWorldFrameSpreadFromTheSameRollingWindowAsTheMean) {
  Tracker tracker;
  const auto robot_pose = pose(8, 4, std::acos(-1.0) / 2);
  EXPECT_TRUE(tracker.update(batch(0, {pose()}), robot_pose).tracks.empty());
  auto track = tracker.update(batch(1, {pose(0.0625, 0.125)}), robot_pose).tracks.at(0);
  const auto covariance = track.position_covariance;
  EXPECT_NEAR(covariance[0], 0.125 * 0.125 / 4, 1e-9);
  EXPECT_NEAR(covariance[1], -0.125 * 0.0625 / 4, 1e-9);
  EXPECT_EQ(covariance[1], covariance[2]);
  EXPECT_NEAR(covariance[3], 0.0625 * 0.0625 / 4, 1e-9);
  EXPECT_EQ(tracker.update(batch(2, {}), robot_pose).tracks.at(0).position_covariance, covariance);
  for (int i = 3; i <= 12; ++i) {
    track = tracker.update(batch(i, {pose()}), robot_pose).tracks.at(0);
  }
  EXPECT_EQ(track.position_covariance, (std::array<double, 4>{}));
}

TEST(Tracker, RevisitsResumeTheOriginalStationIdAndRollingWindow) {
  Tracker tracker;
  const double rad = std::acos(-1.0) / 180;
  interfaces::msg::TrackArray seen;
  for (int i = 0; i < 10; ++i) {
    seen = tracker.update(batch(i, {pose(0, 0, 89 * rad)}), pose());
  }
  ASSERT_EQ(seen.tracks.size(), 1u);
  const auto id = seen.tracks.front().station_id;
  const auto boundary = tracker.update(batch(1'000'000'009, {}), pose());
  ASSERT_EQ(boundary.tracks.size(), 1u);
  EXPECT_EQ(boundary.tracks.front().detection_index, -1);
  EXPECT_TRUE(tracker.update(batch(1'000'000'010, {pose(5)}), pose()).tracks.empty());
  const auto other = tracker.update(batch(1'000'000'011, {pose(5)}), pose());
  ASSERT_EQ(other.tracks.size(), 1u);
  EXPECT_NE(other.tracks.front().station_id, id);
  const auto revisit = tracker.update(batch(4'000'000'000, {pose(0.125, 0, -89 * rad)}), pose());
  ASSERT_EQ(revisit.tracks.size(), 1u);
  const auto& station = revisit.tracks.front();
  EXPECT_EQ(station.station_id, id);
  EXPECT_EQ(station.detection_index, 0);
  EXPECT_DOUBLE_EQ(station.pose.position.x, 0.0125);
  EXPECT_NEAR(heading(station), 89.2 * rad, 1e-6);
}

TEST(MeasurementQueue, WaitsForStrictlyLaterPoseAndPreservesRepeatedBatches) {
  MeasurementQueue queue(3);
  queue.push(batch(10, {pose(1)}));
  queue.push(batch(10, {pose(1)}));
  queue.push(batch(10, {}));
  queue.push(robot(10, 2));
  queue.push(robot(10, 4));
  EXPECT_FALSE(queue.take_ready());
  queue.push(robot(11, 6));
  const auto pending = queue.take_ready();
  ASSERT_TRUE(pending);
  EXPECT_TRUE(pending->tracks.empty());
  for (int i = 0; i < 2; ++i) {
    const auto result = queue.take_ready();
    ASSERT_TRUE(result);
    EXPECT_EQ(result->header.stamp, stamp(10));
    EXPECT_EQ(result->header.frame_id, "world");
    ASSERT_EQ(result->tracks.size(), 1u);
    EXPECT_DOUBLE_EQ(result->tracks.front().pose.position.x, 5);
  }
  EXPECT_FALSE(queue.take_ready());
}

TEST(MeasurementQueue, EmitsEmptyWorldUpdatesUntilAPoseCanLocateTheBatch) {
  MeasurementQueue queue(1);
  for (int t : {1, 2, 5, 6}) queue.push(batch(t, {pose(2)}));
  EXPECT_FALSE(queue.take_ready());
  queue.push(robot(5, 10));
  for (int t : {1, 2, 5}) {
    const auto result = queue.take_ready();
    ASSERT_TRUE(result);
    EXPECT_EQ(result->header.stamp, stamp(t));
    EXPECT_EQ(result->header.frame_id, "world");
    EXPECT_TRUE(result->tracks.empty());
  }
  const auto located = queue.take_ready();
  ASSERT_TRUE(located);
  ASSERT_EQ(located->tracks.size(), 1u);
  EXPECT_EQ(located->tracks[0].station_id, 0u);
  EXPECT_DOUBLE_EQ(located->tracks[0].pose.position.x, 12);
  EXPECT_FALSE(queue.take_ready());
}

TEST(MeasurementQueue, StreamingUsesTheLastEligiblePoseOnceANewerPoseArrives) {
  MeasurementQueue queue;
  queue.push(robot(5, 6));
  queue.push(batch(9, {pose(1)}));
  queue.push(batch(10, {pose(1)}));
  EXPECT_FALSE(queue.take_ready());
  queue.push(robot(11, 100));
  ASSERT_TRUE(queue.take_ready());
  const auto result = queue.take_ready();
  ASSERT_TRUE(result);
  ASSERT_EQ(result->tracks.size(), 1u);
  EXPECT_DOUBLE_EQ(result->tracks.front().pose.position.x, 7);
  EXPECT_FALSE(queue.take_ready());
}

TEST(MeasurementQueue, HandlesZeroPoseReplayAndAnEmptyDetectionBatch) {
  MeasurementQueue queue(0);
  queue.push(batch(1, {}));
  const auto result = queue.take_ready();
  ASSERT_TRUE(result);
  EXPECT_TRUE(result->tracks.empty());
  EXPECT_FALSE(queue.take_ready());
}

TEST(MeasurementQueue, RejectsRegressingTimesExcessPosesAndWrongFrames) {
  MeasurementQueue queue(2);
  queue.push(robot(2, 0));
  EXPECT_THROW(queue.push(robot(1, 0)), std::invalid_argument);
  queue.push(robot(3, 0));
  EXPECT_THROW(queue.push(robot(4, 0)), std::invalid_argument);
  queue.push(batch(2, {}));
  EXPECT_THROW(queue.push(batch(1, {})), std::invalid_argument);
  auto wrong_frame = batch(3, {});
  wrong_frame.header.frame_id = "world";
  EXPECT_THROW(queue.push(wrong_frame), std::invalid_argument);
}

}  // namespace
