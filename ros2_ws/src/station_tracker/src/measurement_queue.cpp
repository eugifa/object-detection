#include "station_tracker/measurement_queue.hpp"

#include <stdexcept>

namespace station_tracker {
namespace {

std::int64_t nanoseconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

}  // namespace

MeasurementQueue::MeasurementQueue(std::int64_t expected_pose_count)
    : expected_pose_count_(expected_pose_count) {
  if (expected_pose_count < -1) {
    throw std::invalid_argument("expected_pose_count must be -1 or a nonnegative bag message count");
  }
}

void MeasurementQueue::push(const geometry_msgs::msg::PoseStamped& pose) {
  const auto stamp = nanoseconds(pose.header.stamp);
  if (pose.header.frame_id != "world") {
    throw std::invalid_argument("/robot_pose must be expressed in world");
  }
  if (last_pose_stamp_ && stamp < *last_pose_stamp_) {
    throw std::invalid_argument("/robot_pose measurement time moved backwards");
  }
  if (pose_count_ == expected_pose_count_) {
    throw std::invalid_argument("/robot_pose exceeded the expected bag message count");
  }
  poses_.push_back(pose);
  last_pose_stamp_ = stamp;
  ++pose_count_;
}

void MeasurementQueue::push(const geometry_msgs::msg::PoseArray& batch) {
  const auto stamp = nanoseconds(batch.header.stamp);
  if (batch.header.frame_id != "base_link") {
    throw std::invalid_argument("/detections must be expressed in base_link");
  }
  if (last_batch_stamp_ && stamp < *last_batch_stamp_) {
    throw std::invalid_argument("/detections measurement time moved backwards");
  }
  batches_.push_back(batch);
  last_batch_stamp_ = stamp;
}

std::optional<interfaces::msg::TrackArray> MeasurementQueue::take_ready() {
  if (batches_.empty()) {
    return std::nullopt;
  }
  const auto& batch = batches_.front();
  const auto stamp = nanoseconds(batch.header.stamp);
  // An equal-stamp pose may still arrive until we see a later pose or the last bag pose.
  if (pose_count_ != expected_pose_count_ && (!last_pose_stamp_ || *last_pose_stamp_ <= stamp)) {
    return std::nullopt;
  }
  while (!poses_.empty() && nanoseconds(poses_.front().header.stamp) <= stamp) {
    preceding_pose_ = poses_.front().pose;
    poses_.pop_front();
  }
  auto tracks = tracker_.update(batch, preceding_pose_);
  batches_.pop_front();
  return tracks;
}

}  // namespace station_tracker
