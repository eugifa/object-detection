#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "station_tracker/tracker.hpp"

namespace station_tracker {

class MeasurementQueue {
 public:
  explicit MeasurementQueue(std::int64_t expected_pose_count = -1);
  void push(const geometry_msgs::msg::PoseStamped& pose);
  void push(const geometry_msgs::msg::PoseArray& batch);
  std::optional<interfaces::msg::TrackArray> take_ready();

 private:
  std::int64_t expected_pose_count_;
  std::int64_t pose_count_ = 0;
  std::optional<std::int64_t> last_pose_stamp_;
  std::optional<std::int64_t> last_batch_stamp_;
  std::deque<geometry_msgs::msg::PoseStamped> poses_;
  std::deque<geometry_msgs::msg::PoseArray> batches_;
  std::optional<geometry_msgs::msg::Pose> preceding_pose_;
  Tracker tracker_;
};

}  // namespace station_tracker
