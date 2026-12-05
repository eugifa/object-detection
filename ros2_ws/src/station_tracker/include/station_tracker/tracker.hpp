#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "interfaces/msg/track_array.hpp"

namespace station_tracker {

class Tracker {
 public:
  interfaces::msg::TrackArray update(const geometry_msgs::msg::PoseArray& batch,
                                     const std::optional<geometry_msgs::msg::Pose>& robot_pose);

 private:
  class Station {
   public:
    Station(const geometry_msgs::msg::Point& measurement, double yaw, std::int64_t time);
    void observe(const geometry_msgs::msg::Point& measurement, double yaw, std::int64_t time);
    bool confirmed() const { return history_.size() >= 2; }
    void assign_id(std::uint32_t id) { estimate_.station_id = id; }
    const interfaces::msg::Track& estimate() const { return estimate_; }
    std::int64_t last_seen() const { return last_seen_; }

   private:
    std::deque<std::pair<geometry_msgs::msg::Point, double>> history_;
    interfaces::msg::Track estimate_;
    double heading_;
    std::int64_t last_seen_;
  };

  std::uint64_t next_id_ = 0;
  std::vector<Station> stations_;
};

}  // namespace station_tracker
