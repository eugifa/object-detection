#include "station_tracker/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace station_tracker {
namespace {

using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;
constexpr double pi = 3.14159265358979323846;
constexpr double association_radius = 0.20;
constexpr std::int64_t visibility_ns = 1'000'000'000;
constexpr std::size_t window_size = 10;

double input_heading(const Pose& pose) {
  const auto& q = pose.orientation;
  if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return static_cast<float>(
      std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)));
}

struct Observation {
  Point position;
  double yaw;
  std::size_t detection_index;
};

bool nearby(const Point& a, const Point& b) {
  return std::hypot(a.x - b.x, a.y - b.y) < association_radius;
}

std::vector<Observation> world_observations(const geometry_msgs::msg::PoseArray& batch,
                                            const Pose& robot_pose) {
  // The tracking model consumes float32 measurements and uses double for its estimates.
  const double robot_x = static_cast<float>(robot_pose.position.x);
  const double robot_y = static_cast<float>(robot_pose.position.y);
  const double robot_yaw = input_heading(robot_pose);
  const double cosine = std::cos(robot_yaw);
  const double sine = std::sin(robot_yaw);

  std::vector<Observation> observations;
  observations.reserve(batch.poses.size());
  for (std::size_t i = 0; i < batch.poses.size(); ++i) {
    const auto& local = batch.poses[i];
    const double local_x = static_cast<float>(local.position.x);
    const double local_y = static_cast<float>(local.position.y);
    Point point;
    point.x = robot_x + local_x * cosine - local_y * sine;
    point.y = robot_y + local_x * sine + local_y * cosine;
    const double yaw = input_heading(local) + robot_yaw;
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(yaw)) {
      observations.push_back({point, yaw, i});
    }
  }
  return observations;
}

}  // namespace

Tracker::Station::Station(const Point& measurement, double yaw, std::int64_t time)
    : heading_(std::remainder(yaw, 2 * pi)) {
  observe(measurement, yaw, time);
}

void Tracker::Station::observe(const Point& measurement, double yaw, std::int64_t time) {
  // A station axis repeats every half turn. Store all samples on the track's continuous branch.
  const double aligned = heading_ + std::remainder(yaw - heading_, pi);
  history_.emplace_back(measurement, aligned);
  if (history_.size() > window_size) {
    history_.pop_front();
  }

  Point sum;
  double angle_sum = 0;
  for (const auto& [point, angle] : history_) {
    sum.x += point.x;
    sum.y += point.y;
    angle_sum += angle;
  }
  const auto count = history_.size();
  auto& pose = estimate_.pose;
  pose.position.x = sum.x / count;
  pose.position.y = sum.y / count;
  heading_ = angle_sum / count;
  pose.orientation.z = std::sin(heading_ / 2);
  pose.orientation.w = std::cos(heading_ / 2);

  double xx = 0, xy = 0, yy = 0;
  for (const auto& sample : history_) {
    const double dx = sample.first.x - pose.position.x;
    const double dy = sample.first.y - pose.position.y;
    xx += dx * dx;
    xy += dx * dy;
    yy += dy * dy;
  }
  estimate_.position_covariance = {xx / count, xy / count, xy / count, yy / count};
  last_seen_ = time;
}

interfaces::msg::TrackArray Tracker::update(
    const geometry_msgs::msg::PoseArray& batch, const std::optional<Pose>& robot_pose) {
  const auto& stamp = batch.header.stamp;
  const std::int64_t time = static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
  const auto expired = [time](const Station& station) {
    return time - station.last_seen() > visibility_ns;
  };
  stations_.erase(std::remove_if(stations_.begin(), stations_.end(), [&](const Station& station) {
                    return !station.confirmed() && expired(station);
                  }), stations_.end());

  const auto observations = robot_pose ? world_observations(batch, *robot_pose) : std::vector<Observation>{};
  std::vector<std::vector<std::size_t>> candidates(stations_.size());
  std::vector<std::size_t> station_counts(observations.size());
  for (std::size_t i = 0; i < stations_.size(); ++i) {
    for (std::size_t j = 0; j < observations.size(); ++j) {
      if (nearby(stations_[i].estimate().pose.position, observations[j].position)) {
        candidates[i].push_back(j);
        ++station_counts[j];
      }
    }
  }

  interfaces::msg::TrackArray result;
  result.header = batch.header;
  result.header.frame_id = "world";
  for (std::size_t i = 0; i < stations_.size(); ++i) {
    auto& station = stations_[i];
    const auto& matches = candidates[i];
    std::int64_t detection_index = -1;
    if (matches.size() == 1 && station_counts[matches.front()] == 1) {
      const auto j = matches.front();
      if (!station.confirmed()) {
        if (next_id_ > std::numeric_limits<std::uint32_t>::max()) {
          throw std::overflow_error("No station IDs available");
        }
        station.assign_id(static_cast<std::uint32_t>(next_id_++));
      }
      station.observe(observations[j].position, observations[j].yaw, time);
      detection_index = static_cast<std::int64_t>(observations[j].detection_index);
    }
    if (station.confirmed() && !expired(station)) {
      result.tracks.push_back(station.estimate());
      result.tracks.back().detection_index = detection_index;
    }
  }

  for (std::size_t j = 0; j < observations.size(); ++j) {
    if (station_counts[j] != 0) continue;
    const auto& observation = observations[j];
    const bool isolated = std::none_of(observations.begin(), observations.end(), [&](const auto& other) {
      return &other != &observation && nearby(other.position, observation.position);
    });
    if (isolated) stations_.emplace_back(observation.position, observation.yaw, time);
  }
  return result;
}

}  // namespace station_tracker
