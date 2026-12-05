#include <cstdlib>
#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "station_tracker/measurement_queue.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace station_tracker {

class StationTrackerNode : public rclcpp::Node {
 public:
  StationTrackerNode()
      : Node("station_tracker"),
        measurements_(declare_parameter<std::int64_t>("expected_pose_count", -1)) {
    auto qos = rclcpp::QoS(rclcpp::KeepAll()).reliable();
    if (declare_parameter<bool>("transient_local", false)) {
      qos.transient_local();
    }
    tracks_ = create_publisher<interfaces::msg::TrackArray>("/tracks", qos);
    poses_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/robot_pose", qos, [this](const geometry_msgs::msg::PoseStamped& pose) {
          measurements_.push(pose);
          publish_ready();
        });
    detections_ = create_subscription<geometry_msgs::msg::PoseArray>(
        "/detections", qos, [this](const geometry_msgs::msg::PoseArray& batch) {
          measurements_.push(batch);
          publish_ready();
        });
    ready_ = create_service<std_srvs::srv::Trigger>(
        "~/ready", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = poses_->get_publisher_count() > 0 &&
                              detections_->get_publisher_count() > 0 &&
                              tracks_->get_subscription_count() > 0;
        });
  }

 private:
  void publish_ready() {
    while (auto tracks = measurements_.take_ready()) {
      tracks_->publish(*tracks);
    }
  }

  MeasurementQueue measurements_;
  rclcpp::Publisher<interfaces::msg::TrackArray>::SharedPtr tracks_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr poses_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr detections_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_;
};

}  // namespace station_tracker

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<station_tracker::StationTrackerNode>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("station_tracker"), "%s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
