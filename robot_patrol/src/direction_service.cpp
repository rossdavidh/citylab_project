#include <algorithm>
#include <array>
#include <cctype>
#include <memory>
#include <string>
#include <utility>

#include <geometry_msgs/msg/twist.hpp>
#include <get_direction_srv/srv/get_direction.hpp>
#include <rclcpp/rclcpp.hpp>

class DirectionService : public rclcpp::Node {
public:
  DirectionService() : Node("direction_service") {
    // Publisher for movement commands
    publisher_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Create the custom Service Server
    service_ = this->create_service<get_direction_srv::srv::GetDirection>(
        "/direction_service",
        std::bind(&DirectionService::handle_direction_request, this,
                  std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Direction Server initialized");
  }

private:
  void handle_direction_request(
      const std::shared_ptr<get_direction_srv::srv::GetDirection::Request>
          request,
      std::shared_ptr<get_direction_srv::srv::GetDirection::Response>
          response) {

    (void)request;
    auto total_dist_sec_right = 0.0;
    auto total_dist_sec_front = 0.0;
    auto total_dist_sec_left = 0.0;
    auto laser_data = request->laser_data;
    auto min_dist_sec_front = laser_data->range_max;

    // if this is our first call, define the sector ranges
    if ((sectors["Left"].first < 1) && (sectors["Left"].second < 1)) {
      int ninety_degrees =
          static_cast<int>((90.0 / 360.0) * msg->ranges.size());
      int onefifty_degrees =
          static_cast<int>((150.0 / 360.0) * msg->ranges.size());
      int twoten_degrees =
          static_cast<int>((210.0 / 360.0) * msg->ranges.size());
      int twoseventy_degrees =
          static_cast<int>((270.0 / 360.0) * msg->ranges.size());
      sectors = {{"Left", {ninety_degrees, onefifty_degrees}},
                 {"Front", {onefifty_degrees + 1, twoten_degrees}},
                 {"Right", {twoten_degrees + 1, twoseventy_degrees}}};
    }

    // find total dist for each sector
    for (const auto &sector : sectors) {
      int start_idx = sector.second.first;
      int end_idx = sector.second.second;

      // Ensure the index range is within bounds
      if (start_idx < static_cast<int>(laser_data->ranges.size()) &&
          end_idx < static_cast<int>(laser_data->ranges.size())) {

        for (auto it = start_idx; it != end_idx; it++) {
          auto dist = laser_data->ranges[it];
          // reject invalid values; any comparison to na returns false,
          // so must use not() to exclude na also
          if (not(dist > range_min)) {
            continue;
          } else if (not(dist < range_max)) {
            continue;
          }
          // treat inf as range_max
          if (!std::isfinite(dist)) {
            dist = laser_data->range_max;
          }
          if (sector.first == "Left") {
            total_dist_sec_left += dist;
          } else if (sector.first == "Right") {
            total_dist_sec_right += dist;
          } else if (sector.first == "Front") {
            total_dist_sec_front += dist;
            if (dist < min_dist_sec_front) {
              min_dist_sec_front = dist;
            }
          } else {
            RCLCPP_ERROR(this->get_logger(),
                         "Sector map has invalid sector name!");
          }
        }
      }
      auto answer = "";
      if (min_dist_sec_front < 0.35) {
        answer = "Front";
      } else if (total_dist_sec_left > total_dist_sec_right) {
        answer = "Left";
      } else {
        answer = "Right";
      }

      response->direction = answer;
    }
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Service<get_direction_srv::srv::GetDirection>::SharedPtr service_;
  std::map<std::string, std::pair<int, int>> sectors = {
      {"Right", {0, 0}}, {"Front" {0, 0}}, {"Left", {0, 0}}};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DirectionService>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}