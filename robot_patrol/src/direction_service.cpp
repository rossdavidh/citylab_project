#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include <get_direction_srv/srv/get_direction.hpp>
#include <rclcpp/rclcpp.hpp>

class DirectionService : public rclcpp::Node {
public:
  DirectionService() : Node("direction_service") {

    // Create the custom Service Server
    service_ = this->create_service<get_direction_srv::srv::GetDirection>(
        "/direction_service",
        std::bind(&DirectionService::handle_direction_request, this,
                  std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Service Server Ready");
  }

private:
  void handle_direction_request(
      const std::shared_ptr<get_direction_srv::srv::GetDirection::Request>
          request,
      std::shared_ptr<get_direction_srv::srv::GetDirection::Response>
          response) {

    //(void)request;
    RCLCPP_INFO(this->get_logger(), "Request Received");
    auto total_dist_sec_right = 0.0;
    auto total_dist_sec_front = 0.0;
    auto total_dist_sec_left = 0.0;
    auto laser_data = request->laser_data;
    auto min_dist_sec_front = laser_data.range_max;
    int idx_max = static_cast<int>(laser_data.ranges.size()) - 1;

    // if this is our first call, define the sector ranges
    if ((sectors["Left"].first < 1) && (sectors["Left"].second < 1)) {
      idx_max = static_cast<int>(laser_data.ranges.size()) - 1;
      auto rad_conv = M_PI / 180;
      int thirty_deg =
          static_cast<int>(((30 * rad_conv) - laser_data.angle_min) /
                           laser_data.angle_increment);
      int ninety_deg =
          static_cast<int>(((90 * rad_conv) - laser_data.angle_min) /
                           laser_data.angle_increment);
      int twoseventy_deg =
          static_cast<int>(((270 * rad_conv) - laser_data.angle_min) /
                           laser_data.angle_increment);
      int threethirty_deg =
          static_cast<int>(((330 * rad_conv) - laser_data.angle_min) /
                           laser_data.angle_increment);
      sectors = {{"Right", {twoseventy_deg, threethirty_deg}},
                 {"Front_left", {threethirty_deg + 1, idx_max}},
                 {"Front_right", {0, thirty_deg}},
                 {"Left", {thirty_deg + 1, ninety_deg}}};
      /*RCLCPP_INFO(this->get_logger(),
                  ("Left: " + std::to_string(twoseventy_deg) + ", " +
                   std::to_string(threethirty_deg))
                      .c_str());
      RCLCPP_INFO(this->get_logger(),
                  ("Front: " + std::to_string(threethirty_deg + 1) + ", " +
                   std::to_string(thirty_deg))
                      .c_str());
      RCLCPP_INFO(this->get_logger(),
                  ("Right: " + std::to_string(thirty_deg + 1) + ", " +
                   std::to_string(ninety_deg))
                      .c_str());*/
    }
    min_dist_sec_front = laser_data.range_max;
    // find total dist for each sector
    for (const auto &sector : sectors) {
      int start_idx = sector.second.first;
      int end_idx = sector.second.second;
      auto dist = 0.0;

      // Ensure the index range is within bounds
      if ((start_idx <= idx_max) && (end_idx <= idx_max)) {

        for (auto it = start_idx; it <= end_idx; it++) {
          if (std::isnan(dist)) {
            continue;
          }
          if ((laser_data.ranges[it] > laser_data.range_max) ||
              (laser_data.ranges[it] < laser_data.range_min)) {
            continue;
          }
          // treat inf as range_max
          if (!std::isfinite(dist) && (std::isfinite(laser_data.range_max))) {
            dist = laser_data.range_max;
          } else if (!std::isfinite(dist)) {
            dist = 1.0;
          } else {
            dist = laser_data.ranges[it];
          }

          if (sector.first == "Left") {
            total_dist_sec_left += dist;
          } else if (sector.first == "Right") {
            total_dist_sec_right += dist;
          } else if ((sector.first == "Front_left") ||
                     (sector.first == "Front_right")) {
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
      /* else {
        RCLCPP_ERROR(this->get_logger(),
                     ("odd index: " + std::to_string(start_idx) + ", " +
                      std::to_string(end_idx) + ", max " +
                      std::to_string(idx_max))
                         .c_str());
      }*/
    }
    auto answer = "";
    /*RCLCPP_INFO(this->get_logger(),
                ("mflr: " + std::to_string(min_dist_sec_front) + ", " +
                 std::to_string(total_dist_sec_front) + ", " +
                 std::to_string(total_dist_sec_left) + ", " +
                 std::to_string(total_dist_sec_right))
                    .c_str());*/
    if (min_dist_sec_front > 0.35) {
      answer = "Front";
    } else if (total_dist_sec_left > total_dist_sec_right) {
      answer = "Left";
    } else {
      answer = "Right";
    }

    response->direction = answer;
    RCLCPP_INFO(this->get_logger(), "Request Completed");
  }

private:
  rclcpp::Service<get_direction_srv::srv::GetDirection>::SharedPtr service_;
  std::map<std::string, std::pair<int, int>> sectors = {{"Right", {0, 0}},
                                                        {"Front_left", {0, 0}},
                                                        {"Front_right", {0, 0}},
                                                        {"Left", {0, 0}}};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DirectionService>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}