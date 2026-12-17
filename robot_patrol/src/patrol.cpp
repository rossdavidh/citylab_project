#include "rclcpp/publisher_options.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <limits>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <string>

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol_node") {
    // Create two mutually exclusive callback groups
    mutuallyexclusive_group_1_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    mutuallyexclusive_group_2_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    // Set up laserscan for first callback group
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = mutuallyexclusive_group_1_;
    subscriber_laser_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/fastbot_1/scan", 10,
        std::bind(&Patrol::laserscan_callback, this, std::placeholders::_1),
        sub_options);

    timer_action_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&Patrol::determine_action_callback, this),
        mutuallyexclusive_group_2_);

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/fastbot_1/cmd_vel", 10);

    // Initialize state variables
    distance_from_obstacle_ = std::numeric_limits<float>::infinity();

    RCLCPP_INFO(this->get_logger(), "Patrol Node Ready...");
  }

private:
  void laserscan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {

    // Initialize the minimum distances for each sector, etc
    std::map<std::string, float> min_distances;
    std::map<std::string, float> max_distances;
    for (const auto &sector : sectors) {
      min_distances[sector.first] = std::numeric_limits<float>::infinity();
      max_distances[sector.first] = 0.0f;
    }
    safest_direction = "";
    overall_min_distance = std::numeric_limits<float>::infinity();
    float overall_max_distance = 0.0f;
    auto range_min = msg->range_min;
    auto range_max = msg->range_max;

    // if we have not set the sector indices yet, do it now
    if ((sectors["Left"].first < 1) && (sectors["Left"].second < 1)) {
      int twenty_degrees =
          static_cast<int>((20.0 / 360.0) * msg->ranges.size());
      int ninety_degrees =
          static_cast<int>((90.0 / 360.0) * msg->ranges.size());
      int twoseventy_degrees =
          static_cast<int>((270.0 / 360.0) * msg->ranges.size());
      int threeforty_degrees =
          static_cast<int>((340.0 / 360.0) * msg->ranges.size());
      /*for (auto idx = 0; idx < msg->ranges.size(); idx++) {
        RCLCPP_INFO(this->get_logger(), (std::to_string(idx) + ": " +
                                         std::to_string(msg->ranges[idx]))
                                            .c_str());
      }*/

      sectors = {{"Left", {twenty_degrees + 1, ninety_degrees}},
                 {"Front_Left", {0, twenty_degrees}},
                 {"Front_Right", {threeforty_degrees, msg->ranges.size() - 1}},
                 {"Right", {twoseventy_degrees, threeforty_degrees - 1}}};
      for (const auto &alsosector : sectors) {
        RCLCPP_INFO(this->get_logger(),
                    ("Sectors..." + alsosector.first +
                     std::to_string(alsosector.second.first) + ", " +
                     std::to_string(alsosector.second.second))
                        .c_str());
      }
    }
    for (const auto &sector : sectors) {
      int start_idx = sector.second.first;
      int end_idx = sector.second.second;
      bool is_front = (sector.first.find("Front") != std::string::npos);
      bool is_left = (sector.first.find("Left") != std::string::npos);

      // Ensure the index range is within bounds
      if (start_idx < static_cast<int>(msg->ranges.size()) &&
          end_idx < static_cast<int>(msg->ranges.size())) {

        for (auto it = start_idx; it != end_idx; it++) {
          // reject invalid values
          auto dist = msg->ranges[it];
          if (!std::isfinite(dist)) {
            continue;
          } else if (not(dist > range_min)) {
            continue;
          } else if (not(dist < range_max)) {
            continue;
          }

          // if it is the closest we've seen in this sector, save it
          if (dist < min_distances[sector.first]) {
            min_distances[sector.first] = dist;
          }
          // if it is the biggest we've seen in this sector, save it
          if (dist > max_distances[sector.first]) {
            max_distances[sector.first] = dist;
          }
        }
        // what did we learn from this sector?
        if (max_distances[sector.first] > overall_max_distance) {
          // overall max distance is in this sector, so if we are blocked
          // then this is the direction to turn
          if (is_left) {
            safest_direction = "Left";
          } else {
            safest_direction = "Right";
          }
          overall_max_distance = max_distances[sector.first];
        }
        // only update overall_min_distance if it's a front sector
        if (is_front && (min_distances[sector.first] < overall_min_distance)) {
          overall_min_distance = min_distances[sector.first];
        }
        RCLCPP_INFO(this->get_logger(),
                    (sector.first + " " +
                     std::to_string(max_distances[sector.first]) + " " +
                     safest_direction + std::to_string(overall_max_distance))
                        .c_str());
      } else {
        RCLCPP_INFO(this->get_logger(),
                    ("problem with idxs" + sector.first).c_str());
      }
    }
  }

  void determine_action_callback() {
    // Define the threshold for obstacle detection
    float obstacle_threshold = 0.35; // meters

    // Determine suggested action based on detection
    auto action = geometry_msgs::msg::Twist();
    auto clear_path = overall_min_distance > obstacle_threshold;

    // If an obstacle is detected in either front sector, continue turning
    if (clear_path) {
      action.linear.x = 0.1; // Move forward
      action.angular.z = 0.0;
      // RCLCPP_INFO(this->get_logger(), "No obstacles, moving forward.");
    } else if (safest_direction == "Left") {
      current_direction = "Left";
      action.linear.x = 0.05;
      action.angular.z = 0.5; // Turn left
      RCLCPP_INFO(this->get_logger(),
                  ("Obstacle " + std::to_string(overall_min_distance) +
                   " ahead, turning to left.")
                      .c_str());
    } else {
      current_direction = "Right";
      action.linear.x = 0.05;
      action.angular.z = -0.5; // Turn right
      RCLCPP_INFO(this->get_logger(),
                  ("Obstacle " + std::to_string(overall_min_distance) +
                   " ahead, turning to right.")
                      .c_str());
    }

    publisher_->publish(action);
  }

private:
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_1_;
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_2_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_laser_;
  rclcpp::TimerBase::SharedPtr timer_action_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  float distance_from_obstacle_;
  std::map<std::string, std::pair<int, int>> sectors = {{"Right", {0, 0}},
                                                        {"Front_Right", {0, 0}},
                                                        {"Front_Left", {0, 0}},
                                                        {"Left", {0, 0}}};
  float overall_min_distance;
  std::string safest_direction;
  std::string current_direction;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Patrol>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}