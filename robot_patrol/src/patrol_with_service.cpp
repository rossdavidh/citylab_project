#include "rclcpp/publisher_options.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <get_direction_srv/srv/get_direction.hpp>
#include <limits>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <string>

using namespace std::chrono_literals;

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol_node") {
    // Create two mutually exclusive callback groups
    mutuallyexclusive_group_1_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    mutuallyexclusive_group_2_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/fastbot_1/cmd_vel", 10);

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

    // client to call service that returns direction
    std::string name_service = "/direction_service";
    client_ =
        this->create_client<get_direction_srv::srv::GetDirection>(name_service);

    // Wait for the service to be available (checks every second)
    while (!client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(),
                     "Interrupted while waiting for the service. Exiting.");
        return;
      }
      RCLCPP_INFO(this->get_logger(),
                  "Service %s not available, waiting again...",
                  name_service.c_str());
    }

    RCLCPP_INFO(this->get_logger(), "Patrol Node Ready...");
  }

private:
  void laserscan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // store msg in a class variable laser_data
    laser_data = msg;
  }

  void determine_action_callback() {
    if (laser_data) {
      // Create and fill a Turn request
      auto request =
          std::make_shared<get_direction_srv::srv::GetDirection::Request>();
      request->laser_data = *laser_data;
      auto result_callback =
          [this](
              rclcpp::Client<get_direction_srv::srv::GetDirection>::SharedFuture
                  future) {
            auto response = future.get();
            RCLCPP_INFO(this->get_logger(), response->direction.c_str());
            auto direction_ = response->direction.c_str();
            auto action = geometry_msgs::msg::Twist();
            if (strcmp(direction_, "Front") == 0) {
              action.linear.x = 0.1; // Move forward
              action.angular.z = 0.0;
            } else if (strcmp(direction_, "Left") == 0) {
              action.linear.x = 0.1;
              action.angular.z = 0.5; // Turn left
            } else if (strcmp(direction_, "Right") == 0) {
              action.linear.x = 0.1;
              action.angular.z = -0.5; // Turn right
            } else {
              RCLCPP_ERROR(this->get_logger(),
                           "Invalid direciton received from service");
            }

            publisher_->publish(action);
          };
      client_->async_send_request(request, result_callback);
    }
  }
  /*void determine_action_callback() {

    // Determine suggested action based on detection
    auto action = geometry_msgs::msg::Twist();
    // FIXME: call service to receive direction_
    auto direction_ = "Right";
    // If an obstacle is detected in either front sector, continue turning
    if (strcmp(direction_, "Front") == 0) {
      action.linear.x = 0.1; // Move forward
      action.angular.z = 0.0;
    } else if (strcmp(direction_, "Left")) {
      action.linear.x = 0.1;
      action.angular.z = 0.5; // Turn left
    } else if (strcmp(direction_, "Right")) {
      action.linear.x = 0.1;
      action.angular.z = -0.5; // Turn right
    } else {
      RCLCPP_ERROR(this->get_logger(),
                   "Invalid direciton received from service");
    }

    publisher_->publish(action);
  }*/

private:
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_1_;
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_2_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_laser_;
  rclcpp::TimerBase::SharedPtr timer_action_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  sensor_msgs::msg::LaserScan::SharedPtr laser_data;
  rclcpp::Client<get_direction_srv::srv::GetDirection>::SharedPtr client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Patrol>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}