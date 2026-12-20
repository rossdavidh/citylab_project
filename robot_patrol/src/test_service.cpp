#include "rclcpp/publisher_options.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <cmath>
#include <get_direction_srv/srv/get_direction.hpp>
#include <limits>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <string>

using namespace std::chrono_literals;

class TestService : public rclcpp::Node {
public:
  TestService() : Node("test_service_node") {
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
        std::bind(&TestService::laserscan_callback, this,
                  std::placeholders::_1),
        sub_options);

    timer_action_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&TestService::determine_action_callback, this),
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

    RCLCPP_INFO(this->get_logger(), "Client Ready");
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
            RCLCPP_INFO(this->get_logger(), "Response Received");
            // RCLCPP_INFO(this->get_logger(), response->direction.c_str());
          };
      client_->async_send_request(request, result_callback);
      RCLCPP_INFO(this->get_logger(), "Request Sent");
    }
  }

private:
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_1_;
  rclcpp::CallbackGroup::SharedPtr mutuallyexclusive_group_2_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      subscriber_laser_;
  rclcpp::TimerBase::SharedPtr timer_action_;
  sensor_msgs::msg::LaserScan::SharedPtr laser_data;
  rclcpp::Client<get_direction_srv::srv::GetDirection>::SharedPtr client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TestService>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}