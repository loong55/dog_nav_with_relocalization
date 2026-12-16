// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

class InitialJointStatePublisher : public rclcpp::Node
{
public:
  InitialJointStatePublisher()
  : Node("initial_joint_state_publisher")
  {
    topic_name_ = this->declare_parameter<std::string>(
      "topic_name", "serial/gimbal_joint_state");
    publish_rate_ = this->declare_parameter<double>("publish_rate", 200.0);
    joint_names_ = this->declare_parameter<std::vector<std::string>>(
      "joint_names",
      {
        "gimbal_pitch_joint",
        "gimbal_yaw_joint",
        "gimbal_pitch_odom_joint",
        "gimbal_yaw_odom_joint",
      });
    joint_positions_ = this->declare_parameter<std::vector<double>>(
      "joint_positions", {0.0, 0.0, 0.0, 0.0});

    if (joint_names_.empty()) {
      RCLCPP_ERROR(get_logger(), "Parameter `joint_names` must not be empty.");
      throw std::invalid_argument("joint_names is empty");
    }

    if (joint_names_.size() != joint_positions_.size()) {
      RCLCPP_ERROR(
        get_logger(),
        "Parameter size mismatch: joint_names(%zu) != joint_positions(%zu).",
        joint_names_.size(), joint_positions_.size());
      throw std::invalid_argument("joint_names and joint_positions size mismatch");
    }

    if (publish_rate_ <= 0.0) {
      RCLCPP_ERROR(get_logger(), "Parameter `publish_rate` must be greater than 0.");
      throw std::invalid_argument("publish_rate must be greater than 0");
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(topic_name_, 10);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_)),
      std::bind(&InitialJointStatePublisher::publishJointState, this));

    RCLCPP_INFO(
      get_logger(), "Publishing initialized joint states to `%s` at %.2f Hz.",
      topic_name_.c_str(), publish_rate_);
  }

private:
  void publishJointState()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->now();
    msg.name = joint_names_;
    msg.position = joint_positions_;
    joint_state_pub_->publish(msg);
  }

  std::string topic_name_;
  double publish_rate_;
  std::vector<std::string> joint_names_;
  std::vector<double> joint_positions_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InitialJointStatePublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
