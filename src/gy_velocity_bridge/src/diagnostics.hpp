#pragma once
#include "trace_queue.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <locale>
#include <iomanip>
#include <sstream>

namespace gy {
// Only used on the ROS executor. Timestamps describe local events, not
// message source stamps or measured robot response times.
class Diagnostics {
  using Twist = geometry_msgs::msg::TwistStamped;
  using Sdk = geometry_msgs::msg::Vector3Stamped;
  using Text = std_msgs::msg::String;
 public:
  TraceQueue queue;
  Diagnostics(rclcpp::Node &node, std::string mode, std::string axes)
      : mode_(mode), axes_(axes) {
    rclcpp::QoS qos(rclcpp::KeepLast(64));
    qos.best_effort().durability_volatile();
    raw_ = node.create_publisher<Twist>("/gy_bridge/cmd_raw",qos);
    limited_ = node.create_publisher<Twist>("/gy_bridge/cmd_limited",qos);
    sdk_ = node.create_publisher<Sdk>("/gy_bridge/sdk_command",qos);
    status_ = node.create_publisher<Text>("/gy_bridge/status",qos);
  }

  void raw(const geometry_msgs::msg::Twist &v, int64_t ns) noexcept {
    try {
      Twist msg;
      msg.header.stamp = rclcpp::Time(ns);
      msg.twist = v;
      raw_->publish(msg);
    } catch (...) { ++errors_; }
  }

  void drain(unsigned limit = 32) noexcept {
    TimedEvent t;
    while (limit-- && queue.pop(t)) {
      try { publish(t); } catch (...) { ++errors_; }
    }
  }
 private:
  void publish(const TimedEvent &t) {
    const Event &e = t.data;
    const auto op = e.action;
    const bool attempt = op == Action::move || op == Action::stop;
    const auto &v = e.command;
    if (attempt || op == Action::idle) {
      Twist msg;
      msg.header.stamp = rclcpp::Time(t.wall_ns);
      msg.twist.linear.x = v.forward;
      msg.twist.linear.y = v.lateral;
      msg.twist.angular.z = v.yaw;
      limited_->publish(msg);
    }
    if (attempt) {
      Sdk msg;
      msg.header.stamp = rclcpp::Time(t.wall_ns);
      msg.vector.x = v.lateral;
      msg.vector.y = v.forward;
      msg.vector.z = v.yaw;
      sdk_->publish(msg);
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::boolalpha << std::setprecision(10)
        << "{\"stamp_ns\":" << t.wall_ns << ",\"input_ns\":" << e.input_ns
        << ",\"mode\":\"" << mode_ << "\",\"input_axes\":\"" << axes_
        << "\",\"action\":\"" << action_name(op) << "\",\"state\":\"" << label(e.state)
        << "\",\"control\":" << e.control << ",\"rc\":";
    if (op == Action::move_result || op == Action::stop_result || op == Action::init)
      out << e.rc;
    else out << "null";
    out << ",\"scale\":" << e.scale << ",\"spin\":" << e.spin
        << ",\"low_forward\":" << e.low << ",\"tick_age_ms\":" << e.age_ms
        << ",\"rpc_ms\":" << t.rpc_ms << ",\"queue_dropped\":" << queue.dropped()
        << ",\"publish_errors\":" << errors_ << "}";
    Text status;
    status.data = out.str();
    status_->publish(status);
  }
  const std::string mode_, axes_;
  unsigned errors_ = 0;
  rclcpp::Publisher<Twist>::SharedPtr raw_, limited_;
  rclcpp::Publisher<Sdk>::SharedPtr sdk_;
  rclcpp::Publisher<Text>::SharedPtr status_;
};
}  // namespace gy
