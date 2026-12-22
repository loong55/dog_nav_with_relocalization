#include "runtime.hpp"
#include "diagnostics.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <cstdint>
#include <filesystem>
#include <string>
#ifdef GY_WITH_SDK
#include <dlfcn.h>
#endif

namespace gy {
std::unique_ptr<Backend> load_sdk() {
#ifdef GY_WITH_SDK
  const auto file = std::filesystem::read_symlink("/proc/self/exe").parent_path() /
                    "gy_wheel_507.so";
  // Keep the module loaded for the lifetime of the process (vendor DDS threads).
  void *module = dlopen(file.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!module) throw std::runtime_error(dlerror());
  auto factory = reinterpret_cast<CreateBackend>(dlsym(module, "gy_create_wheel"));
  if (!factory) throw std::runtime_error("missing gy_create_wheel");
  auto result = std::unique_ptr<Backend>(factory());
  if (!result) throw std::runtime_error("SDK backend unavailable");
  return result;
#else
  throw std::runtime_error("mode=sdk requires a build with GY_SDK_ROOT");
#endif
}

struct Output {
  std::unique_ptr<Backend> real;
  rclcpp::Logger log;
  const rclcpp::Node &node;
  State previous = State::waiting;
  Clock::time_point next_log{};

  int init() { return real ? real->init() : 0; }
  int GetSdkSwitch() {
    return real ? real->GetSdkSwitch() : int(node.get_parameter("mock_control").as_bool());
  }
  int Move(double lm, double vm, double lrm) {
    if (real) {
      const int rc = real->Move(lm, vm, lrm);
      if (rc == 0 && !reported_move) {
        reported_move = true;
        RCLCPP_INFO(log, "[SDK] Move accepted (rc=0)");
      }
      return rc;
    }
    const auto now = Clock::now();
    if (now >= next_log) {
      RCLCPP_INFO(log, "DRY RUN Move(lm=%.9g, vm=%.9g, lrm=%.9g)", lm, vm, lrm);
      next_log = now + std::chrono::milliseconds(250);
    }
    return 0;
  }
  bool reported_move = false;
  int StopMove() {
    if (real) {
      const int rc = real->StopMove();
      reported_move = false;
      if (rc == 0) RCLCPP_INFO(log, "[SDK] StopMove accepted (rc=0)");
      return rc;
    }
    RCLCPP_INFO(log, "DRY RUN StopMove()");
    return 0;
  }
  void report(State state) {
    if (previous == state) return;
    previous = state;
    if (state == State::active) return;
    next_log = {};
    RCLCPP_INFO(log, "%s no Move (%s)", real ? "SDK" : "DRY RUN", label(state));
  }
};

class VelocityNode final : public rclcpp::Node {
 public:
  VelocityNode() : Node("gy_velocity_bridge") {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto mode = declare_parameter<std::string>("mode", "dry_run", fixed);
    if (mode != "sdk" && mode != "dry_run")
      throw std::invalid_argument("mode must be dry_run or sdk");
    settings_.hardware = mode == "sdk";
    const auto topic = declare_parameter<std::string>("input_topic", "/gydog/cmd_vel", fixed);
    const auto type = declare_parameter<std::string>("input_type", "Twist", fixed);
    const auto reliability = declare_parameter<std::string>("reliability", "reliable", fixed);
    settings_.period = std::chrono::milliseconds(
        declare_parameter<int64_t>("period_ms", 50, fixed));
    settings_.timeout = std::chrono::milliseconds(
        declare_parameter<int64_t>("timeout_ms", 450, fixed));
    auto &l = settings_.limits;
    const auto axes = declare_parameter<std::string>("input_axes", "ros", fixed);
    if (axes != "ros" && axes != "sdk") throw std::invalid_argument("input_axes must be ros or sdk");
    sdk_axes_ = axes == "sdk";
    l.spin_xy_epsilon = declare_parameter<double>("spin_xy_epsilon", .01, fixed);
    l.min_forward_abs = declare_parameter<double>("min_forward_abs", 0., fixed);
    l.gross_factor = declare_parameter<double>("gross_factor", 2., fixed);
    l.retry_stop = declare_parameter<bool>("retry_stop", true, fixed);
    l.caps.forward = declare_parameter<double>("max_forward", 1.5, fixed);
    l.caps.reverse = declare_parameter<double>("max_reverse", 0.5, fixed);
    l.caps.lateral = declare_parameter<double>("max_lateral", 0.4, fixed);
    l.caps.yaw = declare_parameter<double>("max_wz", 0.85, fixed);
    auto &y = settings_.yaw;
    const auto yaw_mode = declare_parameter<std::string>(
        "yaw_mode", "off", fixed);
    if (yaw_mode != "off" && yaw_mode != "velocity" && yaw_mode != "odom")
      throw std::invalid_argument("yaw_mode must be off, velocity or odom");
    y.enabled = yaw_mode != "off";
    y.use_odom = yaw_mode == "odom";
    y.follow_reverse = declare_parameter<bool>("yaw_follow_reverse", false, fixed);
    y.stop_on_feedback_loss = declare_parameter<bool>("stop_on_feedback_loss", true, fixed);
    y.kp = declare_parameter<double>("yaw_kp", y.kp, fixed);
    y.min_speed = declare_parameter<double>("yaw_min_speed", y.min_speed, fixed);
    y.deadband = declare_parameter<double>("yaw_deadband", y.deadband, fixed);
    y.max_rate = declare_parameter<double>("yaw_max_rate", y.max_rate, fixed);
    y.slew = declare_parameter<double>("yaw_rise", y.slew, fixed);
    y.feedback_timeout = std::chrono::milliseconds(
        declare_parameter<int64_t>("yaw_odom_timeout_ms", 150, fixed));
    const auto odom_topic = declare_parameter<std::string>("yaw_odom_topic", "", fixed);
    validate(settings_);
    diagnostics_ = std::make_unique<Diagnostics>(*this, mode, axes);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      diagnostics_->drain();
    });
    reset_ = create_service<std_srvs::srv::Trigger>("~/reset_fault",
        [this](std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = box_.request_reset();
          response->message = response->success
              ? "Reset queued. Wait for RESET OK before resuming."
              : "Not resettable: check fault, stop acknowledgement and idle input.";
        });
    RCLCPP_INFO_STREAM(get_logger(), "GY 0.9.0 limits forward/reverse/lateral/wz="
        << l.caps.forward << "/" << l.caps.reverse << "/" << l.caps.lateral << "/"
        << l.caps.yaw << " gross_factor=" << l.gross_factor
        << " retry=" << l.retry_stop << " yaw_kp=" << y.kp << " yaw_max_rate=" << y.max_rate);
    if (y.use_odom) {
      if (odom_topic.empty() || odom_topic == topic)
        throw std::invalid_argument("set yaw_odom_topic to a separate odometry topic");
      using Odom = nav_msgs::msg::Odometry;
      odom_ = create_subscription<Odom>(odom_topic, rclcpp::SensorDataQoS().keep_last(1),
          [this](Odom::ConstSharedPtr msg) {
            const auto &q = msg->pose.pose.orientation;
            box_.heading(q.x, q.y, q.z, q.w);
          });
    }
    if (!settings_.hardware) declare_parameter<bool>("mock_control", true);
    if (topic.empty()) throw std::invalid_argument("empty input_topic");
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.durability_volatile();
    if (reliability == "best_effort") qos.best_effort();
    else if (reliability == "reliable") qos.reliable();
    else throw std::invalid_argument("invalid reliability");
    using geometry_msgs::msg::Twist;
    using geometry_msgs::msg::TwistStamped;
    if (type == "Twist") {
      sub_ = create_subscription<Twist>(topic, qos, [this](Twist::ConstSharedPtr m) {
        accept(*m);
      });
    } else if (type == "TwistStamped") {
      sub_ = create_subscription<TwistStamped>(topic, qos, [this](TwistStamped::ConstSharedPtr m) {
        accept(m->twist);
      });
    } else throw std::invalid_argument("input_type must be Twist or TwistStamped");
    RCLCPP_INFO_STREAM(get_logger(), "mode=" << mode << " yaw_mode=" << yaw_mode
        << " input_axes=" << axes << " topic=" << sub_->get_topic_name()
        << " type=" << type << " qos=" << reliability << " volatile depth=1 period_ms="
        << settings_.period.count() << " timeout_ms=" << settings_.timeout.count());
  }

  ~VelocityNode() override { stop(); }
  void start() {
    worker_ = std::thread([this] {
      try {
        Output out{settings_.hardware ? load_sdk() : nullptr, get_logger(), *this};
        if (settings_.hardware) RCLCPP_WARN(get_logger(), "SDK mode requested; initialization and control check pending");
        failed_ = !run_loop(out, box_, settings_, [] { return rclcpp::ok(); }, [this] {
          RCLCPP_INFO(get_logger(), "[%s] READY | Waiting for CMD on %s",
                      settings_.hardware ? "SDK" : "DRY RUN", sub_->get_topic_name());
        }, &diagnostics_->queue);
      } catch (const std::exception &e) {
        std::fprintf(stderr, "bridge worker: %s\n", e.what());
        failed_ = true;
      } catch (...) {
        std::fprintf(stderr, "bridge worker: unknown SDK exception\n");
        failed_ = true;
      }
    });
  }
  bool failed() const { return failed_.load(); }
  void stop() {
    box_.close();
    if (worker_.joinable()) worker_.join();
    if (rclcpp::ok()) diagnostics_->drain(256);
  }

 private:
  void accept(const geometry_msgs::msg::Twist &msg) {
    const auto ns = wall_ns();
    box_.receive(extract(msg, sdk_axes_), ns);
    diagnostics_->raw(msg, ns);
  }
  std::unique_ptr<Diagnostics> diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool sdk_axes_ = false;
  Settings settings_;
  Mailbox box_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
  std::atomic<bool> failed_{false};
  rclcpp::SubscriptionBase::SharedPtr sub_;
  rclcpp::SubscriptionBase::SharedPtr odom_;
  std::thread worker_;
};
}  // namespace gy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int rc = 1;
  try {
    auto node = std::make_shared<gy::VelocityNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->start();
    while (rclcpp::ok() && !node->failed())
      executor.spin_once(std::chrono::milliseconds(50));
    node->stop();
    rc = node->failed() ? 1 : 0;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "velocity_bridge: %s\n", e.what());
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return rc;
}
