#include "so101_control/feetech_adapter.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class LeaderNode : public rclcpp::Node
{
public:
  LeaderNode()
  : Node("so101_leader_node")
  {
    const auto port = this->declare_parameter<std::string>("port", "/dev/ttyACM0");
    const auto baudrate = this->declare_parameter<int>("baudrate", 1000000);
    const auto timeout_ms = this->declare_parameter<int>("timeout_ms", 20);
    const auto publish_rate_hz = this->declare_parameter<double>("publish_rate_hz", 30.0);
    const auto use_dummy = this->declare_parameter<bool>("use_dummy", false);

    const auto servo_ids_param = this->declare_parameter<std::vector<int64_t>>(
      "servo_ids",
      std::vector<int64_t>{1, 2, 3, 4, 5, 6});

    const auto joint_names = this->declare_parameter<std::vector<std::string>>(
      "joint_names",
      std::vector<std::string>{
        "base",
        "shoulder",
        "elbow",
        "wrist_pitch",
        "wrist_roll",
        "gripper"
      });

    std::vector<int> servo_ids;
    servo_ids.reserve(servo_ids_param.size());
    for (const auto id : servo_ids_param) {
      servo_ids.push_back(static_cast<int>(id));
    }

    so101_control::FeetechAdapter::Config config;
    config.port = port;
    config.baudrate = baudrate;
    config.timeout_ms = timeout_ms;
    config.servo_ids = servo_ids;
    config.joint_names = joint_names;
    config.use_dummy = use_dummy;

    adapter_ = std::make_unique<so101_control::FeetechAdapter>(config);

    if (!adapter_->openPort()) {
      throw std::runtime_error(
        "Failed to open leader port: " + port +
        ". Check device path, permission, power supply, and baudrate.");
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "/so101/leader/joint_state",
      rclcpp::QoS(10));

    const auto safe_rate = publish_rate_hz > 0.0 ? publish_rate_hz : 30.0;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / safe_rate));

    timer_ = this->create_wall_timer(
      period,
      std::bind(&LeaderNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "leader_node started. port=%s baudrate=%d dummy=%s rate=%.2f Hz",
      port.c_str(),
      static_cast<int>(baudrate),
      use_dummy ? "true" : "false",
      safe_rate);
  }

private:
  void onTimer()
  {
    std::vector<std::string> names;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;

    if (!adapter_->readJointPositions(names, positions, velocities, efforts)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to read leader joint state.");
      return;
    }

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->now();
    msg.name = names;
    msg.position = positions;
    msg.velocity = velocities;
    msg.effort = efforts;

    joint_state_pub_->publish(msg);
  }

  std::unique_ptr<so101_control::FeetechAdapter> adapter_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<LeaderNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("so101_leader_node"), "%s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}