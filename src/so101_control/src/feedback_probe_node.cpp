#include "so101_control/feetech_adapter.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "so101_interfaces/msg/so101_servo_feedback.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class FeedbackProbeNode : public rclcpp::Node
{
public:
  FeedbackProbeNode()
  : Node("so101_feedback_probe_node")
  {
    const auto port = this->declare_parameter<std::string>("port", "/dev/ttyACM1");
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
        "Failed to open follower port: " + port +
        ". Check device path, permission, power supply, and baudrate.");
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "/so101/follower/joint_state",
      rclcpp::QoS(10));

    feedback_pub_ = this->create_publisher<so101_interfaces::msg::So101ServoFeedback>(
      "/so101/follower/servo_feedback",
      rclcpp::QoS(10));

    const auto safe_rate = publish_rate_hz > 0.0 ? publish_rate_hz : 30.0;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / safe_rate));

    timer_ = this->create_wall_timer(
      period,
      std::bind(&FeedbackProbeNode::onTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "feedback_probe_node started. port=%s baudrate=%d dummy=%s rate=%.2f Hz",
      port.c_str(),
      static_cast<int>(baudrate),
      use_dummy ? "true" : "false",
      safe_rate);
  }

private:
  void onTimer()
  {
    std::vector<so101_control::ServoFeedback> feedback_list;

    if (!adapter_->readAllFeedback(feedback_list)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to read follower servo feedback.");
      return;
    }

    const auto stamp = this->now();

    sensor_msgs::msg::JointState joint_state_msg;
    joint_state_msg.header.stamp = stamp;

    so101_interfaces::msg::So101ServoFeedback feedback_msg;
    feedback_msg.header.stamp = stamp;

    for (const auto & feedback : feedback_list) {
      joint_state_msg.name.push_back(feedback.name);
      joint_state_msg.position.push_back(feedback.present_position_rad);
      joint_state_msg.velocity.push_back(feedback.present_velocity_raw_value);
      joint_state_msg.effort.push_back(feedback.present_load_percent);

      feedback_msg.name.push_back(feedback.name);

      feedback_msg.present_position.push_back(static_cast<float>(feedback.present_position_rad));
      feedback_msg.goal_position.push_back(static_cast<float>(feedback.goal_position_rad));
      feedback_msg.position_error.push_back(static_cast<float>(feedback.position_error_rad));

      feedback_msg.present_velocity.push_back(static_cast<float>(feedback.present_velocity_raw_value));
      feedback_msg.present_load.push_back(static_cast<float>(feedback.present_load_percent));
      feedback_msg.present_current.push_back(static_cast<float>(feedback.present_current_ampere));
      feedback_msg.present_voltage.push_back(static_cast<float>(feedback.present_voltage_volt));
      feedback_msg.present_temperature.push_back(static_cast<float>(feedback.present_temperature_celsius));

      feedback_msg.torque_enabled.push_back(feedback.torque_enabled);
    }

    joint_state_pub_->publish(joint_state_msg);
    feedback_pub_->publish(feedback_msg);
  }

  std::unique_ptr<so101_control::FeetechAdapter> adapter_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<so101_interfaces::msg::So101ServoFeedback>::SharedPtr feedback_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<FeedbackProbeNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("so101_feedback_probe_node"), "%s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}