#ifndef SO101_CONTROL_FEETECH_ADAPTER_HPP_
#define SO101_CONTROL_FEETECH_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace so101_control
{

struct ServoFeedback
{
  int id = 0;
  std::string name;

  uint16_t present_position_raw = 0;
  uint16_t goal_position_raw = 0;
  uint16_t present_velocity_raw = 0;
  uint16_t present_load_raw = 0;
  uint16_t present_current_raw = 0;

  double present_position_rad = 0.0;
  double goal_position_rad = 0.0;
  double position_error_rad = 0.0;

  double present_velocity_raw_value = 0.0;
  double present_load_percent = 0.0;
  double present_current_ampere = 0.0;
  double present_voltage_volt = 0.0;
  double present_temperature_celsius = 0.0;

  bool torque_enabled = false;
};

class FeetechAdapter
{
public:
  struct Config
  {
    std::string port = "/dev/ttyACM0";
    int baudrate = 1000000;
    int timeout_ms = 20;

    std::vector<int> servo_ids{1, 2, 3, 4, 5, 6};
    std::vector<std::string> joint_names{
      "base",
      "shoulder",
      "elbow",
      "wrist_pitch",
      "wrist_roll",
      "gripper"
    };

    bool use_dummy = false;
  };

  explicit FeetechAdapter(const Config & config);
  ~FeetechAdapter();

  bool openPort();
  void closePort();
  bool isOpen() const;

  bool readAllFeedback(std::vector<ServoFeedback> & feedback_list);
  bool readJointPositions(
    std::vector<std::string> & names,
    std::vector<double> & positions,
    std::vector<double> & velocities,
    std::vector<double> & efforts);

private:
  bool configureSerialPort();

  bool readRegisterByte(uint8_t servo_id, uint8_t address, uint8_t & value);
  bool readRegisterWord(uint8_t servo_id, uint8_t address, uint16_t & value);
  bool requestRead(uint8_t servo_id, uint8_t address, uint8_t size, std::vector<uint8_t> & data);

  bool writePacket(uint8_t servo_id, uint8_t instruction, const std::vector<uint8_t> & params);
  bool readStatusPacket(
    uint8_t expected_servo_id,
    std::vector<uint8_t> & params,
    uint8_t & error);

  bool readExactBytes(uint8_t * buffer, std::size_t length, int timeout_ms);

  ServoFeedback makeDummyFeedback(std::size_t index, int servo_id, const std::string & name) const;

  static double rawPositionToRadian(uint16_t raw);
  static double rawLoadToPercent(uint16_t raw);
  static double rawCurrentToAmpere(uint16_t raw);
  static double rawVoltageToVolt(uint8_t raw);
  static double rawVelocityToValue(uint16_t raw);

  Config config_;
  int fd_ = -1;
  std::chrono::steady_clock::time_point dummy_start_time_;
};

}  // namespace so101_control

#endif  // SO101_CONTROL_FEETECH_ADAPTER_HPP_