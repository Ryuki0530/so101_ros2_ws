#include "so101_control/feetech_adapter.hpp"

#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace so101_control
{

namespace
{

constexpr uint8_t kInstructionRead = 0x02;

// STS3215/SMS_STS系でよく使うレジスタ。
// ここでは「まず読む」ことを目的にした最小セット。
constexpr uint8_t kAddrTorqueEnable = 40;
constexpr uint8_t kAddrGoalPosition = 42;
constexpr uint8_t kAddrPresentPosition = 56;
constexpr uint8_t kAddrPresentVelocity = 58;
constexpr uint8_t kAddrPresentLoad = 60;
constexpr uint8_t kAddrPresentVoltage = 62;
constexpr uint8_t kAddrPresentTemperature = 63;
constexpr uint8_t kAddrPresentCurrent = 69;

constexpr double kTwoPi = 6.28318530717958647692;

speed_t baudrateToTermiosConstant(int baudrate)
{
  switch (baudrate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
#ifdef B500000
    case 500000:
      return B500000;
#endif
#ifdef B1000000
    case 1000000:
      return B1000000;
#endif
    default:
      throw std::invalid_argument("Unsupported baudrate: " + std::to_string(baudrate));
  }
}

uint8_t calcChecksum(uint8_t servo_id, uint8_t length, uint8_t instruction, const std::vector<uint8_t> & params)
{
  uint16_t sum = servo_id + length + instruction;
  for (const auto p : params) {
    sum += p;
  }
  return static_cast<uint8_t>(~sum);
}

}  // namespace

FeetechAdapter::FeetechAdapter(const Config & config)
: config_(config),
  dummy_start_time_(std::chrono::steady_clock::now())
{
}

FeetechAdapter::~FeetechAdapter()
{
  closePort();
}

bool FeetechAdapter::openPort()
{
  if (config_.use_dummy) {
    return true;
  }

  if (fd_ >= 0) {
    return true;
  }

  fd_ = ::open(config_.port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd_ < 0) {
    return false;
  }

  if (!configureSerialPort()) {
    closePort();
    return false;
  }

  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

void FeetechAdapter::closePort()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool FeetechAdapter::isOpen() const
{
  return config_.use_dummy || fd_ >= 0;
}

bool FeetechAdapter::configureSerialPort()
{
  termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) {
    return false;
  }

  ::cfmakeraw(&tty);

  const speed_t speed = baudrateToTermiosConstant(config_.baudrate);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag |= CLOCAL;
  tty.c_cflag |= CREAD;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_lflag = 0;
  tty.c_oflag = 0;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  return ::tcsetattr(fd_, TCSANOW, &tty) == 0;
}

bool FeetechAdapter::readAllFeedback(std::vector<ServoFeedback> & feedback_list)
{
  feedback_list.clear();

  if (config_.use_dummy) {
    for (std::size_t i = 0; i < config_.servo_ids.size(); ++i) {
      const auto servo_id = config_.servo_ids[i];
      const auto name = i < config_.joint_names.size()
        ? config_.joint_names[i]
        : "joint_" + std::to_string(servo_id);
      feedback_list.push_back(makeDummyFeedback(i, servo_id, name));
    }
    return true;
  }

  if (!isOpen()) {
    return false;
  }

  for (std::size_t i = 0; i < config_.servo_ids.size(); ++i) {
    const int servo_id_int = config_.servo_ids[i];
    const auto servo_id = static_cast<uint8_t>(servo_id_int);

    const auto name = i < config_.joint_names.size()
      ? config_.joint_names[i]
      : "joint_" + std::to_string(servo_id_int);

    uint16_t present_position = 0;
    uint16_t goal_position = 0;
    uint16_t present_velocity = 0;
    uint16_t present_load = 0;
    uint16_t present_current = 0;
    uint8_t present_voltage = 0;
    uint8_t present_temperature = 0;
    uint8_t torque_enabled = 0;

    if (!readRegisterWord(servo_id, kAddrPresentPosition, present_position)) {
      return false;
    }
    if (!readRegisterWord(servo_id, kAddrGoalPosition, goal_position)) {
      return false;
    }
    if (!readRegisterWord(servo_id, kAddrPresentVelocity, present_velocity)) {
      return false;
    }
    if (!readRegisterWord(servo_id, kAddrPresentLoad, present_load)) {
      return false;
    }
    if (!readRegisterWord(servo_id, kAddrPresentCurrent, present_current)) {
      return false;
    }
    if (!readRegisterByte(servo_id, kAddrPresentVoltage, present_voltage)) {
      return false;
    }
    if (!readRegisterByte(servo_id, kAddrPresentTemperature, present_temperature)) {
      return false;
    }
    if (!readRegisterByte(servo_id, kAddrTorqueEnable, torque_enabled)) {
      return false;
    }

    ServoFeedback feedback;
    feedback.id = servo_id_int;
    feedback.name = name;

    feedback.present_position_raw = present_position;
    feedback.goal_position_raw = goal_position;
    feedback.present_velocity_raw = present_velocity;
    feedback.present_load_raw = present_load;
    feedback.present_current_raw = present_current;

    feedback.present_position_rad = rawPositionToRadian(present_position);
    feedback.goal_position_rad = rawPositionToRadian(goal_position);
    feedback.position_error_rad = feedback.goal_position_rad - feedback.present_position_rad;

    feedback.present_velocity_raw_value = rawVelocityToValue(present_velocity);
    feedback.present_load_percent = rawLoadToPercent(present_load);
    feedback.present_current_ampere = rawCurrentToAmpere(present_current);
    feedback.present_voltage_volt = rawVoltageToVolt(present_voltage);
    feedback.present_temperature_celsius = static_cast<double>(present_temperature);
    feedback.torque_enabled = torque_enabled != 0;

    feedback_list.push_back(feedback);
  }

  return true;
}

bool FeetechAdapter::readJointPositions(
  std::vector<std::string> & names,
  std::vector<double> & positions,
  std::vector<double> & velocities,
  std::vector<double> & efforts)
{
  std::vector<ServoFeedback> feedback_list;
  if (!readAllFeedback(feedback_list)) {
    return false;
  }

  names.clear();
  positions.clear();
  velocities.clear();
  efforts.clear();

  for (const auto & feedback : feedback_list) {
    names.push_back(feedback.name);
    positions.push_back(feedback.present_position_rad);
    velocities.push_back(feedback.present_velocity_raw_value);
    efforts.push_back(feedback.present_load_percent);
  }

  return true;
}

bool FeetechAdapter::readRegisterByte(uint8_t servo_id, uint8_t address, uint8_t & value)
{
  std::vector<uint8_t> data;
  if (!requestRead(servo_id, address, 1, data)) {
    return false;
  }

  value = data[0];
  return true;
}

bool FeetechAdapter::readRegisterWord(uint8_t servo_id, uint8_t address, uint16_t & value)
{
  std::vector<uint8_t> data;
  if (!requestRead(servo_id, address, 2, data)) {
    return false;
  }

  value = static_cast<uint16_t>(data[0]) |
    static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);

  return true;
}

bool FeetechAdapter::requestRead(
  uint8_t servo_id,
  uint8_t address,
  uint8_t size,
  std::vector<uint8_t> & data)
{
  data.clear();

  const std::vector<uint8_t> params{address, size};

  if (!writePacket(servo_id, kInstructionRead, params)) {
    return false;
  }

  std::vector<uint8_t> response_params;
  uint8_t error = 0;

  if (!readStatusPacket(servo_id, response_params, error)) {
    return false;
  }

  if (error != 0) {
    return false;
  }

  if (response_params.size() < size) {
    return false;
  }

  data.assign(response_params.begin(), response_params.begin() + size);
  return true;
}

bool FeetechAdapter::writePacket(
  uint8_t servo_id,
  uint8_t instruction,
  const std::vector<uint8_t> & params)
{
  if (fd_ < 0) {
    return false;
  }

  const auto length = static_cast<uint8_t>(params.size() + 2);
  const auto checksum = calcChecksum(servo_id, length, instruction, params);

  std::vector<uint8_t> packet;
  packet.reserve(params.size() + 6);

  packet.push_back(0xFF);
  packet.push_back(0xFF);
  packet.push_back(servo_id);
  packet.push_back(length);
  packet.push_back(instruction);

  for (const auto p : params) {
    packet.push_back(p);
  }

  packet.push_back(checksum);

  const auto written = ::write(fd_, packet.data(), packet.size());
  if (written < 0) {
    return false;
  }

  return static_cast<std::size_t>(written) == packet.size();
}

bool FeetechAdapter::readStatusPacket(
  uint8_t expected_servo_id,
  std::vector<uint8_t> & params,
  uint8_t & error)
{
  params.clear();
  error = 0;

  uint8_t byte = 0;
  uint8_t previous = 0;

  bool header_found = false;
  for (int i = 0; i < 128; ++i) {
    if (!readExactBytes(&byte, 1, config_.timeout_ms)) {
      return false;
    }

    if (previous == 0xFF && byte == 0xFF) {
      header_found = true;
      break;
    }

    previous = byte;
  }

  if (!header_found) {
    return false;
  }

  uint8_t servo_id = 0;
  uint8_t length = 0;

  if (!readExactBytes(&servo_id, 1, config_.timeout_ms)) {
    return false;
  }
  if (!readExactBytes(&length, 1, config_.timeout_ms)) {
    return false;
  }

  if (expected_servo_id != servo_id) {
    return false;
  }

  if (length < 2) {
    return false;
  }

  std::vector<uint8_t> body(length);
  if (!readExactBytes(body.data(), body.size(), config_.timeout_ms)) {
    return false;
  }

  error = body[0];

  const auto param_size = static_cast<std::size_t>(length - 2);
  params.assign(body.begin() + 1, body.begin() + 1 + static_cast<std::ptrdiff_t>(param_size));

  uint16_t sum = servo_id + length + error;
  for (const auto p : params) {
    sum += p;
  }

  const auto expected_checksum = static_cast<uint8_t>(~sum);
  const auto actual_checksum = body.back();

  return expected_checksum == actual_checksum;
}

bool FeetechAdapter::readExactBytes(uint8_t * buffer, std::size_t length, int timeout_ms)
{
  std::size_t total_read = 0;

  while (total_read < length) {
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(fd_, &read_fds);

    timeval timeout{};
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;

    const int ret = ::select(fd_ + 1, &read_fds, nullptr, nullptr, &timeout);
    if (ret <= 0) {
      return false;
    }

    const auto n = ::read(fd_, buffer + total_read, length - total_read);
    if (n <= 0) {
      return false;
    }

    total_read += static_cast<std::size_t>(n);
  }

  return true;
}

ServoFeedback FeetechAdapter::makeDummyFeedback(
  std::size_t index,
  int servo_id,
  const std::string & name) const
{
  const auto now = std::chrono::steady_clock::now();
  const auto elapsed = std::chrono::duration<double>(now - dummy_start_time_).count();

  const double phase = elapsed + static_cast<double>(index) * 0.4;
  const double center = 2048.0;
  const double amplitude = 300.0;

  const auto present_raw = static_cast<uint16_t>(
    std::clamp(center + amplitude * std::sin(phase), 0.0, 4095.0));
  const auto goal_raw = static_cast<uint16_t>(
    std::clamp(center + amplitude * std::sin(phase + 0.15), 0.0, 4095.0));

  ServoFeedback feedback;
  feedback.id = servo_id;
  feedback.name = name;

  feedback.present_position_raw = present_raw;
  feedback.goal_position_raw = goal_raw;
  feedback.present_velocity_raw = static_cast<uint16_t>(100 + index * 10);
  feedback.present_load_raw = static_cast<uint16_t>(50 + index * 5);
  feedback.present_current_raw = static_cast<uint16_t>(80 + index * 4);

  feedback.present_position_rad = rawPositionToRadian(present_raw);
  feedback.goal_position_rad = rawPositionToRadian(goal_raw);
  feedback.position_error_rad = feedback.goal_position_rad - feedback.present_position_rad;

  feedback.present_velocity_raw_value = rawVelocityToValue(feedback.present_velocity_raw);
  feedback.present_load_percent = rawLoadToPercent(feedback.present_load_raw);
  feedback.present_current_ampere = rawCurrentToAmpere(feedback.present_current_raw);
  feedback.present_voltage_volt = 7.4;
  feedback.present_temperature_celsius = 32.0 + static_cast<double>(index);
  feedback.torque_enabled = false;

  return feedback;
}

double FeetechAdapter::rawPositionToRadian(uint16_t raw)
{
  return static_cast<double>(raw) * kTwoPi / 4096.0;
}

double FeetechAdapter::rawLoadToPercent(uint16_t raw)
{
  const auto magnitude = static_cast<double>(raw & 0x03FF);
  const bool negative_direction = (raw & 0x0400) != 0;
  const double percent = magnitude * 100.0 / 1000.0;

  return negative_direction ? -percent : percent;
}

double FeetechAdapter::rawCurrentToAmpere(uint16_t raw)
{
  return static_cast<double>(raw) * 0.0065;
}

double FeetechAdapter::rawVoltageToVolt(uint8_t raw)
{
  return static_cast<double>(raw) * 0.1;
}

double FeetechAdapter::rawVelocityToValue(uint16_t raw)
{
  if ((raw & 0x8000) != 0) {
    const auto magnitude = static_cast<int>(raw & 0x7FFF);
    return static_cast<double>(-magnitude);
  }

  return static_cast<double>(raw);
}

}  // namespace so101_control