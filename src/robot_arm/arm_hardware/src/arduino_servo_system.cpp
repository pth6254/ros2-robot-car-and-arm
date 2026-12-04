#include "arm_hardware/arduino_servo_system.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <unordered_map>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_hardware
{

namespace
{

using ParamMap = std::unordered_map<std::string, std::string>;

std::string require(const ParamMap & params, const std::string & key, const std::string & where)
{
  const auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    throw std::runtime_error("missing parameter '" + key + "' in " + where);
  }
  return it->second;
}

double to_double(const std::string & text, const std::string & what)
{
  std::size_t used = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception &) {
    throw std::runtime_error("'" + what + "' is not a number: '" + text + "'");
  }
  if (used != text.size() || !std::isfinite(value)) {
    throw std::runtime_error("'" + what + "' is not a number: '" + text + "'");
  }
  return value;
}

double seconds_since(std::chrono::steady_clock::time_point then)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - then).count();
}

}  // namespace

hardware_interface::CallbackReturn ArduinoServoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    const ParamMap & hw = info_.hardware_parameters;
    port_ = require(hw, "port", "<hardware>");
    baudrate_ = static_cast<int>(to_double(require(hw, "baudrate", "<hardware>"), "baudrate"));
    state_timeout_ = to_double(require(hw, "state_timeout", "<hardware>"), "state_timeout");
    startup_timeout_ = to_double(require(hw, "startup_timeout", "<hardware>"), "startup_timeout");
    const double velocity_scale =
      to_double(require(hw, "velocity_scale", "<hardware>"), "velocity_scale");
    const double acceleration_scale =
      to_double(require(hw, "acceleration_scale", "<hardware>"), "acceleration_scale");
    if (velocity_scale <= 0.0 || velocity_scale > 1.0 ||
      acceleration_scale <= 0.0 || acceleration_scale > 1.0)
    {
      throw std::runtime_error("velocity_scale / acceleration_scale must be in (0, 1]");
    }

    if (info_.joints.size() != kNumServos) {
      throw std::runtime_error(
              "expected " + std::to_string(kNumServos) + " joints, got " +
              std::to_string(info_.joints.size()));
    }

    std::array<bool, kNumServos> channel_used{};
    joints_.clear();
    for (const auto & info : info_.joints) {
      const std::string where = "joint '" + info.name + "'";
      if (info.command_interfaces.size() != 1 ||
        info.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
      {
        throw std::runtime_error(where + " must have exactly one 'position' command interface");
      }

      Joint joint;
      joint.name = info.name;
      joint.lower = to_double(info.command_interfaces[0].min, where + " position min");
      joint.upper = to_double(info.command_interfaces[0].max, where + " position max");
      if (joint.lower >= joint.upper) {
        throw std::runtime_error(where + ": position min must be below max");
      }

      const double channel = to_double(require(info.parameters, "servo_channel", where),
          "servo_channel");
      if (channel < 0.0 || channel >= static_cast<double>(kNumServos) ||
        channel != std::floor(channel) || channel_used[static_cast<std::size_t>(channel)])
      {
        throw std::runtime_error(where + ": servo_channel must be a unique integer 0..3");
      }
      joint.channel = static_cast<std::size_t>(channel);
      channel_used[joint.channel] = true;

      joint.calibration.direction =
        to_double(require(info.parameters, "servo_direction", where), "servo_direction");
      joint.calibration.offset_deg =
        to_double(require(info.parameters, "servo_offset_deg", where), "servo_offset_deg");
      if (std::abs(joint.calibration.direction) != 1.0) {
        throw std::runtime_error(where + ": servo_direction must be 1 or -1");
      }

      // 소프트 리밋 전체가 서보가 실제로 갈 수 있는 0~180도 안에 있어야 한다.
      // (밖에 있으면 서보가 끝에서 멈춰, ROS 가 아는 자세와 실물이 달라진다)
      for (const double limit : {joint.lower, joint.upper}) {
        const double servo = joint_to_servo_deg(joint.calibration, limit);
        if (servo < kServoMinDeg - 0.05 || servo > kServoMaxDeg + 0.05) {
          throw std::runtime_error(
                  where + ": joint limit " + std::to_string(limit * 180.0 / kPi) +
                  " deg maps to servo angle " + std::to_string(servo) +
                  " deg, outside 0..180. Fix joints/servo in arm_params.yaml.");
        }
      }

      const double max_velocity =
        to_double(require(info.parameters, "max_velocity", where), "max_velocity");
      const double max_acceleration =
        to_double(require(info.parameters, "max_acceleration", where), "max_acceleration");
      if (max_velocity <= 0.0 || max_acceleration <= 0.0) {
        throw std::runtime_error(where + ": max_velocity / max_acceleration must be positive");
      }
      joint.limiter = CommandLimiter(
        joint.lower, joint.upper,
        max_velocity * velocity_scale, max_acceleration * acceleration_scale);

      RCLCPP_INFO(
        get_logger(),
        "%s: channel %c, limits [%.1f, %.1f] deg, max %.0f deg/s, %.0f deg/s^2",
        joint.name.c_str(), static_cast<char>('a' + joint.channel),
        joint.lower * 180.0 / kPi, joint.upper * 180.0 / kPi,
        max_velocity * velocity_scale * 180.0 / kPi,
        max_acceleration * acceleration_scale * 180.0 / kPi);
      joints_.push_back(joint);
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "ArduinoServoSystem configuration error: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArduinoServoSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string error;
  if (!serial_.open(port_, baudrate_, error)) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    return CallbackReturn::ERROR;
  }
  rx_buffer_.clear();
  have_state_ = false;
  RCLCPP_INFO(get_logger(), "opened %s at %d baud", port_.c_str(), baudrate_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArduinoServoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // 포트를 열면 Uno 가 리셋된다. 펌웨어가 올라와 현재 서보 각도를 알려줄 때까지 기다린다.
  // 그 전에는 아무 명령도 보내지 않는다 (로봇암 펌웨어가 아닌 장치를 건드리지 않기 위해서도).
  have_state_ = false;
  const auto start = std::chrono::steady_clock::now();
  while (!have_state_) {
    bool port_ok = true;
    poll_state(port_ok);
    if (!port_ok) {
      RCLCPP_ERROR(get_logger(), "serial port error while waiting for the arm firmware");
      return CallbackReturn::ERROR;
    }
    if (have_state_) {
      break;
    }
    if (seconds_since(start) > startup_timeout_) {
      RCLCPP_ERROR(
        get_logger(),
        "no state message from the arm firmware on %s within %.1f s "
        "(wrong port, wrong firmware, or the port is used by another program)",
        port_.c_str(), startup_timeout_);
      return CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // 지금 서보가 있는 자리에서 정지 상태로 시작한다 (활성화할 때 팔이 튀지 않게)
  for (auto & joint : joints_) {
    if (joint.position < joint.lower - 0.02 || joint.position > joint.upper + 0.02) {
      RCLCPP_WARN(
        get_logger(), "%s starts at %.1f deg, outside its soft limits [%.1f, %.1f] deg. "
        "The first command will move it back inside at the limited speed.",
        joint.name.c_str(), joint.position * 180.0 / kPi,
        joint.lower * 180.0 / kPi, joint.upper * 180.0 / kPi);
    }
    joint.velocity = 0.0;
    // 한계 밖에서 시작해도 한 번에 뛰지 않도록, 리미터는 실제 위치에서 출발시킨다
    joint.limiter.reset(joint.position);
    set_state(joint.name + "/" + hardware_interface::HW_IF_POSITION, joint.position);
    set_state(joint.name + "/" + hardware_interface::HW_IF_VELOCITY, 0.0);
    set_command(joint.name + "/" + hardware_interface::HW_IF_POSITION, joint.position);
  }
  RCLCPP_INFO(get_logger(), "arm firmware is reporting state; hardware active");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArduinoServoSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // 명령 전송만 멈춘다. 서보는 마지막 위치를 유지한다.
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArduinoServoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  serial_.close();
  return CallbackReturn::SUCCESS;
}

bool ArduinoServoSystem::poll_state(bool & port_ok)
{
  port_ok = serial_.read_available(rx_buffer_);
  bool updated = false;
  std::size_t newline;
  while ((newline = rx_buffer_.find('\n')) != std::string::npos) {
    const std::string line = rx_buffer_.substr(0, newline);
    rx_buffer_.erase(0, newline + 1);

    std::array<double, kNumServos> servo_deg;
    if (!parse_state(line, servo_deg)) {
      continue;                      // 시작 메시지("Robot Arm Ready ...") 등
    }
    const auto now = std::chrono::steady_clock::now();
    const double dt = have_state_ ?
      std::chrono::duration<double>(now - last_state_time_).count() : 0.0;
    for (auto & joint : joints_) {
      const double position = servo_deg_to_joint(joint.calibration, servo_deg[joint.channel]);
      // 같은 read() 안에서 여러 줄이 몰려 오면 dt 가 0 에 가깝다. 그때는 속도를 갱신하지 않는다.
      if (dt > 1e-3) {
        joint.velocity = (position - joint.position) / dt;
      }
      joint.position = position;
    }
    if (dt > 1e-3 || !have_state_) {
      last_state_time_ = now;
    }
    have_state_ = true;
    updated = true;
  }
  if (rx_buffer_.size() > 1024) {
    rx_buffer_.clear();              // 줄바꿈 없는 쓰레기 데이터
  }
  return updated;
}

hardware_interface::return_type ArduinoServoSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  bool port_ok = true;
  poll_state(port_ok);
  if (!port_ok) {
    RCLCPP_ERROR(get_logger(), "serial port error (device unplugged?)");
    return hardware_interface::return_type::ERROR;
  }
  if (seconds_since(last_state_time_) > state_timeout_) {
    RCLCPP_ERROR(
      get_logger(), "no state from the arm firmware for more than %.1f s", state_timeout_);
    return hardware_interface::return_type::ERROR;
  }
  for (const auto & joint : joints_) {
    set_state(joint.name + "/" + hardware_interface::HW_IF_POSITION, joint.position);
    set_state(joint.name + "/" + hardware_interface::HW_IF_VELOCITY, joint.velocity);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArduinoServoSystem::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  std::array<double, kNumServos> servo_deg{};
  for (auto & joint : joints_) {
    const double command =
      get_command<double>(joint.name + "/" + hardware_interface::HW_IF_POSITION);
    const double limited = joint.limiter.update(command, period.seconds());
    servo_deg[joint.channel] = joint_to_servo_deg(joint.calibration, limited);
  }
  if (!serial_.write_all(format_command(servo_deg))) {
    RCLCPP_ERROR(get_logger(), "failed to write to the serial port");
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

PLUGINLIB_EXPORT_CLASS(arm_hardware::ArduinoServoSystem, hardware_interface::SystemInterface)
