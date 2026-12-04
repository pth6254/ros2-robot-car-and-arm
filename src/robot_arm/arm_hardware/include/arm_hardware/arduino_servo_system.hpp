// 실물 4축 로봇암 hardware interface (sim_mode:=real).
//
//   ros2_control (position 명령 [rad])
//        -> 소프트 리밋 + 속도/가속도 제한 (CommandLimiter)
//        -> 서보 각도 [deg] -> 시리얼 -> Arduino -> SG90 x4
//
// SG90 에는 위치 센서가 없다. 상태(position/velocity)는 펌웨어가 보고하는
// "지금 서보에 내보내고 있는 각도"이지 실제 관절각의 측정값이 아니다.

#ifndef ARM_HARDWARE__ARDUINO_SERVO_SYSTEM_HPP_
#define ARM_HARDWARE__ARDUINO_SERVO_SYSTEM_HPP_

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "arm_hardware/command_limiter.hpp"
#include "arm_hardware/serial_port.hpp"
#include "arm_hardware/servo_protocol.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_hardware
{

class ArduinoServoSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
  override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct Joint
  {
    std::string name;
    std::size_t channel{0};          // 펌웨어 채널 (0 = 'a' ... 3 = 'd')
    ServoCalibration calibration;
    double lower{0.0};
    double upper{0.0};
    CommandLimiter limiter;
    double position{0.0};
    double velocity{0.0};
  };

  /// 시리얼에서 읽어 둔 상태 줄들을 처리한다. 새 상태를 받았으면 true.
  bool poll_state(bool & port_ok);

  std::vector<Joint> joints_;
  SerialPort serial_;
  std::string rx_buffer_;

  std::string port_;
  int baudrate_{115200};
  double state_timeout_{1.0};
  double startup_timeout_{5.0};

  bool have_state_{false};
  SteadyTime last_state_time_{};
};

}  // namespace arm_hardware

#endif  // ARM_HARDWARE__ARDUINO_SERVO_SYSTEM_HPP_
