// Arduino 펌웨어(arm_hardware/firmware/arm_servo_firmware)와 주고받는 문자열, 관절각 <-> 서보각 변환.
//
//   PC -> Arduino : "a90.0b90.0c90.0d90.0e"      (채널 a~d 의 목표 서보 각도 [deg])
//   Arduino -> PC : "s90.0,90.0,90.0,90.0\n"     (현재 서보 각도 [deg], 20 Hz)
//
//   서보 각도[deg] = 90 + direction * 관절각[deg] + offset_deg
//
// ROS 에 의존하지 않는다 (단위 테스트 대상).

#ifndef ARM_HARDWARE__SERVO_PROTOCOL_HPP_
#define ARM_HARDWARE__SERVO_PROTOCOL_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace arm_hardware
{

constexpr std::size_t kNumServos = 4;
constexpr double kServoMinDeg = 0.0;
constexpr double kServoMaxDeg = 180.0;
constexpr double kPi = 3.14159265358979323846;

struct ServoCalibration
{
  double direction{1.0};   // +1 또는 -1
  double offset_deg{0.0};  // 관절 0 일 때의 서보 각도 - 90
};

inline double joint_to_servo_deg(const ServoCalibration & cal, double joint_rad)
{
  return 90.0 + cal.direction * joint_rad * 180.0 / kPi + cal.offset_deg;
}

inline double servo_deg_to_joint(const ServoCalibration & cal, double servo_deg)
{
  // direction 은 +-1 이므로 나누기와 곱하기가 같다
  return (servo_deg - 90.0 - cal.offset_deg) * cal.direction * kPi / 180.0;
}

/// 채널 순서(a, b, c, d)의 서보 각도 -> 명령 문자열. 각도는 0~180 으로 자른다.
inline std::string format_command(const std::array<double, kNumServos> & servo_deg)
{
  static const char letters[kNumServos] = {'a', 'b', 'c', 'd'};
  std::string out;
  char buf[16];
  for (std::size_t i = 0; i < kNumServos; ++i) {
    const double deg = std::clamp(servo_deg[i], kServoMinDeg, kServoMaxDeg);
    std::snprintf(buf, sizeof(buf), "%c%.1f", letters[i], deg);
    out += buf;
  }
  out += 'e';
  return out;
}

/// 상태 한 줄("s90.0,90.0,90.0,90.0") 해석. 형식이 다르면 false.
inline bool parse_state(const std::string & line, std::array<double, kNumServos> & servo_deg)
{
  if (line.size() < 2 || line[0] != 's') {
    return false;
  }
  const char * p = line.c_str() + 1;
  std::array<double, kNumServos> values{};
  for (std::size_t i = 0; i < kNumServos; ++i) {
    char * end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p || !std::isfinite(v) || v < kServoMinDeg - 1.0 || v > kServoMaxDeg + 1.0) {
      return false;
    }
    values[i] = v;
    p = end;
    if (i + 1 < kNumServos) {
      if (*p != ',') {
        return false;
      }
      ++p;
    }
  }
  while (*p == '\r' || *p == '\n' || *p == ' ') {
    ++p;
  }
  if (*p != '\0') {
    return false;
  }
  servo_deg = values;
  return true;
}

}  // namespace arm_hardware

#endif  // ARM_HARDWARE__SERVO_PROTOCOL_HPP_
