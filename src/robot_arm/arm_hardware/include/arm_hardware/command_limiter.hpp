// 실물로 나가는 위치 명령의 마지막 안전 장치: 소프트 리밋 + 속도/가속도 제한.
//
// 컨트롤러가 어떤 명령을 내더라도(계단 입력, 한계 밖 값, NaN) 서보로 나가는 값은
//   - [lower, upper] 안에 있고
//   - 속도가 max_velocity, 가속도가 max_acceleration 을 넘지 않는다.
// 제한 안에 있는 매끄러운 궤적은 거의 그대로 통과시킨다.
//
// ROS 에 의존하지 않는다 (단위 테스트 대상).

#ifndef ARM_HARDWARE__COMMAND_LIMITER_HPP_
#define ARM_HARDWARE__COMMAND_LIMITER_HPP_

#include <algorithm>
#include <cmath>

namespace arm_hardware
{

class CommandLimiter
{
public:
  CommandLimiter() = default;
  CommandLimiter(double lower, double upper, double max_velocity, double max_acceleration)
  : lower_(lower), upper_(upper), max_velocity_(max_velocity), max_acceleration_(max_acceleration)
  {
  }

  /// 현재 위치에서 정지 상태로 다시 시작한다.
  void reset(double position)
  {
    position_ = std::clamp(position, lower_, upper_);
    velocity_ = 0.0;
    last_target_ = position_;
  }

  /// 목표 target 을 dt 초 동안 따라간 뒤 실제로 내보낼 위치.
  double update(double target, double dt)
  {
    if (dt <= 0.0) {
      return position_;
    }
    if (!std::isfinite(target)) {
      target = last_target_;            // 명령이 없으면 마지막 목표 유지
    }
    target = std::clamp(target, lower_, upper_);

    // 원하는 속도 = 목표가 이번 주기에 움직인 속도 + 지난 주기까지 밀린 오차를 줄이는 속도.
    // 밀린 오차를 줄이는 속도는 "지금부터 최대 감속으로 멈췄을 때 오차만큼만 가는" 크기로 묶어
    // 계단 입력에서도 목표를 지나치지 않게 한다 (이산 시간 제동 곡선).
    const double target_velocity = (target - last_target_) / dt;
    const double backlog = last_target_ - position_;
    const double half = 0.5 * max_acceleration_ * dt;
    const double brake =
      std::sqrt(half * half + 2.0 * max_acceleration_ * std::abs(backlog)) - half;
    double desired = target_velocity + std::clamp(backlog / dt, -brake, brake);

    desired = std::clamp(desired, -max_velocity_, max_velocity_);
    const double dv = max_acceleration_ * dt;
    velocity_ = std::clamp(desired, velocity_ - dv, velocity_ + dv);

    position_ += velocity_ * dt;
    if (position_ <= lower_ || position_ >= upper_) {
      position_ = std::clamp(position_, lower_, upper_);
      velocity_ = 0.0;
    }
    last_target_ = target;
    return position_;
  }

  double position() const {return position_;}
  double velocity() const {return velocity_;}

private:
  double lower_{0.0};
  double upper_{0.0};
  double max_velocity_{0.0};
  double max_acceleration_{0.0};
  double position_{0.0};
  double velocity_{0.0};
  double last_target_{0.0};
};

}  // namespace arm_hardware

#endif  // ARM_HARDWARE__COMMAND_LIMITER_HPP_
