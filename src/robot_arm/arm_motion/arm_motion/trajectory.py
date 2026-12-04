"""점대점 이동 시간 계산 (ROS 비의존).

joint_trajectory_controller 는 시작/끝 속도가 0 인 두 점 사이를 3차 다항식으로 잇는다.
이동량 d, 시간 T 인 3차 보간에서
    최대 속도   = 1.5 * d / T      (중간 지점)
    최대 가속도 = 6.0 * d / T^2    (양 끝)
이므로 속도/가속도 상한을 넘지 않는 최소 시간을 거꾸로 구할 수 있다.
"""

import math


def min_duration(q_from, q_to, max_velocity, max_acceleration):
    """모든 관절이 속도/가속도 상한을 지키는 최소 이동 시간 [s]."""
    duration = 0.0
    for a, b, v_max, a_max in zip(q_from, q_to, max_velocity, max_acceleration):
        if v_max <= 0.0 or a_max <= 0.0:
            raise ValueError('velocity/acceleration limits must be positive')
        d = abs(b - a)
        duration = max(duration, 1.5 * d / v_max, math.sqrt(6.0 * d / a_max))
    return duration
