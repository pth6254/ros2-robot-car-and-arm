import math

import pytest

from arm_motion.trajectory import min_duration


def cubic_peaks(d, t):
    """3차 보간(양 끝 속도 0)을 수치 미분해서 최대 속도/가속도를 구한다."""
    n = 2000
    pos = [d * (3 * (i / n) ** 2 - 2 * (i / n) ** 3) for i in range(n + 1)]
    dt = t / n
    vel = [(pos[i + 1] - pos[i]) / dt for i in range(n)]
    acc = [(vel[i + 1] - vel[i]) / dt for i in range(n - 1)]
    return max(abs(v) for v in vel), max(abs(a) for a in acc)


@pytest.mark.parametrize('d, v_max, a_max', [
    (math.pi / 2, 3.0, 3.0),     # 가속도 제한이 지배
    (math.pi / 2, 0.5, 50.0),    # 속도 제한이 지배
    (0.05, 3.0, 3.0),
])
def test_cubic_respects_limits_and_is_tight(d, v_max, a_max):
    t = min_duration([0.0], [d], [v_max], [a_max])
    v_peak, a_peak = cubic_peaks(d, t)
    assert v_peak <= v_max * 1.001
    assert a_peak <= a_max * 1.001
    # 둘 중 하나는 상한에 닿아야 한다 (쓸데없이 느리지 않음)
    assert max(v_peak / v_max, a_peak / a_max) > 0.99


def test_slowest_joint_decides():
    t_all = min_duration([0, 0], [0.1, 1.0], [1.0, 1.0], [10.0, 10.0])
    t_big = min_duration([0], [1.0], [1.0], [10.0])
    assert t_all == pytest.approx(t_big)


def test_no_motion_is_zero():
    assert min_duration([0.3, -0.2], [0.3, -0.2], [1.0, 1.0], [1.0, 1.0]) == 0.0


def test_rejects_non_positive_limits():
    with pytest.raises(ValueError):
        min_duration([0.0], [1.0], [0.0], [1.0])
