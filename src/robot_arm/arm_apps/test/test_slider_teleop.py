import math

from arm_apps.slider_teleop import slider_target

LOWER = [-1.5, -1.5, -1.5, -1.5]
UPPER = [1.5, 0.12, 0.49, 1.5]
DEADBAND = math.radians(0.2)


def test_untouched_sliders_hold_the_starting_pose():
    """GUI 가 처음 보내는 0 들이 팔을 영점으로 끌어가면 안 된다."""
    engaged = [False] * 4
    hold = [0.3, -0.5, -1.0, 0.2]
    target = slider_target([0.0] * 4, [0.0] * 4, hold, engaged, LOWER, UPPER, DEADBAND)
    assert target == hold
    assert engaged == [False] * 4


def test_only_moved_slider_is_commanded():
    engaged = [False] * 4
    hold = [0.3, -0.5, -1.0, 0.2]
    target = slider_target([0.0] * 4, [0.0, 0.0, -0.4, 0.0], hold, engaged,
                           LOWER, UPPER, DEADBAND)
    assert target == [0.3, -0.5, -0.4, 0.2]
    assert engaged == [False, False, True, False]


def test_engaged_joint_stays_engaged_when_slider_returns():
    engaged = [False] * 4
    hold = [0.3, -0.5, -1.0, 0.2]
    slider_target([0.0] * 4, [0.5, 0.0, 0.0, 0.0], hold, engaged, LOWER, UPPER, DEADBAND)
    target = slider_target([0.0] * 4, [0.0] * 4, hold, engaged, LOWER, UPPER, DEADBAND)
    assert target[0] == 0.0         # 사용자가 0 으로 되돌린 것은 그대로 따른다
    assert target[1:] == hold[1:]


def test_tiny_slider_noise_is_ignored():
    engaged = [False] * 4
    hold = [0.3, -0.5, -1.0, 0.2]
    target = slider_target([0.0] * 4, [1e-4, 0.0, 0.0, 0.0], hold, engaged,
                           LOWER, UPPER, DEADBAND)
    assert target == hold


def test_target_is_clamped_to_joint_limits():
    engaged = [True] * 4
    target = slider_target([0.0] * 4, [2.0, 1.0, 1.0, -2.0], [0.0] * 4, engaged,
                           LOWER, UPPER, DEADBAND)
    assert target == [1.5, 0.12, 0.49, -1.5]
