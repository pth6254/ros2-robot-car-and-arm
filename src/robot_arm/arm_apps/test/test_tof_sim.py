import math

import pytest

from arm_apps.tof_sim import ray_box


def test_ray_hits_box_front_face():
    assert ray_box((0.0, 0.0, 0.2), (1.0, 0.0, 0.0), (0.45, 0.0, 0.2), (0.02, 1.0, 0.4)) == \
        pytest.approx(0.44)


def test_ray_pointing_away_misses():
    assert ray_box((0.0, 0.0, 0.2), (-1.0, 0.0, 0.0), (0.45, 0.0, 0.2), (0.02, 1.0, 0.4)) is None


def test_ray_passing_beside_box_misses():
    d = (math.cos(0.3), math.sin(0.3), 0.0)
    assert ray_box((0.0, 0.0, 0.2), d, (0.22, 0.18, 0.15), (0.01, 0.01, 0.3)) is None


def test_origin_inside_box_is_zero():
    assert ray_box((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.1, 0.1, 0.1)) == 0.0
