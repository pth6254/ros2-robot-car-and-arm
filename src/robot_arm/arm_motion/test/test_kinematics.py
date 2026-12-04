"""arm_motion.kinematics 단위 테스트 (ROS 실행 불필요)."""

import math
import os
import random
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from arm_motion.kinematics import ArmKinematics, IKError, JOINT_NAMES

DESCRIPTION_DIR = os.path.join(os.path.dirname(__file__), '..', '..', 'arm_description')
PARAMS = os.path.join(DESCRIPTION_DIR, 'config', 'arm_params.yaml')
XACRO = os.path.join(DESCRIPTION_DIR, 'urdf', 'arm.urdf.xacro')


@pytest.fixture(scope='module')
def arm():
    return ArmKinematics.from_yaml(PARAMS)


def random_joints(arm, rng):
    return tuple(rng.uniform(lo, hi) for lo, hi in zip(arm.lower, arm.upper))


def assert_pose_close(a, b, pos_tol=1e-9, ang_tol=1e-7):
    assert a[:3] == pytest.approx(b[:3], abs=pos_tol)
    diff = math.atan2(math.sin(a[3] - b[3]), math.cos(a[3] - b[3]))
    assert abs(diff) < ang_tol


# ---------------------------------------------------------------- FK
def test_forward_zero_pose_is_upright(arm):
    with open(PARAMS) as f:
        g = yaml.safe_load(f)['geometry']
    height = (g['base_yaw_origin'][2] + g['shoulder_height'] + g['upper_arm_length']
              + g['forearm_length'] + g['ee_length'])
    x, y, z, pitch = arm.forward((0.0, 0.0, 0.0, 0.0))
    assert (x, y, z) == pytest.approx((g['base_yaw_origin'][0], 0.0, height), abs=1e-12)
    assert pitch == pytest.approx(-math.pi / 2)        # 하늘을 봄


def test_forward_positive_pitch_leans_to_plus_x(arm):
    x, y, _, pitch = arm.forward((0.0, math.pi / 2, 0.0, 0.0))
    assert x == pytest.approx(arm.yaw_x + arm.l1 + arm.l2 + arm.l3)
    assert y == pytest.approx(0.0, abs=1e-12)
    assert pitch == pytest.approx(0.0, abs=1e-12)      # 수평으로 바깥을 봄


def test_forward_positive_yaw_turns_to_plus_y(arm):
    x, y, _, _ = arm.forward((math.pi / 2, math.pi / 2, 0.0, 0.0))
    assert x == pytest.approx(arm.yaw_x, abs=1e-12)
    assert y == pytest.approx(arm.l1 + arm.l2 + arm.l3)


def _urdf_chain():
    """xacro 로 만든 URDF 에서 base_link -> ee_link 변환을 계산하는 함수를 만든다."""
    try:
        urdf = subprocess.run(['xacro', XACRO, f'params_file:={PARAMS}'],
                              check=True, capture_output=True, text=True).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        pytest.skip(f'xacro unavailable (source the workspace first): {e}')
    joints = {j.find('child').get('link'): j for j in ET.fromstring(urdf).findall('joint')}

    def rot(axis, angle):
        axis = np.asarray(axis, dtype=float)
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k

    def transform(q):
        angles = dict(zip(JOINT_NAMES, q))
        t = np.eye(4)
        link = 'ee_link'
        while link != 'base_link':
            joint = joints[link]
            origin = joint.find('origin')
            assert origin.get('rpy', '0 0 0').split() == ['0', '0', '0']
            step = np.eye(4)
            step[:3, 3] = [float(v) for v in origin.get('xyz').split()]
            if joint.get('type') == 'revolute':
                axis = [float(v) for v in joint.find('axis').get('xyz').split()]
                step[:3, :3] = rot(axis, angles[joint.get('name')])
            t = step @ t
            link = joint.find('parent').get('link')
        return t

    return transform


def test_forward_matches_urdf(arm):
    """FK 식이 실제 로봇 기술(xacro)과 같은 위치/방향을 내는지 확인."""
    transform = _urdf_chain()
    rng = random.Random(1)
    for _ in range(200):
        q = random_joints(arm, rng)
        t = transform(q)
        x, y, z, pitch = arm.forward(q)
        assert (x, y, z) == pytest.approx(tuple(t[:3, 3]), abs=1e-9)
        # 끝 링크 방향(ee_link z 축)의 내려다보는 각 = pitch 의 수직 성분
        assert -t[2, 2] == pytest.approx(math.sin(pitch), abs=1e-9)


# ---------------------------------------------------------------- IK
def test_inverse_solutions_reach_target(arm):
    rng = random.Random(2)
    checked = 0
    for _ in range(500):
        target = arm.forward(random_joints(arm, rng))
        for q in arm.inverse(*target):
            assert_pose_close(arm.forward(q), target)
            checked += 1
    assert checked >= 1000


def test_roundtrip_recovers_original_joints(arm):
    rng = random.Random(3)
    tested = 0
    while tested < 500:
        q = random_joints(arm, rng)
        target = arm.forward(q)
        if math.hypot(target[0] - arm.yaw_x, target[1] - arm.yaw_y) < 1e-3:
            continue                       # yaw 축 위(특이점)는 따로 테스트
        solutions = arm.inverse(*target)
        assert any(np.allclose(s, q, atol=1e-6) for s in solutions)
        assert arm.solve(*target, seed=q) == pytest.approx(q, abs=1e-6)
        tested += 1


def test_solve_respects_joint_limits(arm):
    rng = random.Random(4)
    for _ in range(300):
        target = arm.forward(random_joints(arm, rng))
        assert arm.within_limits(arm.solve(*target))


def test_solve_prefers_solution_near_seed(arm):
    q_a = (0.2, -0.6, 0.3, -0.2)
    target = arm.forward(q_a)
    others = [s for s in arm.inverse(*target)
              if arm.within_limits(s) and not np.allclose(s, q_a, atol=1e-6)]
    assert others, 'this target should have more than one valid solution'
    assert arm.solve(*target, seed=q_a) == pytest.approx(q_a, abs=1e-6)
    assert arm.solve(*target, seed=others[0]) == pytest.approx(others[0], abs=1e-6)


def test_target_on_yaw_axis_uses_seed_yaw(arm):
    q = arm.solve(arm.yaw_x, arm.yaw_y, arm.shoulder_z + arm.l1 + arm.l2 + arm.l3,
                  -math.pi / 2, seed=(0.4, 0.0, 0.0, 0.0))
    assert q == pytest.approx((0.4, 0.0, 0.0, 0.0), abs=1e-6)


def test_unreachable_target_raises(arm):
    with pytest.raises(IKError, match='unreachable'):
        arm.solve(1.0, 0.0, 0.1, 0.0)


def test_limit_violation_raises(arm):
    # 받침대 높이보다 낮고 팔 바로 아래: 기하학적 해는 있지만 관절 한계 밖
    target = (arm.yaw_x + 0.02, 0.0, arm.shoulder_z - 0.10, math.pi / 2)
    assert arm.inverse(*target), 'expected a geometric solution'
    with pytest.raises(IKError, match='joint limits'):
        arm.solve(*target)
