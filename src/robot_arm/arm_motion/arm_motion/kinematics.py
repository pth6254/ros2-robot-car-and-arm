"""4축 로봇암(base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch) 해석적 FK / IK.

ROS 에 의존하지 않는 순수 계산 모듈이다. 치수와 관절 한계는
arm_description/config/arm_params.yaml 에서 읽는다 (하드코딩 금지).

좌표 규약 (arm.urdf.xacro 와 동일)
    - 기준 프레임: base_link (z 위, x 앞). 목표점: ee_link 원점.
    - 모든 관절 0 = 팔이 수직으로 선 자세.
    - base_yaw 는 +z 회전, pitch 3개는 +y 회전 (양의 각도 = 팔 평면의 +r 쪽으로 숙임).

팔 평면
    base_yaw 축을 포함하고 yaw 만큼 돌아간 수직 평면. 평면 좌표는 (r, h):
    r = yaw 방향으로의 수평 거리(부호 있음), h = shoulder 축 기준 높이.
    r > 0 이면 '앞쪽(front)', r < 0 이면 팔을 뒤로 넘긴 '뒤쪽(back)' 자세다.

pitch (엔드이펙터 자세)
    끝 링크(wrist -> ee)가 base_yaw 축에서 바깥을 향하는 수평 방향과 이루는 각.
    아래쪽이 양수다.
        pitch =   0      : 수평으로 바깥을 봄
        pitch = +pi/2    : 바닥을 봄
        pitch = -pi/2    : 하늘을 봄 (영점 자세)
"""

from dataclasses import dataclass
import math

JOINT_NAMES = ('base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch')

_EPS = 1e-9


class IKError(ValueError):
    """목표에 도달하는 관절 해가 없음."""


def _wrap(angle):
    """각도를 (-pi, pi] 로."""
    wrapped = math.fmod(angle + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


@dataclass(frozen=True)
class ArmKinematics:
    """기구학 파라미터 (단위 m, rad)."""

    yaw_x: float          # base_link 에서 본 base_yaw 축 위치
    yaw_y: float
    shoulder_z: float     # base_link 에서 본 shoulder_pitch 축 높이 (L0)
    l1: float             # shoulder -> elbow
    l2: float             # elbow -> wrist
    l3: float             # wrist -> ee_link
    lower: tuple          # 관절 하한 x4
    upper: tuple          # 관절 상한 x4
    max_velocity: tuple       # 관절 최대 속도 x4 [rad/s]   (스케일 적용 전)
    max_acceleration: tuple   # 관절 최대 가속도 x4 [rad/s^2] (스케일 적용 전)

    @classmethod
    def from_params(cls, params):
        """arm_params.yaml 을 읽은 dict 로부터 생성."""
        g = params['geometry']
        joints = params['joints']
        return cls(
            yaw_x=float(g['base_yaw_origin'][0]),
            yaw_y=float(g['base_yaw_origin'][1]),
            shoulder_z=float(g['base_yaw_origin'][2]) + float(g['shoulder_height']),
            l1=float(g['upper_arm_length']),
            l2=float(g['forearm_length']),
            l3=float(g['ee_length']),
            lower=tuple(math.radians(joints[n]['lower']) for n in JOINT_NAMES),
            upper=tuple(math.radians(joints[n]['upper']) for n in JOINT_NAMES),
            max_velocity=tuple(math.radians(joints[n]['velocity']) for n in JOINT_NAMES),
            max_acceleration=tuple(
                math.radians(joints[n]['acceleration']) for n in JOINT_NAMES),
        )

    @classmethod
    def from_yaml(cls, path=None):
        """yaml 파일에서 생성. path 가 없으면 설치된 arm_description 의 것을 쓴다."""
        import yaml
        with open(path or default_params_path(), 'r') as f:
            return cls.from_params(yaml.safe_load(f))

    # ------------------------------------------------------------------ FK
    def forward(self, q):
        """관절각 [yaw, shoulder, elbow, wrist] -> (x, y, z, pitch)."""
        q1, q2, q3, q4 = q
        a1 = q2
        a2 = q2 + q3
        a3 = q2 + q3 + q4          # 각 링크가 수직(+z)에서 +r 쪽으로 기운 각
        r = self.l1 * math.sin(a1) + self.l2 * math.sin(a2) + self.l3 * math.sin(a3)
        h = self.l1 * math.cos(a1) + self.l2 * math.cos(a2) + self.l3 * math.cos(a3)
        side = -1.0 if r < 0.0 else 1.0
        return (
            self.yaw_x + r * math.cos(q1),
            self.yaw_y + r * math.sin(q1),
            self.shoulder_z + h,
            _wrap(side * a3 - math.pi / 2.0),
        )

    # ------------------------------------------------------------------ IK
    def inverse(self, x, y, z, pitch, yaw_hint=0.0):
        """기하학적으로 가능한 모든 해를 돌려준다 (관절 한계는 검사하지 않음).

        최대 4개: (앞쪽 / 뒤쪽) x (elbow 굽힘 방향 2가지).
        목표가 base_yaw 축 위에 있으면 yaw 가 정해지지 않으므로 yaw_hint 를 쓴다.
        """
        dx = x - self.yaw_x
        dy = y - self.yaw_y
        rho = math.hypot(dx, dy)
        h = z - self.shoulder_z

        if rho < 1e-6:
            candidates = [(yaw_hint, 0.0, 1.0), (yaw_hint, 0.0, -1.0)]
        else:
            yaw = math.atan2(dy, dx)
            candidates = [(yaw, rho, 1.0), (_wrap(yaw + math.pi), -rho, -1.0)]

        solutions = []
        for q1, r, side in candidates:
            a3 = side * (math.pi / 2.0 + pitch)
            # wrist 축 위치 (팔 평면)
            rw = r - self.l3 * math.sin(a3)
            hw = h - self.l3 * math.cos(a3)
            cos_q3 = (rw * rw + hw * hw - self.l1 ** 2 - self.l2 ** 2) / (2.0 * self.l1 * self.l2)
            if abs(cos_q3) > 1.0 + _EPS:
                continue                      # 2링크로 닿지 않는 거리
            cos_q3 = max(-1.0, min(1.0, cos_q3))
            for q3 in {math.acos(cos_q3), -math.acos(cos_q3)}:
                q2 = math.atan2(rw, hw) - math.atan2(self.l2 * math.sin(q3),
                                                     self.l1 + self.l2 * math.cos(q3))
                q4 = a3 - q2 - q3
                solutions.append((_wrap(q1), _wrap(q2), _wrap(q3), _wrap(q4)))
        return solutions

    def within_limits(self, q, tol=1e-6):
        return all(lo - tol <= v <= hi + tol for v, lo, hi in zip(q, self.lower, self.upper))

    def solve(self, x, y, z, pitch, seed=None):
        """관절 한계 안의 해 중 seed(없으면 영점)에 가장 가까운 것을 돌려준다.

        해가 없으면 IKError.
        """
        seed = tuple(seed) if seed is not None else (0.0, 0.0, 0.0, 0.0)
        candidates = self.inverse(x, y, z, pitch, yaw_hint=seed[0])
        if not candidates:
            raise IKError(
                f'unreachable: target ({x:.4f}, {y:.4f}, {z:.4f}) m with pitch '
                f'{math.degrees(pitch):.1f} deg is outside the arm workspace')
        valid = [q for q in candidates if self.within_limits(q)]
        if not valid:
            detail = '; '.join(
                '[' + ', '.join(f'{math.degrees(v):.1f}' for v in q) + ']' for q in candidates)
            raise IKError(
                'joint limits: every solution violates a joint limit '
                f'(candidates in deg: {detail})')
        return min(valid, key=lambda q: sum((a - b) ** 2 for a, b in zip(q, seed)))


def default_params_path():
    """설치된 arm_description 패키지의 arm_params.yaml 경로."""
    import os
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('arm_description'), 'config', 'arm_params.yaml')
