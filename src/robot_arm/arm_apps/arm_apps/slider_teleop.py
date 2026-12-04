"""슬라이더 GUI(joint_state_publisher_gui)로 팔을 직접 조작한다.

    /slider/joint_states (슬라이더 값)  ->  관절 한계 안으로 자르고, 속도/가속도 제한에 맞는
    이동 시간을 붙여  ->  /arm_controller/joint_trajectory (궤적 컨트롤러)

sim_mode(mock / mujoco / real) 와 무관하다. 실물에서도 hardware interface 의 제한이 한 번 더 걸린다.

안전: 슬라이더 GUI 는 처음에 모든 값을 0 으로 띄운다. 그 값을 그대로 보내면 팔이 영점 자세로
튄다. 그래서 '사용자가 실제로 움직인 슬라이더'의 관절만 명령하고, 나머지 관절은 시작 때의
실제 자세를 유지한다.
"""

import math

from arm_motion.kinematics import ArmKinematics, JOINT_NAMES
from arm_motion.trajectory import min_duration
from builtin_interfaces.msg import Duration
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def slider_target(baseline, slider, hold, engaged, lower, upper, deadband):
    """슬라이더 값으로 관절 목표를 만든다 (ROS 비의존, 테스트 대상).

    baseline : 처음 받은 슬라이더 값
    slider   : 지금 슬라이더 값
    hold     : 아직 움직이지 않은 관절이 유지할 자세 (시작 때의 실제 자세)
    engaged  : 관절별로 사용자가 이미 움직였는지 (이 함수가 갱신한다)
    """
    target = []
    for j, value in enumerate(slider):
        if not engaged[j] and abs(value - baseline[j]) > deadband:
            engaged[j] = True
        chosen = value if engaged[j] else hold[j]
        target.append(min(max(chosen, lower[j]), upper[j]))
    return target


class SliderTeleop(Node):

    def __init__(self):
        super().__init__('slider_teleop')
        self.declare_parameter('controller', 'arm_controller')
        self.declare_parameter('velocity_scale', 0.3)
        self.declare_parameter('acceleration_scale', 0.3)
        self.declare_parameter('rate', 10.0)              # [Hz] 명령 전송 상한
        self.declare_parameter('deadband_deg', 0.2)       # 이보다 작은 변화는 무시
        self.declare_parameter('min_duration', 0.1)       # [s]

        gp = self.get_parameter
        self.arm = ArmKinematics.from_yaml()
        self.max_velocity = [v * gp('velocity_scale').value for v in self.arm.max_velocity]
        self.max_acceleration = [
            a * gp('acceleration_scale').value for a in self.arm.max_acceleration]
        self.deadband = math.radians(gp('deadband_deg').value)
        self.min_duration = gp('min_duration').value

        self.actual = None
        self.slider = None
        self.baseline = None
        self.hold = None
        self.engaged = [False] * len(JOINT_NAMES)
        self.last_sent = None

        controller = gp('controller').value
        self.pub = self.create_publisher(
            JointTrajectory, f'/{controller}/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.on_actual, 10)
        self.create_subscription(JointState, '/slider/joint_states', self.on_slider, 10)
        self.create_timer(1.0 / gp('rate').value, self.tick)
        self.get_logger().info('slider teleop ready: only sliders you move are commanded')

    @staticmethod
    def _pick(msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINT_NAMES):
            return [positions[name] for name in JOINT_NAMES]
        return None

    def on_actual(self, msg):
        values = self._pick(msg)
        if values is not None:
            self.actual = values

    def on_slider(self, msg):
        values = self._pick(msg)
        if values is None:
            return
        if self.baseline is None:
            self.baseline = values
        self.slider = values

    def tick(self):
        if self.slider is None or self.actual is None:
            return
        if self.hold is None:
            self.hold = list(self.actual)
        target = slider_target(self.baseline, self.slider, self.hold, self.engaged,
                               self.arm.lower, self.arm.upper, self.deadband)
        if not any(self.engaged):
            return
        if self.last_sent is not None and all(
                abs(a - b) <= self.deadband for a, b in zip(target, self.last_sent)):
            return
        duration = max(
            min_duration(self.actual, target, self.max_velocity, self.max_acceleration),
            self.min_duration)
        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1.0) * 1e9))
        msg.points = [point]
        self.pub.publish(msg)
        self.last_sent = target


def main(args=None):
    rclpy.init(args=args)
    node = SliderTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:     # 종료 중 두 번째 Ctrl-C
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
