# 로봇팔 ToF 스캐너 (간이 2D LiDAR).
#
#   1) 팔을 스캔 자세로 보낸다 (기본: shoulder 0, elbow 0, wrist +90도 -> 센서가 수평을 봄)
#   2) base_yaw 를 base_min_deg ~ base_max_deg 사이에서 step_deg 씩 왕복
#   3) 스텝마다 궤적 컨트롤러로 이동(FollowJointTrajectory) -> 도착 -> settle_time 대기
#      -> /tof/range 한 개 수집
#   4) 그 순간의 TF(base_link -> tof_sensor)로 측정점의 3D 좌표를 계산
#
#   발행
#     /scan       : sensor_msgs/LaserScan, frame 'scan_plane' (센서 높이의 수평면)
#     /tof/points : sensor_msgs/PointCloud2, 최근 keep_sweeps 회 스캔의 3D 점
#
#   sim_mode(mock / mujoco / real) 와 무관하다. 팔은 궤적 컨트롤러로만 움직이고,
#   이동 시간은 속도/가속도 제한(기본 30%)에 맞춰 정한다.
#   /tof/range 는 가상 센서(tof_sim)든 실물 센서든 상관없다.

import math
import time

from action_msgs.msg import GoalStatus
from arm_motion.kinematics import ArmKinematics, JOINT_NAMES
from arm_motion.trajectory import min_duration
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, Range
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_apps.tof_sim import quat_to_matrix


class ArmScanner(Node):

    def __init__(self):
        super().__init__('arm_scanner')
        self.declare_parameter('scan_pose_deg', [0.0, 0.0, 90.0])  # shoulder, elbow, wrist
        self.declare_parameter('base_min_deg', -90.0)
        self.declare_parameter('base_max_deg', 90.0)
        self.declare_parameter('step_deg', 2.0)
        self.declare_parameter('velocity_scale', 0.3)
        self.declare_parameter('acceleration_scale', 0.3)
        self.declare_parameter('min_step_time', 0.1)      # s, 스텝 이동 최소 시간
        self.declare_parameter('settle_time', 0.08)       # s, 도착 후 진동이 멎을 때까지
        self.declare_parameter('step_timeout', 3.0)       # s, 이동 시간 + 이 시간 안에 끝나야 함
        self.declare_parameter('range_timeout', 0.5)      # s, 거리값이 안 오면 측정 실패
        self.declare_parameter('keep_sweeps', 2)
        self.declare_parameter('controller', 'arm_controller')
        self.declare_parameter('world_frame', 'base_link')
        self.declare_parameter('sensor_frame', 'tof_sensor')
        self.declare_parameter('scan_frame', 'scan_plane')
        self.declare_parameter('plane_tolerance', 0.05)   # m, 이 높이 차 안의 점만 /scan 에 포함

        gp = self.get_parameter
        arm = ArmKinematics.from_yaml()
        pose = [math.radians(v) for v in gp('scan_pose_deg').value]
        if len(pose) != 3:
            raise ValueError('scan_pose_deg must have 3 values: [shoulder, elbow, wrist]')
        self.pose = pose
        # base 범위는 관절 한계 안으로 줄인다. 스캔 자세가 한계 밖이면 시작하지 않는다.
        self.bmin = max(math.radians(gp('base_min_deg').value), arm.lower[0])
        self.bmax = min(math.radians(gp('base_max_deg').value), arm.upper[0])
        for q in ((self.bmin, *pose), (self.bmax, *pose)):
            if not arm.within_limits(q):
                raise ValueError(
                    f'scan pose {gp("scan_pose_deg").value} deg is outside the joint limits '
                    '(arm_params.yaml)')
        self.step = math.radians(gp('step_deg').value)
        self.max_velocity = [v * gp('velocity_scale').value for v in arm.max_velocity]
        self.max_acceleration = [
            a * gp('acceleration_scale').value for a in arm.max_acceleration]
        self.min_step_time = gp('min_step_time').value
        self.settle = gp('settle_time').value
        self.step_timeout = gp('step_timeout').value
        self.range_timeout = gp('range_timeout').value
        self.keep = max(1, gp('keep_sweeps').value)
        self.world = gp('world_frame').value
        self.sensor = gp('sensor_frame').value
        self.scan_frame = gp('scan_frame').value
        self.plane_tol = gp('plane_tolerance').value

        self.actual = None
        self.last_range = None        # (수신 시각, Range)
        self.target_base = self.bmin
        self.direction = 1
        self.state = 'init'
        self.state_time = time.monotonic()
        self.move_deadline = 0.0
        self.move_done = False
        self.move_ok = False
        self.last_target = None
        self.plane_z = None
        self.sweep_points = []
        self.old_sweeps = []
        self.sweep_start = None
        n_bins = int(round(2 * math.pi / self.step))
        self.scan_ranges = [math.inf] * n_bins

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.client = ActionClient(
            self, FollowJointTrajectory,
            f'/{gp("controller").value}/follow_joint_trajectory')
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, 'tof/points', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.create_subscription(Range, 'tof/range', self.on_range, 10)
        self.create_timer(0.01, self.loop)

        self.get_logger().info(
            f'scanner: base {math.degrees(self.bmin):.0f}..{math.degrees(self.bmax):.0f} deg, '
            f'step {math.degrees(self.step):.1f} deg, pose {gp("scan_pose_deg").value}')

    # ---------------------------------------------------------------- 입력
    def on_joint_states(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.actual = [pos[n] for n in JOINT_NAMES]

    def on_range(self, msg):
        self.last_range = (time.monotonic(), msg)

    # ---------------------------------------------------------------- 이동
    def target(self):
        return [self.target_base] + self.pose

    def send_move(self):
        target = self.target()
        start = self.last_target if self.last_target is not None else self.actual
        duration = max(min_duration(start, target, self.max_velocity, self.max_acceleration),
                       self.min_step_time)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.time_from_start = DurationMsg(
            sec=int(duration), nanosec=int((duration % 1.0) * 1e9))
        goal.trajectory.points = [point]

        self.move_done = False
        self.move_ok = False
        self.move_deadline = time.monotonic() + duration + self.step_timeout
        self.last_target = target
        self.client.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.move_done = True
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        wrapped = future.result()
        self.move_ok = (wrapped.status == GoalStatus.STATUS_SUCCEEDED
                        and wrapped.result.error_code == 0)
        self.move_done = True

    def set_state(self, state):
        self.state = state
        self.state_time = time.monotonic()

    # ---------------------------------------------------------------- 메인 루프
    def loop(self):
        now = time.monotonic()
        elapsed = now - self.state_time

        if self.state == 'init':
            if self.actual is not None and self.client.server_is_ready() and elapsed >= 0.0:
                self.last_target = None          # 시작 자세까지는 실제 자세에서 출발
                self.send_move()
                self.set_state('to_start')
        elif self.state == 'to_start' and self.move_done and not self.move_ok:
            # 컨트롤러의 action 서버는 활성화 직전에 먼저 보인다 -> 거부되면 잠시 뒤 다시 보낸다
            self.get_logger().info('controller not ready yet; retrying move to scan pose')
            self.set_state('init')
            self.state_time = now + 1.0          # 1 s 뒤에 재시도 (elapsed 가 음수인 동안 대기)
        elif self.state in ('to_start', 'moving'):
            if self.move_done or now > self.move_deadline:
                if not self.move_ok:
                    self.get_logger().warn(
                        f'move to base {math.degrees(self.target_base):.0f} deg did not finish '
                        'cleanly; measuring anyway', throttle_duration_sec=5.0)
                if self.state == 'to_start':
                    self.start_sweep()
                self.set_state('settling')
        elif self.state == 'settling':
            if elapsed >= self.settle:
                self.set_state('measuring')
        elif self.state == 'measuring':
            if self.last_range is not None and self.last_range[0] >= self.state_time:
                self.record(self.last_range[1])
                self.next_step()
            elif elapsed > self.range_timeout:
                self.get_logger().warn('no range reading (/tof/range)', throttle_duration_sec=5.0)
                self.record(None)
                self.next_step()

    def start_sweep(self):
        self.sweep_points = []
        self.sweep_start = time.monotonic()
        self.update_scan_plane()

    def next_step(self):
        nxt = self.target_base + self.direction * self.step
        if nxt > self.bmax + 1e-6 or nxt < self.bmin - 1e-6:
            self.finish_sweep()
            self.direction *= -1
            nxt = self.target_base + self.direction * self.step
            self.start_sweep()
        self.target_base = nxt
        self.send_move()
        self.set_state('moving')

    def finish_sweep(self):
        hits = sum(1 for p in self.sweep_points if p is not None)
        self.get_logger().info(
            f'sweep done: {hits} points from {len(self.sweep_points)} steps in '
            f'{time.monotonic() - self.sweep_start:.1f} s')
        self.old_sweeps.append([p for p in self.sweep_points if p is not None])
        self.old_sweeps = self.old_sweeps[-(self.keep - 1):] if self.keep > 1 else []

    # ---------------------------------------------------------------- 측정 처리
    def sensor_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.world, self.sensor, Time(),
                                                 timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z), quat_to_matrix(tf.transform.rotation)

    def update_scan_plane(self):
        pose = self.sensor_pose()
        if pose is None:
            return
        self.plane_z = pose[0][2]
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.world
        tf.child_frame_id = self.scan_frame
        tf.transform.translation.z = self.plane_z
        tf.transform.rotation.w = 1.0
        self.static_tf.sendTransform(tf)

    def record(self, rng):
        point = None
        pose = self.sensor_pose()
        if rng is not None and pose is not None and math.isfinite(rng.range):
            (ox, oy, oz), R = pose
            r = rng.range
            point = (ox + R[0][0] * r, oy + R[1][0] * r, oz + R[2][0] * r)
        self.sweep_points.append(point)

        # LaserScan: scan_plane 원점에서 본 각도 칸에 수평 거리 기록
        if pose is not None and self.plane_z is not None:
            if point is not None and abs(point[2] - self.plane_z) <= self.plane_tol:
                ang, dist = math.atan2(point[1], point[0]), math.hypot(point[0], point[1])
            else:  # 측정 실패/평면 밖 -> 센서가 보던 방향 칸을 비운다
                ang = math.atan2(pose[1][1][0], pose[1][0][0])
                dist = math.inf
            idx = int(round((ang + math.pi) / self.step)) % len(self.scan_ranges)
            self.scan_ranges[idx] = dist
            self.publish_scan()
        self.publish_cloud()

    def publish_scan(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.scan_frame
        msg.angle_min = -math.pi
        msg.angle_increment = self.step
        msg.angle_max = -math.pi + self.step * (len(self.scan_ranges) - 1)
        msg.range_min = 0.0
        msg.range_max = 2.0
        msg.ranges = [float(r) for r in self.scan_ranges]
        self.scan_pub.publish(msg)

    def publish_cloud(self):
        pts = [p for s in self.old_sweeps for p in s]
        pts += [p for p in self.sweep_points if p is not None]
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.world
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))


def main(args=None):
    rclpy.init(args=args)
    node = ArmScanner()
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
