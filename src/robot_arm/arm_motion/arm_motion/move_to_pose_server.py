"""MoveToPose action server.

    목표 (x, y, z, pitch)  ->  해석적 IK  ->  FollowJointTrajectory (joint_trajectory_controller)

이 노드는 시뮬레이터/실물을 모른다. 쓰는 것은 두 가지뿐이다.
    - /joint_states                              (현재 관절각)
    - <controller_action> FollowJointTrajectory  (궤적 실행)

안전 장치
    - 관절 한계(arm_params.yaml) 밖의 해는 쓰지 않는다 (소프트 리밋).
    - 이동 시간은 (최대 속도 x velocity_scale), (최대 가속도 x acceleration_scale) 를
      넘지 않게 정한다. 기본 스케일은 둘 다 0.3 (30%).
    - 목표 z 가 min_z 보다 낮으면 거부한다 (바닥). 받침대와의 충돌은 검사하지 않는다.
"""

import math
import threading
import time

from action_msgs.msg import GoalStatus
from arm_interfaces.action import MoveToPose
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_motion.kinematics import ArmKinematics, IKError, JOINT_NAMES
from arm_motion.trajectory import min_duration


class MoveToPoseServer(Node):

    def __init__(self):
        super().__init__('move_to_pose_server')

        self.declare_parameter('params_file', '')   # 비우면 arm_description 의 arm_params.yaml
        self.declare_parameter('controller_action', '/arm_controller/follow_joint_trajectory')
        self.declare_parameter('velocity_scale', 0.3)       # 최대 속도 대비 비율 (0~1]
        self.declare_parameter('acceleration_scale', 0.3)   # 최대 가속도 대비 비율 (0~1]
        self.declare_parameter('min_z', 0.0)                # [m] 목표 z 하한 (base_link z=0 = 바닥면)
        self.declare_parameter('min_duration', 0.2)         # [s] 아주 작은 이동의 최소 시간
        self.declare_parameter('feedback_rate', 10.0)       # [Hz]
        self.declare_parameter('result_timeout', 5.0)       # [s] 궤적 시간 이후 추가로 기다리는 한도

        gp = self.get_parameter
        self.arm = ArmKinematics.from_yaml(gp('params_file').value or None)
        v_scale = gp('velocity_scale').value
        a_scale = gp('acceleration_scale').value
        if not (0.0 < v_scale <= 1.0 and 0.0 < a_scale <= 1.0):
            raise ValueError('velocity_scale / acceleration_scale must be in (0, 1]')
        self.max_velocity = [v * v_scale for v in self.arm.max_velocity]
        self.max_acceleration = [a * a_scale for a in self.arm.max_acceleration]
        self.min_z = gp('min_z').value
        self.min_duration = gp('min_duration').value
        self.feedback_period = 1.0 / gp('feedback_rate').value
        self.result_timeout = gp('result_timeout').value

        self._lock = threading.Lock()
        self._joints = None          # 최신 관절각 (JOINT_NAMES 순서)
        self._busy = False

        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10,
                                 callback_group=group)
        self._trajectory_client = ActionClient(
            self, FollowJointTrajectory, gp('controller_action').value, callback_group=group)
        self._server = ActionServer(
            self, MoveToPose, 'move_to_pose',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group)

        self.get_logger().info(
            f'move_to_pose ready (velocity {v_scale:.0%}, acceleration {a_scale:.0%}, '
            f'controller: {gp("controller_action").value})')

    # ------------------------------------------------------------------ 입력
    def _on_joint_states(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINT_NAMES):
            with self._lock:
                self._joints = tuple(positions[name] for name in JOINT_NAMES)

    def _current_joints(self):
        with self._lock:
            return self._joints

    def _on_goal(self, _goal):
        with self._lock:
            if self._busy:
                self.get_logger().warn('goal rejected: another goal is still executing')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ 실행
    def _execute(self, goal_handle):
        try:
            return self._run(goal_handle)
        finally:
            with self._lock:
                self._busy = False

    def _run(self, goal_handle):
        goal = goal_handle.request
        target = (goal.x, goal.y, goal.z)
        result = MoveToPose.Result()

        def finish(success, message):
            joints = self._current_joints()
            result.success = success
            result.message = message
            if joints is not None:
                result.joint_positions = list(joints)
                result.position_error = math.dist(self.arm.forward(joints)[:3], target)
            if success:
                self.get_logger().info(f'move_to_pose succeeded: {message}')
            else:
                self.get_logger().warn(f'move_to_pose failed: {message}')
            return result

        def abort(message):
            goal_handle.abort()
            return finish(False, message)

        # ---- 목표 검사
        if not all(math.isfinite(v) for v in (*target, goal.pitch, goal.duration)):
            return abort('goal contains NaN or infinity')
        if goal.z < self.min_z:
            return abort(f'target z {goal.z:.3f} m is below min_z {self.min_z:.3f} m')
        start = self._current_joints()
        if start is None:
            return abort('no joint_states received yet')

        # ---- IK (관절 한계 안의 해 중 현재 자세에 가장 가까운 것)
        try:
            q_goal = self.arm.solve(goal.x, goal.y, goal.z, goal.pitch, seed=start)
        except IKError as e:
            return abort(str(e))

        # ---- 이동 시간: 속도/가속도 제한을 지키는 최소 시간 이상으로
        limit = max(min_duration(start, q_goal, self.max_velocity, self.max_acceleration),
                    self.min_duration)
        duration = max(goal.duration, limit)
        note = ''
        if 0.0 < goal.duration < limit:
            note = f' (requested {goal.duration:.2f} s raised to the limit {limit:.2f} s)'

        # ---- 궤적 전송
        if not self._trajectory_client.wait_for_server(timeout_sec=2.0):
            return abort('trajectory controller action server is not available')

        trajectory_goal = FollowJointTrajectory.Goal()
        trajectory_goal.trajectory.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = list(q_goal)
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1.0) * 1e9))
        trajectory_goal.trajectory.points = [point]

        send_future = self._trajectory_client.send_goal_async(trajectory_goal)
        if not self._wait(send_future, 2.0):
            return abort('trajectory controller did not respond to the goal')
        trajectory_handle = send_future.result()
        if not trajectory_handle.accepted:
            return abort('trajectory controller rejected the goal')

        self.get_logger().info(
            f'moving to ({goal.x:.3f}, {goal.y:.3f}, {goal.z:.3f}) m, pitch '
            f'{math.degrees(goal.pitch):.1f} deg in {duration:.2f} s{note}')

        # ---- 실행 중: 피드백, 취소 처리
        result_future = trajectory_handle.get_result_async()
        deadline = time.monotonic() + duration + self.result_timeout
        feedback = MoveToPose.Feedback()
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                self._wait(trajectory_handle.cancel_goal_async(), 2.0)
                self._wait(result_future, 2.0)
                goal_handle.canceled()
                return finish(False, 'canceled')
            if time.monotonic() > deadline:
                trajectory_handle.cancel_goal_async()
                return abort('timed out waiting for the trajectory controller')
            joints = self._current_joints()
            feedback.x, feedback.y, feedback.z = self.arm.forward(joints)[:3]
            feedback.distance_remaining = math.dist((feedback.x, feedback.y, feedback.z), target)
            goal_handle.publish_feedback(feedback)
            time.sleep(self.feedback_period)

        wrapped = result_future.result()
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or wrapped.result.error_code != 0:
            return abort(f'trajectory controller failed (status {wrapped.status}, '
                         f'error_code {wrapped.result.error_code}): {wrapped.result.error_string}')

        time.sleep(0.1)     # 마지막 joint_states 반영
        goal_handle.succeed()
        return finish(True, f'reached in {duration:.2f} s{note}')

    @staticmethod
    def _wait(future, timeout):
        """다른 스레드(executor)가 future 를 완료할 때까지 기다린다."""
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.005)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = MoveToPoseServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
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
