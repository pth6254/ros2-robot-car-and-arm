#!/usr/bin/env python3
"""정해진 관절 자세 순서를 실행하면서 명령(reference)과 상태(feedback)를 CSV 로 기록한다.

MuJoCo 와 실물에서 같은 순서를 돌려 비교(compare_responses.py)하거나,
실물 기록으로 MuJoCo 서보 모델을 맞출 때(identify_servo.py) 쓴다.
sim_mode 와 무관하다: FollowJointTrajectory 와 컨트롤러 상태 토픽만 쓴다.

    ros2 launch arm_bringup bringup.launch.py sim_mode:=mujoco      # 또는 real
    ros2 run arm_mujoco record_response.py --output ~/arm_sysid/mujoco.csv

CSV 열: t [s], move (자세 번호), ref_<joint> [rad], fb_<joint> [rad]
"""

import argparse
import csv
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from arm_motion.kinematics import ArmKinematics, JOINT_NAMES
from arm_motion.trajectory import min_duration
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


class Recorder(Node):

    def __init__(self, controller):
        super().__init__('record_response')
        self.rows = []
        self.move = -1
        self._t0 = None
        self.latest_feedback = None
        self.client = ActionClient(
            self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory')
        self.create_subscription(
            JointTrajectoryControllerState, f'/{controller}/controller_state', self._on_state, 100)

    def _on_state(self, msg):
        index = [msg.joint_names.index(name) for name in JOINT_NAMES]
        feedback = [msg.feedback.positions[i] for i in index]
        self.latest_feedback = feedback
        if self.move < 0 or len(msg.reference.positions) < len(index):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._t0 is None:
            self._t0 = stamp
        self.rows.append([stamp - self._t0, self.move]
                         + [msg.reference.positions[i] for i in index] + feedback)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def move_to(self, positions, duration):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1.0) * 1e9))
        goal.trajectory.points = [point]
        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            raise RuntimeError('trajectory goal rejected')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        code = result.result().result.error_code
        if code != 0:
            raise RuntimeError(f'trajectory failed: {result.result().result.error_string}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--output', required=True, help='CSV file to write')
    parser.add_argument('--sequence', default=None, help='pose sequence yaml')
    parser.add_argument('--controller', default='arm_controller')
    parser.add_argument('--velocity-scale', type=float, default=0.3)
    parser.add_argument('--acceleration-scale', type=float, default=0.3)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    sequence_path = args.sequence or os.path.join(
        get_package_share_directory('arm_mujoco'), 'config', 'sysid_sequence.yaml')
    with open(sequence_path) as f:
        sequence = yaml.safe_load(f)
    poses = [tuple(math.radians(v) for v in pose) for pose in sequence['poses']]
    hold = float(sequence['hold'])

    arm = ArmKinematics.from_yaml()
    for number, pose in enumerate(poses):
        if len(pose) != len(JOINT_NAMES) or not arm.within_limits(pose):
            print(f'pose {number} {sequence["poses"][number]} is outside the joint limits',
                  file=sys.stderr)
            return 1
    max_velocity = [v * args.velocity_scale for v in arm.max_velocity]
    max_acceleration = [a * args.acceleration_scale for a in arm.max_acceleration]

    rclpy.init()
    node = Recorder(args.controller)
    try:
        if not node.client.wait_for_server(timeout_sec=5.0):
            print('trajectory controller is not available', file=sys.stderr)
            return 1
        node.spin_for(1.0)
        if node.latest_feedback is None:
            print('no controller_state messages received', file=sys.stderr)
            return 1

        # 첫 자세로 간 뒤부터 기록한다 (시작 자세가 실행마다 달라도 기록은 같게)
        current = node.latest_feedback
        node.move_to(poses[0], max(min_duration(
            current, poses[0], max_velocity, max_acceleration), 0.5))
        node.spin_for(hold)

        current = poses[0]
        for number, pose in enumerate(poses[1:], start=1):
            duration = max(min_duration(current, pose, max_velocity, max_acceleration), 0.5)
            print(f'move {number}/{len(poses) - 1}: '
                  f'{[round(math.degrees(v), 1) for v in pose]} deg in {duration:.2f} s')
            node.move = number
            node.move_to(pose, duration)
            node.spin_for(hold)
            current = pose
        node.move = -1
    except (KeyboardInterrupt, RuntimeError) as e:
        print(f'recording stopped: {e!r}', file=sys.stderr)
        return 1
    finally:
        rows = node.rows
        node.destroy_node()
        rclpy.try_shutdown()

    os.makedirs(os.path.dirname(os.path.abspath(os.path.expanduser(args.output))), exist_ok=True)
    with open(os.path.expanduser(args.output), 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'move'] + [f'ref_{n}' for n in JOINT_NAMES]
                        + [f'fb_{n}' for n in JOINT_NAMES])
        writer.writerows(rows)
    print(f'wrote {len(rows)} samples ({rows[-1][0]:.1f} s) to {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
