"""MoveToPose action client (명령행).

    ros2 run arm_motion move_to_pose 0.12 0.0 0.15 0            # x y z [m], pitch [deg]
    ros2 run arm_motion move_to_pose 0.12 0.0 0.15 0 --duration 3
    (Ctrl-C 로 이동 취소)
"""

import argparse
import math
import sys

from arm_interfaces.action import MoveToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def main(argv=None):
    parser = argparse.ArgumentParser(description='Send a MoveToPose goal')
    parser.add_argument('x', type=float, help='target x in base_link [m]')
    parser.add_argument('y', type=float, help='target y in base_link [m]')
    parser.add_argument('z', type=float, help='target z in base_link [m]')
    parser.add_argument('pitch_deg', type=float,
                        help='tool pitch [deg]: 0 = horizontal outward, 90 = pointing down')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='move time [s]; 0 = shortest time within the speed limits')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])

    # SIGINT 를 rclpy 가 가로채면 컨텍스트가 먼저 내려가 취소 요청을 보낼 수 없다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('move_to_pose_client')
    client = ActionClient(node, MoveToPose, 'move_to_pose')
    exit_code = 1
    handle = None
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            print('move_to_pose action server is not available', file=sys.stderr)
            return 1

        goal = MoveToPose.Goal(x=args.x, y=args.y, z=args.z,
                               pitch=math.radians(args.pitch_deg), duration=args.duration)

        def on_feedback(msg):
            fb = msg.feedback
            print(f'  ee = ({fb.x:.3f}, {fb.y:.3f}, {fb.z:.3f}) m, '
                  f'remaining {fb.distance_remaining * 1000:.1f} mm')

        send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, send_future)
        handle = send_future.result()
        if not handle.accepted:
            print('goal rejected (server busy?)', file=sys.stderr)
            return 1

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        result = result_future.result().result
        handle = None
        joints = ', '.join(f'{math.degrees(v):.1f}' for v in result.joint_positions)
        print(f'{"SUCCESS" if result.success else "FAILED"}: {result.message}')
        print(f'  joints [deg] = [{joints}], position error = {result.position_error * 1000:.2f} mm')
        exit_code = 0 if result.success else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        if handle is not None and rclpy.ok():
            print('canceling...')
            rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=2.0)
            rclpy.spin_until_future_complete(node, handle.get_result_async(), timeout_sec=3.0)
            print('canceled')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
