"""IK 를 손으로 확인하는 명령행 도구 (ROS 노드 아님).

    ros2 run arm_motion ik 0.10 0.0 0.12 0        # x y z [m], pitch [deg]
    ros2 run arm_motion ik 0.10 0.0 0.12 0 --all  # 한계 밖 해까지 모두 표시
"""

import argparse
import math
import sys

from arm_motion.kinematics import ArmKinematics, IKError, JOINT_NAMES


def _fmt(q):
    return '  '.join(f'{name}={math.degrees(v):7.2f}' for name, v in zip(JOINT_NAMES, q))


def main(argv=None):
    parser = argparse.ArgumentParser(description='4-DOF arm analytic IK check')
    parser.add_argument('x', type=float, help='target x in base_link [m]')
    parser.add_argument('y', type=float, help='target y in base_link [m]')
    parser.add_argument('z', type=float, help='target z in base_link [m]')
    parser.add_argument('pitch_deg', type=float,
                        help='tool pitch [deg]: 0 = horizontal outward, 90 = pointing down')
    parser.add_argument('--all', action='store_true',
                        help='list every geometric solution, including ones outside joint limits')
    parser.add_argument('--params', default=None, help='arm_params.yaml path')
    args = parser.parse_args(argv)

    arm = ArmKinematics.from_yaml(args.params)
    pitch = math.radians(args.pitch_deg)

    if args.all:
        for q in arm.inverse(args.x, args.y, args.z, pitch):
            mark = 'ok    ' if arm.within_limits(q) else 'LIMIT '
            print(f'{mark}{_fmt(q)}  [deg]')

    try:
        q = arm.solve(args.x, args.y, args.z, pitch)
    except IKError as e:
        print(f'IK failed: {e}', file=sys.stderr)
        return 1

    fx, fy, fz, fp = arm.forward(q)
    print(f'solution  {_fmt(q)}  [deg]')
    print('rad       [' + ', '.join(f'{v:.4f}' for v in q) + ']')
    print(f'FK check  x={fx:.4f} y={fy:.4f} z={fz:.4f} m, pitch={math.degrees(fp):.2f} deg')
    return 0


if __name__ == '__main__':
    sys.exit(main())
