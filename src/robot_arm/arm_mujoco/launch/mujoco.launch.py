# MuJoCo 시뮬레이션 실행 (sim_mode:=mujoco)
#
#   ros2 launch arm_mujoco mujoco.launch.py                 # MuJoCo 창 + RViz
#   ros2 launch arm_mujoco mujoco.launch.py headless:=true rviz:=false
#
# 하는 일
#   1) xacro 로부터 MJCF 를 생성한다 (generate_mjcf.py). 손으로 관리하는 MJCF 는 없다.
#   2) mujoco_ros2_control 의 ros2_control_node 를 띄운다 (MuJoCo 가 hardware 역할).
#   3) arm_control 의 controllers.yaml 로 mock 과 똑같은 컨트롤러를 올린다.
#
# 상위 인터페이스는 mock 과 동일하다: /arm_controller/follow_joint_trajectory

import os
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
import xacro


def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration('headless').perform(context)
    description_share = FindPackageShare('arm_description').perform(context)

    # 1) MJCF 생성
    mjcf_path = LaunchConfiguration('mjcf_out').perform(context)
    generator = os.path.join(
        FindPackagePrefix('arm_mujoco').perform(context), 'lib', 'arm_mujoco', 'generate_mjcf.py')
    done = subprocess.run([generator, '--output', mjcf_path], capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f'MJCF generation failed:\n{done.stdout}\n{done.stderr}')

    # 2) 같은 xacro 에서 hardware plugin 만 mujoco 로 바꾼 robot_description
    robot_description = xacro.process_file(
        os.path.join(description_share, 'urdf', 'arm.urdf.xacro'),
        mappings={'sim_mode': 'mujoco', 'mujoco_model': mjcf_path, 'mujoco_headless': headless},
    ).toxml()

    sim_time = {'use_sim_time': True}
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare('arm_control'), 'config', 'controllers.yaml'])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[sim_time, {
            'robot_description': ParameterValue(robot_description, value_type=str)}],
    )
    mujoco = Node(
        package='mujoco_ros2_control',
        executable='ros2_control_node',
        output='screen',
        emulate_tty=True,
        parameters=[sim_time, controllers_yaml],
        on_exit=Shutdown(),     # MuJoCo 창을 닫으면 전체 종료
    )
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )
    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(description_share, 'rviz', 'arm.rviz')],
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return [
        robot_state_publisher,
        mujoco,
        joint_state_broadcaster,
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[arm_controller],
        )),
        rviz,
    ]


def generate_launch_description():
    default_mjcf = os.path.join(tempfile.gettempdir(), 'arm_mujoco', 'arm.xml')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='true 면 MuJoCo 창을 띄우지 않는다'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mjcf_out', default_value=default_mjcf,
                              description='생성한 MJCF 를 저장할 경로'),
        OpaqueFunction(function=launch_setup),
    ])
