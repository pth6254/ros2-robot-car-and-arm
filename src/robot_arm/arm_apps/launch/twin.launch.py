# 디지털 트윈: 실제 팔(진하게) + 명령 고스트(반투명) + 슬라이더 조작 + RViz
#
#   ros2 launch arm_apps twin.launch.py                       # sim_mode:=mock
#   ros2 launch arm_apps twin.launch.py sim_mode:=mujoco
#   ros2 launch arm_apps twin.launch.py sim_mode:=real velocity_scale:=0.1 acceleration_scale:=0.1
#
#   [실제]  /joint_states          (ros2_control) -> robot_state_publisher -> TF *
#   [명령]  /command/joint_states  (command_ghost: 궤적 컨트롤러의 reference)
#                                  -> robot_state_publisher(command) -> TF cmd/*
#   [조작]  슬라이더 GUI -> /slider/joint_states -> slider_teleop -> 궤적 컨트롤러
#
# MoveToPose 서버도 함께 뜬다 (arm_bringup). 슬라이더와 move_to_pose 를 동시에 쓰지 말 것.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_mode = LaunchConfiguration('sim_mode')
    sim_time = ParameterValue(
        PythonExpression(["'", sim_mode, "' == 'mujoco'"]), value_type=bool)
    v_scale = LaunchConfiguration('velocity_scale')
    a_scale = LaunchConfiguration('acceleration_scale')

    ghost_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution(
                [FindPackageShare('arm_description'), 'urdf', 'arm.urdf.xacro']),
            ' sim_mode:=mock',
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='mock',
                              choices=['mock', 'mujoco', 'real']),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='sim_mode:=real 일 때 Arduino 시리얼 포트'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='sim_mode:=mujoco 일 때 MuJoCo 창을 띄우지 않는다'),
        DeclareLaunchArgument('velocity_scale', default_value='0.3'),
        DeclareLaunchArgument('acceleration_scale', default_value='0.3'),
        DeclareLaunchArgument('gui', default_value='true', description='슬라이더 조작'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution(
            [FindPackageShare('arm_apps'), 'rviz', 'twin.rviz'])),

        # 컨트롤러 + hardware + MoveToPose 서버 (RViz 는 이 launch 가 띄운다)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('arm_bringup'), 'launch', 'bringup.launch.py'])),
            launch_arguments={
                'sim_mode': sim_mode,
                'port': LaunchConfiguration('port'),
                'headless': LaunchConfiguration('headless'),
                'velocity_scale': v_scale,
                'acceleration_scale': a_scale,
                'rviz': 'false',
            }.items(),
        ),

        # ---------- 명령 고스트 ----------
        Node(
            package='arm_apps',
            executable='command_ghost',
            output='screen',
            parameters=[{'use_sim_time': sim_time}],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='command',
            output='screen',
            parameters=[{'robot_description': ghost_description,
                         'frame_prefix': 'cmd/',
                         'use_sim_time': sim_time}],
        ),
        # 고스트의 루트를 실제 모델의 루트에 겹쳐 놓는다
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='ghost_root_tf',
            arguments=['--frame-id', 'world', '--child-frame-id', 'cmd/world'],
            parameters=[{'use_sim_time': sim_time}],
        ),

        # ---------- 슬라이더 조작 ----------
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            namespace='slider',
            output='screen',
            remappings=[('robot_description', '/robot_description')],
            condition=IfCondition(LaunchConfiguration('gui')),
        ),
        Node(
            package='arm_apps',
            executable='slider_teleop',
            output='screen',
            parameters=[{'velocity_scale': v_scale,
                         'acceleration_scale': a_scale,
                         'use_sim_time': sim_time}],
            condition=IfCondition(LaunchConfiguration('gui')),
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
