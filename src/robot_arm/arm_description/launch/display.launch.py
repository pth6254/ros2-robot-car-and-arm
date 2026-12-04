# 로봇암 모델 확인용: xacro -> robot_state_publisher + joint_state_publisher_gui + RViz
#
#   ros2 launch arm_description display.launch.py
#   ros2 launch arm_description display.launch.py sim_mode:=mujoco
#
# (컨트롤러/시뮬레이터 없이 슬라이더로 관절만 움직여 보는 용도)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('arm_description')

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([pkg, 'urdf', 'arm.urdf.xacro']),
            ' sim_mode:=', LaunchConfiguration('sim_mode'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='mock',
                              choices=['mock', 'mujoco', 'real'],
                              description='ros2_control hardware plugin 선택 (모델 형상은 동일)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='joint_state_publisher_gui 슬라이더 사용'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(LaunchConfiguration('gui')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'arm.rviz'])],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
