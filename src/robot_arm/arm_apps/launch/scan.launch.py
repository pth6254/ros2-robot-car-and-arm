# ToF 스캐너 (간이 2D LiDAR): 디지털 트윈 + 가상 ToF 센서 + 스캐너 + RViz
#
#   ros2 launch arm_apps scan.launch.py                       # sim_mode:=mock
#   ros2 launch arm_apps scan.launch.py sim_mode:=mujoco
#   ros2 launch arm_apps scan.launch.py sim_mode:=real        # 실물 팔 + 가상 센서
#   ros2 launch arm_apps scan.launch.py step_deg:=1.0
#
# 슬라이더 대신 arm_scanner 가 팔을 움직인다.
# 센서는 가상(tof_sim, config/sim_world.yaml)이다. 현재 Arduino 펌웨어는 실물 ToF 를 읽지 않는다.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('arm_apps')
    sim_mode = LaunchConfiguration('sim_mode')
    sim_time = ParameterValue(
        PythonExpression(["'", sim_mode, "' == 'mujoco'"]), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='mock',
                              choices=['mock', 'mujoco', 'real']),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('velocity_scale', default_value='0.3'),
        DeclareLaunchArgument('acceleration_scale', default_value='0.3'),
        DeclareLaunchArgument('step_deg', default_value='2.0', description='스캔 각도 간격'),
        DeclareLaunchArgument('rviz', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, 'launch', 'twin.launch.py'])),
            launch_arguments={
                'sim_mode': sim_mode,
                'port': LaunchConfiguration('port'),
                'headless': LaunchConfiguration('headless'),
                'velocity_scale': LaunchConfiguration('velocity_scale'),
                'acceleration_scale': LaunchConfiguration('acceleration_scale'),
                'gui': 'false',
                'rviz': LaunchConfiguration('rviz'),
                'rviz_config': PathJoinSubstitution([pkg, 'rviz', 'scan.rviz']),
            }.items(),
        ),
        Node(
            package='arm_apps',
            executable='tof_sim',
            name='tof_sim',
            output='screen',
            parameters=[PathJoinSubstitution([pkg, 'config', 'sim_world.yaml']),
                        {'use_sim_time': sim_time}],
        ),
        Node(
            package='arm_apps',
            executable='arm_scanner',
            name='arm_scanner',
            output='screen',
            parameters=[{'step_deg': ParameterValue(LaunchConfiguration('step_deg'),
                                                    value_type=float),
                         'velocity_scale': ParameterValue(
                             LaunchConfiguration('velocity_scale'), value_type=float),
                         'acceleration_scale': ParameterValue(
                             LaunchConfiguration('acceleration_scale'), value_type=float),
                         'use_sim_time': sim_time}],
        ),
    ])
