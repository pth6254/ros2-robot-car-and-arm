# 전체 실행: ros2_control(컨트롤러) + MoveToPose action server (+ RViz)
#
#   ros2 launch arm_bringup bringup.launch.py                     # sim_mode:=mock
#   ros2 launch arm_bringup bringup.launch.py sim_mode:=mujoco    # MuJoCo 창 + RViz
#   ros2 launch arm_bringup bringup.launch.py sim_mode:=mujoco headless:=true rviz:=false
#   ros2 launch arm_bringup bringup.launch.py sim_mode:=real port:=/dev/ttyACM0   # 실물
#
# 실행 후 (어느 sim_mode 든 같은 명령):
#   ros2 run arm_motion move_to_pose 0.12 0.0 0.15 0
#
# sim_mode 는 "무엇이 hardware 역할을 하는가"만 고른다. MoveToPose 서버는 sim_mode 를 모른다.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz = LaunchConfiguration('rviz')
    is_mujoco = PythonExpression(["'", LaunchConfiguration('sim_mode'), "' == 'mujoco'"])

    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='mock', choices=['mock', 'mujoco', 'real'],
                              description='hardware 선택'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='sim_mode:=real 일 때 Arduino 시리얼 포트'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='sim_mode:=mujoco 일 때 MuJoCo 창을 띄우지 않는다'),
        DeclareLaunchArgument('velocity_scale', default_value='0.3',
                              description='속도 제한 (최대 속도 대비 비율). MoveToPose 와 실물 hardware 에 적용'),
        DeclareLaunchArgument('acceleration_scale', default_value='0.3',
                              description='가속도 제한 (최대 가속도 대비 비율). MoveToPose 와 실물 hardware 에 적용'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('arm_control'), 'launch', 'control.launch.py'])),
            launch_arguments={
                'sim_mode': LaunchConfiguration('sim_mode'),
                'rviz': rviz,
                'port': LaunchConfiguration('port'),
                'velocity_scale': LaunchConfiguration('velocity_scale'),
                'acceleration_scale': LaunchConfiguration('acceleration_scale'),
            }.items(),
            condition=UnlessCondition(is_mujoco),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('arm_mujoco'), 'launch', 'mujoco.launch.py'])),
            launch_arguments={'headless': LaunchConfiguration('headless'), 'rviz': rviz}.items(),
            condition=IfCondition(is_mujoco),
        ),

        Node(
            package='arm_motion',
            executable='move_to_pose_server',
            output='screen',
            parameters=[{
                'velocity_scale': LaunchConfiguration('velocity_scale'),
                'acceleration_scale': LaunchConfiguration('acceleration_scale'),
                'use_sim_time': ParameterValue(is_mujoco, value_type=bool),
            }],
        ),
    ])
