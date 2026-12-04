# ros2_control 실행: controller_manager + joint_state_broadcaster + arm_controller(JTC)
#
#   ros2 launch arm_control control.launch.py                # sim_mode:=mock, RViz 포함
#   ros2 launch arm_control control.launch.py rviz:=false
#   ros2 launch arm_control control.launch.py sim_mode:=real port:=/dev/ttyACM0   # 실물
#
# 궤적 보내기:
#   /arm_controller/follow_joint_trajectory (control_msgs/action/FollowJointTrajectory)
#
# sim_mode:=mujoco 는 MuJoCo 쪽이 controller_manager 를 띄우므로 arm_mujoco/launch/mujoco.launch.py 가 맡고,
# sim_mode:=real 은 이 launch 가 맡는다 (hardware plugin 만 arm_hardware 로 바뀐다).

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_pkg = FindPackageShare('arm_description')
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare('arm_control'), 'config', 'controllers.yaml'])

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([description_pkg, 'urdf', 'arm.urdf.xacro']),
            ' sim_mode:=', LaunchConfiguration('sim_mode'),
            ' serial_port:=', LaunchConfiguration('port'),
            ' velocity_scale:=', LaunchConfiguration('velocity_scale'),
            ' acceleration_scale:=', LaunchConfiguration('acceleration_scale'),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    # robot_description 은 robot_state_publisher 가 발행하는 토픽에서 받는다
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[controllers_yaml],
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
        arguments=['-d', PathJoinSubstitution([description_pkg, 'rviz', 'arm.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim_mode', default_value='mock', choices=['mock', 'real'],
                              description='hardware plugin 선택 (mujoco 는 arm_mujoco 의 launch)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='sim_mode:=real 일 때 Arduino 시리얼 포트'),
        DeclareLaunchArgument('velocity_scale', default_value='0.3',
                              description='sim_mode:=real 속도 상한 (최대 속도 대비 비율)'),
        DeclareLaunchArgument('acceleration_scale', default_value='0.3',
                              description='sim_mode:=real 가속도 상한 (최대 가속도 대비 비율)'),
        DeclareLaunchArgument('rviz', default_value='true'),

        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster,
        # 관절 상태가 나오기 시작한 뒤에 궤적 컨트롤러를 올린다
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[arm_controller],
        )),
        rviz,
    ])
