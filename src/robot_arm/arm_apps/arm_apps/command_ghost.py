"""디지털 트윈의 '명령' 고스트.

궤적 컨트롤러가 지금 hardware 에 내리고 있는 명령(reference)을 관절 상태로 다시 내보낸다.
RViz 에서는 이것으로 반투명 고스트 팔을 그리고, 진한 팔(/joint_states, 실제 상태)과 겹쳐 본다.

    구독  /arm_controller/controller_state  (control_msgs/JointTrajectoryControllerState)
    발행  /command/joint_states            명령 자세 -> 고스트용 robot_state_publisher
          /arm/tracking_error              명령 - 실제 [rad]

sim_mode(mock / mujoco / real) 와 무관하다.
실물에서 '실제'는 펌웨어가 보고한 서보 각도다 (SG90 에는 위치 센서가 없다).
"""

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


class CommandGhost(Node):

    def __init__(self):
        super().__init__('command_ghost')
        self.declare_parameter('controller', 'arm_controller')
        controller = self.get_parameter('controller').value
        self.command_pub = self.create_publisher(JointState, 'command/joint_states', 10)
        self.error_pub = self.create_publisher(JointState, 'arm/tracking_error', 10)
        self.create_subscription(
            JointTrajectoryControllerState, f'/{controller}/controller_state', self.on_state, 10)

    def on_state(self, msg):
        names = list(msg.joint_names)
        feedback = list(msg.feedback.positions)
        # 실행 중인 궤적이 없으면 reference 가 비어 있을 수 있다 -> 고스트를 실제 자세에 겹친다
        reference = list(msg.reference.positions)
        if len(reference) != len(names):
            reference = feedback
        if len(feedback) != len(names):
            return

        command = JointState()
        command.header.stamp = msg.header.stamp
        command.name = names
        command.position = reference
        self.command_pub.publish(command)

        error = JointState()
        error.header.stamp = msg.header.stamp
        error.name = names
        error.position = [r - f for r, f in zip(reference, feedback)]
        self.error_pub.publish(error)


def main(args=None):
    rclpy.init(args=args)
    node = CommandGhost()
    try:
        rclpy.spin(node)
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
