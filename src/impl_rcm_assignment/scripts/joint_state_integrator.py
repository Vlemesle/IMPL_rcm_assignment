#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

JOINT_NAMES = [f'panda_joint{i}' for i in range(1, 8)]
PUBLISH_RATE_HZ = 100


class JointStateIntegrator(Node):
    def __init__(self):
        super().__init__('joint_state_integrator')
        self._q  = [0.0] * 7
        self._dq = [0.0] * 7
        self._last_stamp_ns = None

        self.create_subscription(
            Float64MultiArray,
            '/joint_velocity_command_controller/commands',
            self._velocity_cb,
            10)

        self._pub_rviz   = self.create_publisher(JointState, '/joint_states', 10)
        self._pub_franka = self.create_publisher(JointState, '/franka/joint_states', 10)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish)

        # Initialise to Panda ready pose so the RCM node starts from a
        # non-singular configuration.
        self._q = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]

    def _velocity_cb(self, msg: Float64MultiArray):
        now_ns = self.get_clock().now().nanoseconds
        if self._last_stamp_ns is not None:
            dt = (now_ns - self._last_stamp_ns) * 1e-9
            for i in range(7):
                self._q[i] += msg.data[i] * dt
        self._dq = list(msg.data[:7])
        self._last_stamp_ns = now_ns

    def _publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name     = JOINT_NAMES
        msg.position = list(self._q)
        msg.velocity = list(self._dq)
        self._pub_rviz.publish(msg)
        self._pub_franka.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(JointStateIntegrator())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
