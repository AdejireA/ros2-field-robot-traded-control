#!/usr/bin/env python3
"""
Cut the autonomous command stream on request (Condition C).

The gate sits between Nav2 and the arbitration node:

    Nav2 -> /cmd_vel_nav -> cmd_vel_gate -> /cmd_vel_auto -> arbitration_node -> /cmd_vel

While it is open, every command passes through unchanged. While it is closed,
commands are counted but not passed on, and nothing is sent in their place. To
the arbitration node this looks like a crashed controller or a lost connection.
Its own 0.5 s timeout then has to stop the robot, which is what Condition C
measures.

Topics:
    /gate/set    std_msgs/Bool    True opens the gate, False closes it
    /gate/state  std_msgs/Bool    current state; late subscribers get it too
    /gate/event  std_msgs/String  each change, with its simulation time

Used only by experiment.launch.py. The normal launch (full_system.launch.py)
does not include it.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool, String


class CmdVelGate(Node):

    def __init__(self):
        super().__init__('cmd_vel_gate')

        self.declare_parameter('start_open', True)
        self._open = bool(self.get_parameter('start_open').value)

        state_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self.create_subscription(TwistStamped, '/cmd_vel_nav', self._cmd_cb, 10)
        self.create_subscription(Bool, '/gate/set', self._set_cb, 10)

        self._pub = self.create_publisher(TwistStamped, '/cmd_vel_auto', 10)
        self._state_pub = self.create_publisher(Bool, '/gate/state', state_qos)
        self._event_pub = self.create_publisher(String, '/gate/event', 10)

        self._forwarded = 0
        self._dropped = 0

        self._publish_state()
        self._log_event(f'gate initialised, start_open={self._open}')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _log_event(self, text: str):
        msg = String()
        msg.data = f't_sim={self._now():.6f} {text}'
        self._event_pub.publish(msg)
        self.get_logger().info(text)

    def _publish_state(self):
        msg = Bool()
        msg.data = self._open
        self._state_pub.publish(msg)

    def _set_cb(self, msg: Bool):
        requested = bool(msg.data)
        if requested == self._open:
            return
        self._open = requested
        self._publish_state()
        self._log_event(
            f"gate {'OPENED' if self._open else 'CLOSED'} "
            f'(forwarded={self._forwarded}, dropped={self._dropped})'
        )

    def _cmd_cb(self, msg: TwistStamped):
        if self._open:
            self._forwarded += 1
            self._pub.publish(msg)
        else:
            # Closed: drop the command and send nothing in its place.
            self._dropped += 1


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
