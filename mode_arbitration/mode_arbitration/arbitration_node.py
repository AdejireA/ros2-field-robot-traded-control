"""
Decides who controls the robot: Nav2 (AUTO) or the operator (MANUAL).

A ROS 2 node is a program that exchanges messages on named topics. This node
receives velocity commands from both sources and passes on only those from the
source in control.

Receives:
  /mode            std_msgs/String             "auto" or "manual"
  /cmd_vel_auto    geometry_msgs/TwistStamped  commands from Nav2
  /cmd_vel_teleop  geometry_msgs/TwistStamped  commands from the operator

Sends:
  /cmd_vel         geometry_msgs/TwistStamped  commands to the robot
  /current_mode    std_msgs/String             the current mode, once a second

The node starts in MANUAL. It stops the robot and logs a warning if the source
in control goes silent:
  in AUTO    after AUTO_TIMEOUT seconds without a Nav2 command
  in MANUAL  after `manual_timeout` seconds without an operator command

manual_timeout is a ROS parameter (default 0.5). Setting it to 0 turns the
manual timeout off, as it was for the 60 trials of Conditions A, B and C.

A manual command left over from an earlier takeover is discarded when MANUAL
starts, so it cannot move the robot again.

To change mode from a terminal:
  ros2 topic pub /mode std_msgs/msg/String "data: 'auto'"
  ros2 topic pub /mode std_msgs/msg/String "data: 'manual'"
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

AUTO_TIMEOUT = 0.5  # seconds without a Nav2 command before the robot is stopped
MANUAL_TIMEOUT = 0.5  # the same for the operator; default of `manual_timeout`


class ArbMode:
    MANUAL = 'manual'
    AUTO   = 'auto'


class ArbitrationNode(Node):

    def __init__(self):
        super().__init__('arbitration_node')

        # State
        self._mode: str = ArbMode.MANUAL
        self._auto_cmd   = TwistStamped()
        self._teleop_cmd = TwistStamped()
        self._last_auto_time: float = 0.0  # seconds
        self._last_teleop_time: float = 0.0  # 0 until this takeover's first command

        self.declare_parameter('manual_timeout', MANUAL_TIMEOUT)
        self._manual_timeout = float(self.get_parameter('manual_timeout').value)

        # Subscriptions
        self.create_subscription(String,       '/mode',           self._mode_cb,   10)
        # TwistStamped is a velocity with a timestamp, the type the Gazebo
        # bridge expects.
        self.create_subscription(TwistStamped, '/cmd_vel_auto',   self._auto_cb,   10)
        self.create_subscription(TwistStamped, '/cmd_vel_teleop', self._teleop_cb, 10)

        # Publisher
        self._cmd_pub    = self.create_publisher(TwistStamped, '/cmd_vel',      10)
        self._status_pub = self.create_publisher(String,       '/current_mode', 10)

        # Send a command to the robot 20 times a second
        self.create_timer(0.05, self._forward_cb)

        # Report the current mode once a second
        self.create_timer(1.0,  self._status_cb)

        self.get_logger().info(
            'ArbitrationNode ready — default mode: MANUAL, manual timeout: '
            f'{self._manual_timeout} s (0 = off)\n'
            '  Switch: ros2 topic pub /mode std_msgs/msg/String "data: \'auto\'"'
        )

    # Callbacks

    def _stamped_stop(self) -> TwistStamped:
        stop = TwistStamped()
        stop.header.stamp = self.get_clock().now().to_msg()
        stop.header.frame_id = 'base_link'
        return stop

    def _mode_cb(self, msg: String):
        requested = msg.data.strip().lower()
        if requested not in (ArbMode.MANUAL, ArbMode.AUTO):
            self.get_logger().warn(
                f"Unknown mode '{msg.data}'. Valid values: 'auto', 'manual'."
            )
            return
        if requested != self._mode:
            self.get_logger().info(
                f'Mode switched: {self._mode.upper()} → {requested.upper()}'
            )
            self._mode = requested
            if requested == ArbMode.MANUAL:
                # Stop the robot as soon as the operator takes over, and forget
                # the last command of any earlier takeover.
                stop = self._stamped_stop()
                self._teleop_cmd = stop
                self._last_teleop_time = 0.0
                self._cmd_pub.publish(stop)

    def _auto_cb(self, msg: TwistStamped):
        self._auto_cmd = msg
        self._last_auto_time = self.get_clock().now().nanoseconds * 1e-9

    def _teleop_cb(self, msg: TwistStamped):
        self._teleop_cmd = msg
        self._last_teleop_time = self.get_clock().now().nanoseconds * 1e-9

    # Pass on the command from the source in control

    def _forward_cb(self):
        if self._mode == ArbMode.AUTO:
            now = self.get_clock().now().nanoseconds * 1e-9
            if (self._last_auto_time > 0.0 and
                    now - self._last_auto_time > AUTO_TIMEOUT):
                self.get_logger().warn(
                    'No /cmd_vel_auto received for '
                    f'{AUTO_TIMEOUT} s — stopping robot.',
                    throttle_duration_sec=2.0,
                )
                self._cmd_pub.publish(self._stamped_stop())
                return
            self._cmd_pub.publish(self._auto_cmd)
        else:
            now = self.get_clock().now().nanoseconds * 1e-9
            if (self._manual_timeout > 0.0 and self._last_teleop_time > 0.0 and
                    now - self._last_teleop_time > self._manual_timeout):
                self.get_logger().warn(
                    'No /cmd_vel_teleop received for '
                    f'{self._manual_timeout} s — stopping robot.',
                    throttle_duration_sec=2.0,
                )
                self._cmd_pub.publish(self._stamped_stop())
                return
            self._cmd_pub.publish(self._teleop_cmd)

    def _status_cb(self):
        msg = String()
        msg.data = self._mode
        self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArbitrationNode()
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
