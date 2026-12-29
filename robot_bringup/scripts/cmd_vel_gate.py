#!/usr/bin/env python3
"""
cmd_vel_gate — command-stream-loss injection for Condition C (dead-man test).

Sits between Nav2's smoothed output and the arbitration node's AUTO input:

    Nav2 (velocity_smoother) -> /cmd_vel_nav -> cmd_vel_gate -> /cmd_vel_auto -> arbitration_node -> /cmd_vel

(navigation.launch.py experiment:=true wires controller_server/velocity_smoother
to produce /cmd_vel_nav instead of /cmd_vel_auto directly — see that file's
docstring for why velocity_smoother's INPUT also had to be remapped.)

OPEN (gate passes, default): every /cmd_vel_nav message is immediately
republished to /cmd_vel_auto, unchanged.

CLOSED: /cmd_vel_nav messages are received and counted but NOT republished.
No zero Twist is substituted. This is genuine command-stream silence, not a
graceful stop — arbitration_node.py is untouched and unaware of the gate;
its own AUTO_TIMEOUT (0.5 s) stale-command safety branch is what stops the
robot, exactly as it would for any real loss of the autonomous command
stream (crashed controller, dropped network link, etc).

Control: publish std_msgs/Bool on /gate/set (True=open, False=closed).
State:   /gate/state (std_msgs/Bool, TRANSIENT_LOCAL so a late subscriber —
         e.g. experiment_recorder started after this node — immediately
         sees the current state) plus a human-readable std_msgs/String on
         /gate/event for every transition, timestamped with this node's own
         sim-time reading (use_sim_time:=true) so the exact close instant is
         recoverable without depending solely on message header stamps.

Used only by the Condition A/B/C experiment (experiment.launch.py, navigation
experiment:=true). Not part of full_system.launch.py / the production
mode-arbitration path, and does not import or modify
mode_arbitration/arbitration_node.py.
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
            # CLOSED: deliberately do not forward and do not substitute a
            # zero Twist — this silence is the Condition C failure mode.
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
