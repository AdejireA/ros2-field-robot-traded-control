#!/usr/bin/env python3
"""
experiment_recorder — raw sim-clock event trace for one Phase B trial.

Subscribes to every topic needed to reconstruct the metrics in
EXPERIMENT_PROTOCOL.md without re-running anything: /mode, /current_mode,
/cmd_vel, /cmd_vel_auto, /cmd_vel_nav, /cmd_vel_teleop, /odom, /gate/state,
/gate/event, /teleop_sequence/phase, /teleop_sequence/done,
/experiment/event, /rosout (filtered), the tf2 map->base_link pose, /amcl_pose
(RUNTIME LOCALIZATION FIX, 2026-09-05 -- diagnostic only, present only when
navigation.launch.py's experiment:=true/AMCL path is active), and (if
present) the Condition B rock's contact sensor.

Writes ONE flat CSV, one row per (message, field) pair:
    sample_id, sim_t, wall_t, topic, field, value, header_stamp, frame_id, child_frame_id

Phase B1-fix (blocker #9, "recorder timestamp atomicity"): sample_id, sim_t,
and wall_t are computed EXACTLY ONCE per incoming message (in
_begin_message()) and shared by every row derived from that message —
previously each field's row called the clock independently, so a single
Odometry message's 5 fields could carry 5 slightly different sim_t values.
header_stamp/frame_id/child_frame_id are populated from the message's own
header where the message type carries one (Odometry, TwistStamped);
empty otherwise.

Phase B1-fix (blocker #10, "record map-frame pose"): a 20 Hz timer looks up
map->base_link via tf2 (experiment_common.MapPoseTracker) and logs it as
topic /pose_map (pos_x, pos_y, yaw), independent of and in addition to the
raw /odom (odom-frame) rows.

Phase B1-fix (blocker #12, collision evidence): if the Condition B rocks are
spawned (experiment.launch.py, spawn_rock:=true) each rock's contact sensor
is bridged to ROS; this node logs every non-empty contact event as
/contact/<entity> (MISSION EXTENSION 2026-09-06: two rocks --
/contact/obstacle_rock_c1 and /contact/obstacle_rock_c3 -- one per
intervention instance B1/B2). The subscriptions are unconditional — for
Condition A/C trials the topics simply never publish.
RUNTIME CONDITION B READINESS FIX (2026-09-05): that gz-sim Harmonic
contact sensor is EVENT-DRIVEN — it publishes a Contacts message only on a
real physical contact, NOT a periodic empty heartbeat (runtime-proven: an
untouched spawned rock produced nothing over a 10 s gz-side and ROS-side
observation). So a received Contacts message means only "contact
occurred". "The sensor/bridge chain is up" is recorded separately as
/contact/obstacle_rock sensor_chain_publishers (a 1 Hz, change-only count
of live publishers on the bridged contact topic), so the analyser can
still tell "chain up, no collision" from "chain never came up".

Phase B1-fix (blocker #13, readiness): publishes /experiment_recorder/status
(String, TRANSIENT_LOCAL) once the output file is successfully opened, so
reset_trial.py can confirm the recorder is actually writing before a trial
starts.

No metric computation happens here — that is analyse_experiment.py's job,
run once over the raw traces of many trials, so a disputed metric can
always be re-derived from the raw trace.

Required parameter: event_csv_path (absolute path; parent directories are
created if needed).
"""
import csv
import math
import os
import sys
import time as _time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy,
                        QoSHistoryPolicy)
from geometry_msgs.msg import TwistStamped, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool
from rcl_interfaces.msg import Log

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import experiment_common as ec

try:
    from ros_gz_interfaces.msg import Contacts
    _HAVE_CONTACTS = True
except ImportError:
    _HAVE_CONTACTS = False

# MISSION EXTENSION (2026-09-06): Condition B now spawns TWO rocks
# (obstacle_rock_c1, obstacle_rock_c3) for its two intervention instances.
# Each has its own gz contact topic (scoped by entity name) and its own CSV
# 'topic' label (/contact/<entity>). experiment_common.INTERVENTIONS is the
# single source of truth for both.
CONTACT_TOPICS = [(iv['id'], iv['contact_topic'], iv['contact_log_topic'])
                  for iv in ec.INTERVENTIONS]
# Back-compat: the pre-extension single topic/label (== the B2 / Corridor-3
# instance), still referenced by older analysis paths.
CONTACT_TOPIC = ec.INTERVENTIONS[1]['contact_topic']

# Only these node names' /rosout lines are kept — enough to catch
# arbitration_node's dead-man warning line and this experiment's own nodes,
# without recording the entire system's log traffic.
ROSOUT_NAME_FILTER = ('arbitration_node', 'cmd_vel_gate', 'teleop_sequence',
                       'run_experiment_monitor')

CSV_HEADER = ['sample_id', 'sim_t', 'wall_t', 'topic', 'field', 'value',
              'header_stamp', 'frame_id', 'child_frame_id']


class ExperimentRecorder(Node):

    def __init__(self):
        super().__init__('experiment_recorder')

        self.declare_parameter('event_csv_path', '')
        path = self.get_parameter('event_csv_path').value
        self._path = path
        self._sample_id = 0

        status_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._status_pub = self.create_publisher(String, '/experiment_recorder/status', status_qos)
        self._file_open = False

        if path:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            self._file = open(path, 'w', newline='')
            self._writer = csv.writer(self._file)
            self._writer.writerow(CSV_HEADER)
            self._file_open = True
        else:
            self.get_logger().error(
                'event_csv_path parameter is required — recorder will not write anything.')
            self._file = None
            self._writer = None

        # Phase B1-fix2 (blocker #1): the recorder's readiness state must be
        # observable AT ANY TIME a subscriber attaches, not only via a
        # one-shot startup message that a heartbeat then overwrites (a
        # reset_trial.py subscriber attaching after the first message would
        # have seen only the later "rows_written=N" text and never learned
        # whether the file actually opened). Every published status message
        # now carries the FULL persistent state on one line; the TRANSIENT_LOCAL
        # QoS means whichever message went out last is always what a new
        # subscriber sees, and that message is always self-sufficient.
        self._rows_written = 0
        self._publish_status()
        self.create_timer(1.0, self._publish_status)

        self.create_subscription(String, '/mode', self._mk_string_cb('/mode'), 10)
        self.create_subscription(String, '/current_mode', self._mk_string_cb('/current_mode'), 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self._mk_twist_cb('/cmd_vel'), 10)
        self.create_subscription(TwistStamped, '/cmd_vel_auto', self._mk_twist_cb('/cmd_vel_auto'), 10)
        self.create_subscription(TwistStamped, '/cmd_vel_nav', self._mk_twist_cb('/cmd_vel_nav'), 10)
        self.create_subscription(TwistStamped, '/cmd_vel_teleop', self._mk_twist_cb('/cmd_vel_teleop'), 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Bool, '/gate/state', self._mk_bool_cb('/gate/state'), 10)
        self.create_subscription(String, '/gate/event', self._mk_string_cb('/gate/event'), 10)
        self.create_subscription(String, '/teleop_sequence/phase', self._mk_string_cb('/teleop_sequence/phase'), 10)
        self.create_subscription(String, '/teleop_sequence/done', self._mk_string_cb('/teleop_sequence/done'), 10)
        self.create_subscription(String, '/experiment/event', self._mk_string_cb('/experiment/event'), 10)
        self.create_subscription(Log, '/rosout', self._rosout_cb, 10)

        # RUNTIME LOCALIZATION FIX (2026-09-05): AMCL's own reported pose +
        # covariance, as an ADDITIONAL diagnostic stream alongside the
        # existing /odom and /pose_map rows -- same flat schema (topic,
        # field, value), no CSV_HEADER change. Unconditional subscription,
        # same pattern as the rock's contact sensor above: /amcl_pose only
        # ever publishes when navigation.launch.py's experiment:=true
        # (AMCL) path is active; for experiment:=false (the original
        # evaluation, still a static map->odom transform) the topic simply
        # never exists and nothing is received here.
        # RUNTIME READINESS FIX (2026-09-05): nav2_amcl publishes /amcl_pose
        # RELIABLE + TRANSIENT_LOCAL (runtime-confirmed). Match RELIABLE +
        # TRANSIENT_LOCAL so this subscription is QoS-compatible and so the
        # recorder captures AMCL's latched initial pose even if it connects
        # after AMCL's first publish; KEEP_LAST depth 10 (not 1) keeps a
        # normal recorder queue for the continuous stream that follows.
        amcl_pose_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                  self._amcl_pose_cb, amcl_pose_qos)

        # MISSION EXTENSION (2026-09-06): one subscription + one chain-tick
        # state entry per Condition B rock. self._contact_state[id] carries
        # the gz topic (for count_publishers) and the CSV label.
        self._contact_state = {
            cid: {'topic': topic, 'log_topic': log_topic, 'last_pub_count': None}
            for cid, topic, log_topic in CONTACT_TOPICS
        }
        if _HAVE_CONTACTS:
            for cid, topic, log_topic in CONTACT_TOPICS:
                self.create_subscription(
                    Contacts, topic, self._mk_contact_cb(log_topic), 10)
        else:
            self.get_logger().warn(
                'ros_gz_interfaces not importable — /contact/<rock> will not be recorded')

        # RUNTIME CONDITION B READINESS FIX (2026-09-05): the gz-sim Harmonic
        # contact sensor is EVENT-DRIVEN, not a heartbeat -- an untouched but
        # correctly-spawned rock emits NO Contacts messages at all (runtime-
        # proven). The old "throttled n_points=0 heartbeat" therefore does
        # NOT arrive for a clean no-collision Condition B trial, so it can no
        # longer be what tells the analyser "sensor chain was up" apart from
        # "sensor never came up". This 1 Hz tick records the number of live
        # publishers on the bridged contact topic (>=1 => contact_bridge is
        # relaying a real gz sensor) as /contact/obstacle_rock
        # sensor_chain_publishers, written on change only. Actual Contacts
        # messages are now reserved purely for collision evidence.
        self.create_timer(1.0, self._contact_chain_tick)

        self._map_pose = ec.MapPoseTracker(self)
        # Phase B1-fix2 (blocker #17): also publish this live, not only into
        # the CSV -- reset_trial.py's required-stream readiness check (and
        # RViz, if wanted) can then observe /pose_map directly.
        self._pose_map_pub = self.create_publisher(PoseStamped, '/pose_map', 10)
        self.create_timer(0.05, self._map_pose_tick)  # 20 Hz

        self.get_logger().info(f'experiment_recorder writing to {path}')

    # ── Atomic per-message id/timestamps (blocker #9) ─────────────────────
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _begin_message(self):
        self._sample_id += 1
        return self._sample_id, self._now(), _time.time()

    def _write_row(self, sample_id, sim_t, wall_t, topic, field, value,
                    header_stamp='', frame_id='', child_frame_id=''):
        if self._writer is None:
            return
        self._writer.writerow([sample_id, f'{sim_t:.6f}', f'{wall_t:.6f}', topic,
                                field, value, header_stamp, frame_id, child_frame_id])
        self._file.flush()
        self._rows_written += 1

    def _publish_status(self):
        """Phase B1-fix2 (blocker #1): publish the FULL persistent state on
        every message, not a one-shot 'file_open:<path>' that a later
        'rows_written=N' heartbeat then overwrites. A reset_trial.py
        subscriber attaching at any time — before the first message, or
        after 50 heartbeats — sees the same self-sufficient line and can
        determine file_open/healthy without having witnessed history."""
        msg = String()
        msg.data = (f'file_open={str(self._file_open).lower()} '
                    f'path={self._path or ""} '
                    f'rows_written={self._rows_written} '
                    f'healthy=true')
        self._status_pub.publish(msg)

    # ── Per-topic callbacks — one _begin_message() call each ──────────────
    def _mk_string_cb(self, topic):
        def cb(msg):
            sid, st, wt = self._begin_message()
            self._write_row(sid, st, wt, topic, 'data', msg.data)
        return cb

    def _mk_bool_cb(self, topic):
        def cb(msg):
            sid, st, wt = self._begin_message()
            self._write_row(sid, st, wt, topic, 'data', msg.data)
        return cb

    def _mk_twist_cb(self, topic):
        def cb(msg: TwistStamped):
            sid, st, wt = self._begin_message()
            hstamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            fid = msg.header.frame_id
            self._write_row(sid, st, wt, topic, 'linear_x', f'{msg.twist.linear.x:.6f}',
                             header_stamp=f'{hstamp:.6f}', frame_id=fid)
            self._write_row(sid, st, wt, topic, 'angular_z', f'{msg.twist.angular.z:.6f}',
                             header_stamp=f'{hstamp:.6f}', frame_id=fid)
        return cb

    def _odom_cb(self, msg: Odometry):
        sid, st, wt = self._begin_message()
        hstamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        fid, cfid = msg.header.frame_id, msg.child_frame_id
        for field, value in (
            ('pos_x', f'{msg.pose.pose.position.x:.6f}'),
            ('pos_y', f'{msg.pose.pose.position.y:.6f}'),
            ('yaw', f'{yaw:.6f}'),
            ('lin_x', f'{msg.twist.twist.linear.x:.6f}'),
            ('ang_z', f'{msg.twist.twist.angular.z:.6f}'),
        ):
            self._write_row(sid, st, wt, '/odom', field, value,
                             header_stamp=f'{hstamp:.6f}', frame_id=fid, child_frame_id=cfid)

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        """RUNTIME LOCALIZATION FIX (2026-09-05): AMCL's own belief and
        uncertainty about the robot's map-frame pose -- a diagnostic
        cross-check against /pose_map's tf2 lookup (which reads the SAME
        map->odom transform AMCL publishes, composed with odom->base_link;
        the two should track closely, since /pose_map is downstream of
        AMCL's own output). Only the diagonal covariance terms (x, y, yaw)
        are recorded, not the full 6x6 matrix -- enough to see whether AMCL
        itself is confident or uncertain, without a schema change to carry
        36 numbers per message."""
        sid, st, wt = self._begin_message()
        hstamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        fid = msg.header.frame_id
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cov = msg.pose.covariance  # row-major 6x6 (x,y,z,roll,pitch,yaw)
        for field, value in (
            ('pos_x', f'{msg.pose.pose.position.x:.6f}'),
            ('pos_y', f'{msg.pose.pose.position.y:.6f}'),
            ('yaw', f'{yaw:.6f}'),
            ('cov_xx', f'{cov[0]:.6f}'),
            ('cov_yy', f'{cov[7]:.6f}'),
            ('cov_yawyaw', f'{cov[35]:.6f}'),
        ):
            self._write_row(sid, st, wt, '/amcl_pose', field, value,
                             header_stamp=f'{hstamp:.6f}', frame_id=fid)

    def _rosout_cb(self, msg: Log):
        if msg.name in ROSOUT_NAME_FILTER:
            sid, st, wt = self._begin_message()
            self._write_row(sid, st, wt, '/rosout', msg.name, msg.msg.replace('\n', ' '))

    def _contact_chain_tick(self):
        # RUNTIME CONDITION B READINESS FIX (2026-09-05): positive "sensor
        # chain available" marker, since the event-driven sensor emits
        # nothing while untouched. Written per rock, only when that rock's
        # publisher count changes (so a whole trial adds a handful of rows).
        # MISSION EXTENSION (2026-09-06): one row stream per rock.
        for s in self._contact_state.values():
            try:
                n = self.count_publishers(s['topic'])
            except Exception:
                continue
            if n == s['last_pub_count']:
                continue
            s['last_pub_count'] = n
            sid, st, wt = self._begin_message()
            self._write_row(sid, st, wt, s['log_topic'],
                            'sensor_chain_publishers', str(n))

    def _mk_contact_cb(self, log_topic):
        # Phase B1-fix2 (blocker #15) + RUNTIME CONDITION B READINESS FIX
        # (2026-09-05): a Contacts message means ONE thing only -- a real
        # physical contact occurred -- so it is recorded in full (pairs,
        # n_points) under this rock's own CSV label. "Sensor chain was up" is
        # established solely by the sensor_chain_publishers rows
        # (_contact_chain_tick); the event-driven gz-sim Harmonic sensor
        # emits no empty heartbeat (runtime-proven), so there is no
        # empty-message branch.
        def cb(msg):
            if not msg.contacts:
                return
            sid, st, wt = self._begin_message()
            pairs = ';'.join(
                f'{c.collision1.name}~{c.collision2.name}' for c in msg.contacts)
            self._write_row(sid, st, wt, log_topic, 'pairs', pairs)
            self._write_row(sid, st, wt, log_topic, 'n_points', str(len(msg.contacts)))
        return cb

    def _map_pose_tick(self):
        pose = self._map_pose.get_pose()
        if pose is None:
            return
        x, y, yaw = pose
        sid, st, wt = self._begin_message()
        for field, value in (('pos_x', f'{x:.6f}'), ('pos_y', f'{y:.6f}'), ('yaw', f'{yaw:.6f}')):
            self._write_row(sid, st, wt, '/pose_map', field, value,
                             frame_id='map', child_frame_id='base_link')

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self._pose_map_pub.publish(msg)

    def destroy_node(self):
        if self._file is not None:
            try:
                self._file.flush()
                self._file.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentRecorder()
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
