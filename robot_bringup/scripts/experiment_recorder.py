#!/usr/bin/env python3
"""
Record everything that happens in one trial to a CSV file.

The node subscribes to the mode, velocity, odometry, gate, scripted-drive and
event topics, the log messages of a few nodes, AMCL's position estimate and
the rocks' contact sensors. It also looks up the robot's map position 20 times
a second and saves it as /pose_map.

It only records. The metrics are worked out later by analyse_experiment.py, so
any result can be checked against the raw recording.

The file has one row for each value in each message:
    sample_id, sim_t, wall_t, topic, field, value, header_stamp, frame_id,
    child_frame_id

sample_id, sim_t (simulation time) and wall_t (real time) are taken once per
message, so all rows from the same message share them. The last three columns
come from the message header and are empty if it has none.

Contacts are saved as /contact/obstacle_rock_c1 and /contact/obstacle_rock_c3.
The sensor sends a message only when something touches the rock, so the number
of publishers on the topic is saved as well (sensor_chain_publishers). This
shows whether the sensor was working in a trial without contacts. In
Conditions A and C there are no rocks and these topics stay silent.

Once the file is open the node reports it on /experiment_recorder/status, and
reset_trial.py checks this before the trial starts.

Required parameter: event_csv_path (absolute path; missing folders are
created).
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

# One contact topic per Condition B rock, each with its own label in the CSV
# file.
CONTACT_TOPICS = [(iv['id'], iv['contact_topic'], iv['contact_log_topic'])
                  for iv in ec.INTERVENTIONS]
# The B2 rock's topic and label, for code written for a single rock.
CONTACT_TOPIC = ec.INTERVENTIONS[1]['contact_topic']

# Log messages (/rosout) are saved only from these nodes, which include the
# timeout warning from arbitration_node.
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

        # Every status message describes the full state, and the last one is
        # kept for late subscribers. reset_trial.py can therefore connect at
        # any time and still learn whether the file is open.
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

        # AMCL's own estimate of the robot's position, saved next to /odom and
        # /pose_map for diagnosis. The topic exists only in experiment mode;
        # otherwise nothing arrives here. These settings match AMCL's, so its
        # first estimate is recorded even if this node connects later.
        amcl_pose_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                  self._amcl_pose_cb, amcl_pose_qos)

        # For each rock: the contact topic, its label in the CSV file and the
        # last publisher count.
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

        # Gazebo's contact sensor sends a message only when something touches
        # the rock. A quiet sensor and a missing one therefore look the same in
        # the recording. To tell them apart, this timer checks once a second
        # whether the contact topic has a publisher and records the count
        # whenever it changes.
        self.create_timer(1.0, self._contact_chain_tick)

        self._map_pose = ec.MapPoseTracker(self)
        # The map position is also published so that reset_trial.py, or RViz,
        # can see it.
        self._pose_map_pub = self.create_publisher(PoseStamped, '/pose_map', 10)
        self.create_timer(0.05, self._map_pose_tick)  # 20 Hz

        self.get_logger().info(f'experiment_recorder writing to {path}')

    # Atomic per-message id/timestamps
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
        """Publish the full state as one line. A subscriber that connects late
        needs only the latest message.
        """
        msg = String()
        msg.data = (f'file_open={str(self._file_open).lower()} '
                    f'path={self._path or ""} '
                    f'rows_written={self._rows_written} '
                    f'healthy=true')
        self._status_pub.publish(msg)

    # One function per topic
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
        """Record AMCL's position and how uncertain it is.

        It should stay close to /pose_map, which depends on AMCL's output. Only
        the variances of x, y and heading are saved, not the full 6x6 matrix.
        """
        sid, st, wt = self._begin_message()
        hstamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        fid = msg.header.frame_id
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cov = msg.pose.covariance  # 6x6 matrix stored row by row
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
        # Written once per change for each rock, so it adds only a few rows per
        # trial.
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
        # A message here means that something touched the rock, so all of it is
        # saved. Whether the sensor was working is shown by the
        # sensor_chain_publishers rows.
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
