#!/usr/bin/env python3
"""
Check that everything is ready before a trial starts.

run_experiment_trials.sh restarts the simulator and all ROS 2 nodes for every
trial. This script waits until each part is running and in its starting state.
Every check has its own name, so a failed trial shows what went wrong.

Always checked:
  clock_advancing                 simulation time is running
  odom_publishing                 odometry is arriving
  odom_near_reset_origin          odometry starts near zero
  scan_publishing                 laser scans are arriving
  tf_map_to_base_link             the robot's map position is available
  map_pose_near_spawn             that position is near the starting point
  bt_navigator_active             Nav2 is ready to accept goals
  arbitration_node_up             the arbitration node is running
  arbitration_initial_manual      the robot starts in MANUAL
  no_residual_nav2_goal           no goal is left from an earlier run
  map_fingerprint_available       the map files can be read
  correct_map_loaded              Nav2's map matches the files on disk

With --experiment:
  amcl_active, map_to_odom_transform_present, no_competing_static_map_to_odom
      AMCL, and nothing else, is providing the robot's position on the map.
  amcl_nomotion_service_available, amcl_nomotion_update_ok,
  amcl_fresh_pose_received, initial_pose_position_ok, initial_pose_heading_ok
      AMCL has given a new estimate and it matches the starting point.
  cmd_vel_gate_up, gate_initial_open
      The Condition C gate is running and open.
  experiment_recorder_up, recorder_file_open
      The recorder is running and writing to its file.
  cmd_vel_topic_present, cmd_vel_nav_topic_present,
  cmd_vel_auto_topic_present, pose_map_topic_present
      The topics that will be recorded exist.

With --experiment --scripted-teleop:
  teleop_sequence_up, teleop_sequence_idle
      The scripted operator is running and waiting.
  keyboard_teleop_absent, teleop_exclusive_publisher
      Nothing else is sending manual commands.

With --experiment --expect-rock:
  yes (Condition B): rock_<cX>_contact_bridge_up and rock_<cX>_spawn_confirmed
      for each rock (c1 and c3).
  no (Conditions A and C): rock_absent_as_expected.

Other scripts can call wait_for_ready(), which returns (ok, report).

Usage:
    python3 reset_trial.py [--experiment] [--scripted-teleop]
                            [--expect-rock {yes,no}] [--timeout 90]
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, Bool
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseWithCovarianceStamped
from action_msgs.msg import GoalStatusArray, GoalStatus
from tf2_ros import Buffer, TransformListener

try:
    from ros_gz_interfaces.msg import Contacts
    _HAVE_CONTACTS = True
except ImportError:
    _HAVE_CONTACTS = False

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import experiment_common as ec

CHECK_TIMEOUT_DEFAULT = 90.0
ODOM_ORIGIN_TOLERANCE_M = 1.0  # m; the robot settles slightly after it appears
SPAWN_POSE_TOLERANCE_M = 1.0  # m; same reason
EXPECTED_MAP_WIDTH = 520
EXPECTED_MAP_HEIGHT = 560
EXPECTED_MAP_RESOLUTION = 0.05
MAP_YAML_PATH = os.path.expanduser('~/ros2_ws/src/nav2_config/maps/farm_map.yaml')
MAP_ORIGIN_TOLERANCE_M = 0.01
MAP_OCCUPIED_COUNT_TOLERANCE_FRAC = 0.02  # 2%, for rounding between the image and the loaded map

# The two Condition B rocks. Both must be present for Condition B and both
# absent for A and C.
ROCKS = [
    {
        'id': iv['id'],
        'entity': iv['rock_entity'],
        'contact_topic': iv['contact_topic'],
        # The launch file names each bridge after the last part of the rock's
        # name.
        'bridge_node': f"contact_bridge_{iv['rock_entity'].split('_')[-1]}",
        'key_tag': iv['rock_entity'].split('_')[-1],  # 'c1' or 'c3'
    }
    for iv in ec.INTERVENTIONS
]
# The B2 rock's topic, for code written for a single rock.
ROCK_CONTACT_TOPIC = ROCKS[1]['contact_topic']
GZ_WORLD_NAME = ec.GZ_WORLD_NAME  # world name in farm.sdf
GZ_BIN = shutil.which('gz')  # None if the gz command is not installed


def _gz_model_present(model_name, timeout_s=6.0):
    """Ask Gazebo whether a model exists, using the `gz model --list` command.

    The rock's contact sensor cannot answer this, because it sends nothing
    until something touches the rock.

    Returns:
    - True if the model is listed
    - False if the command ran and the model is not listed
    - None if the command could not be run; Condition B counts this as a
      failure, while A and C rely on the ROS checks instead
    """
    if GZ_BIN is None:
        return None
    try:
        out = subprocess.run([GZ_BIN, 'model', '--list'],
                             capture_output=True, text=True, timeout=timeout_s)
    except Exception:
        return None
    if out.returncode != 0:
        return None
    for line in out.stdout.splitlines():
        if line.strip().lstrip('-').strip() == model_name:
            return True
    return False


ACTIVE_GOAL_STATUSES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)

# Quality of service (QoS) settings decide how ROS 2 delivers messages. Some
# topics here are published once and kept for later subscribers ("transient
# local"), for example /map. A subscriber with the default settings that joins
# after that single message never receives it, so these settings are used for
# every topic of that kind.
LATCHED_STATUS_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
)


def _expected_map_fingerprint():
    """Read the map files and return (width, height, resolution, origin_xy,
    occupied_count), which the map loaded by Nav2 must match.

    The values are read from disk each time, so they stay correct if the map is
    generated again. Returns None if the files or the Python packages needed to
    read them are missing, and the caller counts that as a failed check.
    """
    try:
        import yaml
        from PIL import Image
        with open(MAP_YAML_PATH) as f:
            meta = yaml.safe_load(f)
        pgm_path = os.path.join(os.path.dirname(MAP_YAML_PATH), meta['image'])
        img = Image.open(pgm_path)
        w, h = img.size
        occupied = sum(1 for px in img.getdata() if px < 10)  # dark pixels are occupied
        origin = tuple(meta['origin'][:2])
        return w, h, float(meta['resolution']), origin, occupied
    except Exception:
        return None


class _Probe(Node):
    def __init__(self):
        super().__init__('reset_trial_probe')
        self._clock_ticks = 0
        self._last_clock = None
        self.odom_seen = False
        self.odom_xy = None
        self.scan_seen = False
        self.mode = None
        self.gate_open = None
        self.recorder_status = None
        self.teleop_phase = None
        self.map_info = None
        self.map_occupied_count = None
        self.nav2_goal_active = None
        self.rock_contact_msg_count = 0
        # AMCL's estimate, used only with --experiment.
        self.amcl_pose_xy = None
        self.amcl_pose_yaw = None
        self.amcl_pose_header_t = None

        # Topics published all the time. The default settings are fine for
        # these.
        self.create_subscription(Clock, '/clock', self._clock_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(String, '/current_mode', self._mode_cb, 10)

        # Topics whose last message is kept for late subscribers. The gate and
        # teleop_sequence publish only at startup and when something changes,
        # so the default settings could miss them. Nav2's goal status topics
        # work the same way: without these settings the check for leftover
        # goals would receive nothing and always pass.
        self.create_subscription(Bool, '/gate/state', self._gate_cb, LATCHED_STATUS_QOS)
        self.create_subscription(String, '/experiment_recorder/status', self._recorder_cb,
                                  LATCHED_STATUS_QOS)
        self.create_subscription(String, '/teleop_sequence/phase', self._teleop_cb,
                                  LATCHED_STATUS_QOS)
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, LATCHED_STATUS_QOS)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                  self._nav2_status_cb, LATCHED_STATUS_QOS)

        # Contact sensor on the rocks. It sends a message only when something
        # touches a rock, so silence says nothing about whether the rock is
        # there. The count is kept for diagnosis: a contact before the trial
        # starts would mean that something is wrong.
        if _HAVE_CONTACTS:
            for _rock in ROCKS:
                self.create_subscription(Contacts, _rock['contact_topic'],
                                          self._contact_cb, 10)

        # AMCL's estimate of the robot's position (experiment mode only). AMCL
        # keeps its last message for late subscribers, so an estimate arrives
        # as soon as this node connects. That one may be old, so the check asks
        # for a new estimate and accepts only a position newer than the request
        # (see _amcl_request_fresh_pose).
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                  self._amcl_pose_cb, LATCHED_STATUS_QOS)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        # Used only with --experiment, because AMCL is not started otherwise.
        self.amcl_state_client = self.create_client(GetState, '/amcl/get_state')
        # Service that asks AMCL for a new estimate. AMCL stops publishing
        # while the robot is still, so the check has to ask.
        self.nomotion_client = self.create_client(Empty, ec.AMCL_NOMOTION_SERVICE)

    def _clock_cb(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self._last_clock is not None and t > self._last_clock:
            self._clock_ticks += 1
        self._last_clock = t

    def _odom_cb(self, msg):
        self.odom_seen = True
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _scan_cb(self, msg):
        self.scan_seen = True

    def _mode_cb(self, msg):
        self.mode = msg.data.strip().lower()

    def _gate_cb(self, msg):
        self.gate_open = bool(msg.data)

    def _recorder_cb(self, msg):
        self.recorder_status = msg.data

    def _teleop_cb(self, msg):
        self.teleop_phase = msg.data

    def _map_cb(self, msg: OccupancyGrid):
        self.map_info = (msg.info.width, msg.info.height, msg.info.resolution,
                          (msg.info.origin.position.x, msg.info.origin.position.y))
        self.map_occupied_count = sum(1 for v in msg.data if v >= 65)

    def _nav2_status_cb(self, msg: GoalStatusArray):
        self.nav2_goal_active = any(s.status in ACTIVE_GOAL_STATUSES for s in msg.status_list)

    def _contact_cb(self, msg):
        self.rock_contact_msg_count += 1

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        self.amcl_pose_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.amcl_pose_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.amcl_pose_header_t = (msg.header.stamp.sec +
                                    msg.header.stamp.nanosec * 1e-9)

    def map_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y)

    def map_to_odom_present(self):
        """True if anything provides the map-to-odometry transform. It does not
        say whether AMCL or a fixed transform is the source;
        no_competing_static_map_to_odom checks that.
        """
        try:
            self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            return True
        except Exception:
            return False

    def node_up(self, name):
        return name in self.get_node_names()

    def cmd_vel_teleop_publisher_nodes(self):
        """Sorted names of the nodes that publish /cmd_vel_teleop, or None if
        this ROS version cannot list them.
        """
        try:
            infos = self.get_publishers_info_by_topic('/cmd_vel_teleop')
        except Exception:
            return None
        try:
            return sorted(i.node_name for i in infos)
        except Exception:
            return None

    def teleop_authority_ok(self):
        """True if /cmd_vel_teleop has exactly one publisher and, when its name
        can be read, that publisher is teleop_sequence.
        """
        nodes = self.cmd_vel_teleop_publisher_nodes()
        if nodes is None:
            return self.count_publishers('/cmd_vel_teleop') == 1
        return nodes == ['teleop_sequence']

    def topic_advertised(self, name):
        return any(n == name for n, _ in self.get_topic_names_and_types())

    def _lifecycle_active(self, client):
        if not client.service_is_ready():
            return False
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if future.done() and future.result() is not None:
            return future.result().current_state.label == 'active'
        return False

    def bt_active(self):
        return self._lifecycle_active(self.bt_state_client)

    def amcl_active(self):
        """True if AMCL is running and active. Used only in experiment mode."""
        return self._lifecycle_active(self.amcl_state_client)


def _spin_until(node, predicate, timeout_s):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            if predicate():
                return True
        except Exception:
            pass
    return False


def _spin_for(node, duration_s):
    """Receive messages for a fixed time. Used when checking that something is
    absent.
    """
    deadline = time.time() + duration_s
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


def _spin_until_gz_model(node, model_name, want, timeout_s):
    """Check about once a second whether Gazebo lists the model, for up to
    timeout_s, while still receiving ROS messages.

    want=True: returns True once the model is listed. Returns False on timeout,
    or if `gz` cannot be run.
    want=False: returns True once the model is not listed, or if `gz` cannot be
    run (the ROS checks then decide). Returns False if the model is still
    listed at the timeout.
    """
    deadline = time.time() + max(timeout_s, 1.0)
    last_poll = 0.0
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time()
        if now - last_poll >= 1.0:
            last_poll = now
            result = _gz_model_present(model_name)
            if want and result is True:
                return True
            if (not want) and (result is not True):
                return True
    return False


def _amcl_request_fresh_pose(node):
    """Ask AMCL for a new position estimate and wait for it.

    Steps: wait for the service, note the simulation time, discard any earlier
    estimate, call the service, then wait for a position with a later
    timestamp.

    Returns three results, always with the same keys:
    - amcl_nomotion_service_available
    - amcl_nomotion_update_ok
    - amcl_fresh_pose_received
    On success node.amcl_pose_xy and node.amcl_pose_yaw hold the new estimate,
    which the position and heading checks then use.
    """
    r = {
        'amcl_nomotion_service_available': False,
        'amcl_nomotion_update_ok': False,
        'amcl_fresh_pose_received': False,
    }

    deadline = time.time() + ec.AMCL_NOMOTION_SERVICE_WAIT_S
    while time.time() < deadline and not node.nomotion_client.service_is_ready():
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.nomotion_client.service_is_ready():
        return r
    r['amcl_nomotion_service_available'] = True

    # Simulation time just before the request. The clock check has already
    # passed by now; 0.0 is only a fallback.
    ref_t = node._last_clock if node._last_clock is not None else 0.0
    node.amcl_pose_header_t = None
    node.amcl_pose_xy = None
    node.amcl_pose_yaw = None

    future = node.nomotion_client.call_async(Empty.Request())
    rclpy.spin_until_future_complete(node, future,
                                     timeout_sec=ec.AMCL_NOMOTION_SERVICE_WAIT_S)
    if not (future.done() and future.result() is not None):
        return r
    r['amcl_nomotion_update_ok'] = True

    deadline = time.time() + ec.AMCL_FRESH_UPDATE_TIMEOUT_S
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.amcl_pose_header_t is not None and node.amcl_pose_header_t > ref_t:
            r['amcl_fresh_pose_received'] = True
            return r
    return r


def _recorder_healthy(status_text):
    """Read the recorder's status line, for example 'file_open=true path=...
    rows_written=N healthy=true'.
    """
    if status_text is None:
        return False
    return 'file_open=true' in status_text and 'healthy=true' in status_text


def _recorder_status_path(status_text):
    """Return the path in the recorder's status line, or None."""
    if status_text is None:
        return None
    for tok in status_text.split():
        if tok.startswith('path='):
            return tok.split('=', 1)[1]
    return None


def wait_for_ready(experiment: bool = False, scripted_teleop: bool = False,
                    expect_rock=None, expected_event_csv_path=None,
                    timeout_s: float = CHECK_TIMEOUT_DEFAULT):
    """Run all the readiness checks and return (ok, report).

    expect_rock: True if both rocks must be present (Condition B), False if
    both must be absent (A and C), None to skip the check.
    expected_event_csv_path: the file the recorder should be writing to. Any
    other path fails, because it means a recorder from an earlier attempt is
    still running.

    ROS is started and stopped here if it is not already running, so this can
    be called from another script or used on its own.
    """
    owns_rclpy = not rclpy.ok()
    if owns_rclpy:
        rclpy.init()

    node = _Probe()
    report = {}
    # Number of checks, used to divide the total time between them:
    #   12 always
    #   16 in experiment mode: 3 for the source of the map-to-odometry
    #      transform, 5 for AMCL's estimate, 4 for the gate and recorder,
    #      4 for topics
    #    1 for the recorder's file path
    #    4 for the scripted drive and its topic
    #    2 per rock in Condition B, or 1 in total in A and C
    n_checks = (12 + (16 if experiment else 0) +
                (1 if experiment and expected_event_csv_path is not None else 0) +
                (4 if experiment and scripted_teleop else 0) +
                ((2 * len(ROCKS)) if experiment and expect_rock
                 else (1 if experiment and expect_rock is False else 0)))
    per_check = timeout_s / max(n_checks, 1)

    report['clock_advancing'] = _spin_until(node, lambda: node._clock_ticks > 3, per_check)
    report['odom_publishing'] = _spin_until(node, lambda: node.odom_seen, per_check)
    report['odom_near_reset_origin'] = _spin_until(
        node,
        lambda: node.odom_xy is not None and math.hypot(*node.odom_xy) < ODOM_ORIGIN_TOLERANCE_M,
        per_check)
    report['scan_publishing'] = _spin_until(node, lambda: node.scan_seen, per_check)
    report['tf_map_to_base_link'] = _spin_until(node, lambda: node.map_pose() is not None, per_check)

    def _near_spawn():
        p = node.map_pose()
        if p is None:
            return False
        return math.hypot(p[0] - ec.SPAWN[0], p[1] - ec.SPAWN[1]) < SPAWN_POSE_TOLERANCE_M
    report['map_pose_near_spawn'] = _spin_until(node, _near_spawn, per_check)

    report['bt_navigator_active'] = _spin_until(node, node.bt_active, per_check)
    report['arbitration_node_up'] = _spin_until(node, lambda: node.node_up('arbitration_node'), per_check)
    report['arbitration_initial_manual'] = _spin_until(node, lambda: node.mode == 'manual', per_check)

    def _no_residual_goal():
        return node.nav2_goal_active is None or node.nav2_goal_active is False
    report['no_residual_nav2_goal'] = _spin_until(node, _no_residual_goal, per_check)

    # If the map files cannot be read, both map checks fail. Comparing only the
    # size of the map would not prove that it is the right one.
    expected_fp = _expected_map_fingerprint()
    report['map_fingerprint_available'] = expected_fp is not None

    def _map_ok():
        if expected_fp is None or node.map_info is None or node.map_occupied_count is None:
            return False
        ew, eh, eres, eorigin, eoccupied = expected_fp
        w, h, res, origin = node.map_info
        dims_ok = (w == ew and h == eh and abs(res - eres) < 1e-6 and
                   w == EXPECTED_MAP_WIDTH and h == EXPECTED_MAP_HEIGHT and
                   abs(res - EXPECTED_MAP_RESOLUTION) < 1e-6)
        origin_ok = (abs(origin[0] - eorigin[0]) < MAP_ORIGIN_TOLERANCE_M and
                     abs(origin[1] - eorigin[1]) < MAP_ORIGIN_TOLERANCE_M)
        occ_tol = max(1, int(eoccupied * MAP_OCCUPIED_COUNT_TOLERANCE_FRAC))
        occupied_ok = abs(node.map_occupied_count - eoccupied) <= occ_tol
        return dims_ok and origin_ok and occupied_ok
    report['correct_map_loaded'] = (
        _spin_until(node, _map_ok, per_check) if expected_fp is not None else False)

    if experiment:
        # In experiment mode AMCL must be the only source of the
        # map-to-odometry transform. A fixed transform left over from another
        # launch would also make map_to_odom_transform_present pass, so all
        # three checks are needed.
        report['amcl_active'] = _spin_until(node, node.amcl_active, per_check)
        report['map_to_odom_transform_present'] = _spin_until(
            node, node.map_to_odom_present, per_check)
        report['no_competing_static_map_to_odom'] = _spin_until(
            node, lambda: not node.node_up('map_to_odom'), per_check)

        # AMCL being active does not mean that it has found the robot. Ask for
        # a new estimate, then check its position and heading.
        report.update(_amcl_request_fresh_pose(node))

        def _initial_pose_position_ok():
            if node.amcl_pose_xy is None:
                return False
            d = math.hypot(node.amcl_pose_xy[0] - ec.SPAWN[0],
                            node.amcl_pose_xy[1] - ec.SPAWN[1])
            return d <= ec.AMCL_INITIAL_POSE_POSITION_TOLERANCE_M
        report['initial_pose_position_ok'] = _spin_until(node, _initial_pose_position_ok, per_check)

        def _initial_pose_heading_ok():
            if node.amcl_pose_yaw is None:
                return False
            return ec.yaw_close(node.amcl_pose_yaw, ec.SPAWN[2],
                                 ec.AMCL_INITIAL_HEADING_TOLERANCE)
        report['initial_pose_heading_ok'] = _spin_until(node, _initial_pose_heading_ok, per_check)

        report['cmd_vel_gate_up'] = _spin_until(node, lambda: node.node_up('cmd_vel_gate'), per_check)
        report['gate_initial_open'] = _spin_until(node, lambda: node.gate_open is True, per_check)
        report['experiment_recorder_up'] = _spin_until(
            node, lambda: node.node_up('experiment_recorder'), per_check)
        report['recorder_file_open'] = _spin_until(
            node, lambda: _recorder_healthy(node.recorder_status), per_check)
        if expected_event_csv_path is not None:
            def _path_matches():
                if not _recorder_healthy(node.recorder_status):
                    return False
                return _recorder_status_path(node.recorder_status) == expected_event_csv_path
            report['recorder_path_matches'] = _spin_until(node, _path_matches, per_check)

        # For these topics it is enough that they exist. They appear as soon as
        # their node is running, before any message is sent.
        report['cmd_vel_topic_present'] = _spin_until(node, lambda: node.topic_advertised('/cmd_vel'), per_check)
        report['cmd_vel_nav_topic_present'] = _spin_until(
            node, lambda: node.topic_advertised('/cmd_vel_nav'), per_check)
        report['cmd_vel_auto_topic_present'] = _spin_until(
            node, lambda: node.topic_advertised('/cmd_vel_auto'), per_check)
        report['pose_map_topic_present'] = _spin_until(
            node, lambda: node.topic_advertised('/pose_map'), per_check)

        if scripted_teleop:
            report['teleop_sequence_up'] = _spin_until(
                node, lambda: node.node_up('teleop_sequence'), per_check)
            report['teleop_sequence_idle'] = _spin_until(
                node, lambda: node.teleop_phase == 'IDLE', per_check)
            # /cmd_vel_teleop is not expected to carry messages yet. The
            # scripted drive sends commands only once it is triggered.

            # teleop_sequence must be the only node publishing /cmd_vel_teleop.
            # keyboard_teleop sends zeros on the same topic ten times a second,
            # and mixed with the scripted commands they slow the robot's turns
            # (in one test 0.35 rad/s became about 0.02 rad/s).
            report['keyboard_teleop_absent'] = _spin_until(
                node, lambda: not node.node_up('keyboard_teleop'), per_check)
            report['teleop_exclusive_publisher'] = _spin_until(
                node, lambda: node.teleop_authority_ok(), per_check)
            if node.cmd_vel_teleop_publisher_nodes() is None:
                print('  NOTE  teleop_exclusive_publisher: rclpy graph endpoint '
                      'API did not resolve publisher node names -- enforced '
                      'publisher count == 1 only (could not confirm the sole '
                      'publisher is teleop_sequence)')

        if expect_rock is True:
            # Condition B: check both rocks. For each one:
            # - rock_<cX>_contact_bridge_up: the node that passes contact
            #   messages from Gazebo to ROS is running and publishing
            # - rock_<cX>_spawn_confirmed: Gazebo lists the rock and its
            #   contact topic has a publisher
            # The check fails if the `gz` command cannot be run.
            for rock in ROCKS:
                tag = rock['key_tag']
                topic = rock['contact_topic']
                bridge = rock['bridge_node']
                report[f'rock_{tag}_contact_bridge_up'] = _spin_until(
                    node,
                    (lambda t=topic, b=bridge:
                        node.node_up(b) and node.count_publishers(t) > 0),
                    per_check)
                ros_endpoint_ok = _spin_until(
                    node, (lambda t=topic: node.count_publishers(t) > 0),
                    per_check)
                gz_present = _spin_until_gz_model(
                    node, rock['entity'], want=True, timeout_s=per_check)
                report[f'rock_{tag}_spawn_confirmed'] = bool(ros_endpoint_ok and gz_present)
        elif expect_rock is False:
            # Conditions A and C: confirm that neither rock is present. A
            # silent contact sensor does not prove this, because an untouched
            # rock is silent too. Instead:
            # - the contact bridge node must not be running
            # - the contact topic must have no publisher
            # - Gazebo must not list the rock (skipped if `gz` cannot be run)
            _spin_for(node, min(per_check, 3.0))
            all_absent = True
            for rock in ROCKS:
                gz_absent = _spin_until_gz_model(
                    node, rock['entity'], want=False, timeout_s=min(per_check, 6.0))
                if not (not node.node_up(rock['bridge_node'])
                        and node.count_publishers(rock['contact_topic']) == 0
                        and gz_absent):
                    all_absent = False
            report['rock_absent_as_expected'] = all_absent

    node.destroy_node()
    if owns_rclpy:
        rclpy.shutdown()

    ok = all(report.values())
    return ok, report


def first_failure(report: dict):
    for k, v in report.items():
        if not v:
            return k
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--experiment', action='store_true')
    ap.add_argument('--scripted-teleop', action='store_true')
    ap.add_argument('--expect-rock', choices=['yes', 'no'], default=None)
    ap.add_argument('--event-csv-path', default=None,
                     help='exact event CSV path this trial attempt requested -- '
                          'checked against the recorder-reported path')
    ap.add_argument('--timeout', type=float, default=CHECK_TIMEOUT_DEFAULT)
    args = ap.parse_args()

    expect_rock = {'yes': True, 'no': False, None: None}[args.expect_rock]

    ok, report = wait_for_ready(experiment=args.experiment,
                                 scripted_teleop=args.scripted_teleop,
                                 expect_rock=expect_rock,
                                 expected_event_csv_path=args.event_csv_path,
                                 timeout_s=args.timeout)
    for k, v in report.items():
        print(f'  {"OK  " if v else "FAIL"}  {k}')
    if ok:
        print('READY')
    else:
        print(f'NOT READY: first_failure={first_failure(report)}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
