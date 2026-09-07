#!/usr/bin/env python3
"""
reset_trial — readiness gate for the S1 (full relaunch) reset strategy.

Waits until every subsystem a trial needs is actually up AND in the
expected initial state before run_experiment.py sends the first goal.
Every check is reported under a SPECIFIC name (never a bare
"readiness_or_launch_timeout") so run_experiment_trials.sh can write a
precise failure_reason into trials_index.csv.

Checks:
  clock_advancing, odom_publishing, odom_near_reset_origin, scan_publishing,
  tf_map_to_base_link, map_pose_near_spawn, bt_navigator_active,
  arbitration_node_up, arbitration_initial_manual, no_residual_nav2_goal,
  correct_map_loaded (dimensions + resolution + origin + occupied-cell count,
  cross-checked against the map file on disk right now -- not a hard-coded
  historical figure that would go stale after a legitimate map regeneration)
  (--experiment only)
  amcl_active, map_to_odom_transform_present, no_competing_static_map_to_odom
  (RUNTIME LOCALIZATION FIX, 2026-09-05: experiment mode now localises with
  AMCL instead of a static map->odom transform -- see navigation.launch.py.
  These three checks make sure experiment start does NOT proceed merely
  because *some* map->odom transform exists; it must come from AMCL, AMCL
  must actually be ACTIVE, and the static_transform_publisher node the
  original evaluation still uses must NOT also be up, so there is never
  more than one map->odom authority.)
  amcl_nomotion_service_available, amcl_nomotion_update_ok,
  amcl_fresh_pose_received, initial_pose_position_ok, initial_pose_heading_ok
  (RUNTIME READINESS FIX, 2026-09-05: an earlier revision used a PASSIVE age
  test -- "current sim time - /amcl_pose header stamp < 2 s". Runtime proved
  that wrong: a STATIONARY AMCL does not continuously republish /amcl_pose,
  so a cached sample stayed at stamp ~7.3 s while /clock advanced past
  600 s, and the passive test could never pass for a robot that had not
  moved since spawn. The readiness gate now instead POSITIVELY requests a
  fresh estimate: once AMCL is active and /scan and /clock are available it
  records the current sim time, calls AMCL's /request_nomotion_update
  service (std_srvs/srv/Empty), and waits (bounded) for a NEW /amcl_pose
  whose header stamp is newer than that reference time. That refreshed pose
  -- not any cached one -- is what initial_pose_position_ok /
  initial_pose_heading_ok then check against the known spawn
  (-9.5, -10.0, yaw=+1.5708). nav2_amcl was manually confirmed to answer
  this service and immediately publish a fresh, still-correctly-localised
  pose.
  IMPORTANT (composite-proof note): no single one of the AMCL-related checks
  in this file proves map->odom authority by itself. Together they
  establish it: (a) navigation.launch.py statically excludes the old
  static_transform_publisher whenever --experiment is passed -- confirmed by
  direct launch_setup() invocation, not inferred at runtime; (b) amcl_active
  proves AMCL is up and lifecycle-ACTIVE right now;
  (c) amcl_nomotion_service_available / amcl_nomotion_update_ok /
  amcl_fresh_pose_received / initial_pose_position_ok /
  initial_pose_heading_ok prove AMCL responded to an explicit refresh
  request with a current, correctly-localised belief -- not merely "some
  node is active somewhere"; (d) map_to_odom_transform_present proves a live
  map->odom transform actually exists in the TF tree right now, not just
  that AMCL
  claims to be running; (e) no_competing_static_map_to_odom proves that
  transform cannot be coming from the old static publisher, since that node
  is not up. A bare "no node named map_to_odom" check alone was never
  sufficient proof of authority and is not treated as such here.)
  cmd_vel_gate_up, gate_initial_open, experiment_recorder_up,
  recorder_file_open (Phase B1-fix2: parses the recorder's now-persistent
  structured status line -- "file_open=true ... healthy=true" -- which is
  republished every second, not a one-shot message a heartbeat then
  overwrites),
  cmd_vel_topic_present, cmd_vel_nav_topic_present, cmd_vel_auto_topic_present,
  pose_map_topic_present
  (--experiment --scripted-teleop only)
  teleop_sequence_up, teleop_sequence_idle,
  keyboard_teleop_absent  -- no 'keyboard_teleop' node in the graph (CONDITION
    B TELEOP COMMAND-AUTHORITY FIX 2026-09-06, §24.14: keyboard_teleop
    publishes a 10 Hz zero stream to /cmd_vel_teleop with no interactive TTY,
    so it must not run in scripted mode; experiment.launch.py now gates it
    behind scripted_teleop:=false, and stale copies from a prior run fail
    this check),
  teleop_exclusive_publisher -- /cmd_vel_teleop has exactly ONE publisher
    endpoint and (where the rclpy graph endpoint API resolves node names)
    that publisher is 'teleop_sequence'. If node-name resolution is
    unavailable this degrades to "publisher count == 1" and the report notes
    the limitation.
  (--experiment --expect-rock={yes,no} only — Phase B1-fix2 blocker #2)
  RUNTIME CONDITION B READINESS FIX (2026-09-05): the gz-sim Harmonic
  contact sensor here is EVENT-DRIVEN, not a heartbeat -- with the rock
  spawned and untouched, a 10 s observation on BOTH the gz topic and the
  bridged ROS topic produced zero Contacts messages. So "received a
  Contacts message" cannot be used to prove the rock/sensor exist; it only
  ever means a real physical contact occurred. Presence/absence is now
  proven by the entity + sensor-publisher + bridge chain instead:
  MISSION EXTENSION (2026-09-06): Condition B now spawns TWO rocks
  (obstacle_rock_c1, obstacle_rock_c3 -- experiment_common.INTERVENTIONS)
  for its two intervention instances B1/B2. Readiness proves BOTH.
  expect_rock=yes (Condition B), per rock <cX> in {c1, c3}:
    rock_<cX>_contact_bridge_up  -- the 'contact_bridge_<cX>' NODE is up AND
      it has a live publisher endpoint on that rock's ROS contact topic
      (count_publishers > 0; a stale topic NAME from an earlier run has
      zero publishers -- runtime-confirmed).
    rock_<cX>_spawn_confirmed    -- "rock entity + sensor + bridge chain
      confirmed present", NOT ">=1 contact message". Requires that rock's
      entity present in Gazebo (via `gz model --list`) AND its ROS contact
      topic to have a live publisher endpoint. FAILS CLOSED if the `gz` CLI
      cannot be run.
  expect_rock=no (Condition A/C):
    rock_absent_as_expected -- for EVERY rock: its contact_bridge_<cX> node
      must NOT be up AND its ROS contact topic must have NO publisher
      endpoint AND, where the `gz` CLI is available, its entity must be
      absent from Gazebo. Zero Contacts messages is NOT absence proof -- an
      untouched present rock also produces zero messages.

Usable as a library — wait_for_ready() returns (ok: bool, report: dict).

Standalone:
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
ODOM_ORIGIN_TOLERANCE_M = 1.0     # generous: allow for a brief settle motion
SPAWN_POSE_TOLERANCE_M = 1.0      # generous: allow for a brief settle motion
EXPECTED_MAP_WIDTH = 520
EXPECTED_MAP_HEIGHT = 560
EXPECTED_MAP_RESOLUTION = 0.05
MAP_YAML_PATH = os.path.expanduser('~/ros2_ws/src/nav2_config/maps/farm_map.yaml')
MAP_ORIGIN_TOLERANCE_M = 0.01
MAP_OCCUPIED_COUNT_TOLERANCE_FRAC = 0.02  # 2% -- PGM-vs-OccupancyGrid threshold rounding

# MISSION EXTENSION (2026-09-06): Condition B spawns TWO rocks
# (obstacle_rock_c1, obstacle_rock_c3) for its two intervention instances.
# Readiness must prove BOTH present (Condition B) / BOTH absent (A/C).
# experiment_common.INTERVENTIONS is the single source of truth.
ROCKS = [
    {
        'id': iv['id'],
        'entity': iv['rock_entity'],
        'contact_topic': iv['contact_topic'],
        # launch names the bridge contact_bridge_<suffix> (entity's last _ part)
        'bridge_node': f"contact_bridge_{iv['rock_entity'].split('_')[-1]}",
        'key_tag': iv['rock_entity'].split('_')[-1],   # 'c1' / 'c3'
    }
    for iv in ec.INTERVENTIONS
]
# Back-compat single-topic alias (== the B2 / Corridor-3 rock).
ROCK_CONTACT_TOPIC = ROCKS[1]['contact_topic']
GZ_WORLD_NAME = ec.GZ_WORLD_NAME               # matches farm.sdf <world name=...>
GZ_BIN = shutil.which('gz')                    # None if the gz CLI is not on PATH


def _gz_model_present(model_name, timeout_s=6.0):
    """RUNTIME CONDITION B READINESS FIX (2026-09-05): positive Gazebo-side
    entity check -- the contact sensor is event-driven here, so a spawned
    but untouched rock cannot be proven via Contacts messages.

    `gz model --list` is used rather than gz-transport from Python because
    reset_trial.py is an rclpy-only process with no gz-transport binding;
    shelling out to the same `gz` CLI the operator already uses (same shell
    environment, so GZ_PARTITION / GZ_TRANSPORT match the running sim) is
    the robust option. Bounded by `timeout_s`.

    Returns True  -- model present,
            False -- `gz` ran and the model is not listed,
            None  -- `gz` could not be run / parsed (caller decides;
                     Condition B treats None as a FAILED check, Condition
                     A/C treats it as "cannot confirm, fall back to the
                     ROS-side evidence")."""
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

# RUNTIME SMOKE BUG 3 (2026-09-05): reset_trial subscribed to /map with
# default QoS (RELIABLE + VOLATILE), but Nav2's map_server publishes /map as
# RELIABLE + TRANSIENT_LOCAL (confirmed by manual runtime QoS inspection --
# the disk and runtime map fingerprints were identical; the map was NEVER
# the problem). A VOLATILE subscriber that connects after a TRANSIENT_LOCAL
# publisher's one-shot latched sample has already gone out never receives
# it and waits indefinitely. This QoS profile (matching map_server's own)
# is reused for every other topic in this file with the SAME durability --
# see the audit at each subscription site below for which ones actually
# needed it and which were already correctly volatile.
LATCHED_STATUS_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
)


def _expected_map_fingerprint():
    """Reads the map YAML + PGM ON DISK RIGHT NOW and returns
    (width, height, resolution, origin_xy, occupied_count) -- the ground
    truth this trial SHOULD have loaded. Deliberately not a hard-coded
    historical figure: if the farm is legitimately regenerated, this
    recomputes rather than going stale.

    Phase B1-fix3 (blocker #5): FAILS CLOSED. Returns None if the map files,
    PyYAML, or PIL aren't available or the file can't be parsed -- this used
    to make correct_map_loaded silently degrade to a dimensions/resolution-
    only check, which is exactly the "quietly hope it's fine" behaviour a
    readiness gate must not have. The caller treats None as an outright
    correct_map_loaded FAILURE (map_fingerprint_unavailable), not a reason
    to check less."""
    try:
        import yaml
        from PIL import Image
        with open(MAP_YAML_PATH) as f:
            meta = yaml.safe_load(f)
        pgm_path = os.path.join(os.path.dirname(MAP_YAML_PATH), meta['image'])
        img = Image.open(pgm_path)
        w, h = img.size
        occupied = sum(1 for px in img.getdata() if px < 10)  # trinary "occupied" ~0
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
        # RUNTIME READINESS HARDENING (2026-09-05): AMCL's own reported pose,
        # for the freshness/position/heading checks below. None of these are
        # touched outside --experiment mode.
        self.amcl_pose_xy = None
        self.amcl_pose_yaw = None
        self.amcl_pose_header_t = None

        # Genuinely continuous/volatile streams -- left at default QoS
        # (RELIABLE + VOLATILE, depth 10). None of these are latched: /clock
        # and /odom publish continuously from simulation start; /scan
        # publishes continuously from the LIDAR bridge; /current_mode is
        # published by arbitration_node.py with plain default QoS too
        # (confirmed by reading its publisher -- no mismatch to fix here).
        self.create_subscription(Clock, '/clock', self._clock_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(String, '/current_mode', self._mode_cb, 10)

        # Latched/transient-local publishers (audit, item 3): confirmed by
        # reading each publisher's own QoS profile that all four of these
        # use RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1) -- cmd_vel_gate.py's
        # /gate/state and teleop_sequence.py's /teleop_sequence/phase are
        # each published ONCE at startup (plus on real state changes only,
        # no periodic republish), so a volatile subscriber joining after
        # that single publish would hang exactly like /map did.
        # experiment_recorder.py's /experiment_recorder/status republishes
        # every ~1s so a volatile subscriber usually still catches a live
        # sample in practice, but the QoS mismatch is real and fixed for
        # correctness rather than relying on that timing. Nav2's own
        # /<action>/_action/status topics use this exact QoS by ROS 2
        # convention (rclpy.qos.qos_profile_action_status_default,
        # confirmed against this installed ROS Jazzy) -- under the old
        # volatile subscription, no_residual_nav2_goal never received
        # anything and trivially passed every time (node.nav2_goal_active
        # stayed None, which the check treats as "no goal"), silently
        # never verifying what it claims to check.
        self.create_subscription(Bool, '/gate/state', self._gate_cb, LATCHED_STATUS_QOS)
        self.create_subscription(String, '/experiment_recorder/status', self._recorder_cb,
                                  LATCHED_STATUS_QOS)
        self.create_subscription(String, '/teleop_sequence/phase', self._teleop_cb,
                                  LATCHED_STATUS_QOS)
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, LATCHED_STATUS_QOS)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                  self._nav2_status_cb, LATCHED_STATUS_QOS)

        # Contact sensor: NOT latched, default QoS. RUNTIME CONDITION B
        # READINESS FIX (2026-09-05): this gz-sim Harmonic contact sensor is
        # EVENT-DRIVEN -- it emits a Contacts message only on an actual
        # physical contact, NOT a periodic empty heartbeat (runtime-proven:
        # 10 s of gz-side and ROS-side observation of an untouched spawned
        # rock produced nothing). readiness therefore no longer uses
        # rock_contact_msg_count to prove the rock spawned -- see
        # _gz_model_present + count_publishers below. This subscription is
        # retained only as a diagnostic: if a Contacts message DOES arrive
        # during the readiness window something is already touching the rock,
        # which for a fresh spawn would itself be unexpected.
        if _HAVE_CONTACTS:
            for _rock in ROCKS:
                self.create_subscription(Contacts, _rock['contact_topic'],
                                          self._contact_cb, 10)

        # RUNTIME READINESS FIX (2026-09-05): /amcl_pose, --experiment only
        # (nav2_amcl is only launched in that mode). Uses LATCHED_STATUS_QOS
        # (RELIABLE + TRANSIENT_LOCAL + KEEP_LAST depth 1). An earlier
        # revision guessed VOLATILE here because the QoS could not be
        # extracted from the installed nav2_amcl binary offline; a live
        # `ros2 topic echo /amcl_pose --once` has since CONFIRMED nav2_amcl
        # publishes this topic RELIABLE + TRANSIENT_LOCAL and that a direct
        # read returns the correct spawn pose (x=-9.5, y=-10.0,
        # yaw~+1.5708) immediately. A VOLATILE subscriber joining after
        # AMCL's periodic publish -- which is exactly what this readiness
        # gate is, connecting seconds into the launch -- would then wait on
        # the next publish and, on a run where AMCL had already settled and
        # gone quiet, could miss it entirely: the same late-joiner failure
        # mode this file's /map bug had. TRANSIENT_LOCAL delivers AMCL's
        # last published pose to this subscriber on connect. The readiness
        # gate does not rely on that cached pose being current, though: it
        # explicitly forces a fresh one via /request_nomotion_update (see
        # _amcl_request_fresh_pose) and only accepts a pose stamped after
        # the request.
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                  self._amcl_pose_cb, LATCHED_STATUS_QOS)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        # RUNTIME LOCALIZATION FIX (2026-09-05): only ever queried when
        # --experiment (AMCL is only launched in that mode) -- see
        # amcl_active() below.
        self.amcl_state_client = self.create_client(GetState, '/amcl/get_state')
        # RUNTIME READINESS FIX (2026-09-05): AMCL's no-motion update
        # trigger. std_srvs/srv/Empty. Runtime proved a stationary AMCL
        # stops republishing /amcl_pose, so the readiness gate calls this
        # to force a fresh, current-stamped estimate rather than waiting
        # passively for one that never comes. --experiment only.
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
        """RUNTIME LOCALIZATION FIX (2026-09-05): True iff SOME map->odom
        transform currently exists in the TF tree -- deliberately does not
        distinguish AMCL's from a static one; no_competing_static_map_to_odom
        (below) is the check that confirms it can only be AMCL's in
        experiment mode."""
        try:
            self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            return True
        except Exception:
            return False

    def node_up(self, name):
        return name in self.get_node_names()

    def cmd_vel_teleop_publisher_nodes(self):
        """CONDITION B TELEOP COMMAND-AUTHORITY FIX (2026-09-06, §24.14):
        names of the nodes publishing /cmd_vel_teleop, via the rclpy graph
        endpoint API. Returns a sorted list, or None if the API is
        unavailable on this distro (caller then falls back to a bare count)."""
        try:
            infos = self.get_publishers_info_by_topic('/cmd_vel_teleop')
        except Exception:
            return None
        try:
            return sorted(i.node_name for i in infos)
        except Exception:
            return None

    def teleop_authority_ok(self):
        """True iff exactly one publisher on /cmd_vel_teleop AND, when node
        names resolve, that publisher is 'teleop_sequence'."""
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
        """RUNTIME LOCALIZATION FIX (2026-09-05): only meaningful (and only
        ever queried) in --experiment mode, where navigation.launch.py
        actually brings amcl up as a managed LifecycleNode."""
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
    """Spins without a success predicate -- used for the rock-ABSENCE check,
    which needs to observe a window of silence, not race to the first True."""
    deadline = time.time() + duration_s
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


def _spin_until_gz_model(node, model_name, want, timeout_s):
    """RUNTIME CONDITION B READINESS FIX (2026-09-05): poll `gz model --list`
    (via _gz_model_present) at ~1 Hz while keeping the node spun, up to
    timeout_s (>= 1 s). The subprocess is NOT called from a 10 Hz spin
    predicate.
      want=True  -> return True as soon as the model is listed; False on
                    timeout (including when the `gz` CLI is unavailable --
                    Condition B fails closed).
      want=False -> return True as soon as the model is confirmed NOT listed
                    (gz ran and did not list it) OR the `gz` CLI is
                    unavailable (fall back to the caller's ROS-side
                    evidence); False only if gz keeps listing it until
                    timeout.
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
    """RUNTIME READINESS FIX (2026-09-05): positively obtain a fresh AMCL
    estimate instead of passively waiting for one. A stationary AMCL stops
    republishing /amcl_pose, so:
      1. wait (bounded) for the /request_nomotion_update service,
      2. record the current sim time as the reference,
      3. discard any cached /amcl_pose so only a genuinely new one counts,
      4. call the service (std_srvs/srv/Empty),
      5. wait (bounded) for an /amcl_pose whose header stamp is newer than
         the reference time.
    Returns a dict of three booleans (always all three keys present, so the
    overall report ordering / count is stable):
      amcl_nomotion_service_available -> False => amcl_nomotion_service_unavailable
      amcl_nomotion_update_ok         -> False => amcl_nomotion_update_failed
      amcl_fresh_pose_received        -> False => amcl_fresh_update_timeout
    On success node.amcl_pose_xy / node.amcl_pose_yaw hold the REFRESHED
    pose, which initial_pose_position_ok / initial_pose_heading_ok then
    check."""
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

    # Reference time captured immediately before the request. clock_advancing
    # is checked earlier in wait_for_ready, so _last_clock is populated here;
    # fall back to 0.0 defensively so a missing clock cannot mask a stale
    # pose as "newer".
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
    """Parses the persistent structured status line ('file_open=true
    path=... rows_written=N healthy=true'), not the old one-shot
    'file_open:<path>' string a heartbeat used to overwrite."""
    if status_text is None:
        return False
    return 'file_open=true' in status_text and 'healthy=true' in status_text


def _recorder_status_path(status_text):
    """Extracts the 'path=' value from the status line, or None."""
    if status_text is None:
        return None
    for tok in status_text.split():
        if tok.startswith('path='):
            return tok.split('=', 1)[1]
    return None


def wait_for_ready(experiment: bool = False, scripted_teleop: bool = False,
                    expect_rock=None, expected_event_csv_path=None,
                    timeout_s: float = CHECK_TIMEOUT_DEFAULT):
    """expect_rock: True (Condition B — rock must be confirmed present),
    False (Condition A/C — rock must be confirmed absent), or None (no rock
    check, e.g. calling this outside the experiment context at all).
    expected_event_csv_path (Phase B1-fix3 blocker #6): if given, the
    recorder's reported status path must match EXACTLY — a mismatch (e.g.
    the recorder still running with a stale path from a previous attempt
    that failed to tear down) reports recorder_path_mismatch rather than
    silently passing recorder_file_open.
    Returns (ok, report). Initialises/shuts down rclpy itself if not already
    running, so this is safe to call standalone or import."""
    owns_rclpy = not rclpy.ok()
    if owns_rclpy:
        rclpy.init()

    node = _Probe()
    report = {}
    n_checks = (12 + (16 if experiment else 0) +  # base 12; +3 localisation
                                                   # authority (amcl_active,
                                                   # map_to_odom_transform_present,
                                                   # no_competing_static_map_to_odom)
                                                   # +5 localisation REFRESH/
                                                   # CORRECTNESS (amcl_nomotion_service_available,
                                                   # amcl_nomotion_update_ok,
                                                   # amcl_fresh_pose_received,
                                                   # initial_pose_position_ok,
                                                   # initial_pose_heading_ok),
                                                   # +4 gate/recorder, +4 topic-presence
                (1 if experiment and expected_event_csv_path is not None else 0) +
                # teleop_sequence_up, teleop_sequence_idle,
                # keyboard_teleop_absent, teleop_exclusive_publisher (§24.14)
                (4 if experiment and scripted_teleop else 0) +
                # MISSION EXTENSION (2026-09-06): 2 rocks x 2 keys each for
                # Condition B; still 1 combined absence key for A/C.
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

    # Phase B1-fix3 (blocker #5): FAIL CLOSED. If the expected fingerprint
    # cannot be computed (YAML/PGM/PIL/PyYAML unavailable or unreadable),
    # that is now its own reported failure (map_fingerprint_available) and
    # correct_map_loaded is FORCED to fail rather than silently degrading to
    # a dimensions-only check.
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
        # RUNTIME LOCALIZATION FIX (2026-09-05): experiment mode localises
        # with AMCL, not a static map->odom transform (navigation.launch.py).
        # Do not allow a trial to start merely because SOME map->odom
        # transform exists (map_to_odom_transform_present alone would pass
        # just as happily for a leftover static one) -- amcl_active and
        # no_competing_static_map_to_odom together are what actually prove
        # AMCL, and only AMCL, is the map->odom authority right now.
        report['amcl_active'] = _spin_until(node, node.amcl_active, per_check)
        report['map_to_odom_transform_present'] = _spin_until(
            node, node.map_to_odom_present, per_check)
        report['no_competing_static_map_to_odom'] = _spin_until(
            node, lambda: not node.node_up('map_to_odom'), per_check)

        # RUNTIME READINESS FIX (2026-09-05, no-motion refresh): the three
        # checks above prove AMCL is active and SOME map->odom transform
        # exists; they do NOT prove AMCL has actually localised. A passive
        # "/amcl_pose is younger than 2 s" test was tried and runtime-proven
        # wrong -- a STATIONARY AMCL stops republishing /amcl_pose, so that
        # test can never pass for a robot that has not moved since spawn.
        # Instead, now that amcl_active / scan_publishing / clock_advancing
        # have all passed, explicitly ask AMCL for a fresh estimate via
        # /request_nomotion_update and wait for a pose stamped AFTER the
        # request. That refreshed pose -- not any cached one -- is what the
        # position/heading checks below then validate.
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

        # Required-stream readiness (blocker #17) -- topic advertisement is
        # enough (these publishers exist as soon as their node is alive,
        # independent of message flow), not "has already published".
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
            # Explicitly NOT required: /cmd_vel_teleop actively publishing --
            # the scripted sequence is idle until triggered (blocker #17).

            # CONDITION B TELEOP COMMAND-AUTHORITY FIX (2026-09-06, §24.14):
            # the scripted intervention is only deterministic if teleop_sequence
            # is the SOLE /cmd_vel_teleop publisher. keyboard_teleop (or a
            # stale copy from a previous run) publishes a 10 Hz zero stream
            # there and arbitration_node forwards whichever sample landed last,
            # so its angular command gets diluted (B_SMOKE_05: −0.35 rad/s
            # commanded, ~0.02 rad/s effective).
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
            # RUNTIME CONDITION B READINESS FIX (2026-09-05): the gz-sim
            # Harmonic contact sensor is EVENT-DRIVEN -- a correctly-spawned
            # but untouched rock produces ZERO Contacts messages, so spawn is
            # proven by the entity + sensor-publisher + bridge chain, NOT by
            # "a Contacts message arrived".
            # MISSION EXTENSION (2026-09-06): Condition B spawns TWO rocks --
            # prove BOTH. Per rock <cX> (c1 / c3):
            #   rock_<cX>_contact_bridge_up  -- its contact_bridge_<cX> NODE
            #     is up AND its ROS contact topic has a live publisher
            #     endpoint (count_publishers > 0; a stale topic NAME has 0).
            #   rock_<cX>_spawn_confirmed    -- its entity is listed by
            #     `gz model --list` AND its contact topic has a live
            #     publisher. FAILS CLOSED if the `gz` CLI cannot be run.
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
            # Absence proof (RUNTIME CONDITION B READINESS FIX, 2026-09-05):
            # the earlier revision required the contact_bridge node absent
            # AND zero Contacts messages over a settle window. Runtime then
            # proved "zero messages" is NOT positive absence evidence -- an
            # untouched PRESENT rock also produces zero messages (the sensor
            # is event-driven, not a heartbeat). Replaced with:
            #   (a) the contact_bridge node must NOT be up (gated on
            #       spawn_rock -- unlike a topic name, a node name is not
            #       left behind by an earlier run);
            #   (b) the ROS contact topic must have NO live publisher
            #       endpoint (count_publishers == 0 -- a stale topic NAME
            #       has zero publishers, so this rejects the stale-name
            #       case without depending on names at all);
            #   (c) where the `gz` CLI is available, the rock entities must be
            #       absent from Gazebo. `gz` unavailable (None) falls back
            #       to (a)+(b), which is already strong since a spawned rock
            #       always brings up its contact_bridge via the same
            #       spawn_rock gate.
            # MISSION EXTENSION (2026-09-06): NEITHER rock may be present --
            # one combined key over both entities.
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
                          'checked against the recorder-reported path (blocker #6)')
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
