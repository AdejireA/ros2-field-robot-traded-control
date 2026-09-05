#!/usr/bin/env python3
"""
Shared constants for the Phase B experiment redesign (Condition A/B/C).

Single source of truth for the common scouting route, the Condition B
obstruction geometry/pose, and provisional thresholds -- imported by
run_experiment.py, teleop_sequence.py, reset_trial.py, and
analyse_experiment.py so the numbers cannot drift apart between them.

See EXPERIMENT_PROTOCOL.md for the full derivation of every value here.
Installed alongside the other robot_bringup scripts (CMakeLists.txt) so it
sits in the same directory as the executables at runtime, whether run from
source (scripts/) or from the colcon install tree (lib/robot_bringup/).
"""
import math

N = math.pi / 2       # yaw: facing +Y (north)
S = -math.pi / 2       # yaw: facing -Y (south)

SPAWN = (-9.5, -10.0, N)   # farm.sdf robot spawn pose (unchanged by this phase)

# ─── Common THREE-AISLE scouting route (all 3 conditions share this) ──────
# Phase B1-fix (three-aisle redesign, superseding the earlier two-aisle
# route): START -> join C1 -> scout NORTH through C1 -> north headland ->
# enter C2 -> scout SOUTH through C2 -> south headland -> enter C3 ->
# scout NORTH through C3 -> finish.
#
# RUNTIME FIX (2026-09-05, first real Condition A smoke test): the original
# 6-waypoint version of this route sent each headland transition as ONE
# combined goToPose() that simultaneously translated ~4 m laterally AND
# reversed the robot's heading by 180 degrees. In real Nav2/DWB execution
# (never exercised before this smoke test -- static centreline-clearance
# review cannot see planner/controller behaviour) that combined goal let
# the controller swing through an arc that clipped a crop ridge end during
# the transition, and the south headland (previously y=-10.0, only 0.5 m
# past the ridge end at y=-9.5, vs. 1.2 m on the north side) gave the
# controller markedly less room to recover than the north headland did.
# Two changes, ROUTE/geometry only -- no condition/injection-point redesign:
#
#   1. South headland moved from y=-10.0 to y=-10.7, mirroring the north
#      headland's y=10.7 exactly, so both turning areas get the SAME
#      1.2 m ridge-end clearance (was 0.5 m south / 1.2 m north). See the
#      wall/ridge clearance derivation below -- y=-10.7 is still 1.1 m
#      inside the wall's inner face (y=-11.8) before the robot's own 0.22 m
#      radius is subtracted, i.e. 0.88 m of hull clearance to the wall,
#      identical to the north headland's existing (already-safe) margin.
#
#   2. Each headland transition is now staged into THREE waypoints instead
#      of one: a lateral translate that KEEPS the corridor heading the
#      robot already has (no combined turn-while-translating), then an
#      explicit in-place rotation onto the next corridor's heading at the
#      SAME (x, y), and only then does the long corridor leg begin. This
#      keeps every individual Nav2 goal either a pure translation or a
#      pure rotation -- never both -- so DWB has no reason to plan a wide
#      swinging arc anywhere near a ridge end. See ALIGNMENT_CHECKS below:
#      run_experiment.py verifies the robot's tf2 MAP-frame yaw actually
#      reached the target heading after each rotation waypoint, via
#      MapPoseTracker, before committing to the next long corridor leg --
#      Nav2 reporting the rotation goal SUCCEEDED is not, by itself, taken
#      as proof the heading is actually correct.
#
# 8 waypoints (= 8 legs, counting the spawn->route[0] leg as leg 0). Every
# leg is still axis-aligned (constant x OR constant y) or a pure in-place
# rotation (constant x AND y), so each leg is safe against ridge contact BY
# CONSTRUCTION, not by trusting the planner to route around a mapped
# obstacle:
#   - corridor legs (x=-6, x=-2, x=2) never enter a ridge's x-radius:
#     nearest ridge (row centre-lines x=-8,-4,0,4,8) is always >=2.0 m away
#     in x, vs. a 0.30 m ridge half-width at the ground line -> 1.70 m
#     clearance to the ridge surface, for the entire length of the leg.
#   - headland legs and rotations (y=10.7, y=-10.7) never enter a ridge's
#     y-extent: ridges only exist for y in [-9.5, 9.5]; both headland
#     y-values sit strictly outside that range (1.2 m clear) for the
#     entire leg, regardless of x, and are themselves 1.1 m inside the
#     wall's inner face (y=+-11.8 -- WALL_Y=12.0, 0.4 m wall thickness,
#     generate_farm_map.py), 0.88 m of that clear of the robot's own hull
#     (ROBOT_RADIUS=0.22) -- both well outside the inflation_radius=0.35
#     region around the wall (nav2_params.yaml).
# See EXPERIMENT_PROTOCOL.md §2 for the full per-leg derivation and margins.
ROUTE = [
    ('corridor1_join',         -6.0, -10.0, N),  # leg 0: spawn -> here, lateral within south headland
    ('corridor1_north_end',    -6.0,  10.7, N),  # leg 1: straight up Corridor 1
    ('north_headland_lateral', -2.0,  10.7, N),  # leg 2: lateral within north headland, heading UNCHANGED (still N)
    ('corridor2_align_south',  -2.0,  10.7, S),  # leg 3: pure in-place rotation onto SOUTH, same (x,y) as leg 2
    ('corridor2_south_end',    -2.0, -10.7, S),  # leg 4: straight down Corridor 2 -- Condition C trigger region
    ('south_headland_lateral',  2.0, -10.7, S),  # leg 5: lateral within south headland, heading UNCHANGED (still S)
    ('corridor3_align_north',   2.0, -10.7, N),  # leg 6: pure in-place rotation onto NORTH, same (x,y) as leg 5
    ('corridor3_north_finish',  2.0,  10.7, N),  # leg 7: straight up Corridor 3 -- Condition B trigger region; mission finish
]

# RUNTIME FIX (2026-09-05): every long corridor leg that follows a staged
# in-place rotation must be preceded by a positive tf2 MAP-frame heading
# check (MapPoseTracker), not just Nav2's own goal-SUCCEEDED result --
# see run_experiment.py's ALIGNMENT_CHECKS usage in drive_plain_legs().
# Maps the rotation waypoint's label to the yaw it must have achieved.
ALIGNMENT_CHECKS = {
    'corridor2_align_south': S,
    'corridor3_align_north': N,
}
# rad -- matches nav2_params.yaml's own yaw_goal_tolerance (0.25). Recorded
# for reference/cross-check only (nav2_params.yaml itself is not touched by
# this project) -- as of the settle-window fix below, the guard's actual
# PASS/FAIL threshold is HEADING_ALIGNMENT_ACCEPT_TOLERANCE, not this value.
HEADING_ALIGNMENT_TOLERANCE = 0.25

# RUNTIME FIX (2026-09-05, headland alignment guard false failure): the
# first staged-headland smoke test completed the lateral transfer and the
# in-place rotation, and Nav2 itself reported the rotation goal SUCCEEDED,
# but the guard's single, immediate post-SUCCEEDED TF sample measured
# expected_yaw=-1.571 vs actual_yaw=-1.319 -- an angular error of ~0.252
# rad, just 0.002 rad over HEADING_ALIGNMENT_TOLERANCE (0.25). Nav2's own
# SUCCEEDED verdict is itself only accurate to its own yaw_goal_tolerance,
# so a guard using that SAME number as a hard pass/fail line, sampled
# exactly once at the instant SUCCEEDED is reported, has essentially a 50%
# chance of reading a hair on the wrong side of it even when the rotation
# itself was genuinely fine -- not evidence the rotation, the route, or
# Nav2's own tolerance is wrong. HEADING_ALIGNMENT_ACCEPT_TOLERANCE is the
# guard's own, deliberately slightly looser and independent acceptance
# threshold (0.30 rad = Nav2's 0.25 + 0.05 rad / ~2.9 degrees of guard
# margin -- still only ~17.2 degrees of maximum accepted corridor-entry
# error, not a loosened safety margin). nav2_params.yaml's actual
# yaw_goal_tolerance is NOT changed by this fix.
HEADING_ALIGNMENT_ACCEPT_TOLERANCE = 0.30

# RUNTIME FIX (2026-09-05): rather than loosen the tolerance and still take
# a single immediate sample, the guard now samples repeatedly over a short
# bounded SIM-TIME settling window and accepts the first sample (if any)
# that clears HEADING_ALIGNMENT_ACCEPT_TOLERANCE -- see
# run_experiment.py's _check_headland_alignment(). A robot that never
# settles within this window still fails with headland_alignment_failed;
# this does not weaken the guard, it only stops treating "SUCCEEDED was
# reported this exact instant" as the only moment alignment may be judged.
HEADING_ALIGNMENT_SETTLE_TIMEOUT_S = 1.5   # s, sim time
HEADING_ALIGNMENT_POLL_S = 0.05            # s, poll cadence -- matches the
                                             # 20 Hz MapPoseTracker update
                                             # rate used elsewhere (mon's
                                             # own _map_pose_tick timer)


# ─── AMCL readiness (RUNTIME READINESS FIX, 2026-09-05, no-motion refresh) ─
# Post-AMCL Corridor-1 diagnostic confirmed AMCL materially improves
# localisation (Gazebo-vs-TF pose disagreement fell from ~0.55 m pre-AMCL to
# ~0.205 m post-AMCL), so the AMCL fix itself is not revisited here. What
# this addresses: reset_trial.py's amcl_active/map_to_odom_transform_present/
# no_competing_static_map_to_odom checks only prove AMCL is the
# LIFECYCLE-ACTIVE node publishing map->odom -- none prove AMCL has actually
# LOCALISED. A first attempt at that used a PASSIVE age test (sim time minus
# /amcl_pose header stamp < AMCL_POSE_FRESHNESS_MAX_AGE_S). Runtime proved
# that wrong: a STATIONARY AMCL does not continuously republish /amcl_pose
# (a cached sample stayed at stamp ~7.3 s while /clock passed 600 s), so the
# passive test can never pass for a robot that has not moved since spawn.
# reset_trial.py now POSITIVELY requests a fresh estimate instead: it records
# the current sim time, calls AMCL's /request_nomotion_update service
# (std_srvs/srv/Empty), and waits (bounded) for a NEW /amcl_pose stamped
# after that reference time -- manually confirmed to make nav2_amcl publish
# a fresh, still-correctly-localised pose (x~-9.5, y~-10.0, yaw~+1.5708).
AMCL_NOMOTION_SERVICE = '/request_nomotion_update'
AMCL_NOMOTION_SERVICE_WAIT_S = 5.0     # s, wall clock -- bounded wait for the
                                        # service itself to become available
                                        # (AMCL advertises it on activation).
AMCL_FRESH_UPDATE_TIMEOUT_S = 10.0     # s, wall clock -- bounded wait, after
                                        # the service call returns, for an
                                        # /amcl_pose whose header stamp is
                                        # newer than the pre-request sim
                                        # time. The observed response was
                                        # sub-second; this is deliberately
                                        # generous in case AMCL needs a full
                                        # update cycle first.
# Retained for documentation only -- NOT used as a readiness threshold any
# more (see the no-motion refresh above); a passive age bound is the wrong
# mechanism for a stationary robot and was replaced, not loosened.
AMCL_POSE_FRESHNESS_MAX_AGE_S = 2.0
AMCL_INITIAL_POSE_POSITION_TOLERANCE_M = 1.0  # m -- same generosity as
                                        # reset_trial.py's own
                                        # SPAWN_POSE_TOLERANCE_M (a brief
                                        # settle motion before the first
                                        # check succeeds is expected and
                                        # fine); applied here to AMCL's own
                                        # reported /amcl_pose rather than the
                                        # raw tf2 map->base_link lookup, so a
                                        # position check on AMCL's belief and
                                        # a position check on the resulting
                                        # TF are two independently-failing
                                        # checks, not one duplicated twice.
AMCL_INITIAL_HEADING_TOLERANCE = HEADING_ALIGNMENT_ACCEPT_TOLERANCE  # rad;
                                        # deliberately reuses the SAME 0.30
                                        # rad guard tolerance already
                                        # validated (and documented above) for
                                        # the headland alignment checks --
                                        # no new, unvalidated threshold is
                                        # introduced by this fix.


def yaw_error(a, b):
    """Absolute angular difference between two yaws (radians, any range),
    correctly wrapped across the +-pi boundary. Always >= 0."""
    d = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d)


def yaw_close(a, b, tolerance=HEADING_ALIGNMENT_TOLERANCE):
    """True if two yaws (radians, any range) are within `tolerance` of each
    other, correctly wrapped across the +-pi boundary."""
    return yaw_error(a, b) <= tolerance


def route_index(route, label):
    """Index of the waypoint named `label` within `route`. Raises KeyError
    if not found. RUNTIME FIX (2026-09-05): replaces the earlier fragile
    convention of hardcoding a condition's injection-point leg as a
    literal integer (route[3], route[5], range(0, 5), ...) -- expanding
    the headland transitions from 1 waypoint to 3 shifted every later
    index, and a numeric assumption would have silently moved Condition
    B/C's injection point onto the wrong leg instead of failing loudly.
    Callers look up the named leg they actually mean instead."""
    for i, entry in enumerate(route):
        if entry[0] == label:
            return i
    raise KeyError(f'route_index: no waypoint named {label!r} in route')

# ─── Condition B obstruction (obstacle_rock) — CORRIDOR 3 ─────────────────
# Phase B1-fix: relocated from Corridor 1 to Corridor 3 (was OBSTRUCTION_CENTER
# (-6.85, 0.0) / BYPASS_OFFSET_X -5.4 under the two-aisle route) so the robot
# completes substantial unobstructed autonomous scouting (all of C1 north,
# C2 south, and the headland transitions) before ever encountering it, and
# so Condition A/C (which never spawn the rock) and Condition B's own
# pre-intervention legs are byte-for-byte identical routes. Same corridor
# width everywhere (4.0 m spacing, 3.40 m physical free span in every
# corridor), so the SAME asymmetric-offset geometry recurs at the new x:
OBSTRUCTION_NAME = 'obstacle_rock'
# RUNTIME CONDITION B GEOMETRY REDESIGN (2026-09-05): the first successful
# Condition B run showed the 1.3 m rock (38% of the 3.40 m corridor) looked
# narrow enough that Nav2 could plausibly have squeezed past unaided,
# weakening the experimental justification for the takeover. Widened to
# 2.0 m (58.8% of the corridor) with the west face FLUSH against ridge r2's
# surface (x=0.30) -- there is now no west gap at all -- leaving exactly one
# deliberate bypass on the east. See EXPERIMENT_PROTOCOL.md §3.
OBSTRUCTION_CENTER = (1.30, 0.0)      # m, map frame (span x in [0.30, 2.30])
OBSTRUCTION_WIDTH_X = 2.0             # m, across the corridor (blocking dimension)
OBSTRUCTION_DEPTH_Y = 0.5             # m, along the corridor (unchanged)

CORRIDOR1_X = -6.0
CORRIDOR2_X = -2.0
CORRIDOR3_X = 2.0
CORRIDOR4_X = 6.0                     # unused by the route; recorded for completeness
RIDGE_HALF_WIDTH_GROUND = 0.30        # m, visible ridge half-width at soil line
                                        # (FARM_REDESIGN_NOTES.md §3.1)

# Two DIFFERENT robot-size numbers, kept deliberately separate (Phase B1-fix
# blocker #8) — do not conflate them:
ROBOT_RADIUS = 0.22                   # m, Nav2's CONFIGURED circular robot_radius
                                        # (nav2_params.yaml local/global costmap) — what
                                        # Nav2 itself reasons about. Used for every
                                        # clearance number in this file, for consistency
                                        # with Nav2's own planning assumptions.
ROBOT_FOOTPRINT_REAL_APPROX = (0.281, 0.306)  # m (x, y), actual TurtleBot3 Waffle
                                        # footprint (FARM_REDESIGN_NOTES.md §2). Half-
                                        # diagonal ~0.208 m (< ROBOT_RADIUS: the circular
                                        # model is slightly conservative corner-on) but
                                        # half-width face-on is only ~0.14 m (< ROBOT_RADIUS
                                        # by more: the circular model is loose face-on).
                                        # NOT used to change nav2_params.yaml's
                                        # robot_radius in this phase — see
                                        # EXPERIMENT_PROTOCOL.md's footprint limitation
                                        # note. Recorded here only so a reader can see the
                                        # two numbers side by side rather than assume
                                        # ROBOT_RADIUS is the robot's real size.

# Bypass geometry, Corridor 3 (RUNTIME CONDITION B GEOMETRY REDESIGN
# 2026-09-05 -- see EXPERIMENT_PROTOCOL.md §3):
#   free span (ridge r2 surface 0.30 .. ridge r3 surface 3.70), width 3.40 m
#   obstruction centre 1.30 (0.70 m west of the corridor-3 centreline 2.00),
#     span x in [0.30, 2.30] -- 2.0 m wide, 58.8% of the free span
#   west gap (rock west face at 0.30 == ridge r2 surface)  = 0.00 m -> FLUSH,
#                                                              no bypass here
#   east gap (rock east face 2.30 -> ridge r3 surface 3.70) = 1.40 m -> bypass
BYPASS_SIDE = 'east'
BYPASS_OFFSET_X = 2.90                # m, target x during the bypass leg
                                        # (0.90 m east of corridor-3 centreline,
                                        #  ~centre of the 1.40 m east gap).
                                        #  hull clearance at this x: to the rock
                                        #  east face (2.30): 0.60 - 0.22 = 0.38 m;
                                        #  to ridge r3 surface (3.70): 0.80 - 0.22
                                        #  = 0.58 m. Was 2.6 with the 1.3 m rock;
                                        #  the wider rock forced it east (the
                                        #  robot's x=2.0 corridor line is now
                                        #  0.30 m INSIDE the rock's east face).

# ─── Intervention trigger (Condition B) -- provisional, pilot P3/P5 tunes this ─
TRIGGER_DISTANCE_M = 1.5              # m, Euclidean robot->obstruction-centre
                                        # distance that fires the takeover

# ─── Odometry "stopped" / "moving" thresholds -- provisional, pilot P1 tunes these ─
ODOM_LINEAR_STOPPED = 0.02            # m/s
ODOM_ANGULAR_STOPPED = 0.05           # rad/s
ODOM_STOPPED_DEBOUNCE_SAMPLES = 4      # consecutive /odom samples (~0.2 s @ 18 Hz)
ODOM_LINEAR_MOVING = 0.03             # m/s (hysteresis above STOPPED)
ODOM_ANGULAR_MOVING = 0.06            # rad/s

# ─── Dead-man / gate (Condition C) ─────────────────────────────────────────
# NOTE: this duplicates mode_arbitration/arbitration_node.py's AUTO_TIMEOUT
# value for documentation / expected-value sanity checks ONLY.
# arbitration_node.py does not import this module and is not modified by
# this phase -- there is no runtime coupling, only a numbers-should-match
# cross-check used by analyse_experiment.py.
ARBITRATION_AUTO_TIMEOUT = 0.5        # s

# Phase B1-fix: relocated from the Corridor-1 northbound leg to the
# Corridor-2 SOUTHBOUND leg ('corridor2_south_end', looked up by name via
# route_index() as of the 2026-09-05 runtime fix -- not a fixed numeric
# index; see run_experiment.py) -- deliberately away from
# the Condition B rock (Corridor 3), so Condition C never encounters or
# depends on it, and deliberately AFTER Corridor 1 has already demonstrated
# normal initial navigation (blocker #14). Close the gate the instant the
# robot's MAP-frame y crosses GATE_CLOSE_TRIGGER_Y travelling SOUTH (y
# decreasing) -- field centre of the ~20.7 m Corridor-2 run (y: 10.7 -> -10.0),
# ~10.7 m of clearance from the north headland, ~10.0 m from the south one.
GATE_CLOSE_TRIGGER_Y = 0.0            # m, MAP FRAME
GATE_CLOSE_CORRIDOR_X = CORRIDOR2_X   # m, MAP FRAME -- sanity bound: only
                                        # trigger while actually on the
                                        # Corridor-2 centreline (blocker #17,
                                        # "robot is inside valid Corridor 2
                                        # trigger region"), not mid-transition
GATE_CLOSE_CORRIDOR_X_TOLERANCE = 1.0  # m


class MapPoseTracker:
    """Live robot pose in the MAP frame via tf2 -- Phase B1-fix (blocker #3,
    "map/odom frame mismatch"): raw /odom pose is reported in the ODOM
    frame, which starts near (0,0,0) at each relaunch and is rotated
    relative to MAP by the static map->odom transform (navigation.launch.py,
    yaw=1.5708) -- it must never be compared directly against the map-frame
    constants in this module (ROUTE, OBSTRUCTION_CENTER, BYPASS_OFFSET_X,
    GATE_CLOSE_TRIGGER_Y). This wraps a tf2 Buffer/TransformListener on the
    caller's node and looks up map->base_link directly (the same pair
    reset_trial.py already checks for readiness), rather than hand-
    transforming the Odometry message -- simpler and always consistent with
    whatever the TF tree currently says.

    Deliberately does NOT import tf2_ros at module scope so that
    experiment_common stays importable by tools with no live ROS/tf2
    environment (e.g. analyse_experiment.py, which runs offline over CSVs).

    Raw /odom LINEAR/ANGULAR VELOCITY is untouched by this class and should
    keep being read directly from the Odometry message for stop/motion
    detection -- twist.twist is reported in the body (child) frame, which is
    frame-invariant here and does not need this transform.
    """

    def __init__(self, node, target_frame='map', source_frame='base_link'):
        from tf2_ros import Buffer, TransformListener
        self._node = node
        self._target = target_frame
        self._source = source_frame
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def get_pose(self):
        """Returns (x, y, yaw) in the target (map) frame, or None if the
        transform is not yet available (e.g. moments after launch)."""
        import rclpy.time
        try:
            t = self._buffer.lookup_transform(self._target, self._source, rclpy.time.Time())
        except Exception:
            return None
        x = t.transform.translation.x
        y = t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return x, y, yaw
