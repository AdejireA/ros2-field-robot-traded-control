#!/usr/bin/env python3
"""
Settings shared by the experiment scripts (Conditions A to E).

The route, the positions of the rocks, the time limits and the thresholds are
kept here so that run_experiment.py, teleop_sequence.py, reset_trial.py and
analyse_experiment.py all use the same numbers.

Positions are in metres on the map and angles are in radians. The file is
installed next to the scripts so that they can import it.
"""
import math

N = math.pi / 2  # facing north (+y)
S = -math.pi / 2  # facing south (-y)
W = math.pi  # facing west (-x), for the return home

SPAWN = (-9.5, -10.0, N)  # starting position in farm.sdf
HOME = (SPAWN[0], SPAWN[1])  # where the robot must return to
# How close to its starting point the robot must finish, in metres. It is
# larger than Nav2's own goal tolerance (0.25) and smaller than the tolerance
# used for the starting position check in reset_trial.py (1.0).
HOME_POSITION_TOLERANCE_M = 0.40

# Route, shared by all three conditions
#
# The robot visits each of the four corridors once and then returns to its
# starting point (RTH, return to home):
#
#   start, C1 north, C2 south, C3 north, C4 south, west along the south
#   headland, home
#
# The five crop ridges are centred at x = -8, -4, 0, 4 and 8 m, which leaves
# corridors at x = -6 (C1), -2 (C2), 2 (C3) and 6 (C4). A headland is the open
# strip at the end of the rows where the robot turns.
#
# Each waypoint is (label, x, y, heading) on the map. Between two waypoints the
# robot either drives in a straight line along x or y, or turns on the spot. In
# early tests a single goal that moved sideways and turned at the same time
# made the robot swing wide and clip the end of a ridge, so the two are kept
# separate.
#
# Clearances:
# - Corridors: the ridge surface is 1.70 m from the corridor centre line (2.0 m
#   to the ridge centre, less 0.30 m for half its width).
# - Headlands (y = 10.7 and -10.7): 1.2 m from the ridge ends, which are at y =
#   9.5 and -9.5, and 1.1 m from the walls. Taking off the 0.22 m robot radius
#   leaves 0.88 m to the wall.
ROUTE = [
    ('corridor1_join',            -6.0, -10.0, N),  # leg 0: from the start along the south headland
    ('corridor1_north_end',       -6.0,  10.7, N),  # leg 1: along Corridor 1; takeover B1
    ('north_headland_lateral',    -2.0,  10.7, N),  # leg 2: across the north headland, still facing north
    ('corridor2_align_south',     -2.0,  10.7, S),  # leg 3: turn to face south
    ('corridor2_south_end',       -2.0, -10.7, S),  # leg 4: along Corridor 2; Condition C command loss
    ('south_headland_lateral',     2.0, -10.7, S),  # leg 5: across the south headland, still facing south
    ('corridor3_align_north',      2.0, -10.7, N),  # leg 6: turn to face north
    ('corridor3_north_finish',     2.0,  10.7, N),  # leg 7: along Corridor 3; takeover B2
    ('north_headland_lateral_c4',  6.0,  10.7, N),  # leg 8: across the north headland, still facing north
    ('corridor4_align_south',      6.0,  10.7, S),  # leg 9: turn to face south
    ('corridor4_south_finish',     6.0, -10.7, S),  # leg 10: along Corridor 4
    ('rth_align_west',             6.0, -10.7, W),  # leg 11: turn to face west
    ('rth_south_headland_west',   -9.5, -10.7, W),  # leg 12: return along the south headland
    ('rth_align_home',            -9.5, -10.7, N),  # leg 13: turn to face north
    ('home',                      -9.5, -10.0, N),  # leg 14: back to the starting point
]

# The legs that make up the return home.
RTH_WAYPOINTS = ('rth_align_west', 'rth_south_headland_west', 'rth_align_home', 'home')

# Turns after which the heading is checked on the map before the next corridor
# starts, with the heading expected after each one. See drive_plain_legs() in
# run_experiment.py.
ALIGNMENT_CHECKS = {
    'corridor2_align_south': S,
    'corridor3_align_north': N,
    'corridor4_align_south': S,
    'rth_align_west': W,
    'rth_align_home': N,
}
# Nav2's own heading tolerance in radians (yaw_goal_tolerance in
# nav2_params.yaml). Kept for reference; the check uses the value below.
HEADING_ALIGNMENT_TOLERANCE = 0.25

# Largest heading error accepted by the check, in radians (about 17 degrees).
# It is 0.05 rad wider than Nav2's tolerance. Nav2 can report success right at
# its own limit, and in an early test a good turn measured 0.252 rad and was
# rejected.
HEADING_ALIGNMENT_ACCEPT_TOLERANCE = 0.30

# How long the check keeps taking readings, in simulation time. If the robot
# has not settled on the heading by then, the trial fails with
# headland_alignment_failed.
HEADING_ALIGNMENT_SETTLE_TIMEOUT_S = 1.5
# Time between readings in seconds (20 Hz, the same rate as the position
# tracker).
HEADING_ALIGNMENT_POLL_S = 0.05


# Localisation check (AMCL)
#
# AMCL is the Nav2 component that works out where the robot is by matching
# laser scans to the map. It can be running without having found the robot yet,
# so reset_trial.py asks it for a new estimate through the
# /request_nomotion_update service and waits for a position newer than the
# request. Waiting without asking does not work, because AMCL stops publishing
# while the robot is still.
AMCL_NOMOTION_SERVICE = '/request_nomotion_update'
# Longest wait for the AMCL service to appear, in real seconds.
AMCL_NOMOTION_SERVICE_WAIT_S = 5.0
# Longest wait for the new position after asking, in real seconds. It normally
# arrives in under a second.
AMCL_FRESH_UPDATE_TIMEOUT_S = 10.0
# Not used by the check. A limit on the age of the last position cannot work
# for a robot that is standing still.
AMCL_POSE_FRESHNESS_MAX_AGE_S = 2.0
# Largest accepted distance between AMCL's position and the starting point, in
# metres. The same limit is applied separately to the robot's position from tf2
# (ROS 2's coordinate-frame library) in reset_trial.py.
AMCL_INITIAL_POSE_POSITION_TOLERANCE_M = 1.0
# Largest accepted heading error at the start, in radians. Same value as the
# headland check.
AMCL_INITIAL_HEADING_TOLERANCE = HEADING_ALIGNMENT_ACCEPT_TOLERANCE


def yaw_error(a, b):
    """Smallest angle between two headings, in radians. Always 0 or more."""
    d = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d)


def yaw_close(a, b, tolerance=HEADING_ALIGNMENT_TOLERANCE):
    """True if two headings are within `tolerance` radians of each other."""
    return yaw_error(a, b) <= tolerance


def route_index(route, label):
    """Return the position of the waypoint called `label` in `route`.

    Raises KeyError if there is none. Looking legs up by name means that adding
    a waypoint cannot move an event to the wrong leg.
    """
    for i, entry in enumerate(route):
        if entry[0] == label:
            return i
    raise KeyError(f'route_index: no waypoint named {label!r} in route')

# Corridor centre lines (x)
CORRIDOR1_X = -6.0
CORRIDOR2_X = -2.0
CORRIDOR3_X = 2.0
CORRIDOR4_X = 6.0
RIDGE_HALF_WIDTH_GROUND = 0.30  # m, half the width of a ridge at ground level
GZ_WORLD_NAME = 'farm_world'  # world name in farm.sdf

# Condition B: the rocks
#
# Each Condition B trial has two takeovers, B1 in Corridor 1 and B2 in Corridor
# 3. They belong to the same trial and are not separate conditions. Both
# corridors are driven north, so the rock position and the way round it are the
# same and only x changes.
#
# The rock is 2.0 m wide and blocks 58.8% of the 3.40 m corridor. It touches
# the west ridge and leaves a 1.40 m gap on the east side for the robot. The
# offsets below are measured from the corridor centre line.
OBSTRUCTION_NAME = 'obstacle_rock'  # model name; each rock is spawned under its own name
OBSTRUCTION_WIDTH_X = 2.0  # m, across the corridor
OBSTRUCTION_DEPTH_Y = 0.5  # m, along the corridor
OBSTRUCTION_HEIGHT_Z = 0.30  # m, too high for the robot to climb
OBSTRUCTION_Y = 0.0  # m, middle of the field
OBSTRUCTION_OFFSET_FROM_CENTRE_X = -0.70  # rock centre
BYPASS_OFFSET_FROM_CENTRE_X = 0.90  # robot path past the rock
BYPASS_SIDE = 'east'  # the open side of the rock


def _contact_topic(entity_name):
    """Gazebo topic of a rock's contact sensor. The topic name includes the
    name the rock was spawned with, which is why the two rocks need different
    names.
    """
    return (f'/world/{GZ_WORLD_NAME}/model/{entity_name}/link/link'
            f'/sensor/rock_contact/contact')


def _intervention(iv_id, corridor_label, corridor_x, monitored_leg):
    entity = f'{OBSTRUCTION_NAME}_{corridor_label.lower()}'
    return {
        'id': iv_id,  # 'B1' or 'B2'
        'corridor': corridor_label,  # 'C1' or 'C3'
        'corridor_x': corridor_x,
        'rock_entity': entity,  # name in Gazebo
        'monitored_leg': monitored_leg,  # route leg on which the takeover happens
        'centre': (round(corridor_x + OBSTRUCTION_OFFSET_FROM_CENTRE_X, 4), OBSTRUCTION_Y),
        'bypass_offset_x': round(corridor_x + BYPASS_OFFSET_FROM_CENTRE_X, 4),
        'contact_topic': _contact_topic(entity),
        'contact_log_topic': f'/contact/{entity}',  # label in the recorded CSV
    }


# The two takeovers, in the order they happen.
INTERVENTIONS = [
    _intervention('B1', 'C1', CORRIDOR1_X, 'corridor1_north_end'),
    _intervention('B2', 'C3', CORRIDOR3_X, 'corridor3_north_finish'),
]


def intervention_by_id(iv_id):
    for iv in INTERVENTIONS:
        if iv['id'] == iv_id:
            return iv
    raise KeyError(f'intervention_by_id: no intervention {iv_id!r}')


# Shorter names for the B2 (Corridor 3) rock, used by code written for a single
# rock.
OBSTRUCTION_CENTER = INTERVENTIONS[1]['centre']      # (1.30, 0.0)
OBSTRUCTION_WIDTH_X_ALIAS = OBSTRUCTION_WIDTH_X

# Time limits for the scripted drive around the rock
#
# teleop_sequence.py applies one limit to each phase. run_experiment.py must
# wait at least as long as all of them together; otherwise it could hand
# control back to Nav2 while the scripted drive is still moving the robot. In
# an early test that ended in a collision with the rock. Both scripts read the
# limits from here so that they always agree.
TELEOP_PHASE_TIMEOUTS_S = {
    'STABILISE': 3.0,
    'TURN_TO_BYPASS': 8.0,
    'ADVANCE_BYPASS': 12.0,
    'TURN_BACK': 8.0,
    'ADVANCE_CLEAR': 12.0,
    'TURN_TO_CENTRE': 8.0,
    'ADVANCE_TO_CENTRE': 10.0,
    'REALIGN_NORTH': 8.0,
}
TELEOP_PHASE_BUDGET_S = sum(TELEOP_PHASE_TIMEOUTS_S.values())     # 69.0
# Extra time added to the sum of the phase limits. It covers starting the
# sequence, waiting for the robot to come to rest, and message delays.
TELEOP_OUTER_TIMEOUT_MARGIN_S = 15.0
TELEOP_OUTER_TIMEOUT_S = TELEOP_PHASE_BUDGET_S + TELEOP_OUTER_TIMEOUT_MARGIN_S   # 84.0

# Condition B: cancelling the Nav2 goal
#
# Longest wait, in seconds, for Nav2 to confirm that the current goal has been
# cancelled before the switch to MANUAL. It normally takes well under a second.
# If there is no confirmation in this time the takeover does not start and the
# trial fails.
NAV_CANCEL_CONFIRM_TIMEOUT_S = 5.0
NAV_CANCEL_CONFIRM_POLL_S = 0.05

# Two sizes for the same robot: the circle Nav2 uses and the real outline.
# Robot radius in metres as set in nav2_params.yaml. Nav2 treats the robot as a
# circle of this size, and all clearances in this file use it.
ROBOT_RADIUS = 0.22
# Approximate real size of the TurtleBot3 Waffle in metres (x, y), for
# comparison only. Its corners are about 0.208 m from the centre and its sides
# about 0.14 m, so the 0.22 m circle is slightly larger than the robot.
ROBOT_FOOTPRINT_REAL_APPROX = (0.281, 0.306)

# Path around the rock, the same in both corridors:
#   free width     3.40 m between the two ridge surfaces
#   rock centre    corridor_x - 0.70, touching the west ridge
#   gap            1.40 m between the rock and the east ridge
#   robot path     corridor_x + 0.90
#   clearance      0.38 m to the rock, 0.58 m to the east ridge
#   B1             rock at x = -6.70, robot path at x = -5.10
#   B2             rock at x = 1.30, robot path at x = 2.90
# The name below refers to the B2 value.
BYPASS_OFFSET_X = INTERVENTIONS[1]['bypass_offset_x']   # 2.90

# Takeover trigger (Condition B)
TRIGGER_DISTANCE_M = 1.5  # m, from the robot to the centre of the rock

# When the robot counts as stopped or moving. The moving limits are a little
# higher so that noise does not flip the result back and forth.
ODOM_LINEAR_STOPPED = 0.02            # m/s
ODOM_ANGULAR_STOPPED = 0.05           # rad/s
ODOM_STOPPED_DEBOUNCE_SAMPLES = 4  # readings in a row
ODOM_LINEAR_MOVING = 0.03  # m/s
ODOM_ANGULAR_MOVING = 0.06            # rad/s

# Condition C: cutting the command stream
#
# Copy of the autonomous command timeout in arbitration_node.py, used only to
# compare measured values with the expected one. Changing it here does not
# change the robot's behaviour.
ARBITRATION_AUTO_TIMEOUT = 0.5  # s

# The gate closes while the robot drives south along Corridor 2, when its map y
# falls past this value. That is the middle of the field, more than 10 m from
# either headland. Corridor 2 has no rock, and the robot has already shown
# normal driving in Corridor 1.
GATE_CLOSE_TRIGGER_Y = 0.0  # m
# Map x of the Corridor 2 centre line, in metres. The gate closes only while
# the robot is close to it.
GATE_CLOSE_CORRIDOR_X = CORRIDOR2_X
GATE_CLOSE_CORRIDOR_X_TOLERANCE = 1.0  # m

# Condition E: the operator goes silent
#
# Manual command timeout used for Condition E. experiment.launch.py passes it to
# the arbitration node (manual_timeout); this copy is only for comparing
# measured values with the expected one.
ARBITRATION_MANUAL_TIMEOUT = 0.5  # s

# The scripted operator stops sending commands during this phase, once the phase
# has lasted this long. The robot is then driving straight, right beside the
# rock in Corridor 1.
MANUAL_LOSS_PHASE = 'ADVANCE_CLEAR'
MANUAL_LOSS_AFTER_S = 2.0
MANUAL_LOSS_INTERVENTION_ID = 'B1'
# Longest wait for the robot to stop after the operator goes silent, in real
# seconds. If it is still moving after this, the trial fails.
MANUAL_LOSS_STOP_WAIT_S = 5.0


class MapPoseTracker:
    """Gives the robot's position on the map.

    ROS 2 describes positions in named coordinate frames. Wheel odometry
    (/odom) uses its own frame, which starts at zero wherever the robot starts
    and is rotated relative to the map, so it must not be compared with the map
    coordinates in this file. tf2 is the ROS 2 library that converts between
    frames, and this class uses it to look up the robot (base_link) in the map
    frame.

    Speeds are still read directly from /odom, because they are measured
    relative to the robot itself.

    tf2 is imported inside the class so that analyse_experiment.py can use this
    file on a computer without ROS.
    """

    def __init__(self, node, target_frame='map', source_frame='base_link'):
        from tf2_ros import Buffer, TransformListener
        self._node = node
        self._target = target_frame
        self._source = source_frame
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def get_pose(self):
        """Return (x, y, heading) on the map, or None if it is not available
        yet, for example just after launch.
        """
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
