#!/usr/bin/env python3
"""
test_experiment_launch_teleop_authority.py — static test for the CONDITION B
TELEOP COMMAND-AUTHORITY FIX (2026-09-06, EXPERIMENT_PROTOCOL.md §24.14).

No ROS runtime, no Gazebo. Loads experiment.launch.py, builds its
LaunchDescription, and evaluates the launch conditions on the
keyboard_teleop and teleop_sequence Node actions for both values of
scripted_teleop:

  scripted_teleop:=true   -> teleop_sequence launched, keyboard_teleop NOT
  scripted_teleop:=false  -> keyboard_teleop launched, teleop_sequence NOT

Also asserts there is exactly ONE keyboard_teleop launch action across every
launch file in robot_bringup/launch (no duplicate launch paths).

Run directly:  python3 test_experiment_launch_teleop_authority.py
Exit code 0 iff every case passes.
"""
import glob
import importlib.util
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_LAUNCH_DIR = os.path.normpath(os.path.join(_HERE, '..', 'launch'))
_EXP_LAUNCH = os.path.join(_LAUNCH_DIR, 'experiment.launch.py')

from launch import LaunchContext
from launch_ros.actions import Node


def _load(path):
    spec = importlib.util.spec_from_file_location('_ld_mod', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _node_map(ld):
    out = {}
    for e in ld.entities:
        if isinstance(e, Node):
            out[getattr(e, '_Node__node_executable', None)] = e
    return out


def test_condition_truth_table():
    ld = _load(_EXP_LAUNCH).generate_launch_description()
    ns = _node_map(ld)
    assert 'keyboard_teleop' in ns and 'teleop_sequence' in ns, list(ns)
    assert ns['keyboard_teleop'].condition is not None, \
        'keyboard_teleop must be gated (UnlessCondition), not unconditional'
    assert ns['teleop_sequence'].condition is not None

    for val, want_kb, want_ts in (('true', False, True), ('false', True, False)):
        ctx = LaunchContext()
        ctx.launch_configurations['scripted_teleop'] = val
        kb = ns['keyboard_teleop'].condition.evaluate(ctx)
        ts = ns['teleop_sequence'].condition.evaluate(ctx)
        assert kb is want_kb, f'scripted_teleop={val}: keyboard_teleop={kb} want {want_kb}'
        assert ts is want_ts, f'scripted_teleop={val}: teleop_sequence={ts} want {want_ts}'
    print('  ok: scripted_teleop=true -> teleop_sequence only; '
          '=false -> keyboard_teleop only')


def test_single_keyboard_teleop_launch_path():
    # Source scan: exactly one launch file references keyboard_teleop, and it
    # is experiment.launch.py (no duplicate launch inclusion / second file).
    hits = []
    for path in glob.glob(os.path.join(_LAUNCH_DIR, '*.launch.py')):
        with open(path) as fh:
            if "executable='keyboard_teleop'" in fh.read():
                hits.append(os.path.basename(path))
    assert hits == ['experiment.launch.py'], \
        f'keyboard_teleop must be launched from exactly one launch file, got {hits}'
    # ...and exactly once within that file.
    with open(_EXP_LAUNCH) as fh:
        n = fh.read().count("executable='keyboard_teleop'")
    assert n == 1, f'keyboard_teleop declared {n}x in experiment.launch.py'
    print('  ok: exactly one keyboard_teleop launch action (experiment.launch.py)')


def test_experiment_launch_generates():
    _load(_EXP_LAUNCH).generate_launch_description()   # must not raise
    print('  ok: experiment.launch.py imports + generates cleanly')


def main():
    print('test_experiment_launch_teleop_authority:')
    test_experiment_launch_generates()
    test_condition_truth_table()
    test_single_keyboard_teleop_launch_path()
    print('All launch teleop-authority checks PASSED.')


if __name__ == '__main__':
    main()
