cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/scout_mission.py
  RENAME scout_mission
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/slam_coverage_drive.py
  RENAME slam_coverage_drive
  DESTINATION lib/${PROJECT_NAME}
)

# ── Phase B experiment redesign (Condition A/B/C) ─────────────────────────
install(PROGRAMS
  scripts/cmd_vel_gate.py
  RENAME cmd_vel_gate
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/experiment_recorder.py
  RENAME experiment_recorder
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/run_experiment.py
  RENAME run_experiment
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/reset_trial.py
  RENAME reset_trial
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/teleop_sequence.py
  RENAME teleop_sequence
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/analyse_experiment.py
  RENAME analyse_experiment
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/reconcile_trial_index.py
  RENAME reconcile_trial_index
  DESTINATION lib/${PROJECT_NAME}
)

# Not an executable node — a plain module imported by the scripts above.
# Installed to the same directory so `sys.path.insert(dirname(__file__))`
# finds it at runtime whether run from source or from the install tree.
install(FILES
  scripts/experiment_common.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/run_experiment_trials.sh
  DESTINATION lib/${PROJECT_NAME}
)

# Sourced (not executed) by run_experiment_trials.sh and by
# test_header_match.sh -- same rationale as experiment_common.py above.
install(FILES
  scripts/header_match.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
