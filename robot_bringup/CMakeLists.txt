cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/slam_coverage_drive.py
  RENAME slam_coverage_drive
  DESTINATION lib/${PROJECT_NAME}
)

# Experiment scripts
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

# Shared settings, imported by the scripts above, so it has to be installed
# next to them.
install(FILES
  scripts/experiment_common.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/run_experiment_trials.sh
  DESTINATION lib/${PROJECT_NAME}
)

# Used by run_experiment_trials.sh and test_header_match.sh.
install(FILES
  scripts/header_match.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
