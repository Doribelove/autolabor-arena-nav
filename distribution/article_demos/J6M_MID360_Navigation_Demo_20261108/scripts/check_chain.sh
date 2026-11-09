#!/usr/bin/env bash
# Read-only inspection in a sourced ROS Noetic terminal.
set -u
check() {
  printf '\n$'; printf ' %q' "$@"; printf '\n'
  timeout --signal=INT 5s "$@"
  code=$?
  if [[ "$code" != 0 && "$code" != 124 ]]; then printf 'exit=%s\n' "$code"; fi
}
check date --iso-8601=ns
check rosparam get /use_sim_time
check rostopic hz /livox/lidar
check rostopic hz /livox/imu
check rostopic hz /Odometry
check rostopic echo -n 1 /livox/lidar/header
check rostopic echo -n 1 /scan/header
check rostopic echo -n 1 /map/info
check rosrun tf tf_echo map base_link
check rostopic echo -n 1 /fast_lio/localization_status
check rosparam get /move_base/base_local_planner
check rospack find igo_local_planner
