#!/usr/bin/env bash
# Build/test only the new plugin, without changing the running workspace build.
set -euo pipefail
igo_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
mkdir -p "$igo_ws/runtime/igo_tmp" "$igo_ws/validation/igo_20261107"
exec bwrap --die-with-parent --unshare-net --unshare-pid \
  --ro-bind / / --bind "$igo_ws" "$igo_ws" --bind "$igo_ws/runtime/igo_tmp" /tmp \
  --dev /dev --proc /proc --chdir "$igo_ws" --setenv ROBOT_OPTIMIZED_SANDBOX 1 \
  --setenv IGO_VALIDATE_MODE "${1:-build}" bash -c '
    set -e
    source scripts/setup_env.sh
    export CMAKE_PREFIX_PATH="$PWD/devel:$PWD/../robot_j6m_ws_navigation_20260907/devel:$CMAKE_PREFIX_PATH"
    export ROS_MASTER_URI=http://127.0.0.1:11524 ROS_IP=127.0.0.1
    unset ROS_HOSTNAME
    if [[ "$IGO_VALIDATE_MODE" == build ]]; then
      exec catkin_make --build runtime/igo_build -DCATKIN_DEVEL_PREFIX="$PWD/runtime/igo_devel" \
        -DCATKIN_WHITELIST_PACKAGES=igo_local_planner -DCATKIN_ENABLE_TESTING=ON \
        -DCMAKE_BUILD_TYPE=Release -j2 -l2
    fi
    if [[ "$IGO_VALIDATE_MODE" == test ]]; then
      exec runtime/igo_devel/lib/igo_local_planner/igo_scenarios validation/igo_20261107
    fi
    if [[ "$IGO_VALIDATE_MODE" == sim || "$IGO_VALIDATE_MODE" == contracts || "$IGO_VALIDATE_MODE" == launch ]]; then
      export PYTHONPATH="$PWD/devel/lib/python3/dist-packages:$PWD/src/application/autolabor_coverage/src:$PYTHONPATH"
      export ROS_HOME="$PWD/runtime/igo_ros_home" ROS_LOG_DIR="$PWD/validation/igo_20261107/ros_logs"
      mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
      if [[ "$IGO_VALIDATE_MODE" == contracts ]]; then
        roscore -p 11524 > validation/igo_20261107/contracts_master.log 2>&1 &
        igo_master_pid=$!
        trap "kill $igo_master_pid 2>/dev/null || true" EXIT
        python3 -c '"'"'import os,time,xmlrpc.client
for attempt in range(100):
    try:
        xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"]).getPid("/igo_test")
        break
    except OSError: time.sleep(.05)
else: raise RuntimeError("isolated test master did not start")'"'"'
        python3 -B src/application/autolabor_coverage/test/test_coverage_manager_state_machine.py
        python3 -B src/navigation_arena/igo_local_planner/test/test_coverage_adapter.py
        exit
      fi
      export CMAKE_PREFIX_PATH="$PWD/runtime/igo_devel:$CMAKE_PREFIX_PATH"
      export LD_LIBRARY_PATH="$PWD/runtime/igo_devel/lib:$LD_LIBRARY_PATH"
      export ROS_PACKAGE_PATH="$PWD/src/navigation_arena/igo_local_planner:$ROS_PACKAGE_PATH"
      export IGO_ISOLATED_SIMULATION=1
      if [[ "$IGO_VALIDATE_MODE" == launch ]]; then
        for igo_selection in teb igo; do
          roslaunch --dump-params src/platform/autolabor_dual_host/launch/j6m_fastlio_navigation.launch \
            local_planner:="$igo_selection" use_static_map:=true \
            map_file:=/tmp/unchanged_map.yaml fast_lio_map_file:=/tmp/unchanged_map.pcd \
            > "validation/igo_20261107/launch_$igo_selection.yaml"
        done
        python3 -B src/navigation_arena/igo_local_planner/test/check_launch.py
        exit
      fi
      exec roslaunch -p 11524 src/navigation_arena/igo_local_planner/test/simulation.launch \
        output:="$PWD/validation/igo_20261107"
    fi
    echo "Usage: validate_igo.sh [build|test|contracts|sim|launch]" >&2
    exit 2
  '
