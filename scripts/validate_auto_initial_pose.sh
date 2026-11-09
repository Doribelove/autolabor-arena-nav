#!/usr/bin/env bash
# Uses an isolated ROS network and recorded point clouds; no physical devices.
set -euo pipefail
pose_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
mkdir -p "$pose_ws/runtime/auto_pose_tmp" "$pose_ws/validation/auto_initial_pose_20261107/integration"
exec bwrap --die-with-parent --unshare-net --unshare-pid --ro-bind / / \
  --bind "$pose_ws" "$pose_ws" --bind "$pose_ws/runtime/auto_pose_tmp" /tmp \
  --dev /dev --proc /proc --chdir "$pose_ws" --setenv ROBOT_OPTIMIZED_SANDBOX 1 \
  --setenv OPENBLAS_NUM_THREADS 1 --setenv OMP_NUM_THREADS 1 bash -c '
    set -e
    source scripts/setup_env.sh
    export ROS_MASTER_URI=http://127.0.0.1:11525 ROS_IP=127.0.0.1
    unset ROS_HOSTNAME
    export ROS_HOME="$PWD/runtime/auto_pose_ros_home"
    export ROS_LOG_DIR="$PWD/validation/auto_initial_pose_20261107/integration/ros_logs"
    mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
    roscore -p 11525 > validation/auto_initial_pose_20261107/integration/master.log 2>&1 &
    pose_master_pid=$!
    trap "kill $pose_master_pid 2>/dev/null || true" EXIT
    python3 -B -c '"'"'import os,time,xmlrpc.client
for attempt in range(100):
    try:
        xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"]).getPid("/test")
        break
    except OSError: time.sleep(.05)
else: raise RuntimeError("test master failed")'"'"'
    python3 -B src/localization_fastlio/fast_lio_localization/test/test_known_map_localizer_contract.py
    QT_QPA_PLATFORM=offscreen runtime/auto_pose_devel/lib/autolabor_operator_gui/test_rviz_callback_isolation \
      --gtest_filter=RvizCallbackIsolationTest.AutomaticPoseOnlyRequestsOnClick
    python3 -B -u src/localization_fastlio/fast_lio_localization/test/button_integration.py \
      "$PWD/validation/auto_initial_pose_20261107/integration"
  '
