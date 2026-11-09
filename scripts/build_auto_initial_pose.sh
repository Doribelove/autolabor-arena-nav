#!/usr/bin/env bash
set -euo pipefail
pose_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
mkdir -p "$pose_ws/runtime/auto_pose_tmp"
exec bwrap --die-with-parent --unshare-net --unshare-pid --ro-bind / / \
  --bind "$pose_ws" "$pose_ws" --bind "$pose_ws/runtime/auto_pose_tmp" /tmp \
  --dev /dev --proc /proc --chdir "$pose_ws" --setenv ROBOT_OPTIMIZED_SANDBOX 1 bash -c '
    set -e
    source scripts/setup_env.sh
    export CMAKE_PREFIX_PATH="$PWD/devel:$PWD/../robot_j6m_ws_navigation_20260907/devel:$CMAKE_PREFIX_PATH"
    exec catkin_make --build runtime/auto_pose_build -DCATKIN_DEVEL_PREFIX="$PWD/runtime/auto_pose_devel" \
      -DCATKIN_WHITELIST_PACKAGES="fast_lio_localization;autolabor_operator_gui" \
      -DCATKIN_ENABLE_TESTING=ON -DCMAKE_BUILD_TYPE=Release -j2 -l2
  '
