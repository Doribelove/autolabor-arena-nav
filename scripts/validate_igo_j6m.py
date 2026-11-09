#!/usr/bin/env python3
"""Run the real IGO ROS plugin on J6M in a network-isolated simulated vehicle.

No sensor/serial device, production ROS master, map release, or current link is
changed. Requires the existing board ROS chroot and validate_igo.sh build.
"""
import json
import io
from pathlib import Path
import shutil
import subprocess
import tarfile
import time

WS = Path(__file__).resolve().parents[1]
SSH = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']


def main():
    stamp = time.strftime('%Y%m%d_%H%M%S')
    work = WS/'runtime/igo_board_test'/stamp
    payload = work/'payload'
    package = payload/'overlay/share/igo_local_planner'
    package.mkdir(parents=True)
    source = WS/'src/navigation_arena/igo_local_planner'
    for name in ('package.xml', 'igo_plugin.xml'):
        shutil.copy2(source/name, package/name)
    for name in ('config', 'test', 'scripts'):
        shutil.copytree(source/name, package/name, ignore=shutil.ignore_patterns('__pycache__'))
    lib = payload/'overlay/lib'; lib.mkdir(parents=True)
    shutil.copy2(WS/'runtime/igo_devel/lib/libigo_local_planner.so', lib)
    shutil.copytree(WS/'runtime/igo_devel/lib/python3/dist-packages/igo_local_planner',
                    lib/'python3/dist-packages/igo_local_planner')
    shutil.copy2(WS/'runtime/igo_devel/lib/igo_local_planner/igo_scenarios', payload)
    for name in ('results', 'logs', 'ros-home'):
        (payload/name).mkdir()
    (payload/'hosts').write_text('127.0.0.1 localhost hobot\n')
    (payload/'inner.sh').write_text('''#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /opt/autolabor/ros/install/setup.bash
nav=/opt/autolabor/dual_host/releases/20260914_095005/install
source "$nav/setup.bash"
export CMAKE_PREFIX_PATH="/tmp/overlay:$nav:/opt/autolabor/ros/install:/opt/ros/noetic"
export ROS_PACKAGE_PATH="/tmp/overlay/share:$nav/share:/opt/autolabor/ros/install/share:/opt/ros/noetic/share"
export PYTHONPATH="/tmp/overlay/lib/python3/dist-packages:$nav/lib/python3/dist-packages:/opt/autolabor/ros/install/lib/python3/dist-packages:/opt/ros/noetic/lib/python3/dist-packages:/usr/lib/python3/dist-packages"
export LD_LIBRARY_PATH="/tmp/overlay/lib:$nav/lib:/opt/autolabor/ros/install/lib:/opt/ros/noetic/lib:/usr/local/lib"
python3 -c 'import ctypes;ctypes.CDLL("/tmp/overlay/lib/libigo_local_planner.so");from igo_local_planner.cfg import IGOConfig;print("IGO board ABI/config: OK")'
/tmp/igo_scenarios /tmp/results > /tmp/results/core_scenarios.jsonl
exec roslaunch -p 11524 /tmp/overlay/share/igo_local_planner/test/simulation.launch output:=/tmp/results
''')
    (payload/'namespace.sh').write_text('''#!/bin/bash
set -euo pipefail
run_dir="$1"
[[ "$run_dir" == /map/conbine_navigation/igo-sim-* ]] || exit 2
base=/map/autolabor_runtime/rootfs
navigation=/map/robot_j6m_navigation_20260907/rootfs/opt/autolabor/dual_host
mount --make-rprivate /
ip link set lo up
mount --bind "$base" "$base"
mount -o remount,bind,ro "$base"
mount --bind "$run_dir" "$base/tmp"
mount --bind "$navigation" "$base/opt/autolabor/dual_host"
mount -o remount,bind,ro "$base/opt/autolabor/dual_host"
mount -t tmpfs -o size=16m,mode=755 tmpfs "$base/dev"
for spec in 'null 1 3' 'zero 1 5' 'random 1 8' 'urandom 1 9'; do
  read -r device major minor <<<"$spec"
  mknod -m 666 "$base/dev/$device" c "$major" "$minor"
done
mkdir -m 1777 "$base/dev/shm"
mount -t proc proc "$base/proc"
mount --bind "$run_dir/hosts" "$base/etc/hosts"
exec chroot "$base" /usr/bin/env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \\
  LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 ROS_HOME=/tmp/ros-home ROS_LOG_DIR=/tmp/logs \\
  ROS_MASTER_URI=http://127.0.0.1:11524 ROS_IP=127.0.0.1 IGO_ISOLATED_SIMULATION=1 \\
  /bin/bash /tmp/inner.sh
''')
    archive = work/'payload.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for item in payload.iterdir():
            tar.add(item, arcname=item.name)
    remote = '/map/conbine_navigation/igo-sim-'+stamp
    subprocess.run(SSH+['mkdir', '-p', remote], check=True)
    with archive.open('rb') as stream:
        subprocess.run(SSH+['tar', '-xzf', '-', '-C', remote], stdin=stream, check=True)
    report = WS/'validation/igo_20261107/j6m_ros'
    report.mkdir(parents=True, exist_ok=True)
    (report/'deployment.json').write_text(json.dumps({'remote': remote, 'isolated_network': True,
                                                     'hardware_motion': False}, indent=2)+'\n')
    with (report/'run.log').open('w') as log:
        completed = subprocess.run(SSH+['unshare', '--mount', '--net', '--pid', '--fork',
                                       '--kill-child=SIGTERM', 'bash', remote+'/namespace.sh', remote],
                                   stdout=log, stderr=subprocess.STDOUT, timeout=240)
    archive_result = subprocess.run(SSH+['tar', '-czf', '-', '-C', remote+'/results', '.'],
                                    check=True, capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(archive_result), mode='r:gz') as tar:
        for item in tar.getmembers():
            if item.name.startswith('/') or '..' in Path(item.name).parts or item.issym() or item.islnk():
                raise RuntimeError('Unexpected test artifact')
        tar.extractall(report)
    result = json.loads((report/'ros_simulation.json').read_text())
    if result['errors'] or len(result['results']) != 3:
        raise RuntimeError(result['errors'])
    print(json.dumps({'board': remote, 'results': result['results'],
                      'roslaunch_exit': completed.returncode}, indent=2))


if __name__ == '__main__':
    main()
