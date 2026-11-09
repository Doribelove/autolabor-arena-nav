#!/usr/bin/env python3
"""Extract IGO inputs from bags without ROS publishers or a ROS master.

Full costmap messages supply coherent snapshots; updates are retained in the
minimal bag but not independently treated as full grids. A recorded global
path is a frozen test reference, not proof that a historical goal stayed active.
"""
import argparse
import bisect
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
import rosbag
import rospy
import tf2_py

TOPICS = ('/tf', '/tf_static', '/odom',
          '/move_base/local_costmap/costmap', '/move_base/local_costmap/costmap_updates',
          '/move_base/CoverageGlobalPlanner_navfn/plan',
          '/move_base/IGOLocalPlannerROS/parameter_updates',
          '/move_base/TebLocalPlannerROS/parameter_updates')
FRAMES = {'map', 'camera_init', 'body', 'base_link', 'odom'}


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def identity(path):
    s = path.stat()
    return dict(path=str(path.resolve()), size=s.st_size, mtime_ns=s.st_mtime_ns,
                inode=s.st_ino, device=s.st_dev)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bags', type=Path, nargs='+', required=True)
    parser.add_argument('--parameters', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=True)
    if (out/'igo_inputs.bag').exists():
        raise ValueError('Use a new output directory; existing extracts are preserved')
    before = [identity(p) for p in args.bags]
    counts = Counter(); maps, paths, odoms = [], [], []
    transforms = tf2_py.BufferCore(rospy.Duration(3600))
    with rosbag.Bag(str(out/'igo_inputs.bag'), 'w') as dst:
        for filename in args.bags:
            with rosbag.Bag(str(filename)) as src:
                # A nonempty allowlist is essential: rosbag topics=[] reads ALL.
                for topic, msg, receipt in src.read_messages(topics=list(TOPICS)):
                    if topic in ('/tf', '/tf_static'):
                        msg.transforms = [t for t in msg.transforms if
                            t.header.frame_id.lstrip('/') in FRAMES and t.child_frame_id.lstrip('/') in FRAMES]
                        if not msg.transforms:
                            continue
                        for t in msg.transforms:
                            if topic == '/tf_static':
                                transforms.set_transform_static(t, 'recorded_bag')
                            else:
                                transforms.set_transform(t, 'recorded_bag')
                    dst.write(topic, msg, receipt); counts[topic] += 1
                    if topic == '/odom': odoms.append((msg.header.stamp.to_sec(), msg))
                    elif topic.endswith('/costmap'): maps.append((msg.header.stamp.to_sec(), msg))
                    elif topic.endswith('/plan') and msg.poses: paths.append((receipt.to_sec(), msg))
    assert before == [identity(p) for p in args.bags], 'Source bags changed during read'
    params = json.loads(args.parameters.read_text())['move_base']
    selected = {k: params[k] for k in ('local_costmap', 'TebLocalPlannerROS', 'IGOLocalPlannerROS') if k in params}
    (out/'parameters.json').write_text(json.dumps(selected, indent=2)+'\n')
    odoms.sort(key=lambda v: v[0]); paths.sort(key=lambda v: v[0]); maps.sort(key=lambda v: v[0])
    odom_times = [v[0] for v in odoms]; path_times = [v[0] for v in paths]
    snapshots, rejected = [], []
    for index, (stamp, grid) in enumerate(maps):
        try:
            oi = bisect.bisect_right(odom_times, stamp)-1
            pi = bisect.bisect_right(path_times, stamp)-1
            if oi < 0 or pi < 0: raise ValueError('no preceding wheel twist or recorded global reference')
            ot, odom = odoms[oi]; pt, path = paths[pi]
            if stamp-ot > .3: raise ValueError('wheel twist older than 0.3 s')
            if grid.header.frame_id != 'map' or path.header.frame_id != 'map':
                raise ValueError('this recorded-input adapter expects map-frame grid and reference')
            t = transforms.lookup_transform_core('map', 'base_link', grid.header.stamp)
            q = t.transform.rotation; pos = t.transform.translation
            robot = [pos.x, pos.y, yaw(q), odom.twist.twist.linear.x, odom.twist.twist.angular.z]
            reference = [[p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)] for p in path.poses]
            file = 'snapshot_%03d.npz'%index
            np.savez_compressed(out/file, occupancy=np.asarray(grid.data, dtype=np.int16).reshape(
                grid.info.height, grid.info.width), robot=np.asarray(robot), reference=np.asarray(reference),
                grid_geometry=np.array([grid.info.resolution, grid.info.origin.position.x, grid.info.origin.position.y]))
            snapshots.append(dict(file=file, stamp=stamp, twist_age_s=stamp-ot, reference_age_s=stamp-pt,
                                  width=grid.info.width, height=grid.info.height, robot=robot))
        except Exception as e:
            rejected.append(dict(stamp=stamp, reason=str(e)))
    report = dict(sources=before, topics=dict(counts), snapshots=snapshots, rejected=rejected,
                  bytes=(out/'igo_inputs.bag').stat().st_size, original_bags_unchanged=True,
                  published_to_ros=False, control_commands_included=False,
                  note='Input/TF validation only, not closed-loop navigation. Recorded Navfn path is a frozen reference; action-goal continuity is not recorded. OccupancyGrid is a lossy encoding of costmap costs.')
    (out/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(dict(topics=dict(counts), snapshots=len(snapshots), rejected=len(rejected), bytes=report['bytes'])))
    if not snapshots: raise RuntimeError('No coherent IGO input snapshots; see report.json')


if __name__ == '__main__':
    main()
