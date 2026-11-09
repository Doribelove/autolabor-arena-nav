#!/usr/bin/env python3
"""Extract original, digest-checked camera JPEGs from saved visual bags.

Inventory only: these files have no ground-truth labels and must not be treated
as negative examples. No ROS master, sensor startup or motion is needed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct

import rosbag

ROOT=Path(__file__).resolve().parents[2]
SESSIONS={
    'indoor_spot':'/home/slam/Desktop/室内垃圾定点清扫包/visual/current',
    'outdoor_leaf':'/home/slam/Desktop/室外落叶清扫包/visual/current',
    'outdoor_water':'/home/slam/Desktop/室外积水清扫包/visual/current',
}


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=ROOT/'runtime/fcos_goal_20261108/vehicle_review')
    p.add_argument('--interval',type=float,default=20.);args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True);rows=[]
    for session,folder in SESSIONS.items():
        last=-float('inf');count=0
        for path in sorted(Path(folder).glob('visual_*.bag')):
            with rosbag.Bag(str(path))as bag:
                for _,message,stamp in bag.read_messages(topics=['/experiment/http/views']):
                    t=stamp.to_sec()
                    if t-last<args.interval:continue
                    packet=bytes(message.data);magic,n,body=struct.unpack('!4sII',packet[:12])
                    if magic!=b'MV01'or len(packet)!=12+n+body:raise ValueError('Invalid camera packet')
                    header=json.loads(packet[12:12+n]);cursor=12+n+header['ground_bytes']
                    for view in header['views']:
                        data=packet[cursor:cursor+view['bytes']];cursor+=view['bytes'];digest=hashlib.sha256(data).hexdigest()
                        if digest!=view['sha256']:raise ValueError('Camera JPEG digest mismatch')
                        name=f"{session}_{count:04d}_{view['camera']}.jpg";target=args.output/name
                        if not target.exists():target.write_bytes(data)
                        elif hashlib.sha256(target.read_bytes()).hexdigest()!=digest:raise ValueError('Existing sample changed')
                        rows.append(dict(file_name=name,session= session,group_id=session,camera=view['camera'],
                            stamp_recorded_s=t,source_bag=str(path.resolve()),source_packet_sha256=hashlib.sha256(packet).hexdigest(),
                            sha256=digest,size=view['size'],annotation_status='unlabeled',training_eligible=False))
                    if cursor!=len(packet):raise ValueError('Trailing camera bytes')
                    count+=1;last=t
        print(session,count,'synchronized sets',flush=True)
    (args.output/'inventory.json').write_text(json.dumps(dict(images=rows,annotation_status='unlabeled',
        split_rule='Keep complete capture sessions together. No random frame/camera split.',
        metric_ground_truth_available=False),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
