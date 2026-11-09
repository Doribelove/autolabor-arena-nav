#!/usr/bin/env python3
"""Measure sustained four-view FCOS protocol throughput using recorded views."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.image_detector import SelftestFcosViewsDetector


def distribution(values):
    return dict(median=float(np.median(values)),p95=float(np.percentile(values,95)),maximum=float(max(values)))


def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--warmup',type=int,default=3)
    args=p.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    inventory=ROOT/'runtime/fcos_goal_20261108/vehicle_review/inventory.json'
    rows=json.loads(inventory.read_text())['images'];groups=collections.defaultdict(list)
    for row in rows:
        if row['session']not in ['outdoor_leaf','outdoor_water']:continue
        groups[Path(row['file_name']).stem.rsplit('_',1)[0]].append(row)
    prepared=[]
    for identity,images in sorted(groups.items()):
        if {v['camera']for v in images}!={'front','left','right','rear'} or len(images)!=4:
            raise ValueError('Incomplete recorded four-view set')
        views={}
        for row in images:
            path=inventory.parent/row['file_name']
            if hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('Source image changed')
            views[row['camera']]=cv2.imread(str(path))
            if views[row['camera']]is None:raise ValueError('Invalid source image')
        prepared.append((identity,views,images))
    if not prepared:raise ValueError('No saved outdoor inputs')
    cv2.setNumThreads(1);engine=SelftestFcosViewsDetector(log_path=out/'worker.log',profile_path=args.profile)
    samples=[]
    try:
        for i in range(args.warmup):engine.predict_views(prepared[i%len(prepared)][1],source_id='warmup-'+str(i))
        for identity,views,images in prepared:
            started=time.monotonic();detections,timing=engine.predict_views(views,source_id='benchmark-'+identity)
            wall=(time.monotonic()-started)*1000
            samples.append(dict(identity=identity,host_call_ms=wall,roundtrip_ms=engine.last_roundtrip_ms,
                per_camera=timing,detection_counts={k:len(v)for k,v in detections.items()},
                detections=detections,
                source_images=[dict(file_name=v['file_name'],sha256=v['sha256'])for v in images]))
        host=[v['host_call_ms']for v in samples]
        result=dict(model_sha256=engine.model_sha256,checkpoint_sha256=engine.checkpoint_sha256,
            profile_sha256=hashlib.sha256(args.profile.read_bytes()).hexdigest(),actual_metadata=engine.metadata,
            groups=len(samples),warmup_groups=args.warmup,samples=samples,
            host_call_ms=distribution(host),roundtrip_ms=distribution([v['roundtrip_ms']for v in samples]),
            vendor_infer_ms=distribution([t['vendor_infer_ms']for v in samples for t in v['per_camera'].values()]),
            four_view_groups_per_s=1000*len(samples)/sum(host),
            scope='Sequential four-view navigation JPEG requests on recorded outdoor images, including host JPEG encoding and SSH transport. Worker CPU preprocessing concurrency is recorded in actual_metadata; BPU tasks are serialized. Source groups were not exposure-synchronized. No live capture, ROS, TF, map publishing or vehicle control; not capture-to-map latency.')
        (out/'benchmark.json').write_text(json.dumps(result,indent=2))
        print(json.dumps({k:result[k]for k in ['groups','host_call_ms','roundtrip_ms','vendor_infer_ms','four_view_groups_per_s']}),flush=True)
    finally:engine.shutdown()


if __name__=='__main__':main()
