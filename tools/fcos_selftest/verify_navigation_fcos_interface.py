#!/usr/bin/env python3
"""Exercise the production visual protocol with saved JPEGs; no ROS/cameras."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.image_detector import SelftestFcosViewsDetector


def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',type=Path);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    inventory=ROOT/'runtime/fcos_goal_20261108/vehicle_review/inventory.json';rows=json.loads(inventory.read_text())['images']
    selected=[r for r in rows if r['session']=='outdoor_leaf'and'_0000_'in r['file_name']]
    if len(selected)!=4:raise ValueError('Expected four saved views')
    images={}
    for row in selected:
        path=inventory.parent/row['file_name']
        if hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('Saved JPEG changed')
        images[row['camera']]=cv2.imread(str(path))
    engine=SelftestFcosViewsDetector(log_path=out/'worker.log',profile_path=args.profile)
    try:
        detections,timing=engine.predict_views(images,source_id='saved-four-view-interface-test')
        if set(detections)!=set(images):raise ValueError('Missing output views')
        for values in detections.values():
            for d in values:
                if engine.names[d['class_id']]!=d['class_name']:raise ValueError('Class mapping mismatch')
        if 'person'in engine.cleaning_classes:raise ValueError('Person must not be cleaning trash')
        result=dict(passed=True,model_sha256=engine.model_sha256,checkpoint_sha256=engine.checkpoint_sha256,
            metadata=engine.metadata,names=engine.names,cleaning_classes=sorted(engine.cleaning_classes),
            detections=detections,timing=timing,roundtrip_ms=engine.last_roundtrip_ms,
            source_images=[dict(file_name=r['file_name'],sha256=r['sha256'])for r in selected],
            scope='Actual J6M inference through the navigation image protocol on saved JPEGs. No cameras, ROS or vehicle commands; not accuracy or capture-to-map latency.')
        (out/'interface.json').write_text(json.dumps(result,indent=2));print(json.dumps(dict(passed=True,names=engine.names,roundtrip_ms=engine.last_roundtrip_ms)),flush=True)
    finally:engine.shutdown()


if __name__=='__main__':main()
