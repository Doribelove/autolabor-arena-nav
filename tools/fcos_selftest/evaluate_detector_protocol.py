#!/usr/bin/env python3
"""Score labeled validation images through the real JPEG94/BPU view protocol."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.image_detector import SelftestFcosViewsDetector


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--profile',type=Path,required=True)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--split',choices=['val','vehicle_val'],required=True)
    parser.add_argument('--maximum-long-side',type=int,default=1920)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    if args.maximum_long_side<=0:raise ValueError('Expected a positive camera-like maximum long side')
    annotation=args.data/('instances_'+args.split+'.json');doc=json.loads(annotation.read_bytes())
    profile=json.loads(args.profile.read_bytes())
    if profile['active_model']!='trained_selftest6':raise ValueError('Expected a learned six-way FCOS candidate')
    diagnostic=copy.deepcopy(profile);diagnostic['confidence']=.05;diagnostic.pop('class_confidence_thresholds',None)
    diagnostic['deployment_stage']='offline_validation_protocol_raw_scores'
    diagnostic_path=out/'diagnostic_profile.json';write(diagnostic_path,diagnostic)
    cv2.setNumThreads(1);engine=SelftestFcosViewsDetector(log_path=out/'worker.log',profile_path=diagnostic_path)
    predictions=[];trace=[];started=time.monotonic();cameras=['front','left','right','rear']
    try:
        for first in range(0,len(doc['images']),4):
            rows=doc['images'][first:first+4];views={};records=[]
            for camera,row in zip(cameras,rows):
                path=args.data/row['file_name'];digest=sha(path);image=cv2.imread(str(path))
                if image is None or image.shape[:2]!=(row['height'],row['width']):raise ValueError('Validation image geometry changed')
                cap=args.maximum_long_side
                while True:
                    scale=min(1.,cap/max(image.shape[:2]));width=max(1,round(row['width']*scale));height=max(1,round(row['height']*scale))
                    resized=cv2.resize(image,(width,height),interpolation=cv2.INTER_AREA)if scale<1 else image
                    ok,encoded=cv2.imencode('.jpg',resized,[cv2.IMWRITE_JPEG_QUALITY,94])
                    if not ok:raise ValueError('JPEG94 encoding failed')
                    if len(encoded)<=2*1024*1024:break
                    next_cap=max(1,round(cap*.85))
                    if next_cap==cap:raise ValueError('Validation source cannot fit the existing camera JPEG limit')
                    cap=next_cap
                views[camera]=resized
                records.append(dict(file_name=row['file_name'],source_sha256=digest,camera_channel=camera,
                    original_size=[row['width'],row['height']],protocol_size=[width,height],
                    jpeg94_sha256=hashlib.sha256(encoded.tobytes()).hexdigest(),jpeg_bytes=len(encoded)))
            actual,timing=engine.predict_views(views,source_id='validation-'+args.split+'-'+str(first))
            for camera,row,record in zip(cameras,rows,records):
                width,height=record['protocol_size'];values=[]
                for detection in actual[camera]:
                    x,y,right,bottom=detection['bbox']
                    values.append(dict(class_id=detection['class_id'],class_name=detection['class_name'],
                        is_trash=detection['class_id']!=5,confidence=detection['confidence'],
                        bbox_original=[x*row['width']/width,y*row['height']/height,
                                       right*row['width']/width,bottom*row['height']/height]))
                predictions.append(values);trace.append(dict(record,timing=timing[camera]))
            if first%20==0:print(json.dumps(dict(images=min(first+4,len(doc['images'])),total=len(doc['images']))),flush=True)
        write(out/'predictions.json',predictions)
        with(out/'coco.log').open('w')as log:
            subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/audit_operating_points.py'),
                '--annotations',str(annotation),'--predictions',str(out/'predictions.json'),'--output',str(out/'coco.json')],
                check=True,stdout=log,stderr=subprocess.STDOUT)
        report=dict(status='completed_actual_bpu_protocol_validation',images=len(predictions),model_sha256=engine.model_sha256,
            checkpoint_sha256=engine.checkpoint_sha256,profile_sha256=sha(args.profile),annotation_sha256=sha(annotation),
            data_manifest_sha256=sha(args.data/'manifest.json'),predictions_sha256=sha(out/'predictions.json'),
            actual_metadata=engine.metadata,trace=trace,elapsed_s=time.monotonic()-started,
            source_sha256=sha(__file__),runtime_source_sha256=sha(ROOT/'distribution/j6m_bpu_navigation/surround/image_detector.py'),
            scope='Labeled validation through real host JPEG94 encoding/SSH/CPU NV12 prep/one resident J6M BPU model. Long side capped at1920 to fit camera protocol; boxes mapped back to original GT coordinates. Batch camera names are transport channels for independent photos, not exposure-synchronized camera observations. No final tests/live capture/TF/map/vehicle operation.')
        write(out/'comparison.json',report);print(json.dumps(dict(status=report['status'],images=report['images'],model_sha256=engine.model_sha256)),flush=True)
    finally:engine.shutdown()


if __name__=='__main__':main()
