#!/usr/bin/env python3
"""Validation diagnosis: suppress only focus-class duplicate labels.

A high-confidence nonfocus box may duplicate a paper/cigarette prediction.
Unlike cross-class NMS, this rule never removes the other four classes. This
is a fixed offline ablation, not an active navigation/detection policy.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
from train_native import Samples, metrics, overlap, CLASSES


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--evaluation',type=Path,required=True)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--nonfocus-confidence',type=float,default=.8)
    parser.add_argument('--iou',type=float,default=.6)
    args=parser.parse_args()
    if not 0<args.nonfocus_confidence<1 or not 0<args.iou<1:
        raise ValueError('Invalid overlap recipe')
    report_path=args.evaluation/'comparison.json'
    source=json.loads(report_path.read_text())
    if source['annotations_sha256']!=sha(args.data/'instances_val.json') or source['data_manifest_sha256']!=sha(args.data/'manifest.json'):
        raise ValueError('Use the exact fixed-validation source dataset')
    data=Samples(args.data,'val')
    for row,trace in zip(data.rows,source['trace']):
        if row['file_name']!=trace['file_name'] or sha(args.data/row['file_name'])!=trace['image_sha256']:
            raise ValueError('Validation source pixels changed')
    if len(source['trace'])!=len(data):
        raise ValueError('Source trace length differs')
    predictions=json.loads((args.evaluation/'predictions.json').read_text())
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    (output/'source.py').write_bytes(Path(__file__).read_bytes())
    reports={}
    suppressed={}
    for mode in ['full','tiled']:
        filtered=[]
        events=[]
        if len(predictions[mode])!=len(data):
            raise ValueError('Prediction count differs')
        for index,rows in enumerate(predictions[mode]):
            known=[row for row in rows if row['class_id']>=2 and row['confidence']>=args.nonfocus_confidence]
            boxes=np.array([row['bbox_original']for row in known]).reshape(-1,4)
            kept=[]
            for row in rows:
                if row['class_id']not in [0,1] or not known:
                    kept.append(row)
                    continue
                ious=overlap(np.array(row['bbox_original']),boxes)
                j=int(ious.argmax())
                if ious[j]>=args.iou:
                    events.append(dict(file_name=data.rows[index]['file_name'],prediction=row,
                        conflicting_nonfocus=known[j],iou=float(ious[j])))
                else:
                    kept.append(row)
            if [row for row in kept if row['class_id']>=2]!=[row for row in rows if row['class_id']>=2]:
                raise ValueError('Nonfocus outputs changed')
            filtered.append(kept)
        (output/('filtered_'+mode+'.json')).write_text(json.dumps(filtered))
        reports[mode]=dict(original=metrics(data,predictions[mode]),filtered=metrics(data,filtered),
            suppressed_counts={label:sum(e['prediction']['class_id']==i for e in events)for i,label in enumerate(CLASSES[:2])})
        suppressed[mode]=events
        print(json.dumps(dict(mode=mode,suppressed=reports[mode]['suppressed_counts'],
            filtered_ap50={c:v['ap50']for c,v in reports[mode]['filtered']['per_class'].items()})),flush=True)
    report=dict(results=reports,source_evaluation_sha256=sha(report_path),source_predictions_sha256=sha(args.evaluation/'predictions.json'),
        data_manifest_sha256=sha(args.data/'manifest.json'),annotations_sha256=sha(args.data/'instances_val.json'),
        parameters=dict(nonfocus_confidence=args.nonfocus_confidence,iou=args.iou),source_sha256=sha(__file__),
        scope='Fixed validation; only paper/cigarette boxes overlapping confident other-class boxes are removed. Other four classes unchanged, no score edits/new detections. No final-test evaluation or runtime activation.')
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    (output/'suppressed.json').write_text(json.dumps(suppressed,indent=2))


if __name__=='__main__':
    main()
