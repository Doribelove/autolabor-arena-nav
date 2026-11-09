#!/usr/bin/env python3
"""Official COCO bbox metrics and validation-only class threshold selection.

Partial-label sources are evaluated only for the classes they actually label.
No source labels or dataset split files are changed.
"""
import argparse
import contextlib
import hashlib
import io
import json
from pathlib import Path

import numpy as np
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval


def operating_points(ranked,total,pmin,rmin):
    ranked.sort(key=lambda r:-r[0]);tp=fp=0;points=[]
    for i,(score,matched)in enumerate(ranked):
        tp+=int(matched);fp+=int(not matched)
        if i+1<len(ranked)and ranked[i+1][0]==score:continue
        points.append(dict(threshold=score,tp=tp,fp=fp,precision=tp/max(tp+fp,1),recall=tp/max(total,1)))
    valid=[p for p in points if p['precision']>=pmin and p['recall']>=rmin]
    high_precision=[p for p in points if p['precision']>=pmin]
    high_recall=[p for p in points if p['recall']>=rmin]
    return dict(target_met=bool(valid),selected=max(valid,key=lambda p:(p['recall'],p['precision'],p['threshold']))if valid else None,
        best_recall_at_required_precision=max(high_precision,key=lambda p:p['recall'])if high_precision else None,
        best_precision_at_required_recall=max(high_recall,key=lambda p:p['precision'])if high_recall else None,
        best_f1=max(points,key=lambda p:2*p['precision']*p['recall']/max(1e-12,p['precision']+p['recall']))if points else None)


def main():
    p=argparse.ArgumentParser();p.add_argument('--annotations',type=Path,required=True)
    p.add_argument('--predictions',type=Path,required=True);p.add_argument('--mode',choices=['full','tiled'],default='full')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--precision',type=float,default=.85);p.add_argument('--recall',type=float,default=.75)
    args=p.parse_args()
    # This command chooses thresholds. Final-test scoring must consume these
    # locked values through a separate evaluator rather than run this selection.
    if 'test' in args.annotations.name.lower():raise ValueError('Threshold selection is validation-only')
    original=args.annotations.read_bytes();doc=json.loads(original);prediction_document=json.loads(args.predictions.read_text())
    if isinstance(prediction_document,list):pred=prediction_document;prediction_format='flat_list'
    elif 'predictions'in prediction_document:pred=prediction_document['predictions'];prediction_format='board_evaluation_predictions'
    else:pred=prediction_document[args.mode];prediction_format=args.mode
    if len(doc['images'])!=len(pred):raise ValueError('Image/prediction count mismatch')
    doc.setdefault('info',{});results={}
    with contextlib.redirect_stdout(io.StringIO()):
        gt=COCO();gt.dataset=doc;gt.createIndex()
        for category in doc['categories']:
            c=category['id']-1;known=[(im,ps)for im,ps in zip(doc['images'],pred)if c in im['supervised_classes']]
            ids=[im['id']for im,_ in known];boxes=[]
            for im,ps in known:
                for row in ps:
                    if row['class_id']!=c:continue
                    x,y,X,Y=row['bbox_original'];boxes.append(dict(image_id=im['id'],category_id=c+1,bbox=[x,y,X-x,Y-y],score=row['confidence']))
            if boxes:dt=gt.loadRes(boxes)
            else:
                dt=COCO();dt.dataset=dict(images=doc['images'],categories=doc['categories'],annotations=[]);dt.createIndex()
            evaluation=COCOeval(gt,dt,'bbox');evaluation.params.imgIds=ids;evaluation.params.catIds=[c+1]
            evaluation.evaluate();evaluation.accumulate()
            precision=evaluation.eval['precision'];ap50=precision[0,:,0,0,-1];allap=precision[:,:,0,0,-1]
            ranked=[];total=sum(1 for a in doc['annotations']if a['image_id']in ids and a['category_id']==c+1 and not a.get('iscrowd',0))
            for im in evaluation.evalImgs:
                if im is None or im['aRng']!=evaluation.params.areaRng[0]:continue
                ranked.extend((float(s),bool(m))for s,m,ignore in zip(im['dtScores'],im['dtMatches'][0],im['dtIgnore'][0])if not ignore)
            results[category['name']]=dict(objects=total,images=len(known),coco_ap50=float(ap50[ap50>=0].mean())if total else None,
                coco_ap50_95=float(allap[allap>=0].mean())if total else None,
                operating=operating_points(ranked,total,args.precision,args.recall)if total else None)
    report=dict(engine='pycocotools COCOeval bbox, IoU=0.50 for operating points, maxDet=100',mode=args.mode,prediction_format=prediction_format,
        annotation_sha256=hashlib.sha256(original).hexdigest(),prediction_sha256=hashlib.sha256(args.predictions.read_bytes()).hexdigest(),
        precision_target=args.precision,recall_target=args.recall,per_class=results,
        partial_label_rule='Only images whose supervised_classes contains the evaluated class.',thresholds_selected_on='validation')
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
