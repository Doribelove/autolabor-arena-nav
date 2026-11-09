#!/usr/bin/env python3
"""Mine train-only predicted ROI boxes matched to unchanged author task GT."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import torch

from native_center_aux import CenterAuxHead, decode_auxiliary
from train_native import ROOT, overlap

WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--data',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic()
    torch.set_num_threads(2);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
    data=args.data.resolve();manifest=json.loads((data/'manifest.json').read_bytes())
    if not manifest['training_eligible']or(data/'REVOCATION.json').exists():raise ValueError('Finalized clean training data required')
    for name,digest in manifest['preserved_split_sha256'].items():
        if sha(data/name)!=digest:raise ValueError('Protected split changed')
    doc=json.loads((data/'instances_train.json').read_bytes());images={r['id']:r for r in doc['images']};by_name={r['file_name']:r for r in doc['images']};annotations={}
    for a in doc['annotations']:
        row=images[a['image_id']];category=a['category_id']-1
        if category not in row['supervised_classes']or not 0<=category<6:raise ValueError('Explicit six-way training GT required')
        x,y,w,h=a['bbox'];annotations.setdefault(row['file_name'],[]).append(dict(box=[x,y,x+w,y+h],target=category,annotation_id=a['id']))
    cache=WORK/'center_aux_feature_cache';meta=json.loads((cache/'manifest.json').read_bytes())
    if meta['status']!='complete'or sha(cache/'index.jsonl')!=meta['index_sha256']:raise ValueError('Actual frozen training feature cache changed')
    records=[json.loads(s)for s in(cache/'index.jsonl').read_text().splitlines()];records=[r for r in records if r['split']=='train']
    head_path=WORK/'train_center_aux_giou/best.pt';proof=json.loads((WORK/'ptq_trained_center1280/job.json').read_bytes())
    if sha(head_path)!=proof['proof']['auxiliary_checkpoint_sha256']or meta['checkpoint']['sha256']!=proof['proof']['base_checkpoint_sha256']:
        raise ValueError('Original actual trained center/base weights differ')
    head=CenterAuxHead().cuda().eval();head.load_state_dict(torch.load(str(head_path),map_location='cpu')['state_dict'],strict=True)
    selected=[];trace=[];matched=0;classes={str(i):0 for i in range(6)}
    for index,row in enumerate(records):
        if row['file_name']not in by_name or sha(data/row['file_name'])!=row['image_sha256']:
            raise ValueError('Cached training source is not an unchanged latest training image')
        path=cache/row['feature_file']
        if sha(path)!=row['feature_sha256']:raise ValueError('Actual cached training feature changed')
        saved=np.load(path)
        output=[value.cpu()for value in head(torch.from_numpy(saved['low'])[None].cuda().float(),torch.from_numpy(saved['high'])[None].cuda().float())]
        proposals=decode_auxiliary(output,row['scale'],row['valid_size'],row['original_size'])
        gt=annotations.get(row['file_name'],[]);candidates={}
        for proposal in proposals:
            if not gt:continue
            ious=overlap(np.asarray(proposal['bbox_original']),np.asarray([a['box']for a in gt]));order=np.argsort(-ious,kind='stable');owner=int(order[0])
            if ious[owner]<.5:continue
            if any(gt[int(j)]['target']!=gt[owner]['target']and ious[int(j)]>=ious[owner]-.1 for j in order[1:]):continue
            candidates.setdefault(owner,[]).append(dict(proposal=proposal,iou=float(ious[owner])))
        for owner,values in candidates.items():
            annotation=gt[owner];best=max(values,key=lambda v:v['proposal']['confidence'])
            chosen=[best]
            for candidate in sorted(values,key=lambda v:(v['iou'],-v['proposal']['confidence'])):
                if overlap(np.asarray(candidate['proposal']['bbox_original']),np.asarray([best['proposal']['bbox_original']]))[0]<.95:
                    chosen.append(candidate);break
            for value in chosen:
                target=annotation['target'];classes[str(target)]+=1;proposal=value['proposal']
                selected.append(dict(file_name=row['file_name'],width=by_name[row['file_name']]['width'],height=by_name[row['file_name']]['height'],
                    box=proposal['bbox_original'],context=1.4,target=target,source=row['source'],group=row['group'],annotation_id=annotation['annotation_id'],
                    gt_box=annotation['box'],split='train',image_sha256=row['image_sha256'],
                    role='train_matched_prediction',matched_gt_iou=value['iou'],proposal_score=proposal['confidence'],
                    provenance='Actual selected center head on original FP16-stored train backbone features. ROI label comes only from matched original GT, never predicted class.'))
            matched+=1
        trace.append(dict(file_name=row['file_name'],feature_sha256=row['feature_sha256'],proposals=len(proposals),matched_objects=len(candidates)))
        if index%100==0:print(json.dumps(dict(image=index,total=len(records),matched_objects=matched,crops=len(selected),elapsed_s=time.monotonic()-started)),flush=True)
    (out/'rows.json').write_text(json.dumps(selected,indent=2))
    result=dict(status='complete',training_images=len(records),matched_objects=matched,additional_crops=len(selected),per_class_crops=classes,
        data_manifest_sha256=sha(data/'manifest.json'),training_annotations_sha256=sha(data/'instances_train.json'),rows_sha256=sha(out/'rows.json'),
        center_checkpoint_sha256=sha(head_path),source_cache_manifest_sha256=sha(cache/'manifest.json'),trace=trace,
        rule='Train only, IoU>=.5 to explicit GT, reject overlapping different-class ambiguity. Max2 distinct predicted boxes/GT: highest score and lowest IoU. Context1.4 equals deployed crop; no detection labels or protected split files edited.',
        scope='Additional classification training crops from actual predictions; not new detection GT, independent labels, validation/test fitting or a recall metric.',elapsed_s=time.monotonic()-started,source_sha256=sha(__file__))
    (out/'manifest.json').write_text(json.dumps(result,indent=2));(out/'source.py').write_bytes(Path(__file__).read_bytes());print(json.dumps({k:v for k,v in result.items()if k!='trace'}),flush=True)


if __name__=='__main__':main()
