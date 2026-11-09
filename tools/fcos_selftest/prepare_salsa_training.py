#!/usr/bin/env python3
"""Append reviewed SALSA training labels and paper hard negatives to v5 data."""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True)
    p.add_argument('--base-data',type=Path,required=True);p.add_argument('--cigarette-review',type=Path,required=True)
    p.add_argument('--paper-review',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    source=args.source.resolve();base=args.base_data.resolve();selected={};lineage=[]
    for kind,directory in [('cigarette',args.cigarette_review),('paper',args.paper_review)]:
        plan_path=directory/'split_plan.json';review_path=directory/'training_review.json'
        plan=json.loads(plan_path.read_text());review=json.loads(review_path.read_text())
        if review['source_plan_sha256']!=sha(plan_path)or plan['base_manifest_sha256']!=sha(base/'manifest.json'):
            raise ValueError('Review/source data identity mismatch')
        source_manifest=Path(plan['source_manifest'])
        if sha(source_manifest)!=plan['source_manifest_sha256']:raise ValueError('Downloaded source manifest changed')
        rows={r['image_id']:r for r in plan['rows']}
        for decision in review['decisions']:
            row=rows[decision['image_id']]
            if not decision['decision'].startswith('accept'):continue
            if row['proposed_split']!='train'or row['sha256']!=decision['sha256']:
                raise ValueError('Reviewed training identity/split differs')
            if row['exif_orientation']!=1:raise ValueError('Explicit orientation normalization required')
            item=selected.setdefault(row['image_id'],dict(row=row,supervised=set(),boxes={}))
            if item['row']['sha256']!=row['sha256']:raise ValueError('Conflicting source pixels')
            cls=0 if kind=='cigarette'else 1;category=0 if kind=='cigarette'else 8
            item['supervised'].add(cls)
            accepted=set(decision['annotation_ids']if kind=='cigarette'else decision['positive_annotation_ids'])
            known={a['id']:a for a in row['annotations']if a['category_id']==category}
            if not accepted<=set(known):raise ValueError('Unknown reviewed source annotation')
            for identity in accepted:item['boxes'][identity]=(known[identity],cls)
        lineage.append(dict(kind=kind,plan=str(plan_path.resolve()),plan_sha256=sha(plan_path),review=str(review_path.resolve()),review_sha256=sha(review_path)))
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);(out/'images').mkdir();(out/'resized896').mkdir()
    train=json.loads((base/'instances_train.json').read_text());source_files={r['file_name']for r in train['images']}
    preserved={}
    for split in ['val','test','external_val','external_test']:
        name='instances_'+split+'.json';raw=(base/name).read_bytes();(out/name).write_bytes(raw);preserved[name]=sha(out/name)
        source_files.update(r['file_name']for r in json.loads(raw)['images'])
    for name in sorted(source_files):os.link(base/name,out/name)
    for path in (base/'resized896').glob('*.png'):os.link(path,out/'resized896'/path.name)
    next_image=max(r['id']for r in train['images'])+1;next_annotation=max(r['id']for r in train['annotations'])+1;added=[]
    for identity,item in sorted(selected.items()):
        row=item['row'];path=source/'images'/row['file_name']
        if sha(path)!=row['sha256']:raise ValueError('Source pixels changed after review')
        name='images/salsa_'+str(identity)+'.jpg';os.link(path,out/name)
        train['images'].append(dict(id=next_image,file_name=name,width=row['width'],height=row['height'],
            supervised_classes=sorted(item['supervised']),source='salsa',group=row['group']))
        for source_id,(annotation,cls)in sorted(item['boxes'].items()):
            x,y,w,h=annotation['bbox']
            train['annotations'].append(dict(id=next_annotation,image_id=next_image,category_id=cls+1,
                bbox=[x,y,w,h],area=w*h,iscrowd=0,source_annotation_id=source_id));next_annotation+=1
        added.append(dict(source_image_id=identity,file_name=name,sha256=row['sha256'],supervised_classes=sorted(item['supervised']),
            source_annotation_ids=sorted(item['boxes']),positive_classes=[cls for a,cls in item['boxes'].values()],
            source_license=row['license'],source_url=row['url']))
        next_image+=1
    (out/'instances_train.json').write_text(json.dumps(train))
    manifest=dict(training_eligible=True,base_data=str(base),base_manifest_sha256=sha(base/'manifest.json'),
        classes=[v['name']for v in train['categories']],total_train_images=len(train['images']),total_train_objects=len(train['annotations']),
        added_images=len(added),added_objects=dict(collections.Counter(c for r in added for c in r['positive_classes'])),
        added_negative_images=sum(not r['source_annotation_ids']for r in added),reviews=lineage,records=added,
        preserved_split_sha256=preserved,annotation_kind='Author-supplied boxes, filtered by Codex visual taxonomy review; not independently human-verified vehicle truth',
        label_scope='Conventional/hand-rolled cigarette remains; loose paper/receipt/wrapping. Paper containers/packs/signs are training negatives only where fully reviewed. Uncertain images excluded.',
        supervision='Only reviewed cigarette and/or paper source classes supervised; the other four classes remain unknown outside their positive annotations.',
        reserved_salsa_holdouts='Frozen in cigarette review plan, not included as task-specific evaluation labels pending separate taxonomy review.',
        script_sha256=sha(__file__))
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    print(json.dumps({k:manifest[k]for k in ['total_train_images','total_train_objects','added_images','added_objects','added_negative_images']}),flush=True)


if __name__=='__main__':main()
