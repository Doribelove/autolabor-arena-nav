#!/usr/bin/env python3
"""Freeze SALSA image groups and review only the proposed training annotations."""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image,ImageDraw

from prepare_focus import hashes


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True)
    p.add_argument('--base-data',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--paper-review-with-plan',type=Path,help='Audit broad Paper boxes on training-only candidates while excluding the frozen cigarette holdouts')
    args=p.parse_args();category=8 if args.paper_review_with_plan else 0
    manifest_name='download_paper_review.json'if args.paper_review_with_plan else'download_manifest.json'
    root=args.source.resolve();manifest=json.loads((root/manifest_name).read_text())
    if manifest['downloaded_images']!=manifest['selected_images']:raise ValueError('Source download incomplete')
    rows=sorted(manifest['files'],key=lambda v:v['image_id']);base=[]
    for split in ['train','val','test','external_val','external_test']:
        document=json.loads((args.base_data/('instances_'+split+'.json')).read_text())
        for row in document['images']:
            path=args.base_data/row['file_name'];ph,dh=hashes(path)
            base.append(dict(file_name=row['file_name'],split=split,ph=ph,dh=dh))
    if args.paper_review_with_plan:
        frozen=json.loads(args.paper_review_with_plan.read_text())
        for row in frozen['rows']:
            if row['proposed_split']=='train':continue
            ph,dh=hashes(root/'images'/row['file_name'])
            base.append(dict(file_name=row['file_name'],split='salsa_'+row['proposed_split'],ph=ph,dh=dh))
    bp=np.array([v['ph']for v in base]);bd=np.array([v['dh']for v in base]);values=[]
    for row in rows:
        path=root/'images'/row['file_name']
        if hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('Source image changed')
        ph,dh=hashes(path);values.append((ph,dh))
        matched=np.flatnonzero((np.unpackbits(ph^bp,axis=1).sum(1)<=4)&(np.unpackbits(dh^bd,axis=1).sum(1)<=4))
        row['base_near_duplicates']=[{k:base[i][k]for k in ['file_name','split']}for i in matched]
    parents=list(range(len(rows)))
    def find(index):
        while parents[index]!=index:parents[index]=parents[parents[index]];index=parents[index]
        return index
    for i,(ph,dh)in enumerate(values):
        for k in range(i):
            if (np.unpackbits(ph^values[k][0]).sum()<=4 and np.unpackbits(dh^values[k][1]).sum()<=4):parents[find(i)]=find(k)
    components=collections.defaultdict(list)
    for i in range(len(rows)):components[find(i)].append(i)
    for indices in components.values():
        identity='salsa_'+str(min(rows[i]['image_id']for i in indices))
        bucket=int(hashlib.sha256(('20261108_'+identity).encode()).hexdigest()[:8],16)%100
        split='train'if args.paper_review_with_plan else'val'if bucket<15 else'test'if bucket<30 else'train'
        # Reject the complete connected group if any member overlaps old data.
        excluded=any(rows[i]['base_near_duplicates']for i in indices)
        for i in indices:
            rows[i].update(group=identity,proposed_split='excluded'if excluded else split,training_eligible=False)
            for ann in rows[i]['annotations']:
                if ann['category_id']!=category:continue
                x,y,w,h=ann['bbox']
                if not np.isfinite([x,y,w,h]).all()or not (w>0 and h>0 and x>=0 and y>=0 and x+w<=rows[i]['width']+.01 and y+h<=rows[i]['height']+.01):
                    raise ValueError('Invalid source focus box')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    object_key='paper_objects'if args.paper_review_with_plan else'cigarette_objects'
    plan=dict(source_manifest=str((root/manifest_name).resolve()),source_category=category,
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        source_manifest_sha256=hashlib.sha256((root/manifest_name).read_bytes()).hexdigest(),
        base_manifest_sha256=hashlib.sha256((args.base_data/'manifest.json').read_bytes()).hexdigest(),
        grouping='Connected components of pHash<=4 and dHash<=4; same component has one split. Any overlap with existing data excludes the whole component.',
        split_method='Paper training candidates only; frozen cigarette holdouts and their near duplicates excluded.'if args.paper_review_with_plan else'Fixed SHA256 group bucket: 15% validation, 15% test, 70% train. No new validation/test previews generated.',
        image_counts=dict(collections.Counter(r['proposed_split']for r in rows)),
        rows=rows,training_eligible=False,
        caveat='Image hashing does not establish independent physical scenes/objects; location/time grouping is unavailable. Broad Paper/Plastic source classes are not mapped.')
    plan[object_key]=dict(collections.Counter(r['proposed_split']for r in rows for a in r['annotations']if a['category_id']==category))
    (out/'split_plan.json').write_text(json.dumps(plan,indent=2))
    crops=[]
    for row in rows:
        if row['proposed_split']!='train':continue
        for ann in row['annotations']:
            if ann['category_id']==category:crops.append((row,ann))
    for start in range(0,len(crops),24):
        canvas=Image.new('RGB',(1200,300*4),(245,245,245));text=ImageDraw.Draw(canvas)
        for index,(row,ann)in enumerate(crops[start:start+24]):
            image=Image.open(root/'images'/row['file_name']).convert('RGB');x,y,w,h=ann['bbox'];pad=max(w,h)*.6+12
            lo=(max(0,int(x-pad)),max(0,int(y-pad)));hi=(min(image.width,int(x+w+pad)),min(image.height,int(y+h+pad)))
            crop=image.crop((*lo,*hi));draw=ImageDraw.Draw(crop);draw.rectangle((x-lo[0],y-lo[1],x+w-lo[0],y+h-lo[1]),outline='red',width=2)
            crop.thumbnail((195,265));at=(index%6*200,index//6*300)
            canvas.paste(crop,(at[0],at[1]+28));text.text((at[0]+3,at[1]+5),str(row['image_id'])+'/'+str(ann['id']),fill='black')
        canvas.save(out/('training_boxes_%03d.jpg'%(start//24)))
    print(json.dumps({k:plan[k]for k in ['image_counts',object_key,'training_eligible']}),flush=True)


if __name__=='__main__':main()
