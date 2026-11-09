#!/usr/bin/env python3
"""Quarantine existing local material-paper labels for task-specific review.

Reads source trees only. Only train parents in four named source families
are considered; no local label is automatically accepted as paper scraps.
"""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path
import re

import numpy as np
from PIL import Image,ImageDraw

from audit_swim3_paper import transformed_hashes
from prepare_focus import hashes


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def family(stem):
    source,rest=stem.split('__',1)
    if source=='mend':
        match=re.match(r'video_(\d{8}_\d{6})_',rest)
        return source+':video:'+match.group(1) if match else source+':unknown'
    if source in ['gsaind','gsaout']:
        return source+':sequence:'+rest.split('_')[0]
    if source=='hd10k':
        match=re.match(r'hd10k_scene_(\d+_\d{4}-\d+-\d+-\d+-\d+-\d+)_',rest)
        return source+':clip:'+match.group(1) if match else source+':unknown'
    raise ValueError('Unapproved source family')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--base-data',type=Path,required=True)
    parser.add_argument('--source-splits',type=Path,required=True)
    parser.add_argument('--reserved-salsa-plan',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    (output/'source.py').write_bytes(Path(__file__).read_bytes())
    names=[s.strip()for s in (args.source/'classes.txt').read_text(encoding='utf-8-sig').splitlines()if s.strip()]
    if names!=['metal','plastic','paper','glass','kitchen_waste']:
        raise ValueError('Existing local material taxonomy differs')
    split_rows=list(csv.DictReader(args.source_splits.open(encoding='utf-8-sig')))
    prior={row['image']:row for row in split_rows}
    family_roles=collections.defaultdict(set)
    for row in split_rows:family_roles[row['base_group']].add(row['split'])
    references=[]
    for split in ['train','val','test','external_val','external_test']:
        doc=json.loads((args.base_data/('instances_'+split+'.json')).read_text())
        for row in doc['images']:
            path=args.base_data/row['file_name']
            ph,dh=hashes(path)
            references.append(dict(path=str(path.resolve()),split=split,sha256=sha(path),ph=ph,dh=dh))
    plan=json.loads(args.reserved_salsa_plan.read_text())
    source_root=Path(plan['source_manifest']).parent/'images'
    for row in plan['rows']:
        if row['proposed_split'] not in ['val','test']:continue
        path=source_root/row['file_name']
        if sha(path)!=row['sha256']:raise ValueError('Reserved source pixels changed')
        ph,dh=hashes(path)
        references.append(dict(path=str(path),split='salsa_'+row['proposed_split'],sha256=row['sha256'],ph=ph,dh=dh))
    rp=np.array([r['ph']for r in references]);rd=np.array([r['dh']for r in references])
    rows=[];raw_paper_count=0;new_hashes=[]
    for image_path in sorted((args.source/'images/train').glob('*')):
        if image_path.suffix.lower()not in ['.jpg','.jpeg','.png']:continue
        label_path=args.source/'labels/train'/(image_path.stem+'.txt')
        if not label_path.is_file():raise ValueError('Unpaired local training image')
        values=[list(map(float,line.split()))for line in label_path.read_text().splitlines()if line.strip()]
        if any(len(row)!=5 or not np.isfinite(row).all() or row[0]!=int(row[0]) or not 0<=row[0]<5 for row in values):
            raise ValueError('Invalid material annotation')
        paper=[row for row in values if int(row[0])==2]
        if not paper:continue
        raw_paper_count+=1
        source=image_path.stem.split('__')[0]
        if source not in ['mend','gsaind','gsaout','hd10k']:
            rows.append(dict(file_name=image_path.name,reasons=['outside_selected_real_source_families'],eligible_for_review=False))
            continue
        reasons=[]
        with Image.open(image_path)as im:
            width,height=im.size;orientation=im.getexif().get(274,1);im.verify()
        if orientation!=1:reasons.append('unhandled_exif_orientation')
        old=prior.get(image_path.name)
        group=old['base_group'] if old else family(image_path.stem)
        if old and (old['split']!='train' or family_roles[group]!={'train'}):
            reasons.append('prior_source_holdout_or_mixed_family')
        boxes=[]
        for _,x,y,w,h in paper:
            coords=[x-w/2,y-h/2,x+w/2,y+h/2]
            if w<=0 or h<=0 or min(coords)<-1e-6 or max(coords)>1+1e-6:
                reasons.append('source_box_outside_image');continue
            boxes.append([max(0,coords[0])*width,max(0,coords[1])*height,min(1,coords[2])*width,min(1,coords[3])*height])
        digest=sha(image_path);transforms=transformed_hashes(image_path)
        near={(r['split'],r['path'])for r in references if r['sha256']==digest}
        for ph,dh in transforms:
            indices=np.flatnonzero((np.unpackbits(ph^rp,axis=1).sum(1)<=4)&(np.unpackbits(dh^rd,axis=1).sum(1)<=4))
            near.update((references[i]['split'],references[i]['path'])for i in indices)
        if near:reasons.append('existing_exact_or_D4_near_duplicate')
        duplicate=[]
        for old_ph,old_dh,old_name in new_hashes:
            if any(np.unpackbits(ph^old_ph).sum()<=4 and np.unpackbits(dh^old_dh).sum()<=4 for ph,dh in transforms):duplicate.append(old_name)
        if duplicate:reasons.append('new_source_D4_near_duplicate')
        if not reasons:new_hashes.append((*transforms[0],image_path.name))
        rows.append(dict(file_name=image_path.name,path=str(image_path.resolve()),label_path=str(label_path.resolve()),
            sha256=digest,label_sha256=sha(label_path),source=source,family=group,
            width=width,height=height,orientation=orientation,paper_boxes_px=boxes,
            reasons=sorted(set(reasons)),existing_duplicates=sorted(near),new_duplicates=duplicate,
            eligible_for_review=not reasons,provenance='Existing user-local material-paper label; exact original per-box author/relabel method not established. Requires task-specific visual screening; not independent GT.'))
    selected=[];families=collections.Counter();sources=collections.Counter()
    for row in sorted((r for r in rows if r['eligible_for_review']),key=lambda row:row['sha256']):
        if families[row['family']]>=2 or sources[row['source']]>=40 or len(selected)>=128:
            row['selected_for_review']=False;row['selection_note']='predeclared2-per-family/40-per-source/128-total cap'
            continue
        row['selected_for_review']=True
        row['review_id']=len(selected)
        selected.append(row);families[row['family']]+=1;sources[row['source']]+=1
    report=dict(raw_local_paper_training_images=raw_paper_count,records=rows,selected_for_review=len(selected),
        selected_paper_boxes=sum(len(r['paper_boxes_px'])for r in selected),source_counts=dict(sources),
        reference_images=len(references),source_split_sha256=sha(args.source_splits),
        reserved_salsa_plan_sha256=sha(args.reserved_salsa_plan),base_manifest_sha256=sha(args.base_data/'manifest.json'),
        source_sha256=sha(__file__),training_eligible=False,review_complete=False,
        rejection_counts=dict(collections.Counter(reason for row in rows for reason in row['reasons'])),
        scope='Quarantined train parents only, identity hashing may read existing held-out pixels without previews/scoring. No evaluation image becomes a training sample. Family identifiers/hashes do not prove physical independence. Original trees read-only; no automatic material->paper-scrap mapping or training.')
    (output/'audit.json').write_text(json.dumps(report,indent=2))
    panels=[(row,index,box)for row in selected for index,box in enumerate(row['paper_boxes_px'])]
    for first in range(0,len(panels),16):
        canvas=Image.new('RGB',(1200,1200),'white');text=ImageDraw.Draw(canvas)
        for i,(row,index,box)in enumerate(panels[first:first+16]):
            im=Image.open(row['path']).convert('RGB');x,y,X,Y=box
            side=max(96.,(X-x)*1.6,(Y-y)*1.6);cx,cy=(x+X)/2,(y+Y)/2
            left=max(0,min(im.width-side,cx-side/2));top=max(0,min(im.height-side,cy-side/2))
            right=min(im.width,left+side);bottom=min(im.height,top+side)
            crop=im.crop((int(left),int(top),int(right),int(bottom)));sx,sy=288/crop.width,255/crop.height
            crop=crop.resize((288,255));draw=ImageDraw.Draw(crop)
            draw.rectangle([(x-int(left))*sx,(y-int(top))*sy,(X-int(left))*sx,(Y-int(top))*sy],outline='red',width=2)
            px,py=i%4*300,i//4*300
            canvas.paste(crop,(px+4,py+40));text.text((px+4,py+4),'%d:%d %s'%(row['review_id'],index,row['source']),fill='black');text.text((px+4,py+20),row['file_name'][:38],fill='black')
        canvas.save(output/('paper_boxes_%03d.jpg'%(first//16)))
    print(json.dumps({key:report[key]for key in ['raw_local_paper_training_images','selected_for_review','selected_paper_boxes','source_counts','rejection_counts']}),flush=True)


if __name__=='__main__':
    main()
