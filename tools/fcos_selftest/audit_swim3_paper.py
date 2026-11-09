#!/usr/bin/env python3
"""Check frozen paper training exports against existing data and preview labels."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import re

import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageOps

from prepare_focus import hashes


def transformed_hashes(path):
    with Image.open(path)as image:
        image.draft('RGB',(64,64));grey=image.convert('L')
    result=[]
    for mirrored in [False,True]:
        original=ImageOps.mirror(grey)if mirrored else grey
        for degrees in [0,90,180,270]:
            frame=original.rotate(degrees,expand=True)
            array=np.asarray(frame.resize((32,32)),np.float32);dct=cv2.dct(array)[:8,:8].reshape(-1)
            ph=np.packbits(dct>np.median(dct[1:]));array=np.asarray(frame.resize((9,8)));dh=np.packbits((array[:,1:]>array[:,:-1]).reshape(-1))
            result.append((ph,dh))
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True)
    p.add_argument('--base-data',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reserved-salsa-plan',type=Path)
    args=p.parse_args()
    root=args.source.resolve();path=root/'paper_download_manifest.json';manifest=json.loads(path.read_text());rows=manifest['files'];references=[]
    plan_path=root/'paper_selection_plan.json';plan=json.loads(plan_path.read_text())
    if hashlib.sha256(plan_path.read_bytes()).hexdigest()!=manifest['source_plan_sha256']:raise ValueError('Frozen source plan changed')
    def capture_key(row):
        match=re.search(r'(16[0-9]{8})-([0-9]{6,9})',row['group'])
        return 'time_'+match.group(1)+'_'+match.group(2)if match else re.sub(r'_(jpg|png|jpeg)$','',row['group'],flags=re.I)
    source_roles=collections.defaultdict(set)
    for row in plan['rows']:source_roles[capture_key(row)].add(row['split'])
    for split in ['train','val','test','external_val','external_test']:
        doc=json.loads((args.base_data/('instances_'+split+'.json')).read_text())
        for row in doc['images']:
            image_path=args.base_data/row['file_name'];ph,dh=hashes(image_path)
            references.append(dict(file_name=row['file_name'],split=split,ph=ph,dh=dh,sha256=hashlib.sha256(image_path.read_bytes()).hexdigest()))
    if args.reserved_salsa_plan:
        reserved=json.loads(args.reserved_salsa_plan.read_text());image_root=Path(reserved['source_manifest']).parent/'images'
        for row in reserved['rows']:
            if row['proposed_split']not in ['val','test']:continue
            image_path=image_root/row['file_name'];digest=hashlib.sha256(image_path.read_bytes()).hexdigest()
            if digest!=row['sha256']:raise ValueError('Reserved source pixels changed')
            ph,dh=hashes(image_path);references.append(dict(file_name=str(image_path),split='salsa_'+row['proposed_split'],ph=ph,dh=dh,sha256=digest))
    rp=np.array([r['ph']for r in references]);rd=np.array([r['dh']for r in references]);records=[];accepted_hashes=[]
    for index,row in enumerate(rows):
        image_path=root/'reference_labels'/row['member']['path'];raw=image_path.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('Source pixels changed')
        with Image.open(image_path)as image:
            width,height=image.size;orientation=image.getexif().get(274,1);image.verify()
        reasons=[];boxes=[]
        if source_roles[capture_key(row)]!={'train'}:reasons.append('capture_filename_identifier_overlaps_reserved_source')
        if orientation!=1:reasons.append('unhandled_exif_orientation')
        for label in row['labels']:
            c,x,y,w,h=label
            if not np.isfinite(label).all()or c!=int(c)or not 0<=c<=9 or not(w>0 and h>0):
                reasons.append('invalid_yolo_label');continue
            x0,y0,x1,y1=x-w/2,y-h/2,x+w/2,y+h/2
            if min(x0,y0)<-1e-6 or max(x1,y1)>1+1e-6:
                reasons.append('source_box_outside_image');continue
            if int(c)==5:boxes.append([max(0,x0)*width,max(0,y0)*height,min(1,x1)*width,min(1,y1)*height])
        near=[(v['split'],v['file_name'])for v in references if v['sha256']==row['sha256']];transforms=transformed_hashes(image_path)
        for ph,dh in transforms:
            matched=np.flatnonzero((np.unpackbits(ph^rp,axis=1).sum(1)<=4)&(np.unpackbits(dh^rd,axis=1).sum(1)<=4))
            near.extend((references[i]['split'],references[i]['file_name'])for i in matched)
        if near:reasons.append('existing_data_exact_or_transform_near_duplicate')
        duplicate_new=[]
        for old_ph,old_dh,old_stem in accepted_hashes:
            if any(np.unpackbits(ph^old_ph).sum()<=4 and np.unpackbits(dh^old_dh).sum()<=4 for ph,dh in transforms):duplicate_new.append(old_stem)
        if duplicate_new:reasons.append('new_training_transform_near_duplicate')
        if not boxes:reasons.append('no_valid_paper_boxes')
        accepted=not reasons
        record=dict(**row,width=width,height=height,exif_orientation=orientation,paper_boxes_px=boxes,capture_filename_identifier=capture_key(row),
            accepted_for_review=accepted,rejection_reasons=sorted(set(reasons)),existing_near_duplicates=sorted(set(near)),new_training_near_duplicates=duplicate_new)
        records.append(record)
        if accepted:accepted_hashes.append((*transforms[0],row['stem']))
        if index%40==0:print('Audited '+str(index+1)+'/'+str(len(rows)),flush=True)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);accepted=[r for r in records if r['accepted_for_review']]
    report=dict(source_manifest_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),base_manifest_sha256=hashlib.sha256((args.base_data/'manifest.json').read_bytes()).hexdigest(),
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),reference_images=len(references),
        reserved_salsa_plan_sha256=hashlib.sha256(args.reserved_salsa_plan.read_bytes()).hexdigest()if args.reserved_salsa_plan else None,
        files=records,training_eligible=False,accepted_images=len(accepted),accepted_paper_objects=sum(len(r['paper_boxes_px'])for r in accepted),
        rejection_counts=dict(collections.Counter(reason for r in records for reason in r['rejection_reasons'])),
        deduplication='pHash<=4 AND dHash<=4; all eight rotations/reflections of each new image against existing data and prior accepted new images.',
        scope='Training data quality review only. Filename/source derivative grouping and perceptual hashing do not establish physical scene independence; no test previews or model predictions generated.')
    (out/'audit.json').write_text(json.dumps(report,indent=2))
    for first in range(0,len(accepted),16):
        canvas=Image.new('RGB',(1200,1200),'white');text=ImageDraw.Draw(canvas)
        for i,row in enumerate(accepted[first:first+16]):
            image=Image.open(root/'reference_labels'/row['member']['path']).convert('RGB');draw=ImageDraw.Draw(image)
            for box in row['paper_boxes_px']:draw.rectangle(box,outline='red',width=2)
            image.thumbnail((292,270));x=i%4*300;y=i//4*300;canvas.paste(image,(x,y+27));text.text((x+3,y+5),str(first+i)+' '+row['group'][:32],fill='black')
        canvas.save(out/('training_images_%03d.jpg'%(first//16)))
    print(json.dumps({k:report[k]for k in ['accepted_images','accepted_paper_objects','rejection_counts']}),flush=True)


if __name__=='__main__':main()
