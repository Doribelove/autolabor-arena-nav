#!/usr/bin/env python3
"""Add publicly annotated paper and cigarette data, preserving the v1 holdout.

CigWasteNet metadata disagrees with its files (one object/image, no class 1).
Its supplied training partition is auxiliary only; it is not an independent
real-world validation set. CLICK retains separate validation/test reports.
"""
import collections
import hashlib
import json
import os
from pathlib import Path
import random

import cv2
import numpy as np
from PIL import Image,ImageDraw

from prepare_dpx import CLASSES,ROOT

BASE=ROOT/'runtime/fcos_selftest_20261107/data/selftest6'
WORK=ROOT/'runtime/fcos_focus_20261108'
OUT=WORK/'data'


def hashes(path):
    with Image.open(path)as im:
        im.draft('RGB',(64,64));grey=im.convert('L')
        a=np.array(grey.resize((32,32)),dtype=np.float32);dct=cv2.dct(a)[:8,:8].reshape(-1)
        ph=np.packbits(dct>np.median(dct[1:]))
        a=np.array(grey.resize((9,8)));dh=np.packbits((a[:,1:]>a[:,:-1]).reshape(-1))
    return ph,dh


def near(ph,dh,reference):
    if not reference:return False
    p,d=reference
    return bool(np.any((np.unpackbits(ph^p,axis=1).sum(1)<=4)&(np.unpackbits(dh^d,axis=1).sum(1)<=4)))


def main():
    OUT.mkdir(exist_ok=True);(OUT/'images').mkdir(exist_ok=True)
    (OUT/'resized896').mkdir(exist_ok=True)
    for source in (BASE/'resized896').glob('*.png'):
        target=OUT/'resized896'/source.name
        if not target.exists():os.link(source,target)
    old=json.loads((BASE/'manifest.json').read_text());seen={r['sha256']for r in old['records']}
    ph=[];dh=[]
    for r in old['records']:
        source=BASE/r['file_name'];target=OUT/r['file_name']
        if not target.exists():os.link(source,target)
        if r['split']!='train':
            p,d=hashes(source);ph.append(p);dh.append(d)
    holdout=(np.array(ph),np.array(dh));rows=[];rejected=[]
    cig=next((WORK/'cigwastenet').glob('*/dataset/CigWasteNet.yolov8-obb'))
    images=sorted((cig/'train/images').glob('*.jpg'));random.Random(20261108).shuffle(images)
    for path in images:
        digest=hashlib.sha256(path.read_bytes()).hexdigest();p,d=hashes(path)
        if digest in seen or near(p,d,holdout):
            rejected.append(dict(source='cigwastenet',file=path.name,reason='duplicate/near duplicate of existing data'));continue
        with Image.open(path)as im:w,h=im.size
        boxes=[]
        for line in (cig/'train/labels'/(path.stem+'.txt')).read_text().splitlines():
            v=list(map(float,line.split()))
            if len(v)!=9 or int(v[0])not in (0,1):raise ValueError('Unexpected cigarette OBB')
            if int(v[0])==1:continue
            points=np.array(v[1:]).reshape(4,2)
            if not np.isfinite(points).all()or points.min()<0 or points.max()>1:raise ValueError('Invalid OBB')
            lo=points.min(0)*[w,h];hi=points.max(0)*[w,h]
            boxes.append([*lo,*hi,0])
        if not boxes:continue
        name='images/cigaux_'+path.stem+'.jpg'
        if not(OUT/name).exists():os.link(path,OUT/name)
        rows.append(dict(source='cigaux',source_path=str(path),file_name=name,width=w,height=h,boxes=boxes,
            supervised_classes=[0],split='train',sha256=digest,group='cigaux_'+path.name.split('.rf.')[0],
            provenance='Repository README and delivered labels disagree; auxiliary training, not real-data accuracy evidence'))
        seen.add(digest)
        if sum(r['source']=='cigaux'for r in rows)>=800:break
    selected=json.loads((WORK/'click_selection.json').read_text())
    download=json.loads((WORK/'click_download.json').read_text())
    docs={};click_rows=[]
    for r in selected:
        if r['annotation']not in docs:docs[r['annotation']]=json.loads((WORK/'click'/r['annotation']).read_text())
        doc=docs[r['annotation']];image=next(i for i in doc['images']if i['id']==r['image_id']);source=WORK/'click'/r['member']
        categories={c['id']:c['name']for c in doc['categories']};mapping={'Crumbled Paper':1,'Plastic Bottle':4}
        with Image.open(source)as im:
            if im.size!=(image['width'],image['height']):raise ValueError('CLICK dimensions mismatch')
            # cv2 and PIL must see the same orientation as the annotation.
            if im.getexif().get(274,1)!=1:raise ValueError('CLICK EXIF needs explicit normalization')
        boxes=[]
        for a in doc['annotations']:
            if a['image_id']!=r['image_id']or categories[a['category_id']]not in mapping:continue
            x,y,w,h=a['bbox'];boxes.append([x,y,x+w,y+h,mapping[categories[a['category_id']]]])
        digest=hashlib.sha256(source.read_bytes()).hexdigest();p,d=hashes(source)
        click_rows.append(dict(source='click',source_path=str(source),file_name='images/click_'+Path(r['member']).name.replace(' ','_'),
            width=image['width'],height=image['height'],boxes=boxes,supervised_classes=[1,4],
            split=r['split'],sha256=digest,group='click_'+Path(r['member']).stem,ph=p,dh=d))
    click_hold=[r for r in click_rows if r['split']!='train']
    click_hashes={r['sha256']for r in click_hold}
    reference=(np.array([r['ph']for r in click_hold]),np.array([r['dh']for r in click_hold]))if click_hold else None
    for r in click_rows:
        if r['sha256']in seen or near(r['ph'],r['dh'],holdout)or(r['split']=='train'and(r['sha256']in click_hashes or near(r['ph'],r['dh'],reference))):
            rejected.append(dict(source='click',file=r['file_name'],reason='duplicate/near duplicate of existing or held-out data'));continue
        r.pop('ph');r.pop('dh')
        if not(OUT/r['file_name']).exists():os.link(r['source_path'],OUT/r['file_name'])
        rows.append(r);seen.add(r['sha256'])
    def extend(doc,records):
        next_image=max((r['id']for r in doc['images']),default=0)+1
        next_ann=max((r['id']for r in doc['annotations']),default=0)+1
        for row in records:
            i=next_image;next_image+=1
            doc['images'].append(dict(id=i,**{k:row[k]for k in ('file_name','width','height','supervised_classes','source','group')}))
            for x,y,X,Y,c in row['boxes']:
                if not np.isfinite([x,y,X,Y]).all()or not(0<=x<X<=row['width']+.001 and 0<=y<Y<=row['height']+.001):raise ValueError('Invalid converted box')
                doc['annotations'].append(dict(id=next_ann,image_id=i,category_id=int(c)+1,bbox=[x,y,X-x,Y-y],area=(X-x)*(Y-y),iscrowd=0));next_ann+=1
        return doc
    train=json.loads((BASE/'instances_train.json').read_text());extend(train,[r for r in rows if r['split']=='train'])
    (OUT/'instances_train.json').write_text(json.dumps(train))
    for split in ('val','test'):
        # Exact byte-preserving original validation/test files.
        (OUT/('instances_'+split+'.json')).write_bytes((BASE/('instances_'+split+'.json')).read_bytes())
        doc=extend(dict(images=[],annotations=[],categories=train['categories']),[r for r in rows if r['split']==split])
        (OUT/('instances_external_'+split+'.json')).write_text(json.dumps(doc))
    report=dict(base_manifest_sha256=hashlib.sha256((BASE/'manifest.json').read_bytes()).hexdigest(),
        added_images=dict(collections.Counter(r['source']+'_'+r['split']for r in rows)),
        added_objects=dict(collections.Counter(CLASSES[int(b[4])]for r in rows if r['split']=='train'for b in r['boxes'])),
        total_training_images=len(train['images']),total_training_objects=len(train['annotations']),
        old_validation_and_test_unchanged=True,rejected=rejected,
        sources=dict(cigwastenet=json.loads((WORK/'cigwastenet_download.json').read_text()),click=download['source']),
        caveats=['Cigarette supplement is auxiliary; not evidence of real-scene accuracy.',
                 'CLICK scene identities unavailable; near duplicates excluded but viewpoint/scene independence not proven.'])
    (OUT/'manifest.json').write_text(json.dumps(dict(report=report,added_records=rows),indent=2))
    # Show whole images with reference boxes, including confusers with no paper.
    choices=[r for r in rows if r['source']=='click'and any(b[4]==1 for b in r['boxes'])]
    chosen=random.Random(8).sample(choices,min(12,len(choices)))
    canvas=Image.new('RGB',(1200,900),'white');draw=ImageDraw.Draw(canvas)
    for i,r in enumerate(chosen):
        image=Image.open(OUT/r['file_name']).convert('RGB');s=280/max(image.size);image=image.resize((round(image.width*s),round(image.height*s)));d=ImageDraw.Draw(image)
        for x,y,X,Y,c in r['boxes']:
            if c==1:d.rectangle([x*s,y*s,X*s,Y*s],outline='red',width=2)
        x=i%4*300;y=i//4*300;canvas.paste(image,(x,y+20));draw.text((x,y),Path(r['file_name']).name,fill='black')
    canvas.save(WORK/'paper_contact.jpg');print(json.dumps(report),flush=True)


if __name__=='__main__':main()
