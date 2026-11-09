#!/usr/bin/env python3
"""Add original Road Garbage annotations to a fresh real-photo data version.

The old validation/test JSON bytes remain unchanged. Original Road test images
stay held out. Image hashes do not establish physical-object independence.
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import random
import re
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

from prepare_dpx import CLASSES, ROOT
from prepare_focus import hashes, near

MAPPING={'Cigarette End':0,'Tissue':1,'Leaf':2,'Bottle':4}


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def link(source,target):
    target.parent.mkdir(parents=True,exist_ok=True)
    try:os.link(source,target)
    except OSError:shutil.copy2(source,target)


def add(doc,rows):
    image_id=max((r['id']for r in doc['images']),default=0)+1
    ann_id=max((r['id']for r in doc['annotations']),default=0)+1
    for row in rows:
        doc['images'].append(dict(id=image_id,**{k:row[k]for k in ('file_name','width','height','source','group','supervised_classes')}))
        for x,y,X,Y,c in row['boxes']:
            doc['annotations'].append(dict(id=ann_id,image_id=image_id,category_id=c+1,bbox=[x,y,X-x,Y-y],area=(X-x)*(Y-y),iscrowd=0));ann_id+=1
        image_id+=1


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    base=ROOT/'runtime/fcos_focus_20261108/data';original=ROOT/'runtime/fcos_selftest_20261107/data/selftest6'
    road=ROOT/'runtime/fcos_goal_20261108/road_garbage';records=[]
    for split in ['train','test']:
        for path in sorted((road/'extracted'/split).glob('*.xml')):
            tree=ET.parse(path).getroot();image=path.with_suffix('.jpg')
            with Image.open(image)as im:
                width,height=im.size
                if im.getexif().get(274,1)!=1:raise ValueError('Road EXIF needs normalization')
            if (int(tree.findtext('size/width')),int(tree.findtext('size/height')))!=(width,height):raise ValueError('Road dimensions mismatch')
            boxes=[]
            for ob in tree.findall('object'):
                label=ob.findtext('name')
                if label not in MAPPING:continue
                b=ob.find('bndbox');x,y,X,Y=[float(b.findtext(n))for n in ('xmin','ymin','xmax','ymax')]
                # Pascal VOC inclusive one-based bounds -> half-open zero-based.
                x-=1;y-=1
                if not np.isfinite([x,y,X,Y]).all()or not(0<=x<X<=width and 0<=y<Y<=height):raise ValueError('Invalid Road box '+str(path))
                boxes.append([x,y,X,Y,MAPPING[label]])
            match=re.fullmatch(r'(.*?)(\d+)',path.stem)
            if not match:raise ValueError('Unexpected image group')
            ph,dh=hashes(image)
            records.append(dict(file_name='images/roadfull_'+image.name,width=width,height=height,boxes=boxes,
                source='roadfull',source_path=str(image),original_split=split,split=split,
                group='roadfull_'+match[1]+'_'+str(int(match[2])//10),supervised_classes=[0,1,2,4],
                sha256=sha(image),annotation_sha256=sha(path),ph=ph,dh=dh))
    train=json.loads((base/'instances_train.json').read_text())
    train['images']=[r for r in train['images']if r['source']!='cigaux']
    ids={r['id']for r in train['images']};train['annotations']=[a for a in train['annotations']if a['image_id']in ids]
    old_records=json.loads((original/'manifest.json').read_text())['records']
    old_records+=json.loads((base/'manifest.json').read_text())['added_records']
    old_records=[r for r in old_records if r['source']!='cigaux']
    seen={r['sha256']for r in old_records};hold=[base/r['file_name']for r in old_records if r['split']!='train']
    hold_ph=[];hold_dh=[]
    for path in hold:
        ph,dh=hashes(path);hold_ph.append(ph);hold_dh.append(dh)
    # Fixed groups from original training only; no use of detector predictions.
    groups=sorted({r['group']for r in records if r['original_split']=='train'and r['sha256']not in seen})
    random.Random(20261108).shuffle(groups);val_groups=set(groups[:max(1,round(.2*len(groups)))])
    # Keep the original random holdout and add a source block if a focus class
    # is absent. Previously reviewed validation images never move to training.
    for focus,prefix in [(0,'roadfull_cigarette_'),(1,'roadfull_tissue_')]:
        if not any(r['group']in val_groups and r['sha256']not in seen and any(b[4]==focus for b in r['boxes'])for r in records):
            candidate=next((g for g in groups if g.startswith(prefix)and any(r['group']==g and r['sha256']not in seen and any(b[4]==focus for b in r['boxes'])for r in records)),None)
            if candidate is None:raise ValueError('No grouped focus-class validation candidates')
            val_groups.add(candidate)
    for row in records:
        if row['split']=='train'and row['group']in val_groups:row['split']='val'
        if row['split']!='train':hold_ph.append(row['ph']);hold_dh.append(row['dh'])
    holdout=(np.array(hold_ph),np.array(hold_dh));accepted=[];rejected=[]
    for row in records:
        reason=None
        if row['sha256']in seen:reason='exact image already in original or CLICK data'
        elif row['split']=='train'and near(row['ph'],row['dh'],holdout):reason='perceptually near a held-out image (pHash<=4 and dHash<=4)'
        if reason:
            rejected.append(dict(file_name=row['file_name'],original_split=row['original_split'],split=row['split'],reason=reason));continue
        row.pop('ph');row.pop('dh');accepted.append(row);seen.add(row['sha256'])
    for r in old_records:
        link(base/r['file_name'],out/r['file_name'])
    for r in accepted:link(r['source_path'],out/r['file_name'])
    cache=out/'resized896';cache.mkdir()
    for image in train['images']:
        source=base/'resized896'/(Path(image['file_name']).stem+'.png')
        if source.exists():link(source,cache/source.name)
    add(train,[r for r in accepted if r['split']=='train']);(out/'instances_train.json').write_text(json.dumps(train))
    for split in ['val','test']:
        (out/('instances_'+split+'.json')).write_bytes((base/('instances_'+split+'.json')).read_bytes())
        external=json.loads((base/('instances_external_'+split+'.json')).read_text())
        add(external,[r for r in accepted if r['split']==split])
        (out/('instances_external_'+split+'.json')).write_text(json.dumps(external))
    counts=collections.Counter(CLASSES[int(b[4])]for r in accepted if r['split']=='train'for b in r['boxes'])
    report=dict(total_train_images=len(train['images']),total_train_objects=len(train['annotations']),
        added_images=dict(collections.Counter(r['split']for r in accepted)),added_train_objects=dict(counts),
        old_val_sha256=sha(out/'instances_val.json'),old_test_sha256=sha(out/'instances_test.json'),
        base_manifest_sha256=sha(base/'manifest.json'),road_archive_sha256='044bfadc6620936b03ca3883d04e41dcf52c1f1435358382816d6b0e052e9140',
        source='https://www.kaggle.com/datasets/ewainzhuang/road-garbage',license='API reports Unknown; source license needs clarification before redistribution',
        split_method='Original Road test held out; fixed 20% filename blocks plus a focus-class block where absent; previous validation blocks retained; then exact/perceptual cross-holdout exclusions',
        caveats=['Photos share backgrounds and possibly physical objects; image-level deduplication does not prove scene or object independence.',
            'Tissue maps to paper; Bottle images inspected include plastic drinks bottles. Cups, bags, peels, cans, boxes are not additional target categories.',
            'Original validation and test remain unchanged; supplemental validation and original Road test reported separately.'],
        rejected=rejected,added_records=accepted)
    (out/'manifest.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items()if k not in ['rejected','added_records']},indent=2))


if __name__=='__main__':main()
