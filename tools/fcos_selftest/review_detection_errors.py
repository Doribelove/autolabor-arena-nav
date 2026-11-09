#!/usr/bin/env python3
"""Audit known-class validation errors and render review crops, never labels."""
import argparse
import collections
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image,ImageDraw

from prepare_dpx import CLASSES


def iou(box,boxes):
    if not len(boxes):return np.zeros(0)
    a=np.asarray(box);b=np.asarray(boxes);lo=np.maximum(a[:2],b[:,:2]);hi=np.minimum(a[2:],b[:,2:])
    area=np.maximum(hi-lo,0).prod(1)
    return area/np.maximum(1e-9,(a[2:]-a[:2]).prod()+(b[:,2:]-b[:,:2]).prod(1)-area)


def main():
    p=argparse.ArgumentParser();p.add_argument('--data',type=Path,required=True);p.add_argument('--evaluation',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--confidence',type=float,default=.4);p.add_argument('--variant',choices=['full','tiled'],default='full');args=p.parse_args()
    out=args.output;out.mkdir(parents=True,exist_ok=False);evaluation=json.loads(args.evaluation.read_text())
    doc=json.loads((args.data/('instances_'+evaluation['split']+'.json')).read_text())
    predictions=json.loads(args.evaluation.with_suffix('.predictions.json').read_text())[args.variant]
    if len(predictions)!=len(doc['images']):raise ValueError('Image/prediction ordering mismatch')
    annotations=collections.defaultdict(list)
    for a in doc['annotations']:
        x,y,w,h=a['bbox'];annotations[a['image_id']].append([x,y,x+w,y+h,a['category_id']-1])
    records=json.loads((args.data/'manifest.json').read_text()).get('added_records',[])
    source_records={r['file_name']:r for r in records};errors=[];counts=collections.Counter()
    for row,ps in zip(doc['images'],predictions):
        gt=annotations[row['id']];used={c:set()for c in (0,1)};voc=[]
        if row['source']=='roadfull':
            original=Path(source_records[row['file_name']]['source_path']).with_suffix('.xml')
            for ob in ET.parse(original).getroot().findall('object'):
                b=ob.find('bndbox');x,y,X,Y=[float(b.findtext(k))for k in ('xmin','ymin','xmax','ymax')]
                voc.append(([x-1,y-1,X,Y],ob.findtext('name')))
        for c in (0,1):
            if c not in row['supervised_classes']:continue
            truth=[b[:4]for b in gt if int(b[4])==c]
            candidates=sorted([x for x in ps if x['class_id']==c and x['confidence']>=args.confidence],key=lambda x:-x['confidence'])
            for prediction in candidates:
                box=prediction['bbox_original'];values=iou(box,truth);j=int(values.argmax())if len(values)else -1
                if j>=0 and values[j]>=.5 and j not in used[c]:used[c].add(j);counts[(CLASSES[c],'tp')]+=1;continue
                if j>=0 and values[j]>=.5:kind='duplicate'
                elif j>=0 and values[j]>.1:kind='localization'
                else:kind='background'
                near=iou(box,[b[:4]for b in gt]);label=None
                if len(near)and near.max()>=.3:
                    label=CLASSES[int(gt[int(near.argmax())][4])]
                    if label!=CLASSES[c]:kind='target_class_confusion'
                near_voc=iou(box,[b for b,_ in voc]);raw_label=None
                if len(near_voc)and near_voc.max()>=.3:
                    raw_label=voc[int(near_voc.argmax())][1]
                    if raw_label not in ('Cigarette End','Tissue','Leaf','Bottle'):kind='excluded_object'
                counts[(CLASSES[c],kind)]+=1
                errors.append(dict(file_name=row['file_name'],class_name=CLASSES[c],kind=kind,score=prediction['confidence'],bbox=box,matched_target=label,original_voc_label=raw_label))
            for j,box in enumerate(truth):
                if j not in used[c]:
                    counts[(CLASSES[c],'missed')]+=1;errors.append(dict(file_name=row['file_name'],class_name=CLASSES[c],kind='missed',score=0.,bbox=box))
    for c in (0,1):
        for missed in (False,True):
            selected=[];per_image=collections.Counter()
            for e in sorted(errors,key=lambda r:-r['score']):
                if e['class_name']!=CLASSES[c]or(e['kind']=='missed')!=missed or per_image[e['file_name']]>=2:continue
                selected.append(e);per_image[e['file_name']]+=1
                if len(selected)==12:break
            if not selected:continue
            canvas=Image.new('RGB',(1600,((len(selected)+3)//4)*360),'white');draw=ImageDraw.Draw(canvas)
            for index,e in enumerate(selected):
                with Image.open(args.data/e['file_name'])as source:
                    image=source.convert('RGB');x,y,X,Y=e['bbox'];side=max(140.,(X-x)*2,(Y-y)*2);cx=(x+X)/2;cy=(y+Y)/2
                    left=max(0,min(image.width-side,cx-side/2));top=max(0,min(image.height-side,cy-side/2))
                    right=min(image.width,left+side);bottom=min(image.height,top+side)
                    crop=image.crop((int(left),int(top),int(right),int(bottom)));sx=380/crop.width;sy=310/crop.height;crop=crop.resize((380,310));d=ImageDraw.Draw(crop)
                    d.rectangle([(x-int(left))*sx,(y-int(top))*sy,(X-int(left))*sx,(Y-int(top))*sy],outline='green'if missed else'red',width=2)
                px=index%4*400;py=index//4*360;canvas.paste(crop,(px,py+42));draw.text((px,py),Path(e['file_name']).name,fill='black')
                draw.text((px,py+17),e['kind']+' '+str(round(e['score'],3))+' '+str(e.get('original_voc_label')or e.get('matched_target')or''),fill='black')
            canvas.save(out/(CLASSES[c]+('_missed.jpg'if missed else'_false_positive.jpg')))
    report=dict(evaluation=str(args.evaluation),checkpoint_info=evaluation['checkpoint_info'],split=evaluation['split'],variant=args.variant,
        annotations_sha256=evaluation['annotations_sha256'],confidence=args.confidence,
        counts={c:{k:v for (label,k),v in counts.items()if label==c}for c in ('cigarette','paper')},errors=errors,
        scope='Validation diagnosis. Crops/boxes are model errors or supplied annotations, not new training labels.')
    (out/'review.json').write_text(json.dumps(report,indent=2));print(json.dumps(report['counts']),flush=True)


if __name__=='__main__':main()
