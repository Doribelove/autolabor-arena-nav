#!/usr/bin/env python3
"""Merge user COCO subsets and Penn-Fudan into six-class, grouped data.

Original archives are read-only. Category supervision is explicit per source:
an unannotated class in a single-category dataset is not a negative label.
"""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import random
import re
import shutil
import zipfile

import numpy as np
from PIL import Image,ImageOps,ImageDraw

CLASSES=['cigarette','paper','leaf','stone','bottle','person']
ROOT=Path(__file__).resolve().parents[2]


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--input',type=Path,default=Path('/home/slam/Downloads/dpx'))
    parser.add_argument('--output',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/data/selftest6')
    args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    (out/'images').mkdir(exist_ok=True)
    records={};archives=[];duplicates=0;exif_count=0
    for archive in sorted(args.input.glob('*.zip')):
        sha=digest(archive);dest=out/'sources'/archive.stem
        with zipfile.ZipFile(archive)as z:
            for n in z.namelist():
                p=Path(n)
                if p.is_absolute()or'..'in p.parts:raise ValueError('Invalid ZIP path')
            if not (dest/'.archive_sha256').exists():
                if z.testzip()is not None:raise ValueError('ZIP CRC error: '+str(archive))
                z.extractall(dest);(dest/'.archive_sha256').write_text(sha)
            elif (dest/'.archive_sha256').read_text()!=sha:raise ValueError('Source archive changed')
        is_taco=archive.name.startswith('TACO_')
        annpath=dest/('annotations_all_categories.json' if is_taco else 'annotations/instances.json')
        doc=json.loads(annpath.read_text())
        labels={int(c['id']):c['name'] for c in doc['categories']}
        if is_taco:
            # Self-test bottles are plastic beverage bottles. The supplied ZIP
            # also contains glass bottles; these are not positive trash labels.
            mapping={4:4,5:4,30:1,31:1,32:1,33:1,59:0};supervised=[0,1,4];source='taco'
        elif archive.name.startswith('FODA_'):
            mapping={k:3 for k,v in labels.items()if v=='Rock'};supervised=[3];source='foda'
        elif archive.name.startswith('RoadGarbage_'):
            mapping={k:{'Leaf':2,'Tissue':1}[v]for k,v in labels.items()if v in ('Leaf','Tissue')}
            supervised=[1,2];source='roadgarbage'
        else:raise ValueError('Unknown package: '+archive.name)
        byimage=collections.defaultdict(list)
        for ann in doc['annotations']:
            if ann['category_id']in mapping:byimage[ann['image_id']].append(ann)
        archives.append(dict(path=str(archive),sha256=sha,images=len(doc['images']),annotations=len(doc['annotations'])))
        for row in doc['images']:
            key=source+'_'+str(row['id'])
            path=dest/row['file_name']
            if dest.resolve() not in path.resolve().parents:
                raise ValueError('Invalid image path')
            raw_sha=digest(path)
            if key in records:
                if records[key]['raw_sha256']!=raw_sha:raise ValueError('Same source image ID has different bytes')
                duplicates+=1
            else:
                with Image.open(path)as im:
                    orientation=im.getexif().get(274,1)
                    image=ImageOps.exif_transpose(im).convert('RGB')
                    if image.size!=(row['width'],row['height']):raise ValueError('Image/annotation dimensions differ: '+str(path))
                    relative='images/'+key+('.png'if orientation!=1 else path.suffix.lower())
                    target=out/relative
                    if not target.exists():
                        if orientation!=1:image.save(target)
                        else:shutil.copy2(path,target)
                    exif_count+=int(orientation!=1)
                if source=='taco':group='taco_'+re.search(r'batch_\d+',row['file_name']).group()
                elif source=='foda':group='foda_block_'+str(int(Path(row['file_name']).stem)//120)
                else:group='road_'+Path(row['file_name']).stem
                records[key]=dict(key=key,source=source,source_id=row['id'],file_name=relative,width=row['width'],height=row['height'],
                    group=group,source_split=row.get('source_split'),supervised_classes=supervised,
                    raw_sha256=raw_sha,sha256=digest(target),boxes=[])
            known={tuple(b)for b in records[key]['boxes']}
            for a in byimage[row['id']]:
                x,y,w,h=map(float,a['bbox']);cls=mapping[a['category_id']]
                if not np.isfinite([x,y,w,h]).all()or w<=0 or h<=0 or x<-.001 or y<-.001 or x+w>row['width']+.001 or y+h>row['height']+.001:
                    raise ValueError('Invalid box: '+str((key,a['id'])))
                b=(x,y,x+w,y+h,cls)
                if b not in known:records[key]['boxes'].append(list(b));known.add(b)
    penn=ROOT/'runtime/fcos_selftest_20261107/data/PennFudanPed'
    for path in sorted((penn/'PNGImages').glob('*.png')):
        key='penn_'+path.stem;mask=np.array(Image.open(penn/'PedMasks'/(path.stem+'_mask.png')))
        image=Image.open(path);w,h=image.size;boxes=[]
        for value in np.unique(mask):
            if value==0:continue
            ys,xs=np.nonzero(mask==value)
            boxes.append([float(xs.min()),float(ys.min()),float(xs.max()+1),float(ys.max()+1),5])
        relative='images/'+key+'.png';target=out/relative
        if not target.exists():shutil.copy2(path,target)
        match=re.match(r'(.*?)(\d+)$',path.stem)
        records[key]=dict(key=key,source='penn',source_id=path.stem,file_name=relative,width=w,height=h,boxes=boxes,
            supervised_classes=[5],group=match.group(1)+'_'+str(int(match.group(2))//20),sha256=digest(path),raw_sha256=digest(path))
    rng=random.Random(20261107)
    for source in ('taco','foda','penn','roadgarbage'):
        rows=[r for r in records.values()if r['source']==source]
        groups=sorted({r['group'] for r in rows if r.get('source_split')!='test'});rng.shuffle(groups)
        val_count=max(1,round(len(groups)*.15));test_count=0 if source=='roadgarbage' else max(1,round(len(groups)*.15))
        validation=set(groups[:val_count]);test=set(groups[val_count:val_count+test_count])
        for row in rows:
            row['split']='test'if row.get('source_split')=='test'or row['group']in test else 'val'if row['group']in validation else 'train'
    # A repeated source pixel file must never cross train/validation/test.
    hashes={}
    for row in records.values():
        if row['sha256']in hashes and hashes[row['sha256']]!=row['split']:raise ValueError('Exact image leakage')
        hashes[row['sha256']]=row['split']
    counts={};categories=[dict(id=i+1,name=n)for i,n in enumerate(CLASSES)]
    for split in ('train','val','test'):
        rows=[r for r in records.values()if r['split']==split];images=[];anns=[];perclass=collections.Counter()
        for i,row in enumerate(rows,1):
            images.append(dict(id=i,**{k:row[k]for k in ('file_name','width','height','supervised_classes','group','source')}))
            for x0,y0,x1,y1,c in row['boxes']:
                anns.append(dict(id=len(anns)+1,image_id=i,category_id=c+1,bbox=[x0,y0,x1-x0,y1-y0],area=(x1-x0)*(y1-y0),iscrowd=0));perclass[CLASSES[c]]+=1
        counts[split]=dict(images=len(rows),objects=dict(perclass))
        (out/('instances_'+split+'.json')).write_text(json.dumps(dict(images=images,annotations=anns,categories=categories)))
    report=dict(classes=CLASSES,archives=archives,unique_images=len(records),repeated_taco_images_merged=duplicates,
        bottle_scope='TACO Other plastic bottle + Clear plastic bottle; glass bottles excluded',
        exif_normalized_images=exif_count,counts=counts,source_supervision={'taco':[0,1,4],'roadgarbage':[1,2],'foda':[3],'penn':[5]},
        split_note='TACO batch groups; FODA contiguous numeric blocks; Penn contiguous image blocks; RoadGarbage original test retained. Source object/scene independence is not guaranteed.',
        missing_train_classes=[n for n in CLASSES if counts['train']['objects'].get(n,0)==0])
    (out/'manifest.json').write_text(json.dumps(dict(records=list(records.values()),report=report),ensure_ascii=False,indent=2))
    # Representative labels, drawn on display copies only.
    canvas=Image.new('RGB',(1200,900),'white');draw=ImageDraw.Draw(canvas)
    for cls,label in enumerate(CLASSES):
        choices=[r for r in records.values()if any(b[4]==cls for b in r['boxes'])]
        for j,row in enumerate(choices[::max(1,len(choices)//3)][:3]):
            image=Image.open(out/row['file_name']).convert('RGB');sx=380/image.width;sy=260/image.height;s=min(sx,sy)
            image=image.resize((round(image.width*s),round(image.height*s)));d=ImageDraw.Draw(image)
            for x0,y0,x1,y1,c in row['boxes']:
                if c==cls:d.rectangle([x0*s,y0*s,x1*s,y1*s],outline='red',width=2)
            x=(cls%3)*400;y=(cls//3)*450+j*140
            image.thumbnail((390,120));canvas.paste(image,(x,y+22));draw.text((x+5,y+5),label+' '+row['key'],fill='black')
    canvas.save(out/'label_review.jpg')
    print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':main()
