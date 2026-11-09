#!/usr/bin/env python3
"""Create a six-class HEAL config overlay inside the private extracted source."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import shutil

CLASSES=['cigarette','paper','leaf','stone','bottle','person']


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--dataset',type=Path,required=True,help='Packed LMDB dataset directory')
    p.add_argument('--epochs',type=int,default=80)
    p.add_argument('--batch-size',type=int,default=2)
    args=p.parse_args()
    source=args.source.resolve();dest=source/'configs/fcos_selftest6'
    if dest.exists():raise SystemExit('Output already exists: '+str(dest))
    if args.epochs<2 or args.batch_size<1:raise ValueError('invalid training settings')
    shutil.copytree(source/'configs/fcos_efficientnetb3',dest)
    def edit(name,changes):
        path=dest/name;text=path.read_text()
        for old,new in changes:
            if old not in text:raise ValueError('Source layout changed: '+name+' / '+old)
            text=text.replace(old,new)
        ast.parse(text);path.write_text(text)
    edit('common.py',[
        ('task_name = "fcos_efficientnetb3"','task_name = "fcos_selftest6"'),
        ('num_classes = 80','num_classes = 6'),
        ('batch_size_per_gpu = 12','batch_size_per_gpu = '+str(args.batch_size)),
        ('device_ids = [0, 1, 2, 3, 4, 5, 6, 7]','device_ids = [0]'),
        ('seed = None','seed = 20261107')])
    # Changing only head.num_classes leaves target assignment and focal loss
    # at 80 classes. Update all four independent class-count consumers.
    edit('model.py',[
        ('cls_out_channels=80','cls_out_channels=num_classes'),
        ('background_label=80','background_label=num_classes'),
        ('num_classes=80','num_classes=num_classes')])
    edit('data.py',[
        ('data_path = "./tmp_data/heal_data/mscoco/"','data_path = '+repr(str(args.dataset.resolve())+'/')),
        ('epoch_steps=[385]','epoch_steps=['+str(max(1,int(args.epochs*.8)))+']')])
    edit('train.py',[
        ('lr=0.2,','lr='+str(.2*args.batch_size/96)+','),
        ('num_epochs=600','num_epochs='+str(args.epochs)),
        ('sync_bn=True','sync_bn=False')])
    edit('deploy.py',[('jobs=64','jobs=4')])
    metadata=dict(classes=CLASSES,class_ids=dict(enumerate(CLASSES)),
        cleaning_classes=CLASSES[:5],display_only_classes=['person'],
        march='NASH_M',input_size=[896,896],training_has_run=False,
        note='Config only. Missing data or a compatible training environment is not a trained model.',
        source_file_sha256={str(p.relative_to(source)):hashlib.sha256(p.read_bytes()).hexdigest()
                            for p in (source/'configs/fcos_efficientnetb3').glob('*.py')})
    (dest/'selftest_classes.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
    print(dest)


if __name__=='__main__':main()
