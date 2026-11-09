#!/usr/bin/env python3
"""One full enriched-data training from COCO after the warm-start queue."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'
LOADED_SOURCE=Path(__file__).read_bytes()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--wait-unit',default='autolabor-fcos-hard-crop-train.service')
    parser.add_argument('--epochs',type=int,default=30)
    parser.add_argument('--epoch-samples',type=int,default=1600)
    parser.add_argument('--lr',type=float,default=.0002)
    args=parser.parse_args()
    if args.epochs<=0 or args.epoch_samples<=0 or args.lr<=0:raise ValueError('Expected positive training parameters')
    print('Waiting for '+args.wait_unit,flush=True)
    while True:
        state=subprocess.run(['systemctl','--user','show',args.wait_unit,'-p','ActiveState','--value'],capture_output=True,text=True,check=True).stdout.strip()
        if state not in ['active','activating','deactivating']:break
        time.sleep(15)
    if json.loads((WORK/'train_v10_taco_hard_crops/run.json').read_text()).get('status')!='float_training_complete':
        raise RuntimeError('Preceding enriched-data experiment did not finish normally')
    data=WORK/'data_v10_taco_hard_crops'
    smoke=json.loads((WORK/'fresh_training_smoke.json').read_text())
    if not smoke['passed']or smoke['data_manifest_sha256']!=hashlib.sha256((data/'manifest.json').read_bytes()).hexdigest():
        raise ValueError('Fresh initialization smoke/data identity mismatch')
    pretrained=ROOT/'runtime/fcos_selftest_20261107/pretrained/float-checkpoint-best.pth.tar'
    if smoke['pretrained_sha256']!=hashlib.sha256(pretrained.read_bytes()).hexdigest():
        raise ValueError('Official pretrained checkpoint changed')
    import torch
    original=ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'
    baseline=torch.load(str(original),map_location='cpu')['validation']
    paths=[original]
    for name in ['train_v4_legacy_crops','train_v5_road_real','train_v6_p2_real','train_v7_salsa','train_v8_swim3','train_v9_center_negatives','train_v10_taco_hard_crops']:
        directory=WORK/name
        paths.append(directory/'best.pt')
        paths.extend(sorted(directory.glob('epoch_*.pt')))
    records=[]
    for path in paths:
        saved=torch.load(str(path),map_location='cpu')
        validation=saved['validation']
        eligible=all(validation['per_class'][c]['ap50']>=baseline['per_class'][c]['ap50']-.03 for c in ['leaf','stone','bottle','person'])
        records.append(dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            eligible=eligible,selection_score=.5*validation['mean_ap50']+.25*sum(validation['per_class'][c]['ap50']for c in ['cigarette','paper']),
            validation=validation,recipe=saved.get('run',{}).get('args',{})))
    selected=max((row for row in records if row['eligible']),key=lambda row:row['selection_score'])
    center=float(selected['recipe'].get('known_center_negative_fraction',0.))
    legacy=selected['recipe'].get('legacy_crops',not selected['recipe'].get('focus',False))
    command=[sys.executable,'-u',str(ROOT/'tools/fcos_selftest/train_native.py'),'--data',str(data),
        '--pretrained',str(pretrained),'--architecture','official','--focus',
        '--output',str(WORK/'train_v11_fresh'),'--epochs',str(args.epochs),
        '--epoch-samples',str(args.epoch_samples),'--lr',str(args.lr)]
    if legacy:command.append('--legacy-crops')
    if center:command.extend(['--known-center-negative-fraction',str(center)])
    directory=WORK/'fresh_initialization'
    directory.mkdir(exist_ok=False)
    (directory/'launcher.py').write_bytes(LOADED_SOURCE)
    report=dict(command=command,candidates=records,recipe_selected_from=selected,
        initialization='Official COCO80 -> native load_pretrained maps bottle39/person0 to4/5; other four heads initialized by the fixed training seed. No six-class trained weights copied.',
        pretrained_sha256=smoke['pretrained_sha256'],data_manifest_sha256=smoke['data_manifest_sha256'],
        launcher_source_sha256=hashlib.sha256(LOADED_SOURCE).hexdigest(),
        scope='Fresh end-to-end official architecture comparison after v10, LR matches original v1 .0002. Thirty epochs/1600 weighted samples. Retain best observed crop/known-center recipe; all held-out files unchanged. No test or production activation.')
    (WORK/'v11_command.json').write_text(json.dumps(report,indent=2))
    print('Starting fresh training: '+json.dumps(command),flush=True)
    subprocess.run(command,cwd=ROOT,check=True)


if __name__=='__main__':
    main()
