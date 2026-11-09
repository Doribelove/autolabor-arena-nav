#!/usr/bin/env python3
"""Run a reviewed-data ablation after a specified offline training job."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import time

LAUNCHER_BYTES=Path(__file__).read_bytes()

import torch

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--wait-unit',default='autolabor-fcos-p2-train.service')
    parser.add_argument('--prerequisite-run',default='train_v6_p2_real')
    parser.add_argument('--data-name',default='data_v7_salsa')
    parser.add_argument('--run-name',default='train_v7_salsa')
    parser.add_argument('--initialization-name',default='salsa_initialization')
    parser.add_argument('--smoke-name',default='salsa_training_smoke.json')
    parser.add_argument('--recipe-name',default='v7_command.json')
    parser.add_argument('--candidate-runs',nargs='+',default=['train_v4_legacy_crops','train_v5_road_real','train_v6_p2_real'])
    parser.add_argument('--known-center-negative-fraction',type=float,default=None,
        help='Default inherits the selected checkpoint recipe; explicit 0 disables it')
    parser.add_argument('--epochs',type=int,default=12)
    parser.add_argument('--epoch-samples',type=int,default=1200)
    parser.add_argument('--lr',type=float,default=.0001)
    args=parser.parse_args()
    if args.epochs<=0 or args.epoch_samples<=0 or args.lr<=0:raise ValueError('Expected positive training parameters')
    for value in [args.prerequisite_run,args.data_name,args.run_name,args.initialization_name,args.smoke_name,args.recipe_name,*args.candidate_runs]:
        if Path(value).name!=value or value in ['.','..']:raise ValueError('Expected an experiment name within the existing work directory')
    unit=args.wait_unit;print('Waiting for '+unit,flush=True)
    while True:
        state=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','--value'],capture_output=True,text=True,check=True).stdout.strip()
        if state not in ['active','activating','deactivating']:break
        time.sleep(15)
    if json.loads((WORK/args.prerequisite_run/'run.json').read_text()).get('status')!='float_training_complete':
        raise RuntimeError('Preceding training experiment did not finish normally')
    smoke=json.loads((WORK/args.smoke_name).read_text());data=WORK/args.data_name
    if not smoke['passed']or smoke['data_manifest_sha256']!=hashlib.sha256((data/'manifest.json').read_bytes()).hexdigest():
        raise ValueError('Reviewed data smoke/identity mismatch')
    original=ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'
    baseline=torch.load(str(original),map_location='cpu')['validation'];paths=[original];candidates=[]
    for name in args.candidate_runs:
        directory=WORK/name;paths.append(directory/'best.pt');paths.extend(sorted(directory.glob('epoch_*.pt')))
    for path in paths:
        raw=path.read_bytes();saved=torch.load(io.BytesIO(raw),map_location='cpu');validation=saved['validation']
        focus=sum(validation['per_class'][c]['ap50']for c in ['cigarette','paper'])/2
        eligible=all(validation['per_class'][c]['ap50']>=baseline['per_class'][c]['ap50']-.03 for c in ['leaf','stone','bottle','person'])
        candidates.append(dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest(),epoch=saved['epoch'],eligible=eligible,
            selection_score=.5*validation['mean_ap50']+.5*focus,validation=validation,
            architecture=saved.get('run',{}).get('args',{}).get('architecture','official')))
    selected=max((r for r in candidates if r['eligible']),key=lambda r:r['selection_score'])
    raw=Path(selected['path']).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=selected['sha256']:raise ValueError('Selected checkpoint changed')
    saved=torch.load(io.BytesIO(raw),map_location='cpu');directory=WORK/args.initialization_name;directory.mkdir(exist_ok=False)
    checkpoint=directory/'initialization.pt'
    (directory/'launcher.py').write_bytes(LAUNCHER_BYTES)
    torch.save(dict(state_dict=saved['state_dict'],epoch=0,classes=saved['classes'],validation=saved['validation'],
        run=dict(args=dict(architecture=selected['architecture']),source_checkpoint=selected)),checkpoint)
    recipe=saved.get('run',{}).get('args',{});legacy=recipe.get('legacy_crops',not recipe.get('focus',False))
    command=[sys.executable,'-u',str(ROOT/'tools/fcos_selftest/train_native.py'),'--data',str(data),
        '--init-checkpoint',str(checkpoint),'--architecture',selected['architecture'],'--focus',
        '--output',str(WORK/args.run_name),'--epochs',str(args.epochs),'--epoch-samples',str(args.epoch_samples),'--lr',str(args.lr)]
    if legacy:command.append('--legacy-crops')
    center_fraction=args.known_center_negative_fraction
    if center_fraction is None:center_fraction=float(recipe.get('known_center_negative_fraction',0.))
    if center_fraction:command.extend(['--known-center-negative-fraction',str(center_fraction)])
    report=dict(candidates=candidates,selected=selected,command=command,
        initialization_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
        data_manifest_sha256=smoke['data_manifest_sha256'],
        launcher_args=vars(args),effective_known_center_negative_fraction=center_fraction,
        launcher_sha256=hashlib.sha256(LAUNCHER_BYTES).hexdigest(),
        note='Retain selected architecture/crop/sampling/optimizer. Source data and optional known-center supervision are explicit in command/launcher_args. Original/external validation and test bytes unchanged. Additional source views are not independent vehicle evaluation data.')
    (WORK/args.recipe_name).write_text(json.dumps(report,indent=2));print('Starting reviewed data experiment: '+json.dumps(selected),flush=True)
    del saved,raw
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
