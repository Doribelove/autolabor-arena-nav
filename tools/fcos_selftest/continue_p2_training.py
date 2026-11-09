#!/usr/bin/env python3
"""After data/crop experiments, test the P2 branch on the same real data."""
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import time

import torch

from native_float import build_model
from native_p2 import augment_p2

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def main():
    unit='autolabor-fcos-road-train.service';print('Waiting for '+unit,flush=True)
    while True:
        query=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','--value'],capture_output=True,text=True,check=True)
        if query.stdout.strip()not in ('active','activating','deactivating'):break
        time.sleep(15)
    if json.loads((WORK/'train_v5_road_real/run.json').read_text()).get('status')!='float_training_complete':
        raise RuntimeError('Real-photo supplement did not complete normally')
    original=ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'
    baseline=torch.load(str(original),map_location='cpu')['validation'];candidates=[]
    paths=[original,*[WORK/name/'best.pt'for name in ['train_v3_real_only','train_v4_legacy_crops','train_v5_road_real']]]
    paths+=sorted((WORK/'train_v5_road_real').glob('epoch_*.pt'))
    for path in paths:
        raw=path.read_bytes();saved=torch.load(io.BytesIO(raw),map_location='cpu');v=saved['validation']
        focus=sum(v['per_class'][c]['ap50']for c in ('cigarette','paper'))/2
        eligible=all(v['per_class'][c]['ap50']>=baseline['per_class'][c]['ap50']-.03 for c in ['leaf','stone','bottle','person'])
        candidates.append(dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest(),epoch=saved['epoch'],eligible=eligible,
            selection_score=.5*v['mean_ap50']+.5*focus,validation=v))
    selected=max((r for r in candidates if r['eligible']),key=lambda r:r['selection_score'])
    raw=Path(selected['path']).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=selected['sha256']:raise ValueError('Selected weights changed')
    saved=torch.load(io.BytesIO(raw),map_location='cpu');source=ROOT/'runtime/fcos_selftest_20261107/Heal-main'
    model=build_model(source);model.load_state_dict(saved['state_dict'],strict=True);augment_p2(model)
    directory=WORK/'p2_initialization';directory.mkdir(exist_ok=False)
    checkpoint=directory/'initialization.pt'
    run=dict(args=dict(architecture='p2_lateral'),status='converted_initialization_not_trained',source_checkpoint=selected)
    torch.save(dict(state_dict=model.state_dict(),epoch=0,run=run),checkpoint)
    recipe=saved.get('run',{}).get('args',{});legacy=recipe.get('legacy_crops',not recipe.get('focus',False))
    command=[sys.executable,'-u',str(ROOT/'tools/fcos_selftest/train_native.py'),
        '--data',str(WORK/'data_v5b_real_stratified'),'--init-checkpoint',str(checkpoint),
        '--architecture','p2_lateral','--output',str(WORK/'train_v6_p2_real'),'--focus',
        '--epochs','12','--epoch-samples','1200','--lr','0.0001']
    if legacy:command.append('--legacy-crops')
    report=dict(candidates=candidates,selected=selected,command=command,
        initialization_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
        branch_source_sha256=hashlib.sha256((ROOT/'tools/fcos_selftest/native_p2.py').read_bytes()).hexdigest(),
        note='New P2 branch, same real data/sampling/loss/optimizer recipe. Fixed tests unopened; no production deployment.')
    (WORK/'v6_command.json').write_text(json.dumps(report,indent=2));print('Starting P2 experiment: '+json.dumps(selected),flush=True)
    del model,saved,raw
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
