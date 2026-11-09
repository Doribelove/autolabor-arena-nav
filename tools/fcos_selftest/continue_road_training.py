#!/usr/bin/env python3
"""Run the real Road supplement after both controlled ablations finish."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'
OTHER=('leaf','stone','bottle','person')


def main():
    for unit in ['autolabor-fcos-real-train.service','autolabor-fcos-crop-ablation.service']:
        print('Waiting for '+unit,flush=True)
        while True:
            query=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','--value'],capture_output=True,text=True,check=True)
            if query.stdout.strip()not in ('active','activating','deactivating'):break
            time.sleep(15)
    for name in ['train_v3_real_only','train_v4_legacy_crops']:
        if json.loads((WORK/name/'run.json').read_text()).get('status')!='float_training_complete':
            raise RuntimeError('Required ablation did not finish: '+name)
    import torch
    original=ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'
    baseline=torch.load(str(original),map_location='cpu')['validation']
    candidates=[]
    for path,legacy in [(original,True),(WORK/'train_v3_real_only/best.pt',False),(WORK/'train_v4_legacy_crops/best.pt',True)]:
        # Read a single immutable byte snapshot for score and source identity.
        import io
        raw=path.read_bytes();saved=torch.load(io.BytesIO(raw),map_location='cpu');v=saved['validation']
        focus=sum(v['per_class'][c]['ap50']for c in ('cigarette','paper'))/2
        eligible=all(v['per_class'][c]['ap50']>=baseline['per_class'][c]['ap50']-.03 for c in OTHER)
        candidates.append(dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest(),epoch=saved['epoch'],legacy_crops=legacy,
            selection_score=.5*v['mean_ap50']+.5*focus,eligible=eligible,validation=v))
    selected=max((r for r in candidates if r['eligible']),key=lambda r:r['selection_score'])
    command=[sys.executable,'-u',str(ROOT/'tools/fcos_selftest/train_native.py'),
        '--data',str(WORK/'data_v5b_real_stratified'),'--init-checkpoint',selected['path'],
        '--output',str(WORK/'train_v5_road_real'),'--focus','--epochs','12',
        '--epoch-samples','1200','--lr','0.0001']
    if selected['legacy_crops']:command.append('--legacy-crops')
    (WORK/'v5_command.json').write_text(json.dumps(dict(candidates=candidates,selected=selected,command=command,
        note='Validation-only model selection, unchanged fixed test. Other-class AP50 loss limited to .03 for initialization.'),indent=2))
    print('Starting Road real-photo supplement: '+json.dumps(selected),flush=True)
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
