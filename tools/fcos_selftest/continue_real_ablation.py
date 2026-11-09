#!/usr/bin/env python3
"""After the real-only experiment, vary only its crop recipe.

Both experiments start from the same v1 checkpoint and share source filters,
sampling, optimizer, loss and validation. No final test is opened here.
"""
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def main():
    print('Waiting for autolabor-fcos-real-train.service',flush=True)
    while True:
        query=subprocess.run(['systemctl','--user','show','autolabor-fcos-real-train.service','-p','ActiveState','--value'],
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        if query.stdout.strip()not in ('active','activating','deactivating'):break
        time.sleep(15)
    run=json.loads((WORK/'train_v3_real_only/run.json').read_text())
    if run.get('status')!='float_training_complete':raise RuntimeError('Previous ablation did not finish normally')
    command=[sys.executable,str(ROOT/'tools/fcos_selftest/train_native.py'),
        '--data',str(ROOT/'runtime/fcos_focus_20261108/data'),
        '--init-checkpoint',str(ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt'),
        '--output',str(WORK/'train_v4_legacy_crops'),'--focus','--exclude-sources','cigaux',
        '--legacy-crops','--epochs','12','--epoch-samples','1200','--lr','0.0001']
    (WORK/'v4_command.json').write_text(json.dumps(command,indent=2));print('Starting crop-only ablation',flush=True)
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
