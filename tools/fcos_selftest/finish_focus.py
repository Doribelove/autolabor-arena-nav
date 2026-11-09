#!/usr/bin/env python3
"""After the focus run, compare fixed checkpoints on untouched test data.

Then export the selected checkpoint. No navigation process or robot command is
started by this offline workflow.
"""
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_focus_20261108'
EVIDENCE=ROOT/'validation/fcos_focus_20261108'


def main():
    print('Waiting for autolabor-fcos-focus-train.service',flush=True)
    while True:
        state=subprocess.run(['systemctl','--user','show','autolabor-fcos-focus-train.service','-p','ActiveState','--value'],
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True).stdout.strip()
        if state not in ('active','activating','deactivating'):break
        time.sleep(15)
    run=json.loads((WORK/'train_v2/run.json').read_text())
    if run.get('status')!='float_training_complete':raise RuntimeError('Focus training did not complete')
    baseline=ROOT/'runtime/fcos_selftest_20261107/train_v1/best.pt';candidate=WORK/'train_v2/best.pt'
    for name,checkpoint in [('v1',baseline),('v2',candidate)]:
        subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/evaluate_focus.py'),
            '--checkpoint',str(checkpoint),'--data',str(WORK/'data'),'--split','test','--tiles',
            '--output',str(EVIDENCE/(name+'_test.json'))],check=True)
    first=json.loads((EVIDENCE/'v1_test.json').read_text());second=json.loads((EVIDENCE/'v2_test.json').read_text())
    comparison={}
    for mode in ('full','tiled'):
        comparison[mode]={label:dict(before=a['ap50'],after=second[mode]['per_class'][label]['ap50'],
            delta=second[mode]['per_class'][label]['ap50']-a['ap50'])for label,a in first[mode]['per_class'].items()}
    (EVIDENCE/'test_comparison.json').write_text(json.dumps(comparison,indent=2));print(json.dumps(comparison),flush=True)
    subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/export_native.py'),
        '--data',str(WORK/'data'),'--checkpoint',str(candidate),'--output',str(WORK/'export_final'),
        '--calibration-images','96'],check=True)
    (EVIDENCE/'completion.json').write_text(json.dumps(dict(status='float_evaluation_export_complete',
        test_comparison='test_comparison.json',onnx_export=str(WORK/'export_final'),hbm_compiled=False,
        navigation_model_changed=False),indent=2))


if __name__=='__main__':main()
