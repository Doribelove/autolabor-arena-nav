#!/usr/bin/env python3
"""Insert the validated ROI fine-tune after v10 without concurrent optimizers."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'
LAUNCHER_BYTES = Path(__file__).read_bytes()


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    unit = 'autolabor-fcos-hard-crop-train.service'
    print('Waiting for ' + unit, flush=True)
    while True:
        state = subprocess.run(['systemctl', '--user', 'show', unit, '-p', 'ActiveState', '--value'],
                               capture_output=True, text=True, check=True).stdout.strip()
        if state not in ['active', 'activating', 'deactivating']:
            break
        time.sleep(15)
    if json.loads((WORK / 'train_v10_taco_hard_crops/run.json').read_bytes())['status'] != 'float_training_complete':
        raise ValueError('Preceding detector training did not complete normally')
    smoke = json.loads((WORK / 'refiner_training_smoke_v2/run.json').read_bytes())
    manifest = WORK / 'refiner_objects_confusers/manifest.json'
    checkpoint = WORK / 'refiner_linear_v4_backbone/fitted.pt'
    if smoke['status'] != 'smoke_passed' or smoke['manifest_sha256'] != sha(manifest) or smoke['initialization_sha256'] != sha(checkpoint):
        raise ValueError('Actual ROI training smoke/source identity differs')
    if smoke['source_sha256']['train_refiner.py'] != sha(ROOT / 'tools/fcos_selftest/train_refiner.py'):
        raise ValueError('Fine-tuning implementation differs from verified smoke')
    command = [sys.executable, '-u', str(ROOT / 'tools/fcos_selftest/train_refiner.py'),
        '--manifest', str(manifest), '--source', str(ROOT / 'runtime/fcos_selftest_20261107/Heal-main'),
        '--init-checkpoint', str(checkpoint), '--proposals', str(WORK / 'v4_native_tiles/predictions.json'),
        '--epochs', '20', '--epoch-samples', '1500', '--batch-size', '16', '--lr', '.0001',
        '--backbone-lr', '.000001', '--output', str(WORK / 'train_refiner_finetune20')]
    directory = WORK / 'refiner_finetune_initialization'
    directory.mkdir(exist_ok=False)
    (directory / 'launcher.py').write_bytes(LAUNCHER_BYTES)
    report = dict(command=command, initialization_sha256=sha(checkpoint), manifest_sha256=sha(manifest),
        smoke_report=str(WORK / 'refiner_training_smoke_v2/run.json'), smoke_sha256=sha(WORK / 'refiner_training_smoke_v2/run.json'),
        launcher_sha256=hashlib.sha256(LAUNCHER_BYTES).hexdigest(),
        scope='20epoch ROI fine-tune from the measured v4-backbone linear head, after v10. Actual validation proposals every1/5/10/15/20; initial model kept as fallback. No test split or automatic deployment.')
    (WORK / 'refiner_finetune_command.json').write_text(json.dumps(report, indent=2))
    print('Starting ROI fine-tune: ' + json.dumps(command), flush=True)
    subprocess.run(command, cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
