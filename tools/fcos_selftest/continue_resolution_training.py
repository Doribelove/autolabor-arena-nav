#!/usr/bin/env python3
"""Queue one verified1280 experiment after the existing train-only sequence."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    state = dict(status='waiting_for_v13', scope='Offline training only; no ROS, sensors, final test or model activation.')
    def save():
        (WORK / 'resolution_training_queue.json').write_text(json.dumps(state, indent=2))
    try:
        smoke = json.loads((WORK / 'resolution_training_smoke/run.json').read_bytes())
        sources = json.loads((WORK / 'resolution_training_smoke/source_manifest.json').read_bytes())
        equivalence = json.loads((WORK / 'resolution_training_default_equivalence.json').read_bytes())
        if smoke['status'] != 'smoke_passed' or smoke['steps'] != 4 or smoke['input_size'] != 1280 or not equivalence['passed']:
            raise ValueError('Actual high-resolution forward/backward and default regression required')
        for record in sources:
            if sha(ROOT / record['path']) != record['sha256']:
                raise ValueError('Resolution trainer source differs from actual smoke: ' + record['path'])
        data = WORK / 'data_v13_natural_negatives'
        if sha(data / 'manifest.json') != smoke['data_manifest_sha256']:
            raise ValueError('Training data differs from actual smoke')
        state.update(smoke_sha256=sha(WORK / 'resolution_training_smoke/run.json'),
            default_equivalence_sha256=sha(WORK / 'resolution_training_default_equivalence.json'),
            data_manifest_sha256=smoke['data_manifest_sha256'])
        save()
        unit = 'autolabor-fcos-natural-negative-train.service'
        while True:
            query = subprocess.run(['systemctl', '--user', 'show', unit, '-p', 'ActiveState', '--value'],
                capture_output=True, text=True, check=True)
            if query.stdout.strip() not in ['active', 'activating', 'deactivating']:
                break
            time.sleep(15)
        previous = json.loads((WORK / 'train_v13_natural_negatives/run.json').read_bytes())
        if previous['status'] != 'float_training_complete':
            raise ValueError('Existing v13 training did not finish normally')
        # Preserve a controlled, immutable initialization. This run examines
        # training at1280 on v13 data; it is not a one-variable data ablation.
        checkpoint = WORK / 'train_v4_legacy_crops/best.pt'
        if sha(checkpoint) != smoke['initialization']['sha256']:
            raise ValueError('Initialization changed since actual smoke')
        for record in sources:
            if sha(ROOT / record['path']) != record['sha256']:
                raise ValueError('Source changed while queued; rerun numerical smoke before starting')
        command = [sys.executable, str(ROOT / 'tools/fcos_selftest/train_resolution.py'),
            '--data', str(data), '--init-checkpoint', str(checkpoint), '--size', '1280',
            '--output', str(WORK / 'train_v14_resolution1280'), '--epochs', '12',
            '--epoch-samples', '1600', '--lr', '.00005']
        (WORK / 'v14_command.json').write_text(json.dumps(command, indent=2))
        state.update(status='training_v14', command=command)
        save()
        subprocess.run(command, cwd=ROOT, check=True)
        completed = json.loads((WORK / 'train_v14_resolution1280/run.json').read_bytes())
        if completed['status'] != 'float_training_complete':
            raise ValueError('Resolution run ended without completed training')
        state.update(status='completed', run_sha256=sha(WORK / 'train_v14_resolution1280/run.json'))
        save()
    except Exception as error:
        state.update(status='failed', error=repr(error))
        save()
        raise


if __name__ == '__main__':
    main()
