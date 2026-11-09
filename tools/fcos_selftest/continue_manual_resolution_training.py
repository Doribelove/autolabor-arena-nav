#!/usr/bin/env python3
"""Continue the existing offline training queue with reviewed road photographs."""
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
    state = dict(status='waiting_for_v14', prerequisite_unit='autolabor-fcos-resolution1280-train.service',
        scope='Offline FCOS training only; preserves existing queue order, fixed evaluation files and production model.')
    path = WORK / 'hasegawa_training_queue.json'
    def save():
        path.write_text(json.dumps(state, indent=2))
    try:
        smoke_path = WORK / 'hasegawa_training_smoke/run.json'
        smoke = json.loads(smoke_path.read_bytes())
        sources_path = WORK / 'hasegawa_training_smoke/source_manifest.json'
        sources = json.loads(sources_path.read_bytes())
        data = WORK / 'data_v15_hasegawa_manual'
        manifest = json.loads((data / 'manifest.json').read_bytes())
        if (smoke['status'] != 'smoke_passed' or smoke['steps'] != 4 or smoke['input_size'] != 1280
                or smoke['actual_new_source_photos'] != 8 or not manifest['training_eligible']
                or sha(data / 'manifest.json') != smoke['data_manifest_sha256']
                or sha(sources_path) != smoke['source_manifest_sha256']):
            raise ValueError('New-source actual CUDA smoke/data/source proof differs')
        for row in sources:
            if sha(ROOT / row['path']) != row['sha256']:
                raise ValueError('Source differs from actual CUDA smoke: ' + row['path'])
        state.update(data_manifest_sha256=sha(data / 'manifest.json'), smoke_sha256=sha(smoke_path),
            source_manifest_sha256=sha(sources_path), planned_epochs=8, planned_samples_per_epoch=1600,
            planned_lr=.00002, added_train_photos=manifest['added_train_images'],
            added_cigarette_training_boxes=manifest['added_cigarette_training_boxes'])
        save()
        while True:
            result = subprocess.run(['systemctl', '--user', 'show', state['prerequisite_unit'], '-p', 'ActiveState', '--value'],
                check=True, capture_output=True, text=True)
            if result.stdout.strip() not in ['active', 'activating', 'deactivating']:
                break
            time.sleep(15)
        completed = json.loads((WORK / 'train_v14_resolution1280/run.json').read_bytes())
        if completed['status'] != 'float_training_complete':
            raise ValueError('Existing v14 did not finish normally')
        for row in sources:
            if sha(ROOT / row['path']) != row['sha256']:
                raise ValueError('Source changed while queued: ' + row['path'])
        if sha(data / 'manifest.json') != state['data_manifest_sha256']:
            raise ValueError('Reviewed new-source data changed while queued')
        for name, digest in manifest['preserved_split_sha256'].items():
            if sha(data / name) != digest:
                raise ValueError('Protected evaluation identity changed')
        checkpoint = WORK / 'train_v14_resolution1280/best.pt'
        command = [sys.executable, str(ROOT / 'tools/fcos_selftest/train_resolution.py'), '--data', str(data),
            '--init-checkpoint', str(checkpoint), '--size', '1280', '--output', str(WORK / 'train_v15_hasegawa1280'),
            '--epochs', '8', '--epoch-samples', '1600', '--lr', '.00002']
        state.update(status='training_v15', command=command, initialization_sha256=sha(checkpoint))
        (WORK / 'v15_command.json').write_text(json.dumps(command, indent=2))
        save()
        subprocess.run(command, cwd=ROOT, check=True)
        result_path = WORK / 'train_v15_hasegawa1280/run.json'
        if json.loads(result_path.read_bytes())['status'] != 'float_training_complete':
            raise ValueError('New-source training ended without completed status')
        state.update(status='completed', run_sha256=sha(result_path))
        save()
    except Exception as error:
        state.update(status='failed', error=repr(error))
        save()
        raise


if __name__ == '__main__':
    main()
