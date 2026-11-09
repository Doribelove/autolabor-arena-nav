#!/usr/bin/env python3
"""Append clean author-labeled ground cigarettes after the existing v15 run."""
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
    state = dict(status='waiting_for_v15', scope='Clean train-only main-detector continuation; existing sequence preserved. No final-test, production model or vehicle operation.')
    def save():
        (WORK / 'eyad_clean_training_queue.json').write_text(json.dumps(state, indent=2))
    try:
        data = WORK / 'data_v17_eyad_identity'
        smoke_path = WORK / 'eyad_clean_training_smoke/run.json'
        smoke = json.loads(smoke_path.read_bytes())
        source_path = WORK / 'eyad_clean_training_smoke/source_manifest.json'
        sources = json.loads(source_path.read_bytes())
        manifest = json.loads((data / 'manifest.json').read_bytes())
        if (smoke['status'] != 'smoke_passed' or smoke['steps'] != 4 or smoke['actual_new_source_photos'] != 8
                or smoke['input_size'] != 1280 or not manifest['training_eligible']
                or (data / 'REVOCATION.json').exists() or smoke['data_manifest_sha256'] != sha(data / 'manifest.json')
                or smoke['source_manifest_sha256'] != sha(source_path)
                or manifest['added_train_images'] != 68 or manifest['added_cigarette_training_boxes'] != 68):
            raise ValueError('Actual clean-source CUDA/data proof differs')
        def verify():
            for row in sources:
                if sha(ROOT / row['path']) != row['sha256']:
                    raise ValueError('Source differs from actual clean-data smoke: ' + row['path'])
            if sha(data / 'manifest.json') != smoke['data_manifest_sha256']:
                raise ValueError('Clean train-only data changed')
            for name, digest in manifest['preserved_split_sha256'].items():
                if sha(data / name) != digest:
                    raise ValueError('Protected evaluation annotation changed')
        verify()
        state.update(data_manifest_sha256=sha(data / 'manifest.json'), smoke_sha256=sha(smoke_path),
            source_manifest_sha256=sha(source_path), epochs=8, samples_per_epoch=1600, lr=.00002)
        save()
        unit = 'autolabor-fcos-hasegawa-train.service'
        while True:
            actual = subprocess.check_output(['systemctl', '--user', 'show', unit, '-p', 'ActiveState', '-p', 'MainPID'], text=True)
            observed = dict(line.split('=', 1) for line in actual.splitlines())
            state['prerequisite_observed'] = observed
            save()
            if observed['ActiveState'] not in ['active', 'activating', 'deactivating']:
                break
            time.sleep(15)
        previous_path = WORK / 'train_v15_hasegawa1280/run.json'
        previous = json.loads(previous_path.read_bytes())
        if previous['status'] != 'float_training_complete':
            raise ValueError('Existing v15 run did not finish normally')
        verify()
        checkpoint = WORK / 'train_v15_hasegawa1280/best.pt'
        command = [sys.executable, '-u', str(ROOT / 'tools/fcos_selftest/train_resolution.py'), '--data', str(data),
            '--init-checkpoint', str(checkpoint), '--size', '1280', '--output', str(WORK / 'train_v18_eyad1280'),
            '--epochs', '8', '--epoch-samples', '1600', '--lr', '.00002']
        state.update(status='training_v18', command=command, initialization_sha256=sha(checkpoint),
            prerequisite_run_sha256=sha(previous_path))
        save()
        subprocess.run(command, cwd=ROOT, check=True)
        path = WORK / 'train_v18_eyad1280/run.json'
        if json.loads(path.read_bytes())['status'] != 'float_training_complete':
            raise ValueError('Clean-source main training ended without completion')
        state.update(status='completed', run_sha256=sha(path))
        save()
    except Exception as error:
        state.update(status='failed', error=repr(error))
        save()
        raise


if __name__ == '__main__':
    main()
