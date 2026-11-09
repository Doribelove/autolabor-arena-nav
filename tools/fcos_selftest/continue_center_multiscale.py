#!/usr/bin/env python3
"""Run the measured paired-scale center experiment after the GIoU control."""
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
    state = dict(status='waiting_for_giou_control',
        scope='Auxiliary head offline training only; no queue reorder, production activation, final test or vehicle control.')
    def save():
        (WORK / 'center_multiscale_queue.json').write_text(json.dumps(state, indent=2))
    try:
        probe_file = WORK / 'center_aux_multiscale_probe/probe.json'
        probe = json.loads(probe_file.read_bytes())
        if not probe['passed'] or probe['steps'] != 4 or not probe['paired_initialization_exact']:
            raise ValueError('Actual paired-scale CUDA updates required')
        sources = dict(probe['source_sha256'])
        trainer = ROOT / 'tools/fcos_selftest/train_center_aux.py'
        sources[str(trainer)] = sha(trainer)
        def verify():
            for path, digest in sources.items():
                if sha(path) != digest:
                    raise ValueError('Measured training source changed: ' + path)
            for name, key in [('center_aux_feature_cache', 'cache_manifest_sha256'),
                              ('center_aux_feature_cache640', 'small_cache_manifest_sha256')]:
                if sha(WORK / name / 'manifest.json') != probe[key]:
                    raise ValueError('Measured actual feature cache changed')
        verify()
        state.update(probe_sha256=sha(probe_file), source_sha256=sources)
        save()
        while True:
            result = subprocess.run(['systemctl', '--user', 'show',
                'autolabor-fcos-center-aux-giou-train.service', '-p', 'ActiveState', '--value'],
                capture_output=True, text=True, check=True)
            if result.stdout.strip() not in ['active', 'activating', 'deactivating']:
                break
            time.sleep(15)
        previous = json.loads((WORK / 'train_center_aux_giou/run.json').read_bytes())
        if previous['status'] != 'float_training_complete' or previous['completed_epochs'] != 12:
            raise ValueError('Paired single-scale GIoU control did not finish normally')
        verify()
        command = [sys.executable, '-u', str(trainer),
            '--cache', str(WORK / 'center_aux_feature_cache'),
            '--cache-small', str(WORK / 'center_aux_feature_cache640'),
            '--output', str(WORK / 'train_center_aux_giou_multiscale'),
            '--epochs', '12', '--epoch-samples', '1200', '--box-giou-weight', '2',
            '--giou-probe', str(WORK / 'center_aux_giou_probe'),
            '--initialization-control', str(WORK / 'train_center_aux/best.pt')]
        state.update(status='training', command=command,
            single_scale_control_run_sha256=sha(WORK / 'train_center_aux_giou/run.json'))
        save()
        subprocess.run(command, cwd=ROOT, check=True)
        path = WORK / 'train_center_aux_giou_multiscale/run.json'
        if json.loads(path.read_bytes())['status'] != 'float_training_complete':
            raise ValueError('Paired-scale training did not complete normally')
        state.update(status='completed', run_sha256=sha(path))
        save()
    except Exception as error:
        state.update(status='failed', error=repr(error))
        save()
        raise


if __name__ == '__main__':
    main()
