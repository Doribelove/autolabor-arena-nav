#!/usr/bin/env python3
"""Append one reviewed-data1280 run after a named real training prerequisite."""
import argparse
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
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--smoke', type=Path, required=True)
    parser.add_argument('--wait-unit', required=True)
    parser.add_argument('--prerequisite-run', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--queue', type=Path, required=True)
    args = parser.parse_args()
    state = dict(status='validating_reviewed_data', scope='Actual train-only continuation; existing sequence and final tests unchanged. No production activation or vehicle operation.')
    def save():
        args.queue.write_text(json.dumps(state, indent=2))
    try:
        manifest = json.loads((args.data / 'manifest.json').read_bytes())
        smoke = json.loads((args.smoke / 'run.json').read_bytes())
        source_path = args.smoke / 'source_manifest.json'
        sources = json.loads(source_path.read_bytes())
        if (smoke['status'] != 'smoke_passed' or smoke['steps'] != 4 or smoke['input_size'] != 1280
                or not smoke.get('extra_source_photos_exact') or smoke['actual_new_source_photos'] != 8
                or not manifest['training_eligible'] or (args.data / 'REVOCATION.json').exists()
                or smoke['data_manifest_sha256'] != sha(args.data / 'manifest.json')
                or smoke['source_manifest_sha256'] != sha(source_path)):
            raise ValueError('Actual extra-source CUDA/data proof required')
        def verify():
            if sha(args.data / 'manifest.json') != smoke['data_manifest_sha256']:
                raise ValueError('Reviewed data changed')
            for name, digest in manifest['preserved_split_sha256'].items():
                if sha(args.data / name) != digest:
                    raise ValueError('Protected evaluation annotation changed')
            for row in sources:
                if sha(ROOT / row['path']) != row['sha256']:
                    raise ValueError('Actual CUDA source changed: ' + row['path'])
        verify()
        state.update(status='waiting_for_prerequisite', data_manifest_sha256=sha(args.data / 'manifest.json'),
            smoke_sha256=sha(args.smoke / 'run.json'), source_manifest_sha256=sha(source_path),
            epochs=8, epoch_samples=1600, input_size=1280, lr=.00002)
        save()
        while True:
            actual = subprocess.check_output(['systemctl', '--user', 'show', args.wait_unit,
                '-p', 'MainPID', '-p', 'ActiveState', '-p', 'ExecMainStatus'], text=True)
            value = dict(line.split('=', 1) for line in actual.splitlines())
            state['prerequisite_observed'] = dict(unit=args.wait_unit, **value)
            save()
            if value['ActiveState'] not in ['active', 'activating', 'deactivating']:
                if value['ExecMainStatus'] != '0':
                    raise ValueError('Prerequisite training service failed')
                break
            if int(value['MainPID']) == 0 or not (Path('/proc') / value['MainPID']).exists():
                raise ValueError('Prerequisite has no live process')
            time.sleep(15)
        previous = args.prerequisite_run / 'run.json'
        if json.loads(previous.read_bytes())['status'] != 'float_training_complete':
            raise ValueError('Actual prerequisite training is not complete')
        verify()
        checkpoint = args.prerequisite_run / 'best.pt'
        command = [sys.executable, '-u', str(ROOT / 'tools/fcos_selftest/train_resolution.py'),
            '--data', str(args.data.resolve()), '--init-checkpoint', str(checkpoint.resolve()), '--size', '1280',
            '--output', str(args.run.resolve()), '--epochs', '8', '--epoch-samples', '1600', '--lr', '.00002']
        state.update(status='training', prerequisite_run_sha256=sha(previous), initialization_sha256=sha(checkpoint), command=command)
        save()
        subprocess.run(command, cwd=ROOT, check=True)
        result = args.run / 'run.json'
        if json.loads(result.read_bytes())['status'] != 'float_training_complete':
            raise ValueError('Training ended without completed result')
        state.update(status='complete', run_sha256=sha(result)); save()
    except Exception as error:
        state.update(status='failed', error=repr(error)); save(); raise


if __name__ == '__main__':
    main()
