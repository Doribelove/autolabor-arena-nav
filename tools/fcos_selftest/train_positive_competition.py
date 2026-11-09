#!/usr/bin/env python3
"""Apply one positive-only CE recipe through the unchanged1280 trainer."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import train_resolution as trainer
from positive_competition import PositiveCompetitionLoss

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--proof', type=Path, required=True)
    parser.add_argument('--queue', type=Path, required=True)
    parser.add_argument('--wait-unit')
    parser.add_argument('--prerequisite-run', type=Path)
    parser.add_argument('--init-checkpoint', type=Path)
    parser.add_argument('--weight', type=float, default=.5)
    parser.add_argument('--epochs', type=int, default=6)
    parser.add_argument('--epoch-samples', type=int, default=1600)
    parser.add_argument('--lr', type=float, default=.00002)
    parser.add_argument('--smoke-steps', type=int, default=0)
    args = parser.parse_args()
    args.data, args.output, args.proof = args.data.resolve(), args.output.resolve(), args.proof.resolve()
    state = dict(status='checking_actual_criterion_proof',
        scope='One private positive-only six-way CE experiment; source data and existing trainer files unchanged, no final test or production activation.')
    def save():
        args.queue.write_text(json.dumps(state, indent=2))
    try:
        proof_path = args.proof / 'run.json'
        proof = json.loads(proof_path.read_bytes())
        source_path = args.proof / 'source_manifest.json'
        sources = json.loads(source_path.read_bytes())
        manifest = json.loads((args.data / 'manifest.json').read_bytes())
        if (proof['status'] != 'smoke_passed' or proof['steps'] != 4 or proof['weight'] != args.weight
                or proof['input_size'] != 1280 or not proof['negative_only_ce_exact_zero']
                or proof['data_manifest_sha256'] != sha(args.data / 'manifest.json')
                or proof['source_manifest_sha256'] != sha(source_path)):
            raise ValueError('Completed mixed-six-source criterion/backprop proof required')
        def verify():
            for row in sources:
                if sha(ROOT / row['path']) != row['sha256']:
                    raise ValueError('Actual criterion probe source changed: ' + row['path'])
            if sha(args.data / 'manifest.json') != proof['data_manifest_sha256']:
                raise ValueError('Reviewed training data changed')
            for name, digest in manifest['preserved_split_sha256'].items():
                if sha(args.data / name) != digest:
                    raise ValueError('Protected evaluation split changed')
        verify()
        state.update(weight=args.weight, data_manifest_sha256=proof['data_manifest_sha256'],
            actual_criterion_proof_sha256=sha(proof_path), epochs=args.epochs, epoch_samples=args.epoch_samples, lr=args.lr)
        save()
        if args.wait_unit:
            if not args.prerequisite_run or args.init_checkpoint:
                raise ValueError('Named actual prerequisite run required for queued mode')
            state['status'] = 'waiting_for_prerequisite'
            while True:
                query = subprocess.check_output(['systemctl','--user','show',args.wait_unit,
                    '-p','MainPID','-p','ActiveState','-p','ExecMainStatus'],text=True)
                current = dict(row.split('=',1) for row in query.splitlines())
                state['prerequisite_observed'] = dict(unit=args.wait_unit, **current); save()
                if current['ActiveState'] not in ['active','activating','deactivating']:
                    if current['ExecMainStatus'] != '0':
                        raise ValueError('Actual prerequisite training failed')
                    break
                if not (Path('/proc') / current['MainPID']).exists():
                    raise ValueError('Expected the live prerequisite process')
                time.sleep(15)
            previous = args.prerequisite_run / 'run.json'
            if json.loads(previous.read_bytes())['status'] != 'float_training_complete':
                raise ValueError('Actual prerequisite did not finish normally')
            checkpoint = (args.prerequisite_run / 'best.pt').resolve()
            state['prerequisite_run_sha256'] = sha(previous)
        else:
            if not args.init_checkpoint:
                raise ValueError('Explicit initialization checkpoint required')
            checkpoint = args.init_checkpoint.resolve()
        verify()
        criterion = PositiveCompetitionLoss(args.weight)
        trainer.supervised_loss = criterion
        original_save = trainer.save_checkpoint
        criterion_metadata = dict(weight=args.weight, matched_positive_only=True,
            background_class_competition=False, inference_architecture_unchanged=True,
            actual_criterion_proof_sha256=sha(proof_path), loss_source_sha256=sha(Path(__file__).with_name('positive_competition.py')),
            wrapper_sha256=sha(__file__))
        def annotate(run):
            run['positive_competition'] = criterion_metadata
            if 'positive-only six-class CE' not in run['recipe']:
                run['recipe'] += ' + positive-only six-class CE weight%g.' % args.weight
            path = args.output / 'source_manifest.json'
            records = json.loads(path.read_bytes())
            known = {r['path'] for r in records}
            for source in [Path(__file__),Path(__file__).with_name('positive_competition.py')]:
                relative = source.resolve().relative_to(ROOT)
                if str(relative) not in known:
                    destination = args.output/'source'/relative
                    destination.parent.mkdir(parents=True,exist_ok=True); destination.write_bytes(source.read_bytes())
                    records.append(dict(path=str(relative),sha256=sha(source)))
            path.write_text(json.dumps(records,indent=2))
        def save_checkpoint(path, **metadata):
            if 'run' in metadata:
                annotate(metadata['run'])
            original_save(path, **metadata)
        trainer.save_checkpoint = save_checkpoint
        command = [str(Path(trainer.__file__).resolve()),'--data',str(args.data),'--init-checkpoint',str(checkpoint),
            '--output',str(args.output),'--size','1280','--epochs',str(args.epochs),
            '--epoch-samples',str(args.epoch_samples),'--lr',str(args.lr)]
        if args.smoke_steps:
            command += ['--smoke-steps',str(args.smoke_steps)]
        state.update(status='actual_trainer_running', command=command, initialization_sha256=sha(checkpoint),
            criterion=criterion_metadata, last_loss_call=None); save()
        sys.argv = command
        trainer.main()
        path = args.output/'run.json';run = json.loads(path.read_bytes()); annotate(run)
        path.write_text(json.dumps(run,indent=2))
        expected_status = 'smoke_passed' if args.smoke_steps else 'float_training_complete'
        if run['status'] != expected_status or criterion.last_stats is None:
            raise ValueError('Patched actual trainer did not complete/use the new criterion')
        state.update(status='integration_smoke_passed' if args.smoke_steps else 'complete',
            run_sha256=sha(path), last_loss_call=criterion.last_stats); save()
    except Exception as error:
        state.update(status='failed',error=repr(error));save();raise


if __name__ == '__main__':
    main()
