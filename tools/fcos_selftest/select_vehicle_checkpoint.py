#!/usr/bin/env python3
"""Choose a completed target-object checkpoint using a frozen validation rule."""
import argparse
import hashlib
import json
from pathlib import Path

CLASSES = ['cigarette', 'paper', 'leaf', 'stone', 'bottle', 'person']


def read(path):
    return json.loads(Path(path).read_bytes())


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--policy', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run, policy = read(args.run/'run.json'), read(args.policy)
    if run['data_manifest_sha256'] != policy['data_manifest_sha256']:
        raise ValueError('Frozen target data version differs')
    baseline = read(args.run/'baseline.json')
    if sha(args.run/'baseline.json') != policy['baseline_sha256']:
        raise ValueError('Actual initialization baseline differs')
    candidates = [(0, baseline, Path(run['args']['init_checkpoint']))]
    completed = args.run/'epochs.jsonl'
    if completed.exists():
        for line in completed.read_text().splitlines():
            row=json.loads(line)
            candidates.append((row['epoch'],row['validation'],args.run/('epoch_%02d.pt'%row['epoch'])))
    rows=[]
    for epoch, validation, checkpoint in candidates:
        if not checkpoint.is_file():
            raise ValueError('A completed validation checkpoint is missing')
        local,public = validation['vehicle']['ap50'],validation['public']['ap50']
        focus_retained=all(local[c]>=policy['local_focus_floor'][c] for c in CLASSES[:2])
        other_retained=all(public[c]>=policy['public_other_floor'][c] for c in CLASSES[2:])
        public_focus_retained=all(public[c]>=policy['public_focus_floor'][c] for c in CLASSES[:2])
        rows.append(dict(epoch=epoch,checkpoint=str(checkpoint.resolve()),vehicle_ap50=local,public_ap50=public,
            vehicle_five_class_mean_ap50=sum(local[c]for c in CLASSES[:5])/5,
            target_eligible=focus_retained and other_retained,
            balanced_eligible=focus_retained and other_retained and public_focus_retained))
    selected={}
    for kind,key in [('target','target_eligible'),('balanced','balanced_eligible')]:
        eligible=[row for row in rows if row[key]]
        if eligible:
            winner=max(eligible,key=lambda row:(row['vehicle_five_class_mean_ap50'],
                min(row['vehicle_ap50'][c]for c in CLASSES[:2]),-row['epoch']))
            selected[kind]=dict(winner,checkpoint_sha256=sha(winner['checkpoint']))
    result=dict(status='selected_from_completed_epochs',training_status_snapshot=run['status'],
        policy_sha256=sha(args.policy),run_json_sha256=sha(args.run/'run.json'),candidates=rows,selected=selected,
        scope='Vehicle-five-class validation macro AP50 selection under frozen retention floors. No test scores, official competition score, BPU deployment or production selection claim.')
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(completed_candidates=len(rows),selected={k:dict(epoch=v['epoch'],mean_ap50=v['vehicle_five_class_mean_ap50'],vehicle_ap50=v['vehicle_ap50'])for k,v in selected.items()}),ensure_ascii=False))


if __name__=='__main__':main()
