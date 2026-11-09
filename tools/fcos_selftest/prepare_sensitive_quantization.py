#!/usr/bin/env python3
"""Prepare a small, evidence-selected backbone precision comparison."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def main():
    p=argparse.ArgumentParser();p.add_argument('--source-job',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    path=args.source_job/'build/fcos_selftest6_node_info.csv';raw=path.read_bytes()
    rows=list(csv.DictReader(raw.decode().splitlines()))
    selected=[r for r in rows if r['NodeType']=='Conv'and r['Node'].startswith('/model/backbone/')and
        '/_project_conv/'in r['Node']and r['Calibrated Cosine']not in ['', '--']and float(r['Calibrated Cosine'])<.8]
    if len(selected)!=4:raise ValueError('Expected the four measured low-similarity backbone projections; review a different graph explicitly')
    config=json.loads((args.source_job/'compile.yaml').read_text());out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    config['model_parameters']['working_dir']=str(out/'build')
    config['model_parameters']['node_info']={r['Node']:dict(InputType0='int16',InputType1='int16',OutputType='int16')for r in selected}
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    recipe=dict(source_job=str(args.source_job.resolve()),source_node_info_sha256=hashlib.sha256(raw).hexdigest(),
        selection='Backbone pointwise project Conv with measured calibrated cosine < .8; four nodes only.',
        selected=selected,requested_precision=config['model_parameters']['node_info'],
        note='Keep the original max/per-channel calibration, float weights and O0 compile options. Request 16-bit activation, weight and output only at selected projections. Actual supported types/BPU placement, accuracy and latency require compilation and board measurement.')
    (out/'precision_recipe.json').write_text(json.dumps(recipe,indent=2));print(json.dumps(dict(output=str(out),nodes=[r['Node']for r in selected])),flush=True)


if __name__=='__main__':main()
