#!/usr/bin/env python3
"""Compile an existing quantized BC into a fresh, reproducible output directory."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]


def main():
    p=argparse.ArgumentParser();p.add_argument('--source-job',type=Path,required=True);p.add_argument('--bc',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--opt-level',choices=['O0','O1','O2'],default='O0')
    p.add_argument('--timeout',type=int,default=7200);args=p.parse_args()
    if args.timeout<=0:raise ValueError('Expected positive compilation timeout')
    config=json.loads((args.source_job/'compile.yaml').read_text());bc=args.bc.resolve(strict=True)
    if bc.suffix!='.bc':raise ValueError('Expected an actual quantized BC artifact')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    config['model_parameters']['working_dir']=str(out/'build');config['compiler_parameters']['optimize_level']=args.opt_level
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    (out/'source.json').write_text(json.dumps(dict(source_job=str(args.source_job.resolve()),source_bc=str(bc),
        source_bc_sha256=hashlib.sha256(bc.read_bytes()).hexdigest(),optimize_level=args.opt_level,timeout_s=args.timeout,
        note='Compile the existing quantized model; no new calibration or weight training.'),indent=2))
    command=[sys.executable,str(ROOT/'tools/fcos_selftest/oe391_run.py'),'--engine','box64','--preload-mode','full','--timeout',str(args.timeout),
        '--cwd',str(out),'--report',str(out/'process.json'),'--','-m','horizon_tc_ui.hb_compile','--model',str(bc),'--config',str(out/'compile.yaml')]
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
