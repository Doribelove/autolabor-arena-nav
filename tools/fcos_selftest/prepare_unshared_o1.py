#!/usr/bin/env python3
"""Recompile the actually board-validated unshared FCOS PTQ with O1 only."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-job',type=Path,default=WORK/'ptq_v4_1280_unshared')
    parser.add_argument('--board-report',type=Path,default=WORK/'six_v4_1280_unshared_validation/comparison.json')
    args=parser.parse_args()
    source=args.source_job.resolve();report=json.loads(args.board_report.read_bytes())
    completion=json.loads((source/'process.json').read_bytes());model=source/'build/fcos_selftest6.hbm'
    if completion['returncode']!=0 or sha(model)!=report['hbm_sha256']:
        raise ValueError('Actual completed compiler and matching full166 board validation required')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    quantized=source/'build/fcos_selftest6_ptq_model.onnx';destination=out/'fcos_selftest6_ptq.onnx';os.link(quantized,destination)
    config=json.loads((source/'compile.yaml').read_bytes());config['model_parameters']['working_dir']=str(out/'build')
    if config['compiler_parameters']['optimize_level']!='O0':raise ValueError('Expected actually measured O0 source')
    config['compiler_parameters']['optimize_level']='O1';(out/'compile.yaml').write_text(json.dumps(config,indent=2))
    shutil.copyfile(source/'job.json',out/'job.json')
    verification=dict(passed=True,output_sha256=sha(destination),source_ptq_sha256=sha(quantized),
        source_actual_hbm_sha256=report['hbm_sha256'],source_board_report_sha256=sha(args.board_report),
        quantized_weights_and_calibration_unchanged=True,optimization='O0->O1 only',
        source_board_vendor_task_p95_ms=report['bpu_timing_ms']['vendor_infer_ms']['p95'],
        source_board_ap50_drop=report['ap50_drop'],
        scope='Same actual validated saved PTQ, no new calibration, training or float corrections. O1 rounding, full166 precision, device placement and real latency still require actual board measurement.')
    (out/'verification.json').write_text(json.dumps(verification,indent=2));(out/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(verification),flush=True)


if __name__=='__main__':main()
