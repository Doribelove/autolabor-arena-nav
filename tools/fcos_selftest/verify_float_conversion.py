#!/usr/bin/env python3
"""Compare converter-optimized ONNX with the verified original float graph."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort


def main():
    p=argparse.ArgumentParser();p.add_argument('--original',type=Path,required=True);p.add_argument('--converted',type=Path,required=True)
    p.add_argument('--calibration',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    sessions=[ort.InferenceSession(str(path),options,providers=['CPUExecutionProvider'])for path in [args.original,args.converted]]
    records=[]
    for path in sorted(args.calibration.glob('*.npy'))[:3]:
        data=np.load(path);values=[s.run(None,{s.get_inputs()[0].name:data})for s in sessions]
        if len(values[0])!=15 or len(values[1])!=15:raise ValueError('FCOS output count changed')
        differences=[]
        for first,second in zip(*values):
            np.testing.assert_allclose(first,second,rtol=1e-3,atol=1e-3)
            differences.append(dict(shape=list(first.shape),maximum_abs=float(np.max(np.abs(first-second)))))
        records.append(dict(input=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),outputs=differences))
    if not records:raise ValueError('No calibration inputs')
    report=dict(passed=True,original_sha256=hashlib.sha256(args.original.read_bytes()).hexdigest(),
        converted_sha256=hashlib.sha256(args.converted.read_bytes()).hexdigest(),records=records,
        scope='Float conversion equivalence only; not quantization accuracy or vehicle accuracy')
    args.output.write_text(json.dumps(report,indent=2));print(json.dumps(dict(passed=True,samples=len(records),
        maximum_abs=max(o['maximum_abs']for r in records for o in r['outputs']))),flush=True)


if __name__=='__main__':main()
