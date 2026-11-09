#!/usr/bin/env python3
"""Concretize ONNX output metadata from recorded verified float tensor shapes.

The graph computation and weights stay identical. Compare original/static
models with ONNX Runtime before using the new file for PTQ.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort


def main():
    p=argparse.ArgumentParser();p.add_argument('--export',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    report=json.loads((args.export/'export.json').read_text());source=args.export/'fcos_selftest6.onnx'
    if hashlib.sha256(source.read_bytes()).hexdigest()!=report['onnx_sha256']:raise ValueError('Export file changed')
    model=onnx.load(str(source));shapes={r['name']:r['shape']for r in report['onnx_outputs']}
    for value in model.graph.output:
        if value.name not in shapes:raise ValueError('Unverified output name')
        del value.type.tensor_type.shape.dim[:]
        for size in shapes[value.name]:value.type.tensor_type.shape.dim.add().dim_value=size
    model=onnx.shape_inference.infer_shapes(model,strict_mode=True);onnx.checker.check_model(model)
    args.output.parent.mkdir(parents=True,exist_ok=True);onnx.save(model,str(args.output))
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    before=ort.InferenceSession(str(source),options,providers=['CPUExecutionProvider']);after=ort.InferenceSession(str(args.output),options,providers=['CPUExecutionProvider'])
    differences=[]
    for row in report['calibration'][:3]:
        data=np.fromfile(row['file'],np.float32).reshape(1,3,896,896)
        for a,b in zip(before.run(None,{'images_yuv444':data}),after.run(None,{'images_yuv444':data})):
            np.testing.assert_allclose(a,b,atol=1e-5,rtol=1e-5);differences.append(float(np.max(np.abs(a-b))))
    record=dict(original_sha256=report['onnx_sha256'],output_sha256=hashlib.sha256(args.output.read_bytes()).hexdigest(),
        output_shapes=shapes,calibration_comparisons=len(differences),maximum_abs_difference=max(differences),computation_changed=False)
    args.output.with_suffix('.json').write_text(json.dumps(record,indent=2));print(json.dumps(record),flush=True)


if __name__=='__main__':main()
