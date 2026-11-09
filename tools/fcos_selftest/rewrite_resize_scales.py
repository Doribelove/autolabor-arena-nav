#!/usr/bin/env python3
"""Keep 2x bilinear Resize batch-independent, then verify actual float outputs.

HMCT calibrates with a larger batch. Static ONNX sizes=[1,C,H,W] otherwise
request a batch-axis resize, unsupported by ORT bilinear Resize. This changes
only verified 2x spatial resizes to scales=[1,1,2,2]. It never edits SDK files.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper,helper
import onnxruntime as ort


def main():
    p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--calibration',type=Path,required=True);args=p.parse_args()
    if args.output.exists():raise ValueError('Preserve previous graphs; use a new output path')
    paths=sorted(args.calibration.glob('*.npy'))[:3]
    if len(paths)!=3:raise ValueError('Three calibration inputs required')
    model=onnx.shape_inference.infer_shapes(onnx.load(str(args.input)),strict_mode=True)
    shapes={v.name:[d.dim_value for d in v.type.tensor_type.shape.dim]for v in [*model.graph.input,*model.graph.output,*model.graph.value_info]}
    used={x.name for x in model.graph.initializer};changed=[]
    for node in model.graph.node:
        if node.op_type!='Resize':continue
        attributes={a.name:helper.get_attribute_value(a)for a in node.attribute}
        source=shapes.get(node.input[0]);target=shapes.get(node.output[0])
        if (source is None or target is None or len(source)!=4 or len(target)!=4 or not all(source+target)
                or target!=[source[0],source[1],source[2]*2,source[3]*2]
                or attributes.get('mode')!=b'linear' or attributes.get('coordinate_transformation_mode',b'half_pixel')!=b'half_pixel'):
            raise ValueError('Resize requires a separate equivalence review: '+node.name)
        name=node.name+'/batch_independent_scales'
        if name in used:raise ValueError('Initializer collision')
        model.graph.initializer.append(numpy_helper.from_array(np.array([1.,1.,2.,2.],np.float32),name));used.add(name)
        values=[node.input[0],node.input[1]if len(node.input)>1 else'',name]
        del node.input[:];node.input.extend(values);changed.append(dict(name=node.name,input_shape=source,output_shape=target))
    if not changed:raise ValueError('No spatial Resize found')
    onnx.checker.check_model(model);args.output.parent.mkdir(parents=True,exist_ok=True);onnx.save(model,str(args.output))
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    sessions=[ort.InferenceSession(str(path),options,providers=['CPUExecutionProvider'])for path in [args.input,args.output]]
    differences=[];expected=[]
    for path in paths:
        data=np.load(path);first,second=[s.run(None,{s.get_inputs()[0].name:data})for s in sessions]
        expected.append(second)
        for a,b in zip(first,second):np.testing.assert_allclose(a,b,rtol=1e-5,atol=1e-5)
        differences.append(dict(input=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),maximum_abs=max(float(np.max(np.abs(a-b)))for a,b in zip(first,second))))
    dynamic=copy.deepcopy(model);del dynamic.graph.value_info[:]
    for value in [*dynamic.graph.input,*dynamic.graph.output]:value.type.tensor_type.shape.dim[0].dim_param='N'
    batch=ort.InferenceSession(dynamic.SerializeToString(),options,providers=['CPUExecutionProvider'])
    values=batch.run(None,{batch.get_inputs()[0].name:np.concatenate([np.load(path)for path in paths[:2]],axis=0)})
    batch_difference=0.
    for index in range(2):
        for a,b in zip(expected[index],values):
            np.testing.assert_allclose(a,b[index:index+1],rtol=1e-3,atol=1e-3)
            batch_difference=max(batch_difference,float(np.max(np.abs(a-b[index:index+1]))))
    report=dict(passed=True,input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),output_sha256=hashlib.sha256(args.output.read_bytes()).hexdigest(),
        changed=changed,batch_one_comparisons=differences,batch_two_maximum_abs=batch_difference,
        scope='Three-image float equivalence plus actual batch-two execution. No quantization accuracy claim; active PTQ job untouched.')
    args.output.with_suffix('.verification.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(passed=True,resizes=len(changed),batch_one_maximum_abs=max(r['maximum_abs']for r in differences),batch_two_maximum_abs=batch_difference)),flush=True)


if __name__=='__main__':main()
