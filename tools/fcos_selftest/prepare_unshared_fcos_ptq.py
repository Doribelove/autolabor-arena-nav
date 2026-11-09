#!/usr/bin/env python3
"""Prepare an identical full FCOS graph with private parameter storage per use."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
import onnx
import onnxruntime as ort

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-job',type=Path,default=WORK/'ptq_v4_1280_v2');args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);exported=out/'export';exported.mkdir()
    started=time.monotonic();parent=args.source_job.resolve()
    original_path=parent/'export/fcos_selftest6.onnx'
    source=json.loads((parent/'job.json').read_bytes());before_proof=json.loads((parent/'export/verification.json').read_bytes())
    if not before_proof['passed'] or before_proof['output_sha256']!=sha(original_path):
        raise ValueError('Original actual verified full FCOS graph required')
    original=onnx.load(str(original_path));model=copy.deepcopy(original)
    producers={name:i for i,node in enumerate(model.graph.node)for name in node.output}
    parameters={v.name:v for v in model.graph.initializer};inputs={v.name for v in model.graph.input}
    pending=[v.name for v in model.graph.output];kept=set();used=set()
    while pending:
        name=pending.pop()
        if not name or name in inputs:continue
        if name in parameters:used.add(name);continue
        if name not in producers:raise ValueError('Unresolved output dependency: '+name)
        index=producers[name]
        if index not in kept:
            kept.add(index);pending.extend(model.graph.node[index].input)
    retained=[copy.deepcopy(n)for i,n in enumerate(model.graph.node)if i in kept]
    removed=[n.name for i,n in enumerate(model.graph.node)if i not in kept]
    del model.graph.node[:];model.graph.node.extend(retained)
    retained_parameters=[copy.deepcopy(v)for v in model.graph.initializer if v.name in used]
    del model.graph.initializer[:];model.graph.initializer.extend(retained_parameters)
    parameters={v.name:v for v in model.graph.initializer};counts={};clones=[]
    for node in model.graph.node:
        for i,name in enumerate(node.input):
            if name not in parameters:continue
            counts[name]=counts.get(name,0)+1
            if counts[name]==1:continue
            value=copy.deepcopy(parameters[name]);value.name=name+'__private_%d'%counts[name]
            model.graph.initializer.append(value);node.input[i]=value.name
            # Shape, dtype and raw values are preserved; no retraining or
            # numerical bias/scale correction is introduced here.
            if onnx.numpy_helper.to_array(value).tobytes()!=onnx.numpy_helper.to_array(parameters[name]).tobytes():
                raise ValueError('Copied parameter bytes differ')
            clones.append(dict(source=name,copy=value.name,consumer=node.name))
    if not clones:raise ValueError('No shared parameter uses found for controlled experiment')
    onnx.checker.check_model(model);destination=exported/'fcos_selftest6.onnx';onnx.save(model,str(destination))
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    before=ort.InferenceSession(str(original_path),options,providers=['CPUExecutionProvider'])
    after=ort.InferenceSession(str(destination),options,providers=['CPUExecutionProvider'])
    records=source['calibration']
    if len(records)!=64 or any(r['split']!='train'for r in records):raise ValueError('Original64 train calibration tensors required')
    controls=[]
    for index in [0,8,48]:
        row=records[index]
        if sha(row['file'])!=row['tensor_sha256']:raise ValueError('Original train tensor changed')
        tensor=np.load(row['file']);a=before.run(None,{before.get_inputs()[0].name:tensor});b=after.run(None,{after.get_inputs()[0].name:tensor})
        if len(a)!=15 or len(b)!=15:raise ValueError('Original FCOS output count changed')
        for first,second in zip(a,b):np.testing.assert_array_equal(first,second)
        controls.append(dict(index=index,file_name=row['file_name'],all15_outputs_exact=True))
        print(json.dumps(dict(stage='actual_full_model_float_control',sample=index,all15_outputs_exact=True)),flush=True)
    calibration=out/'calibration_npy';calibration.mkdir();rows=[]
    for i,row in enumerate(records):
        if sha(row['file'])!=row['tensor_sha256']:raise ValueError('Original calibration tensor changed')
        path=calibration/('%04d.npy'%i);os.link(row['file'],path);rows.append(dict(row,file=str(path)))
    os.link(parent/'export/checkpoint.pt',exported/'checkpoint.pt')
    metadata=json.loads((parent/'export/export.json').read_bytes())
    metadata.update(onnx_sha256=sha(destination),parameter_storage='Private copy for each additional initializer consumer; all numeric bytes unchanged.')
    (exported/'export.json').write_text(json.dumps(metadata,indent=2))
    verification=dict(passed=True,output_sha256=sha(destination),original_sha256=sha(original_path),
        computation_changed=False,maximum_abs_difference=0.,actual_float_controls=controls,
        original_nodes=len(original.graph.node),retained_nodes=len(model.graph.node),removed_unreachable_nodes=removed,
        cloned_parameter_uses=clones,source_job_sha256=sha(parent/'job.json'),elapsed_s=time.monotonic()-started,
        scope='Actual full15-output float equivalence on3 original train tensors; copy shared initializer storage and delete only output-unreachable nodes. No quantization/HBM accuracy claim, no validation/final-test fitting.')
    (exported/'verification.json').write_text(json.dumps(verification,indent=2))
    job=copy.deepcopy(source);job.update(proof=verification,calibration=rows,export=metadata,source_job_sha256=sha(parent/'job.json'),
        source_sha256=sha(__file__),board_verified=False,final_test_used=False)
    (out/'job.json').write_text(json.dumps(job,indent=2))
    config=json.loads((parent/'compile.yaml').read_bytes());config['model_parameters'].update(onnx_model=str(destination),working_dir=str(out/'build'))
    config['calibration_parameters']['cal_data_dir']=str(calibration)
    (out/'compile.yaml').write_text(json.dumps(config,indent=2));(out/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status='prepared_actual_float_equivalent_graph',cloned_uses=len(clones),removed_unreachable_nodes=len(removed),
        onnx_sha256=sha(destination),controls=controls,scope=verification['scope'])),flush=True)


if __name__=='__main__':main()
