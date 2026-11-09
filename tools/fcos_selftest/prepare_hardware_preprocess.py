#!/usr/bin/env python3
"""Move verified input normalization into the compiler's image preprocess.

The network and weights stay identical. Float equivalence is conditional on
feeding (raw YUV - 128) / 128 to the new graph, and raw YUV to its parent.
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--source-job',type=Path,required=True)
    p.add_argument('--parent-export',type=Path,required=True);p.add_argument('--calibration-manifest',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    config=json.loads((args.source_job/'compile.yaml').read_text());graph=Path(config['model_parameters']['onnx_model'])
    parent=json.loads((args.parent_export/'export.json').read_text());calibration=json.loads(args.calibration_manifest.read_text())
    if sha(args.parent_export/'checkpoint.pt')!=parent['checkpoint_sha256']:raise ValueError('Parent weights changed')
    if calibration['public_split']!='train'or calibration['reserved_vehicle_sessions']!=['indoor_spot']:raise ValueError('Unexpected calibration partition')
    model=onnx.load(str(graph));old_name=model.graph.input[0].name;nodes=list(model.graph.node);constants={v.name:numpy_helper.to_array(v)for v in model.graph.initializer}
    sub,mul=nodes[:2]
    if not(sub.op_type=='Sub'and list(sub.input)==[old_name,'/Sub_input_1']and mul.op_type=='Mul'and
        list(mul.input)==[sub.output[0],'/Div_mul_input_1']and np.all(constants[sub.input[1]]==128.)and np.all(constants[mul.input[1]]==.0078125)):
        raise ValueError('Expected the verified leading subtract-128/multiply-1/128 graph')
    if any(old_name in n.input or sub.output[0]in n.input for n in nodes[2:]):raise ValueError('Normalization has additional consumers')
    normalized_name='images_normalized_yuv444';removed=set(sub.output)|set(mul.output)
    del model.graph.node[:];model.graph.node.extend(nodes[2:]);model.graph.input[0].name=normalized_name
    for node in model.graph.node:
        for i,name in enumerate(node.input):
            if name==mul.output[0]:node.input[i]=normalized_name
    values=[v for v in model.graph.value_info if v.name not in removed];del model.graph.value_info[:];model.graph.value_info.extend(values)
    keep=[v for v in model.graph.initializer if v.name not in [sub.input[1],mul.input[1]]];del model.graph.initializer[:];model.graph.initializer.extend(keep)
    metadata={v.key:v.value for v in model.metadata_props};metadata['conbine.input_contract']='normalized_yuv444';onnx.helper.set_model_props(model,metadata)
    onnx.checker.check_model(model);out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    exported=out/'export';exported.mkdir();destination=exported/'fcos_selftest6.onnx';onnx.save(model,str(destination))
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    before=ort.InferenceSession(str(graph),options,providers=['CPUExecutionProvider']);after=ort.InferenceSession(str(destination),options,providers=['CPUExecutionProvider']);comparisons=[]
    for row in calibration['calibration'][:3]:
        path=Path(row['file'])
        if sha(path)!=row['sha256']:raise ValueError('Calibration source tensor changed')
        raw=np.load(path);first=before.run(None,{old_name:raw});second=after.run(None,{normalized_name:(raw-128.)*.0078125})
        differences=[float(np.max(np.abs(a-b)))for a,b in zip(first,second)]
        if max(differences)!=0:raise ValueError('Externally normalized float results differ')
        comparisons.append(dict(calibration_tensor_sha256=row['sha256'],output_max_abs=differences))
    cal=out/'calibration_npy';cal.mkdir();rows=[]
    for i,row in enumerate(calibration['calibration']):
        path=Path(row['file'])
        if sha(path)!=row['sha256']or sha(row['path'])!=row['source_sha256']:raise ValueError('Calibration source changed')
        raw=np.load(path);normalized=(raw-128.)*.0078125
        if normalized.shape!=(1,3,896,896)or not np.isfinite(normalized).all():raise ValueError('Invalid normalized calibration tensor')
        file=cal/('%03d.npy'%i);np.save(file,normalized.astype(np.float32));rows.append(dict(**{k:v for k,v in row.items()if k not in ['file','sha256']},file=str(file),sha256=sha(file),parent_tensor_sha256=row['sha256']))
    os.link(args.parent_export/'checkpoint.pt',exported/'checkpoint.pt')
    proof=dict(passed=True,parent_sha256=sha(graph),output_sha256=sha(destination),comparisons=comparisons,maximum_abs_difference=0.,
        input_contract='new((raw-128)/128) == parent(raw); graphs have different input value ranges',
        network_and_weights_changed=False,runtime_preprocessing=dict(mean=128.,scale=.0078125),
        source_config_sha256=sha(args.source_job/'compile.yaml'))
    verification=exported/'verification.json';verification.write_text(json.dumps(proof,indent=2))
    export=dict(classes=parent['classes'],checkpoint=str((exported/'checkpoint.pt').resolve()),checkpoint_sha256=parent['checkpoint_sha256'],
        onnx_sha256=sha(destination),architecture=parent.get('architecture','official'),compiled=False,board_verified=False,
        input='normalized YUV444 float32 [1,3,896,896]',input_contract='normalized_yuv444',runtime_preprocessing=proof['runtime_preprocessing'],
        parent_export=str(args.parent_export.resolve()),parent_export_sha256=sha(args.parent_export/'export.json'),
        parent_verified_optimized_graph=str(graph.resolve()),verification=str(verification),calibration=rows)
    (exported/'export.json').write_text(json.dumps(export,indent=2))
    config=copy.deepcopy(config);config['model_parameters'].pop('node_info',None)
    config['model_parameters'].update(onnx_model=str(destination),working_dir=str(out/'build'))
    config['input_parameters'].update(input_name=normalized_name,mean_value='128.0',scale_value='0.0078125')
    config['compiler_parameters']['input_source']={normalized_name:'pyramid'}
    config['calibration_parameters']['cal_data_dir']=str(cal)
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    (out/'job.json').write_text(json.dumps(dict(export=export,proof=proof,calibration=rows,
        official_reference='https://doc.oe.horizon.auto/3.9.1/en/guide/model_compile/onnx/ptq_appendix/normalize_introduction.html',
        scope='Controlled normalization-placement experiment; no new training, labels or production deployment.'),indent=2))
    print(json.dumps(dict(output=str(out),onnx_sha256=export['onnx_sha256'],float_max_abs=0,calibration_images=len(rows))),flush=True)


if __name__=='__main__':main()
