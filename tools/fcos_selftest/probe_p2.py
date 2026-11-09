#!/usr/bin/env python3
"""Verify stride-four transfer, real target gradients and ONNX float outputs."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import onnx
import onnxruntime as ort
import torch

from export_native import ExportModel
from native_float import build_model,checkpoint_with_metadata,training_losses,supervised_loss
from native_p2 import augment_p2,STRIDES
from train_native import Samples,collate,device_batch,ROOT


def convolution_macs(model,data):
    total=[0];handles=[]
    for module in model.modules():
        if isinstance(module,torch.nn.Conv2d):
            def count(layer,inputs,output):
                total[0]+=output.numel()//output.shape[0]*(layer.in_channels//layer.groups)*layer.kernel_size[0]*layer.kernel_size[1]
            handles.append(module.register_forward_hook(count))
    try:
        with torch.no_grad():result=model({'img':data})
    finally:
        for handle in handles:handle.remove()
    return result,total[0]


def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint',type=Path,required=True)
    p.add_argument('--data',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(2);cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False
    source=ROOT/'runtime/fcos_selftest_20261107/Heal-main';state,info=checkpoint_with_metadata(args.checkpoint)
    if info['architecture']!='official':raise ValueError('Expected an official-pyramid checkpoint')
    model=build_model(source);model.load_state_dict(state,strict=True);model.cuda().eval()
    samples=Samples(args.data,'train')
    indices=[next(i for i,r in enumerate(samples.rows)if r['source']=='roadfull'and any(int(b[4])==c for b in samples.boxes[r['id']]))for c in (0,1)]
    data,supervision=device_batch(collate([samples[i]for i in indices]))
    original,base_macs=convolution_macs(model,data['img'])
    model=augment_p2(model).cuda().eval();extended,new_macs=convolution_macs(model,data['img'])
    errors=[]
    for first,second in zip(original,extended):
        for a,b in zip(first[:4],second[1:]):
            torch.testing.assert_close(a,b,rtol=0,atol=0);errors.append(float((a-b).abs().max()))
    shapes=[[list(value.shape)for value in group]for group in extended]
    if any(tuple(t.shape[-2:])!=(896//s,896//s)for group in extended for t,s in zip(group,STRIDES)):
        raise ValueError('P2 output geometry mismatch')
    del original,extended
    model.train()
    for layer in model.modules():
        if isinstance(layer,torch.nn.modules.batchnorm._BatchNorm):layer.eval()
    modules=training_losses(STRIDES);predictions=model({'img':data['img']})
    values=supervised_loss(predictions,data,supervision,modules,exclusive_positives=True)
    loss=sum(values.values());assert torch.isfinite(loss);loss.backward()
    lateral_gradient=float(model.neck.lateral.weight.grad.norm())
    if not np.isfinite(lateral_gradient)or lateral_gradient<=0:raise ValueError('No finite learning signal at the new lateral branch')
    norm=torch.nn.utils.clip_grad_norm_(model.parameters(),10.);assert torch.isfinite(norm)
    model.zero_grad(set_to_none=True);del predictions;model.eval()
    # No optimizer step: preserve the converted initial state as a prototype.
    run=dict(args=dict(architecture='p2_lateral'),status='structure_probe_not_trained',base_checkpoint=info)
    torch.save(dict(state_dict=model.state_dict(),epoch=0,run=run),out/'prototype.pt')
    wrapped=ExportModel(model).cuda().eval();sample=(data['img'][:1]*128.+128.).contiguous()
    names=[f'{kind}_s{s}'for kind in ('cls','ltrb','centerness')for s in STRIDES]
    target=out/'fcos_p2_prototype.onnx'
    torch.onnx.export(wrapped,sample,str(target),opset_version=13,input_names=['images_yuv444'],output_names=names,do_constant_folding=True)
    exported=onnx.load(str(target))
    with torch.no_grad():reference=wrapped(sample)
    for value,tensor in zip(exported.graph.output,reference):
        del value.type.tensor_type.shape.dim[:]
        for n in tensor.shape:value.type.tensor_type.shape.dim.add().dim_value=int(n)
    exported=onnx.shape_inference.infer_shapes(exported,strict_mode=True);onnx.checker.check_model(exported);onnx.save(exported,str(target))
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    session=ort.InferenceSession(str(target),options,providers=['CPUExecutionProvider']);conversion=[]
    for index in range(2):
        value=(data['img'][index:index+1]*128.+128.).contiguous()
        with torch.no_grad():reference=[v.cpu().numpy()for v in wrapped(value)]
        actual=session.run(None,{'images_yuv444':value.cpu().numpy()})
        for a,b in zip(actual,reference):np.testing.assert_allclose(a,b,rtol=1e-3,atol=1e-3)
        conversion.append(max(float(np.max(np.abs(a-b)))for a,b in zip(actual,reference)))
    report=dict(passed=True,architecture='p2_lateral',strides=STRIDES,shapes=shapes,base_checkpoint=info,
        retained_p3_p6_maximum_abs=max(errors),actual_target_loss=float(loss.detach()),lateral_gradient_norm=lateral_gradient,
        original_convolution_macs=base_macs,p2_convolution_macs=new_macs,convolution_mac_ratio=new_macs/base_macs,
        onnx_gpu_maximum_abs=conversion,onnx_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
        prototype_sha256=hashlib.sha256((out/'prototype.pt').read_bytes()).hexdigest(),
        inputs=[samples.rows[i]['file_name']for i in indices],data_manifest_sha256=hashlib.sha256((args.data/'manifest.json').read_bytes()).hexdigest(),
        scope='Untrained P2 branch structure/export/gradient verification only; no accuracy, BPU latency or production acceptance.')
    (out/'probe.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
