#!/usr/bin/env python3
"""Export a six-class float checkpoint and training-only PTQ inputs.

This writes ONNX and a candidate OE configuration, not an HBM. The ONNX accepts
raw YUV444 and includes normalization. A separate BPU run must verify the NV12
preprocessor and real tensor layout after compilation.
"""
import argparse
import hashlib
import json
from pathlib import Path
import random
import shutil
import subprocess
import time

import numpy as np
import onnx
import torch

from native_float import build_model,checkpoint_with_metadata
from train_native import Samples,CLASSES,ROOT


class ExportModel(torch.nn.Module):
    def __init__(self,model):super().__init__();self.model=model
    def forward(self,yuv):
        groups=self.model({'img':(yuv-128.)/128.})
        return tuple(tensor for group in groups for tensor in group)


def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint',type=Path,required=True)
    p.add_argument('--source',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/Heal-main')
    p.add_argument('--data',type=Path,default=ROOT/'runtime/fcos_selftest_20261107/data/selftest6')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--calibration-images',type=int,default=96)
    p.add_argument('--after-training-unit',help='Wait for this training service to finish successfully before exporting')
    args=p.parse_args()
    if args.after_training_unit:
        print('Waiting for training service: '+args.after_training_unit,flush=True)
        while True:
            query=subprocess.run(['systemctl','--user','show',args.after_training_unit,'-p','ActiveState','--value'],
                text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
            state=query.stdout.strip()
            if state not in ('active','activating','deactivating'):break
            time.sleep(15)
        run=json.loads((args.checkpoint.parent/'run.json').read_text())
        if run.get('status')!='float_training_complete':raise RuntimeError('Training did not complete; no final export')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(2)
    # Use the actual training GPU as the export oracle. This native ARM Torch
    # CPU backend produced NaNs on these same finite weights. Disable TF32 for
    # the numerical comparison against ONNX Runtime's FP32 CPU implementation.
    torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False
    # Training replaces best.pt atomically; take one immutable export snapshot.
    snapshot=out/'checkpoint.pt';shutil.copyfile(args.checkpoint,snapshot)
    state,checkpoint_info=checkpoint_with_metadata(snapshot)
    model=build_model(args.source,architecture=checkpoint_info['architecture']);model.load_state_dict(state,strict=True)
    strides=tuple(model.head.out_strides)
    model=ExportModel(model.eval()).cuda().eval()
    names=[f'{kind}_s{s}'for kind in ('cls','ltrb','centerness')for s in strides]
    data=Samples(args.data,'train');rng=random.Random(20261107);selected=[]
    for c in range(6):
        candidates=[i for i,r in enumerate(data.rows)if any(b[4]==c for b in data.boxes[r['id']])]
        rng.shuffle(candidates)
        for i in candidates[:max(1,args.calibration_images//6)]:
            if i not in selected:selected.append(i)
    rest=list(range(len(data)));rng.shuffle(rest)
    for i in rest:
        if len(selected)>=args.calibration_images:break
        if i not in selected:selected.append(i)
    calibration=out/'calibration_yuv444';calibration.mkdir()
    rows=[]
    for i in selected:
        item=data[i];value=item['img'].unsqueeze(0)*128.+128.
        path=calibration/(Path(data.rows[i]['file_name']).stem+'.bin')
        value.numpy().astype(np.float32).tofile(str(path))
        rows.append(dict(file=str(path),source_image=data.rows[i]['file_name'],split='train'))
    sample=(data[selected[0]]['img'].unsqueeze(0)*128.+128.).cuda()
    target=out/'fcos_selftest6.onnx'
    torch.onnx.export(model,sample,str(target),opset_version=13,input_names=['images_yuv444'],
        output_names=names,do_constant_folding=True)
    exported=onnx.load(str(target))
    with torch.no_grad():sample_outputs=model(sample)
    for value,tensor in zip(exported.graph.output,sample_outputs):
        del value.type.tensor_type.shape.dim[:]
        for size in tensor.shape:value.type.tensor_type.shape.dim.add().dim_value=int(size)
    exported=onnx.shape_inference.infer_shapes(exported,strict_mode=True)
    onnx.checker.check_model(exported);onnx.save(exported,str(target))
    # ONNX Runtime is installed only in this task's private dependency directory.
    import onnxruntime as ort
    options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
    session=ort.InferenceSession(str(target),options,providers=['CPUExecutionProvider'])
    differences=[];verification_indices=sorted({selected[0],selected[len(selected)//2],selected[-1]})
    for test_index in verification_indices:
        value=(data[test_index]['img'].unsqueeze(0)*128.+128.).cuda()
        with torch.no_grad():expected=[v.cpu().numpy()for v in model(value)]
        actual=session.run(None,{'images_yuv444':value.cpu().numpy()})
        for j,(name,a,b)in enumerate(zip(names,actual,expected)):
            np.testing.assert_allclose(a,b,rtol=1e-3,atol=1e-3)
            error=float(np.max(np.abs(a-b)))
            if len(differences)<=j:differences.append(dict(name=name,shape=list(a.shape),max_abs=error))
            else:differences[j]['max_abs']=max(differences[j]['max_abs'],error)
    config=dict(model_parameters=dict(onnx_model=str(target),march='nash-m',working_dir=str(out/'build'),output_model_file_prefix='fcos_selftest6'),
        input_parameters=dict(input_name='images_yuv444',input_shape='1x3x896x896',input_type_rt='nv12',input_type_train='yuv444',input_layout_train='NCHW'),
        calibration_parameters=dict(cal_data_dir=str(calibration),calibration_type='max',per_channel=True),
        compiler_parameters=dict(compile_mode='latency',core_num=1,optimize_level='O0',input_source={'images_yuv444':'pyramid'},jobs=2))
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    report=dict(classes=CLASSES,checkpoint=str(args.checkpoint.resolve()),architecture=checkpoint_info['architecture'],strides=strides,
        checkpoint_sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest(),
        onnx_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),onnx_outputs=differences,
        calibration=rows,compiled=False,board_verified=False,
        verification_images=[data.rows[i]['file_name']for i in verification_indices],
        oracle='CUDA FP32 with TF32 disabled, compared with ONNX Runtime CPU',static_output_shapes=True,
        input='raw YUV444 float32 [1,3,896,896]; normalization is in ONNX',
        deployment='NV12 pyramid conversion and tensor layouts require actual HBM verification')
    (out/'export.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
