#!/usr/bin/env python3
"""Measure actual BPU output bias on existing train-only calibration inputs."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def nv12_from_tensor(tensor):
    value = np.rint(tensor[0] * 128. + 128.)
    if value.min() < 0 or value.max() > 255:
        raise ValueError('Calibration tensor is not normalized original YUV bytes')
    raw = value.astype(np.uint8)
    np.testing.assert_array_equal((raw.astype(np.float32)-128.)/128., tensor[0])
    for plane in raw[1:]:
        np.testing.assert_array_equal(plane, plane[::2,::2].repeat(2,0).repeat(2,1))
    y, u, v = raw
    uv = np.stack([u[::2,::2],v[::2,::2]],axis=2)
    return y.tobytes()+uv.tobytes()


def worker(root):
    from native_tensor import TensorEngine
    job=json.loads((root/'job.json').read_bytes());d=job['deployment'];size=job['input_size']
    if sha(d['library']) != d['library_sha256']:
        raise ValueError('Pinned real tensor executor changed')
    rows=[]
    with TensorEngine(d['library'],d['model'],d['model_name'],d['model_sha256']) as engine:
        if job['kind']=='fcos':
            from fcos_tensor import FcosBinding
            binding=FcosBinding(engine.metadata,6)
        else:
            binding=None
        for i,row in enumerate(job['calibration']):
            payload=sys.stdin.buffer.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest()!=row['nv12_sha256']:
                raise ValueError('Actual calibration input changed')
            if binding:
                inputs=binding.inputs(payload)
            else:
                inputs=[None,None];raw=np.frombuffer(payload,np.uint8)
                for j,spec in enumerate(engine.metadata['inputs']):
                    if spec['shape']==[1,size,size,1]:inputs[j]=raw[:size*size].reshape(1,size,size,1)
                    elif spec['shape']==[1,size//2,size//2,2]:inputs[j]=raw[size*size:].reshape(1,size//2,size//2,2)
                    else:raise ValueError('Actual ROI NV12 geometry changed')
            if i==0:
                for _ in range(3):engine.infer(inputs)
            output,timing=engine.infer(inputs)
            if binding:
                values=binding.normalize_outputs(output)[:5]
                means=[v.mean((1,2),dtype=np.float64).tolist() for v in values]
            else:
                if np.prod(output[0].shape)!=6:raise ValueError('Expected actual six-logit ROI model')
                means=[output[0].reshape(6).astype(np.float64).tolist()]
            rows.append(dict(means=means,timing=timing))
        metadata=engine.metadata
    (root/'measured.json').write_text(json.dumps(dict(rows=rows,metadata=metadata),indent=2))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--worker',type=Path)
    parser.add_argument('--kind',choices=['fcos','six'])
    parser.add_argument('--source-job',type=Path)
    parser.add_argument('--deployment',type=Path,help='Candidate profile or actual six-head controller')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.worker:return worker(args.worker)
    import torch
    from native_float import build_model,checkpoint_with_metadata
    from load_six_residual import load_folded_refiner
    torch.set_num_threads(4);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
    args.output.mkdir(parents=True,exist_ok=False);started=time.monotonic()
    source=json.loads((args.source_job/'job.json').read_bytes())
    config=json.loads((args.source_job/'compile.yaml').read_bytes())
    deployment=json.loads(args.deployment.read_bytes())['deployment']
    pinned=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes())
    deployment['library_sha256']=pinned['files'][deployment['library']]
    calibration=source['calibration']
    if len(calibration)!=64:raise ValueError('Expected original64 train calibration samples')
    if args.kind=='fcos':
        state,metadata=checkpoint_with_metadata(args.source_job/'export/checkpoint.pt')
        model=build_model(ROOT/'runtime/fcos_selftest_20261107/Heal-main').cuda().eval();model.load_state_dict(state,strict=True)
        size=1280
        if deployment['checkpoint_sha256']!=metadata['sha256']:raise ValueError('Actual source and BPU weights differ')
    else:
        model,metadata=load_folded_refiner(args.source_job/'export/full_float_model.pt');model.cuda().eval();size=224
        if sha(args.source_job/'export/full_float_model.pt')!=source['checkpoint_sha256']:
            raise ValueError('Actual six-way floating model identity changed')
        info=json.loads((args.source_job/'model_info.json').read_bytes())
        if info['sha256']!=deployment['model_sha256'] or source['onnx_sha256']!=sha(config['model_parameters']['onnx_model']):
            raise ValueError('Six-way compiled/source graph identity differs')
    training_indices={}
    rows=[]
    with torch.no_grad(),(args.output/'inputs.nv12').open('wb') as stream:
        for i,row in enumerate(calibration):
            path=Path(row.get('file',row.get('calibration_file','')))
            expected=row.get('tensor_sha256',row.get('sha256'))
            if sha(path)!=expected:raise ValueError('Original calibration tensor bytes changed')
            if args.kind=='fcos':
                if row.get('split')!='train':raise ValueError('Only original train tensors may fit output correction')
            else:
                image=Path(row['image_path'])
                if sha(image)!=row['image_sha256']:raise ValueError('Original ROI training source changed')
                parents=[p for p in image.parents if (p/'instances_train.json').is_file()]
                if not parents:raise ValueError('ROI calibration source lacks its explicit training split')
                data=parents[0]
                if data not in training_indices:
                    training_indices[data]={r['file_name'] for r in json.loads((data/'instances_train.json').read_bytes())['images']}
                if str(image.relative_to(data))not in training_indices[data]:raise ValueError('ROI calibration source is not in its training split')
            tensor=np.load(path)
            if tensor.shape!=(1,3,size,size):raise ValueError('Calibration source input shape differs')
            payload=nv12_from_tensor(tensor);stream.write(payload)
            if args.kind=='fcos':
                outputs=model({'img':torch.from_numpy(tensor).cuda()})[0]
                means=[v[0].cpu().numpy().mean((1,2),dtype=np.float64).tolist() for v in outputs]
            else:
                means=[model(torch.from_numpy(tensor).cuda()).flatten().cpu().double().tolist()]
            rows.append(dict(index=i,split='train',file=str(path),tensor_sha256=sha(path),nv12_sha256=hashlib.sha256(payload).hexdigest(),float_means=means))
            if i%16==0:print(json.dumps(dict(stage='actual_cuda_training_calibration',image=i)),flush=True)
    job=dict(kind=args.kind,input_size=size,deployment=deployment,calibration=rows)
    (args.output/'job.json').write_text(json.dumps(job,indent=2))
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    with (WORK/'offline_board_validation.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-output-cal-XXXXXXXX'],text=True).strip()
        if not board.startswith('/map/conbine_navigation/fcos-output-cal-'):raise ValueError('Unexpected private calibration directory')
        for path,name in [(Path(__file__),'worker.py'),(args.output/'job.json','job.json'),
            (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py'),
            (ROOT/'distribution/j6m_bpu_navigation/surround/fcos_tensor.py','fcos_tensor.py')]:
            subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=60)
        command=['env','LD_LIBRARY_PATH='+deployment['runtime_library_path']+':/usr/hobot/lib',
            'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
            'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--worker',board]
        with (args.output/'inputs.nv12').open('rb') as stream,(args.output/'worker.log').open('wb') as log:
            subprocess.run(ssh+[shlex.join(command)],stdin=stream,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=300)
        subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/measured.json',str(args.output/'measured.json')],check=True,timeout=60)
    measured=json.loads((args.output/'measured.json').read_bytes())
    if len(measured['rows'])!=len(rows):raise ValueError('Actual calibration incomplete')
    floating=np.asarray([r['float_means'] for r in rows]);actual=np.asarray([r['means'] for r in measured['rows']]);delta=actual-floating
    result=dict(kind=args.kind,status='calibrated_train_only',model_sha256=deployment['model_sha256'],
        float_onnx_sha256=sha(config['model_parameters']['onnx_model']),source_job_sha256=sha(args.source_job/'job.json'),
        calibration_job_sha256=sha(args.output/'job.json'),input_size=size,samples=len(rows),
        offsets=delta.mean(0).tolist(),per_channel_offset_std=delta.std(0).tolist(),
        actual_measurements_sha256=sha(args.output/'measured.json'),input_stream_sha256=sha(args.output/'inputs.nv12'),
        actual_board_directory=board,elapsed_s=time.monotonic()-started,source_sha256=sha(__file__),
        scope='Per-logit-channel mean BPU-minus-FP32 difference estimated solely on original64 training calibration tensors. No GT, validation or final-test fitting. Diagnostic fixed correction; actual validation and BPU-folded artifact still required.')
    (args.output/'calibration.json').write_text(json.dumps(result,indent=2));(args.output/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(status=result['status'],offsets=result['offsets'],elapsed_s=result['elapsed_s'])),flush=True)


if __name__=='__main__':main()
