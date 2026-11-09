#!/usr/bin/env python3
"""Compare six-class BPU and float on identical saved NV12 validation inputs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

import cv2
import numpy as np
import onnxruntime as ort

from train_native import Samples,metrics,ROOT
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_image import prepare_rgb
from surround.fcos_decode import decode


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_predictions(raw,geometry,strides,input_size=896):
    result=[]
    for d in decode(raw,min_confidence=.05,strides=strides,input_size=input_size):
        box=np.asarray(d['bbox_model_px']);box[[0,2]]=np.clip(box[[0,2]]/geometry['scale_x'],0,geometry['width']);box[[1,3]]=np.clip(box[[1,3]]/geometry['scale_y'],0,geometry['height'])
        if box[2]>box[0]and box[3]>box[1]:result.append(dict(class_id=d['class_id'],confidence=d['confidence'],bbox_original=box.tolist()))
    return result


def prepare_at_size(image,size):
    if size==896:return prepare_rgb(image)
    height,width=image.shape[:2];scale=min(size/width,size/height)
    tw,th=max(1,round(width*scale)),max(1,round(height*scale))
    padded=np.zeros((size,size,3),np.uint8)
    padded[:th,:tw]=cv2.resize(image,(tw,th),interpolation=cv2.INTER_LINEAR)
    planar=cv2.cvtColor(padded,cv2.COLOR_BGR2YUV_I420).reshape(-1);count=size*size
    nv12=np.empty(count*3//2,np.uint8);nv12[:count]=planar[:count]
    nv12[count::2]=planar[count:count*5//4];nv12[count+1::2]=planar[count*5//4:]
    return nv12.tobytes(),dict(width=width,height=height,scale_x=tw/width,scale_y=th/height)


def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',type=Path,required=True);p.add_argument('--data',type=Path,required=True)
    p.add_argument('--split',choices=['val','external_val'],default='val');p.add_argument('--float-onnx',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reuse-reference',type=Path,help='Reuse a completed, identical float/NV12 reference for a controlled quantization comparison')
    p.add_argument('--board-root',choices=['/map/conbine_navigation','/tmp'],default='/map/conbine_navigation')
    p.add_argument('--reference-decoder',type=Path,help='Compare CPU decoder outputs/timings on actual tensors; omits combined pipeline timing')
    args=p.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);profile=json.loads(args.profile.read_text());deployment=profile['deployment']
    size=deployment.get('input_size',896)
    if size not in [896,1280,1536]:raise ValueError('Unsupported saved-input experiment size')
    if profile['active_model']!='trained_selftest6':raise ValueError('Expected a real learned six-class HBM candidate')
    data=Samples(args.data,args.split);images=[];float_predictions=[];float_timing=[]
    strides=tuple(deployment['strides']);reference=None;input_contract='raw_yuv444'
    if args.reuse_reference:
        previous=json.loads((args.reuse_reference/'comparison.json').read_text())
        input_contract=previous.get('float_input_contract','raw_yuv444')
        reference_job=json.loads((args.reuse_reference/'job.json').read_text())
        expected=dict(split=args.split,float_onnx_sha256=digest(args.float_onnx),
            checkpoint_sha256=deployment['checkpoint_sha256'],annotations_sha256=digest(args.data/('instances_'+args.split+'.json')),
            data_manifest_sha256=digest(args.data/'manifest.json'))
        if any(previous.get(k)!=v for k,v in expected.items()) or reference_job['profile']['deployment']['strides']!=list(strides):
            raise ValueError('Reference graph/weights/data/split/pyramid differ')
        if digest(args.reuse_reference/'job.json')!=previous['job_sha256']:
            raise ValueError('Reference job metadata changed')
        images=reference_job['images'];float_predictions=json.loads((args.reuse_reference/'float_predictions.json').read_text())
        if len(images)!=len(data) or len(float_predictions)!=len(data):raise ValueError('Reference image count differs')
        for row,prepared in zip(data.rows,images):
            if row['file_name']!=prepared['file_name'] or digest(args.data/row['file_name'])!=prepared['image_sha256']:
                raise ValueError('Reference source pixels changed')
        # Verify every frame, not just the original JPEG names.
        with (args.reuse_reference/'inputs.nv12').open('rb')as source:
            for row in images:
                if hashlib.sha256(source.read(size*size*3//2)).hexdigest()!=row['nv12_sha256']:
                    raise ValueError('Reference NV12 frame changed')
            if source.read(1):raise ValueError('Trailing reference NV12 data')
        if metrics(data,float_predictions)!=previous['float']:raise ValueError('Reference float predictions changed')
        os.link(args.reuse_reference/'inputs.nv12',out/'inputs.nv12')
        reference=dict(directory=str(args.reuse_reference.resolve()),comparison_sha256=digest(args.reuse_reference/'comparison.json'),
            float_predictions_sha256=digest(args.reuse_reference/'float_predictions.json'))
        print('Reusing verified identical float/NV12 reference for '+str(len(data))+' images',flush=True)
    else:
        options=ort.SessionOptions();options.intra_op_num_threads=2;options.inter_op_num_threads=1
        session=ort.InferenceSession(str(args.float_onnx),options,providers=['CPUExecutionProvider'])
        if session.get_inputs()[0].shape!=[1,3,size,size]:raise ValueError('Float/runtime input geometries differ')
        input_contract=session.get_modelmeta().custom_metadata_map.get('conbine.input_contract','raw_yuv444')
        if input_contract not in ['raw_yuv444','normalized_yuv444']:raise ValueError('Unsupported float input contract')
        expected=[f'{kind}_s{s}'for kind in ('cls','ltrb','centerness')for s in strides]
        if [v.name for v in session.get_outputs()]!=expected:raise ValueError('Float output names/pyramid differ')
        cv2.setNumThreads(1)
        with (out/'inputs.nv12').open('wb')as payloads:
            for index,row in enumerate(data.rows):
                path=args.data/row['file_name'];image=cv2.imread(str(path))
                if image is None or image.shape[:2]!=(row['height'],row['width']):raise ValueError('Image shape mismatch')
                payload,geometry=prepare_at_size(image,size);payloads.write(payload);plane=np.frombuffer(payload,np.uint8);n=size*size
                y=plane[:n].reshape(size,size);u=plane[n::2].reshape(size//2,size//2).repeat(2,0).repeat(2,1);v=plane[n+1::2].reshape(size//2,size//2).repeat(2,0).repeat(2,1)
                raw=np.stack([y,u,v])[None].astype(np.float32)
                if input_contract=='normalized_yuv444':raw=(raw-128.)*.0078125
                started=time.monotonic();values=session.run(None,{session.get_inputs()[0].name:raw})
                float_timing.append((time.monotonic()-started)*1000);float_predictions.append(source_predictions([value[0]for value in values],geometry,strides,size))
                images.append(dict(file_name=row['file_name'],image_sha256=digest(path),nv12_sha256=hashlib.sha256(payload).hexdigest(),geometry=geometry))
                if index%20==0:print('Float reference '+str(index+1)+'/'+str(len(data)),flush=True)
    (out/'float_predictions.json').write_text(json.dumps(float_predictions))
    job=dict(profile=profile,images=images,input_transport='stdin_stream');(out/'job.json').write_text(json.dumps(job,indent=2))
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    def remote(values,**kw):return subprocess.run(ssh+[shlex.join(list(map(str,values)))],check=True,timeout=120,**kw)
    board=remote(['mktemp','-d',args.board_root+'/fcos-eval-XXXXXXXX'],capture_output=True,text=True).stdout.strip()
    if not re.fullmatch('(?:/map/conbine_navigation|/tmp)/fcos-eval-[A-Za-z0-9]+',board):raise ValueError('Unexpected private directory')
    files={'job.json':out/'job.json','worker.py':ROOT/'tools/fcos_selftest/bpu_evaluation_worker.py',
        'native_tensor.py':ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','fcos_tensor.py':ROOT/'distribution/j6m_bpu_navigation/surround/fcos_tensor.py',
        'fcos_decode.py':ROOT/'distribution/j6m_bpu_navigation/surround/fcos_decode.py'}
    if args.reference_decoder:files['reference_fcos_decode.py']=args.reference_decoder
    for name,path in files.items():subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
    command=['flock','-n','/map/robot_j6m_navigation_20260907/bpu_lab_20260905/preview_worker.lock','env',
        'LD_LIBRARY_PATH='+deployment['runtime_library_path']+':/usr/hobot/lib','PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
        'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','PYTHONDONTWRITEBYTECODE=1','python3',board+'/worker.py','--root',board,'--stream']
    if args.reference_decoder:command.append('--compare-decoder')
    with (out/'worker.log').open('w')as log,(out/'inputs.nv12').open('rb')as source:
        remote(command,stdin=source,stdout=log,stderr=subprocess.STDOUT)
    subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/bpu_results.json',str(out)],check=True,timeout=60)
    bpu=json.loads((out/'bpu_results.json').read_text())
    if bpu['model_sha256']!=deployment['model_sha256']or len(bpu['predictions'])!=len(data):raise ValueError('BPU result identity mismatch')
    first=metrics(data,float_predictions);second=metrics(data,bpu['predictions'])
    timing={key:dict(median=float(np.median([r[key]for r in bpu['timings']])),p95=float(np.percentile([r[key]for r in bpu['timings']],95)))for key in bpu['timings'][0]}
    report=dict(split=args.split,images=len(data),float=first,bpu=second,bpu_timing_ms=timing,
        input_size=size,
        ap50_drop={c:None if first['per_class'][c]['ap50']is None else first['per_class'][c]['ap50']-second['per_class'][c]['ap50']for c in first['per_class']},
        hbm_sha256=deployment['model_sha256'],float_onnx_sha256=digest(args.float_onnx),float_input_contract=input_contract,checkpoint_sha256=deployment['checkpoint_sha256'],
        annotations_sha256=digest(args.data/('instances_'+args.split+'.json')),data_manifest_sha256=digest(args.data/'manifest.json'),
        private_board_directory=board,job_sha256=digest(out/'job.json'),reused_float_reference=reference,
        worker_source_sha256=digest(files['worker.py']),decoder_source_sha256=digest(files['fcos_decode.py']),
        reference_decoder_sha256=digest(args.reference_decoder)if args.reference_decoder else None,decoder_comparison=bpu.get('decoder_comparison'),
        input_transport='stdin_stream',
        host_environment=dict(opencv=cv2.__version__,numpy=np.__version__,onnxruntime=ort.__version__,python=sys.version.split()[0]),
        scope='Float/BPU validation on identical raw NV12 inputs. Not capture-to-map latency or vehicle localization accuracy.')
    (out/'comparison.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(images=len(data),ap50_drop=report['ap50_drop'],timing=timing)),flush=True)


if __name__=='__main__':main()
