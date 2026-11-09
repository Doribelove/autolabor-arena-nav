#!/usr/bin/env python3
"""Actual fixed-val BPU comparison using a train-calibrated output-bias diagnostic."""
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

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_boxes(decoded,geometry):
    result=[]
    for value in decoded:
        x,y,right,bottom=value['bbox_model_px'];sx,sy=geometry['scale_x'],geometry['scale_y'];w,h=geometry['width'],geometry['height']
        box=[min(w,max(0,x/sx)),min(h,max(0,y/sy)),min(w,max(0,right/sx)),min(h,max(0,bottom/sy))]
        if box[2]>box[0] and box[3]>box[1]:
            result.append(dict(class_id=value['class_id'],confidence=value['confidence'],bbox_original=box))
    return result


def worker(root):
    from fcos_tensor import ResidentFcosTensor
    from fcos_decode import decode
    job=json.loads((root/'job.json').read_bytes());d=job['deployment'];size=d['input_size']
    offsets=np.asarray(job['calibration']['offsets'],np.float32)
    if offsets.shape!=(5,6) or not np.isfinite(offsets).all():raise ValueError('Expected fixed five-level six-class offsets')
    baseline,corrected,timings=[],[],[]
    with ResidentFcosTensor(d['library'],d['model'],d['model_name'],d['model_sha256'],6) as engine:
        for i,row in enumerate(job['images']):
            payload=sys.stdin.buffer.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest()!=row['nv12_sha256']:raise ValueError('Actual saved NV12 differs')
            if i==0:
                for _ in range(5):engine.infer(payload)
            started=time.monotonic();raw,timing=engine.infer(payload);returned=time.monotonic()
            before=time.monotonic()
            control=decode(raw,min_confidence=.05,strides=engine.binding.strides,input_size=size)
            control=source_boxes(control,row['geometry'])
            control_ms=(time.monotonic()-before)*1000
            before=time.monotonic()
            adjusted=[value-offsets[j,:,None,None] if j<5 else value for j,value in enumerate(raw)]
            output=decode(adjusted,min_confidence=.05,strides=engine.binding.strides,input_size=size)
            output=source_boxes(output,row['geometry'])
            candidate_ms=(time.monotonic()-before)*1000
            timing.update(control_decode_ms=control_ms,candidate_correction_decode_ms=candidate_ms,
                candidate_saved_input_infer_decode_ms=(returned-started)*1000+candidate_ms)
            baseline.append(control);corrected.append(output);timings.append(timing)
        metadata=engine.metadata
    (root/'results.json').write_text(json.dumps(dict(model_sha256=d['model_sha256'],metadata=metadata,
        baseline=baseline,corrected=corrected,timings=timings),indent=2))


def distribution(values):return dict(median=float(np.median(values)),p95=float(np.percentile(values,95)),maximum=float(max(values)))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--worker',type=Path)
    parser.add_argument('--calibration',type=Path)
    parser.add_argument('--reference',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.worker:return worker(args.worker)
    while True:
        current=subprocess.check_output(['systemctl','--user','show','autolabor-fcos-main-output-bias.service',
            '-p','MainPID','-p','ActiveState'],text=True)
        value=dict(line.split('=',1) for line in current.splitlines())
        if value['ActiveState'] not in ['active','activating','deactivating']:break
        if not (Path('/proc')/value['MainPID']).exists():raise ValueError('Calibration unit lacks its live process')
        time.sleep(10)
    calibration=json.loads(args.calibration.read_bytes())
    reference=json.loads((args.reference/'comparison.json').read_bytes())
    job=json.loads((args.reference/'job.json').read_bytes());deployment=job['profile']['deployment']
    if (calibration['status']!='calibrated_train_only' or calibration['samples']!=64 or calibration['kind']!='fcos'
            or calibration['model_sha256']!=reference['hbm_sha256'] or calibration['model_sha256']!=deployment['model_sha256']
            or calibration['float_onnx_sha256']!=reference['float_onnx_sha256']
            or sha(args.calibration.parent/'job.json')!=calibration['calibration_job_sha256']
            or sha(args.calibration.parent/'measured.json')!=calibration['actual_measurements_sha256']):
        raise ValueError('Original train-only bias/source/actual measurement lineage differs')
    if len(job['images'])!=166:raise ValueError('Expected full fixed166-image validation')
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/'job.json').write_text(json.dumps(dict(deployment=deployment,images=job['images'],calibration=calibration),indent=2))
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    with (WORK/'offline_board_validation.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-bias-eval-XXXXXXXX'],text=True).strip()
        if not board.startswith('/map/conbine_navigation/fcos-bias-eval-'):raise ValueError('Unexpected private evaluation path')
        files=[(Path(__file__),'worker.py'),(args.output/'job.json','job.json'),
            (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py'),
            (ROOT/'distribution/j6m_bpu_navigation/surround/fcos_tensor.py','fcos_tensor.py'),
            (ROOT/'distribution/j6m_bpu_navigation/surround/fcos_decode.py','fcos_decode.py')]
        for path,name in files:subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=60)
        if sha(files[-1][0])!=reference['decoder_source_sha256']:raise ValueError('Original production decoder differs')
        command=['env','LD_LIBRARY_PATH='+deployment['runtime_library_path']+':/usr/hobot/lib',
            'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
            'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--worker',board]
        with (args.reference/'inputs.nv12').open('rb') as stream,(args.output/'worker.log').open('wb') as log:
            subprocess.run(ssh+[shlex.join(command)],stdin=stream,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=300)
        subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/results.json',str(args.output/'results.json')],check=True,timeout=60)
    measured=json.loads((args.output/'results.json').read_bytes());baseline=json.loads((args.reference/'bpu_results.json').read_bytes())
    if measured['model_sha256']!=baseline['model_sha256'] or measured['baseline']!=baseline['predictions']:
        raise ValueError('All166 same-input BPU baseline predictions must remain exactly equal')
    values=measured['corrected'];(args.output/'predictions.json').write_text(json.dumps(values))
    annotation=ROOT/'runtime/fcos_goal_20261108/data_v19_eyad_extra/instances_val.json'
    with (args.output/'coco.log').open('w') as log:
        subprocess.run([sys.executable,str(ROOT/'tools/fcos_selftest/audit_operating_points.py'),
            '--annotations',str(annotation),'--predictions',str(args.output/'predictions.json'),'--output',str(args.output/'coco.json')],
            check=True,stdout=log,stderr=subprocess.STDOUT)
    corrected=json.loads((args.output/'coco.json').read_bytes())['per_class']
    floating=json.loads((args.reference/'float_coco.json').read_bytes())['per_class']
    report=dict(images=166,model_sha256=calibration['model_sha256'],calibration_sha256=sha(args.calibration),
        all_uncorrected_predictions_exact=True,float_ap50={n:v['coco_ap50'] for n,v in floating.items()},
        corrected_ap50={n:v['coco_ap50'] for n,v in corrected.items()},
        ap50_drop={n:v['coco_ap50']-corrected[n]['coco_ap50'] for n,v in floating.items()},
        timings={name:distribution([r[name] for r in measured['timings']]) for name in measured['timings'][0]},
        actual_board_directory=board,source_sha256=sha(__file__),
        scope='Actual same-HBM saved-NV12 BPU outputs, fixed correction estimated on64train calibration inputs, standard full166val COCO. CPU subtracts fixed logit offsets as diagnostic before original decode; not a BPU-folded model, final-test, four-view or capture-to-map acceptance. Candidate timing excludes separate baseline decode.')
    (args.output/'comparison.json').write_text(json.dumps(report,indent=2));(args.output/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(dict(ap50_drop=report['ap50_drop'],corrected_ap50=report['corrected_ap50'])),flush=True)


if __name__=='__main__':main()
