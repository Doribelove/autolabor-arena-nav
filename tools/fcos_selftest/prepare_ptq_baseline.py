#!/usr/bin/env python3
"""Prepare a six-class PTQ bring-up job with recorded vehicle inputs.

Public images are training-only. The indoor vehicle session remains reserved
for independent review; outdoor images are used without any invented labels.
"""
import hashlib
import json
from pathlib import Path
import random

import cv2
import numpy as np

from train_native import Samples,nv12_tensor,ROOT


def main():
    out=ROOT/'runtime/fcos_goal_20261108/ptq_baseline'
    out.mkdir(parents=True,exist_ok=True);cal=out/'calibration_npy';cal.mkdir(exist_ok=True)
    inventory_path=ROOT/'runtime/fcos_goal_20261108/vehicle_review/inventory.json'
    inventory=json.loads(inventory_path.read_text())['images'];rng=random.Random(20261108);selected=[]
    for session in ['outdoor_leaf','outdoor_water']:
        for camera in ['front','left','right','rear']:
            options=[r for r in inventory if r['session']==session and r['camera']==camera];rng.shuffle(options)
            for r in options[:2]:selected.append(dict(path=str(inventory_path.parent/r['file_name']),source='vehicle_'+session,camera=camera,source_sha256=r['sha256']))
    data=Samples(ROOT/'runtime/fcos_selftest_20261107/data/selftest6','train');ids=[]
    for c in range(6):
        choices=[i for i,r in enumerate(data.rows)if any(int(b[4])==c for b in data.boxes[r['id']])];rng.shuffle(choices)
        for i in choices[:2]:
            if i not in ids:ids.append(i)
    rest=list(range(len(data)));rng.shuffle(rest)
    for i in rest:
        if len(ids)>=16:break
        if i not in ids:ids.append(i)
    for i in ids:
        path=data.root/data.rows[i]['file_name'];selected.append(dict(path=str(path),source='public_train',source_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    for i,row in enumerate(selected):
        path=Path(row['path'])
        if hashlib.sha256(path.read_bytes()).hexdigest()!=row['source_sha256']:raise ValueError('Calibration source changed')
        image=cv2.imread(str(path));h,w=image.shape[:2];s=min(896/w,896/h);rw,rh=round(w*s),round(h*s)
        padded=np.zeros((896,896,3),np.uint8);padded[:rh,:rw]=cv2.resize(image,(rw,rh),interpolation=cv2.INTER_LINEAR)
        array=(nv12_tensor(padded).numpy()[None]*128.+128.).astype(np.float32)
        if array.shape!=(1,3,896,896)or not np.isfinite(array).all():raise ValueError('Invalid calibration tensor')
        destination=cal/f'{i:03d}.npy';np.save(destination,array);row.update(file=str(destination),sha256=hashlib.sha256(destination.read_bytes()).hexdigest())
    model=ROOT/'runtime/fcos_selftest_20261107/export_final/fcos_selftest6.onnx'
    config=dict(model_parameters=dict(onnx_model=str(model),march='nash-m',working_dir=str(out/'build'),output_model_file_prefix='fcos_selftest6'),
        input_parameters=dict(input_name='images_yuv444',input_shape='1x3x896x896',input_type_rt='nv12',input_type_train='yuv444',input_layout_train='NCHW'),
        calibration_parameters=dict(cal_data_dir=str(cal),calibration_type='max',per_channel=True),
        compiler_parameters=dict(compile_mode='latency',core_num=1,optimize_level='O0',input_source={'images_yuv444':'pyramid'},jobs=2))
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    report=dict(scope='six-class deployment bring-up, recognition quality not accepted',
        model=str(model),onnx_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),calibration=selected,
        input_contract='float32 raw YUV444 NCHW; (x-128)/128 is inside ONNX; no external normalization',
        reserved_vehicle_sessions=['indoor_spot'],public_split='train',labels_required_for_calibration=False,
        calibration_sessions_must_not_be_used_as_independent_vehicle_test=True,compiled=False)
    (out/'job.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(output=str(out),calibration_images=len(selected))),flush=True)


if __name__=='__main__':main()
