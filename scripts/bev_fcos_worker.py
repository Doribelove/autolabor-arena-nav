#!/usr/bin/env python3
"""J6M resident FCOS: original RGB JPEGs in, learned-class boxes out; no depth."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
import time

LAB = Path('/map/robot_j6m_navigation_20260907/bpu_lab_20260905')
MODEL = LAB/'models/fcos_nash_m/model.hbm'
MODEL_SHA = '1daacc7dfde181b65872c47f4fe5db84fd31f19d3ad56aa1fa1d902bb5ffd7fa'
LIBRARY_SHA = '3f3534566e73f19bf10963131c8cbff206aa7a6f98ff1f65dd45b2b13e4fa8aa'


def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',type=Path);args=p.parse_args()
    deployment=None;model,model_sha,library_sha=MODEL,MODEL_SHA,LIBRARY_SHA
    if args.profile:
        profile=json.loads(args.profile.read_text());deployment=profile['deployment']
        if profile['active_model']!='trained_selftest6' or profile['required_classes']!=['cigarette','paper','leaf','stone','bottle','person']:
            raise ValueError('Expected the learned six-class FCOS deployment profile')
        model=Path(deployment['model']);model_sha=deployment['model_sha256'];library_sha=deployment['library_sha256']
        runtime=deployment['runtime_library_path']+':/usr/hobot/lib'
    else:runtime = str(LAB/'vendor/runtime_4_9_2/lib')+':/usr/hobot/lib'
    preprocess_workers=deployment.get('preprocess_workers',1)if deployment else 1
    if type(preprocess_workers)is not int or not 1<=preprocess_workers<=4:
        raise ValueError('Expected one to four CPU preprocessing workers')
    if os.environ.get('LD_LIBRARY_PATH') != runtime:
        os.execve(sys.executable, [sys.executable, '-B', *sys.argv],
                  dict(os.environ, LD_LIBRARY_PATH=runtime, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
    wire = os.fdopen(os.dup(sys.stdout.fileno()), 'wb', buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    from tensor_wire import send, receive
    sys.path.append(str(LAB/'vendor/python311'))
    sys.path.append('/map/j6m-dev-b/vision-bpu/conversion_runs/20261019_j4liv6zx/deps')
    import cv2
    import numpy as np
    from fcos_decode import decode
    from fcos_image import prepare_rgb, source_boxes
    cv2.setNumThreads(1)
    model_size=896
    def prepare(jpeg,size):
        started=time.monotonic()
        image=cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
        if image is None or list(image.shape[1::-1])!=size:
            raise ValueError('Image dimensions mismatch')
        nv12,geometry=prepare_rgb(image,input_size=model_size)
        return nv12,geometry,started,time.monotonic()
    library=Path(deployment['library'])if deployment else LAB/'bin/libfcos_resident.so'
    for path, expected in ((model,model_sha),(library,library_sha)):
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('Unexpected FCOS model/runtime identity: '+str(path))
    with (LAB/'preview_worker.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if deployment:
            from fcos_tensor import ResidentFcosTensor
            resident=ResidentFcosTensor(library,model,deployment['model_name'],model_sha,6)
            model_size=resident.binding.input_size
            if model_size!=deployment.get('input_size',896):
                resident.close();raise ValueError('Actual FCOS input size differs from the deployment profile')
            strides=resident.binding.strides
            if list(strides)!=deployment['strides'] or strides not in ((8,16,32,64,128),(4,8,16,32,64)):
                resident.close();raise ValueError('Actual pyramid differs from the deployment profile')
        else:
            from resident_fcos import ResidentFCOS
            resident=ResidentFCOS(LAB,model);strides=(8,16,32,64,128)
        with resident as engine,ThreadPoolExecutor(max_workers=preprocess_workers)as preprocessing:
            blank, _ = prepare_rgb(np.zeros((540,960,3), np.uint8),input_size=model_size)
            for _ in range(3):
                engine.infer(blank)
            metadata = dict(model_name=deployment['model_name']if deployment else'fcos_efficientnetb3_mscoco', library_sha256=library_sha,
                input_shapes=[[1,model_size,model_size,1],[1,model_size//2,model_size//2,2]], input_format='NV12', output_tensors=15,
                task_core='BPU_CORE_0', runtime='DNN 3.14.5 / private runtime_4_9_2',
                preprocessing='aspect resize, top-left black BGR pad, OpenCV I420 to NV12',
                preprocessing_versions=dict(opencv=cv2.__version__,numpy=np.__version__,python=sys.version.split()[0]),
                decoder='HEAL: class sigmoid > 0.05; location top1000; sqrt(class*centerness); ReLU(LTRB)*stride; NMS 0.6',
                decoder_source_archive_sha256='7177dbfef7939dcede09b8062e847d61b3cfdc5003e009ce7fc6fdef7f9e0cc9',
                training_preprocess_equivalence_verified=False,
                preprocess_workers=preprocess_workers,
                depth_used=False)
            if deployment:
                metadata.update(actual_tensors=engine.metadata,strides=list(strides),classes=profile['required_classes'],
                    runtime=engine.metadata['dnn_version'],architecture=deployment['architecture'])
            # The installed COCO HBM has no verified float lineage. A trained
            # deployment carries the immutable export checkpoint identity.
            send(wire, dict(ready=True, model_sha256=model_sha, checkpoint_sha256=deployment['checkpoint_sha256']if deployment else None,
                            metadata=metadata, backend='BPU'))
            while True:
                try:
                    header, payload = receive(sys.stdin.buffer, timeout=60)
                except EOFError:
                    return
                rows = header.get('views', [])
                if not 1 <= len(rows) <= 4 or len({r['camera'] for r in rows}) != len(rows):
                    raise ValueError('Invalid camera set')
                confidence = float(header['confidence'])
                if not 0 < confidence < 1:
                    raise ValueError('Invalid confidence')
                cursor, results = 0, {}
                inputs=[]
                for row in rows:
                    count = row['bytes']
                    if type(count) is not int or not 0 < count <= 2*1024*1024 or cursor+count > len(payload):
                        raise ValueError('Invalid JPEG size')
                    jpeg = payload[cursor:cursor+count]; cursor += count
                    if hashlib.sha256(jpeg).hexdigest() != row['sha256']:
                        raise ValueError('JPEG identity mismatch')
                    inputs.append((row,jpeg))
                if cursor != len(payload):
                    raise ValueError('Trailing input bytes')
                # CPU-only preparation may overlap across cameras. The BPU
                # session and its buffers are still used by this thread alone.
                # Results retain the original request/camera order.
                futures=[preprocessing.submit(prepare,jpeg,row['size'])for row,jpeg in inputs]if preprocess_workers>1 else None
                for index,(row,jpeg)in enumerate(inputs):
                    nv12,geometry,begin,prepared=futures[index].result()if futures else prepare(jpeg,row['size'])
                    infer_started=time.monotonic()
                    raw, timing = engine.infer(nv12)
                    inferred = time.monotonic()
                    boxes = source_boxes(decode(raw, threshold=.05, min_confidence=confidence,
                        class_ids=header.get('class_ids'), nms_iou=.6, maximum=100,strides=strides,input_size=model_size), geometry)
                    timing.update(preprocess_ms=(prepared-begin)*1000,
                        prepared_wait_ms=(infer_started-prepared)*1000,
                        decode_ms=(time.monotonic()-inferred)*1000, image_pipeline_ms=(time.monotonic()-begin)*1000)
                    results[row['camera']] = dict(boxes=boxes, timing=timing)
                send(wire, dict(source_id=header['source_id'], model_sha256=model_sha, results=results))


if __name__ == '__main__':
    main()
