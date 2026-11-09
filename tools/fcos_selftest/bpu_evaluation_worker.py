#!/usr/bin/env python3
"""Private saved-NV12 evaluation through actual J6M BPU tensor bindings."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

from fcos_tensor import ResidentFcosTensor
from fcos_decode import decode


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--stream',action='store_true',help='Read NV12 frames from stdin instead of storing them on the board')
    p.add_argument('--compare-decoder',action='store_true',help='Check exact output equality and alternate CPU timing order against a supplied reference')
    args=p.parse_args();root=args.root
    if args.compare_decoder:from reference_fcos_decode import decode as reference_decode
    job=json.loads((root/'job.json').read_text());profile=job['profile'];deployment=profile['deployment'];predictions=[];timings=[]
    engine=ResidentFcosTensor(deployment['library'],deployment['model'],deployment['model_name'],deployment['model_sha256'],6)
    size=deployment.get('input_size',896)
    if list(engine.binding.strides)!=deployment['strides']or engine.binding.input_size!=size:raise ValueError('Actual FCOS geometry changed')
    if args.compare_decoder and size!=896:raise ValueError('Legacy decoder comparison is defined only for896')
    source=sys.stdin.buffer if args.stream else (root/'inputs.nv12').open('rb')
    with engine, source:
        for index,row in enumerate(job['images']):
            payload=source.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest()!=row['nv12_sha256']:raise ValueError('Evaluation input changed')
            if index==0:
                for _ in range(5):engine.infer(payload)
            started=time.monotonic();outputs,timing=engine.infer(payload);returned=time.monotonic()
            if args.compare_decoder:
                def measured(function):
                    before=time.monotonic();result=function(outputs,min_confidence=.05,strides=engine.binding.strides)
                    return result,(time.monotonic()-before)*1000
                if index%2:
                    decoded,candidate_ms=measured(decode);reference,reference_ms=measured(reference_decode)
                else:
                    reference,reference_ms=measured(reference_decode);decoded,candidate_ms=measured(decode)
                if decoded!=reference:raise ValueError('CPU decoder changed actual FCOS detections')
                timing.update(candidate_decode_ms=candidate_ms,reference_decode_ms=reference_ms)
            else:decoded=decode(outputs,min_confidence=.05,strides=engine.binding.strides,input_size=size)
            geometry=row['geometry'];values=[]
            for d in decoded:
                x,y,X,Y=d['bbox_model_px'];sx=geometry['scale_x'];sy=geometry['scale_y'];w=geometry['width'];h=geometry['height']
                box=[min(w,max(0,x/sx)),min(h,max(0,y/sy)),min(w,max(0,X/sx)),min(h,max(0,Y/sy))]
                if box[2]>box[0]and box[3]>box[1]:values.append(dict(class_id=d['class_id'],confidence=d['confidence'],bbox_original=box))
            if not args.compare_decoder:
                timing.update(decode_ms=(time.monotonic()-returned)*1000,saved_input_infer_decode_ms=(time.monotonic()-started)*1000)
            predictions.append(values);timings.append(timing)
        if source.read(1):raise ValueError('Trailing evaluation bytes')
    result=dict(model_sha256=deployment['model_sha256'],actual_metadata=engine.metadata,predictions=predictions,timings=timings,
        input_transport='stdin_stream'if args.stream else'board_file',
        decoder_comparison=dict(exact_equal=True,images=len(predictions),timing_order='alternating reference/candidate')if args.compare_decoder else None,
        scope='Saved NV12 BPU inference/decoding only. No capture, TF, map publishing, sensors or vehicle control.')
    (root/'bpu_results.json').write_text(json.dumps(result,indent=2));print('Evaluated '+str(len(predictions))+' images',flush=True)


if __name__=='__main__':main()
