#!/usr/bin/env python3
"""Stream input-only ROI embeddings from an already verified private HBM."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from native_tensor import TensorEngine


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,required=True);args=parser.parse_args()
    root=args.root;job=json.loads((root/'job.json').read_bytes());d=job['deployment'];size=224
    features=[];logits=[];durations=[]
    with TensorEngine(d['library'],d['model'],d['model_name'],d['model_sha256'])as engine:
        metadata=engine.metadata;outputs=metadata['outputs']
        if len(metadata['inputs'])!=2 or len(outputs)!=2:raise ValueError('Expected actual NV12 and GAP/logit outputs')
        fi=[i for i,s in enumerate(outputs)if np.prod(s['shape'])==384];li=[i for i,s in enumerate(outputs)if np.prod(s['shape'])==6]
        if len(fi)!=1 or len(li)!=1:raise ValueError('Actual GAP/logit metadata ambiguous')
        for row in job['rows']:
            payload=sys.stdin.buffer.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest()!=row['nv12_sha256']:raise ValueError('Actual ROI stream identity differs')
            raw=np.frombuffer(payload,np.uint8);inputs=[]
            for spec in metadata['inputs']:
                if spec['shape']==[1,size,size,1]and spec['type']==3:inputs.append(raw[:size*size].reshape(spec['shape']))
                elif spec['shape']==[1,size//2,size//2,2]and spec['type']==3:inputs.append(raw[size*size:].reshape(spec['shape']))
                else:raise ValueError('Actual NV12 shape/type differs')
            if not features:
                for _ in range(5):engine.infer(inputs)
            values,timing=engine.infer(inputs)
            feature=values[fi[0]].reshape(384);output=values[li[0]].reshape(6)
            if not np.isfinite(feature).all()or not np.isfinite(output).all():raise ValueError('Nonfinite actual feature outputs')
            features.append(feature);logits.append(output);durations.append(timing['vendor_infer_ms'])
        if sys.stdin.buffer.read(1):raise ValueError('Trailing ROI stream bytes')
    np.savez_compressed(root/'features.npz',features=np.stack(features),logits=np.stack(logits),vendor_infer_ms=np.asarray(durations))
    (root/'result.json').write_text(json.dumps(dict(model_sha256=d['model_sha256'],metadata=metadata,rows=len(features),
        features_sha256=sha(root/'features.npz'),input_roles='Train and fixed-val are explicitly separated in host manifest; worker receives only pixel hashes, no labels.'),indent=2))


if __name__=='__main__':main()
