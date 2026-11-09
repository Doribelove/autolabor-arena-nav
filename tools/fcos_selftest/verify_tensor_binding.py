#!/usr/bin/env python3
"""Exercise measured output order/layout changes with a known pixel box."""
from pathlib import Path
from itertools import product
import json
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_tensor import FcosBinding
from surround.fcos_decode import decode,SIZES

records=[]
for classes,nhwc,strides in product((6,80),(False,True),((8,16,32,64,128),(4,8,16,32,64))):
    sizes=tuple(896//s for s in strides)
    raw=[np.full((classes,s,s),-20.,np.float32)for s in sizes]
    raw += [np.ones((4,s,s),np.float32)for s in sizes]
    raw += [np.full((1,s,s),-20.,np.float32)for s in sizes]
    raw[0][0,20,13]=6;raw[10][0,20,13]=6;raw[5][:,20,13]=[2,3,4,5]
    arrays=[v.transpose(1,2,0)[None]if nhwc else v[None]for v in raw]
    order=np.random.RandomState(7).permutation(15);values=[arrays[i]for i in order]
    # Swap Y/UV as well as the output order.
    meta=dict(inputs=[dict(shape=[1,448,448,2],type=3),dict(shape=[1,896,896,1],type=3)],
        outputs=[dict(name='actual_output_'+str(i),shape=list(arrays[i].shape))for i in order])
    binding=FcosBinding(meta,classes)
    assert binding.strides==strides
    inputs=binding.inputs(bytes(896*896*3//2));assert inputs[1].shape==(1,896,896,1)
    boxes=decode(binding.normalize_outputs(values),min_confidence=.9,strides=binding.strides)
    assert len(boxes)==1 and boxes[0]['class_id']==0
    np.testing.assert_allclose(boxes[0]['bbox_model_px'],np.array([92,140,140,204])*strides[0]/8,atol=1e-5)
    records.append(dict(classes=classes,layout='NHWC'if nhwc else'NCHW',strides=strides,passed=True))
print(json.dumps(records))
