"""Bind FCOS to actual DNN tensor metadata using the existing resident executor.

Supports the project's square, two-plane NV12 FCOS models. Outputs are mapped
by their measured channel count and pyramid size, not a fixed COCO80 buffer.
"""
import numpy as np


class FcosBinding:
    def __init__(self,metadata,classes):
        if classes not in (6,80):raise ValueError('Expected the declared six-class or COCO80 FCOS model')
        inputs=metadata['inputs'];outputs=metadata['outputs']
        if len(inputs)!=2 or len(outputs)!=15:raise ValueError('Expected two NV12 inputs and fifteen FCOS outputs')
        ys=[i for i,s in enumerate(inputs)if len(s['shape'])==4 and s['shape'][0]==1 and s['shape'][-1]==1]
        if len(ys)!=1:raise ValueError('Cannot identify the NV12 Y plane')
        self.y_index=ys[0];self.uv_index=1-self.y_index
        y=inputs[self.y_index];uv=inputs[self.uv_index];h,w=y['shape'][1:3]
        if h!=w or h%2 or y['type']!=3 or uv['type']!=3 or uv['shape']!=[1,h//2,w//2,2]:
            raise ValueError('NV12 geometry/dtype mismatch')
        self.input_size=h;self.classes=classes;by_role={};self.outputs=[]
        for i,s in enumerate(outputs):
            shape=s['shape']
            if len(shape)!=4 or shape[0]!=1:raise ValueError('Expected batch-one FCOS outputs')
            options=[]
            for axis,height,width in [(1,shape[2],shape[3]),(3,shape[1],shape[2])]:
                channels=shape[axis]
                if channels in (classes,4,1)and height==width and height>0 and h%height==0:
                    options.append((axis,channels,h//height))
            if len(options)!=1:raise ValueError('Ambiguous FCOS output layout: '+str(s))
            axis,channels,stride=options[0];role='cls'if channels==classes else'ltrb'if channels==4 else'centerness'
            if (role,stride)in by_role:raise ValueError('Duplicate FCOS pyramid output')
            binding=dict(index=i,name=s['name'],channel_axis=axis,role=role,stride=stride,shape=shape)
            by_role[role,stride]=binding;self.outputs.append(binding)
        strides=sorted({stride for role,stride in by_role if role=='cls'})
        if len(strides)!=5 or any(b!=a*2 for a,b in zip(strides,strides[1:])):
            raise ValueError('Expected five consecutive FCOS scales')
        if any((role,stride)not in by_role for role in ('cls','ltrb','centerness')for stride in strides):
            raise ValueError('Missing FCOS pyramid role')
        self.strides=tuple(strides)
        self.ordered=[by_role[role,stride]for role in ('cls','ltrb','centerness')for stride in strides]

    def inputs(self,nv12):
        n=self.input_size;data=np.frombuffer(nv12,dtype=np.uint8)
        if data.size!=n*n*3//2:raise ValueError('NV12 byte size mismatch')
        values=[None,None];values[self.y_index]=data[:n*n].reshape(1,n,n,1)
        values[self.uv_index]=data[n*n:].reshape(1,n//2,n//2,2);return values

    def normalize_outputs(self,values):
        if len(values)!=15:raise ValueError('FCOS output count changed')
        result=[]
        for binding in self.ordered:
            value=values[binding['index']]
            if list(value.shape)!=binding['shape']or not np.isfinite(value).all():raise ValueError('Invalid FCOS tensor')
            result.append(value[0]if binding['channel_axis']==1 else value[0].transpose(2,0,1))
        return result


class ResidentFcosTensor:
    """Reuse model loading, allocations, cache synchronization and BPU submission."""
    def __init__(self,library,model,model_name,model_sha256,classes):
        from native_tensor import TensorEngine
        self.engine=TensorEngine(library,model,model_name,model_sha256)
        try:self.binding=FcosBinding(self.engine.metadata,classes)
        except Exception:self.engine.close();raise
        self.metadata=self.engine.metadata;self.load_ms=self.engine.load_ms

    def infer(self,nv12):
        outputs,timing=self.engine.infer(self.binding.inputs(nv12))
        return self.binding.normalize_outputs(outputs),timing

    def close(self):self.engine.close()
    def __enter__(self):return self
    def __exit__(self,*_):self.close()
