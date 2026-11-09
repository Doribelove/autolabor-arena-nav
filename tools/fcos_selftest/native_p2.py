"""A stride-four lateral branch around the unchanged HEAL BiFPN.

P3..P6 keep their original neck and per-level head normalization. P2 starts
from bilinearly upsampled P3 and learns a lateral stride-four backbone input.
The original P7 remains inside BiFPN fusion, but its final detection is replaced
by P2. This uses ordinary convolution/Resize/ReLU ops for ONNX PTQ.
"""
import torch
from torch import nn
from torch.nn import functional as F

STRIDES=(4,8,16,32,64)


class P2LateralNeck(nn.Module):
    def __init__(self,base):
        super().__init__();self.base=base
        self.lateral=nn.Conv2d(32,120,1,bias=False)
        self.refine_depthwise=nn.Conv2d(120,120,3,padding=1,groups=120,bias=False)
        self.refine_pointwise=nn.Conv2d(120,120,1,bias=False)
        with torch.no_grad():
            self.lateral.weight.zero_();self.refine_depthwise.weight.zero_()
            self.refine_depthwise.weight[:,:,1,1]=1.
            self.refine_pointwise.weight.zero_()
            self.refine_pointwise.weight[:,:,0,0].copy_(torch.eye(120))

    def forward(self,features):
        pyramid=self.base(features)
        p2=F.interpolate(pyramid[0],scale_factor=2.,mode='bilinear',align_corners=False)
        p2=p2+self.lateral(features[1])
        p2=F.relu(self.refine_pointwise(self.refine_depthwise(p2)))
        return [p2,*pyramid[:4]]


def augment_p2(model):
    if tuple(model.head.out_strides)!=(8,16,32,64,128):
        raise ValueError('P2 conversion requires the original five-level head')
    for name in ['cls_convs','reg_convs']:
        levels=getattr(model.head,name)
        source=[m for m in levels[0].modules()if isinstance(m,nn.BatchNorm2d)]
        target=[m for m in levels[4].modules()if isinstance(m,nn.BatchNorm2d)]
        if len(source)!=4 or len(target)!=4:raise ValueError('Unexpected HEAL head normalization layout')
        for first,last in zip(source,target):last.load_state_dict(first.state_dict())
        setattr(model.head,name,nn.ModuleList([levels[i]for i in (4,0,1,2,3)]))
    model.head.in_strides=list(STRIDES);model.head.out_strides=list(STRIDES)
    model.head.feat_indices=list(range(5));model.neck=P2LateralNeck(model.neck)
    model.architecture='p2_lateral'
    return model
