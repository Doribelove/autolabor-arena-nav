"""Run HEAL's real FCOS float modules with native ARM CUDA PyTorch.

Only package initialization is restricted to the FCOS dependencies. Unrelated
quantized attention modules are not imported. Quantization/export still uses
the Horizon toolchain; this is not a replacement for that plugin.
"""
import ast
import importlib
from pathlib import Path
import sys
import types
import logging
import hashlib
import io

import torch


def load_modules(source):
    source=Path(source).resolve()
    sys.path.insert(0,str(source))
    for name in ('heal','heal.models','heal.models.base_modules','heal.models.backbones',
                 'heal.models.task_modules','heal.models.task_modules.fcos','heal.models.structures',
                 'heal.models.losses'):
        if name not in sys.modules:
            module=types.ModuleType(name)
            module.__path__=[str(source.joinpath(*name.split('.')))]
            sys.modules[name]=module
    bifpn=importlib.import_module('heal.models.base_modules.bifpn')
    if not torch.distributed.is_available():
        # NVIDIA's native Torch build has no distributed backend. This runner
        # is one process / one GPU, so rank-zero logging is ordinary logging.
        bifpn.rank_zero_info=logging.getLogger(__name__).info
    return (
        importlib.import_module('heal.models.backbones.efficientnet').efficientnet,
        bifpn.BiFPN,
        importlib.import_module('heal.models.task_modules.fcos.head').FCOSHead,
        importlib.import_module('heal.models.structures.fcos').FCOS,
    )


def build_model(source,classes=6,architecture='official'):
    efficientnet,BiFPN,FCOSHead,FCOS=load_modules(source)
    tree=ast.parse((Path(source)/'configs/fcos_efficientnetb3/model.py').read_text())
    node=next(n for n in tree.body if isinstance(n,ast.Assign) and
              isinstance(n.targets[0],ast.Name) and n.targets[0].id=='deploy_model')
    scope=dict(num_classes=classes,bn_kwargs={})
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<HEAL deploy_model>','exec'),scope)
    config=scope['deploy_model']
    def args(name):return {k:v for k,v in config[name].items()if k!='type'}
    model=FCOS(backbone=efficientnet(**args('backbone')),neck=BiFPN(**args('neck')),
               head=FCOSHead(**args('head')))
    if architecture=='p2_lateral':
        from native_p2 import augment_p2
        return augment_p2(model)
    if architecture!='official':raise ValueError('Unknown FCOS architecture')
    return model


def checkpoint_with_metadata(path):
    data=Path(path).read_bytes()
    saved=torch.load(io.BytesIO(data),map_location='cpu')
    state=saved.get('state_dict',saved)
    state={k.removeprefix('module.') if hasattr(k,'removeprefix') else
           k[7:] if k.startswith('module.') else k:v for k,v in state.items()}
    return state,dict(sha256=hashlib.sha256(data).hexdigest(),epoch=saved.get('epoch'),path=str(Path(path).resolve()),
        architecture=saved.get('run',{}).get('args',{}).get('architecture','official'))


def checkpoint_state(path):
    return checkpoint_with_metadata(path)[0]


def load_pretrained(model,path):
    state=checkpoint_state(path)
    own=model.state_dict()
    mismatches={k:(tuple(v.shape),tuple(own[k].shape))for k,v in state.items()
                if k in own and hasattr(v,'shape')and v.shape!=own[k].shape}
    # Only the classification predictor is allowed to change shape.
    allowed={'head.conv_cls.weight','head.conv_cls.bias'}
    if set(mismatches)-allowed:raise ValueError('Pretrained architecture mismatch: '+str(mismatches))
    for k in set(mismatches):
        value=own[k].clone()
        value[4]=state[k][39]  # bottle
        value[5]=state[k][0]   # person
        state[k]=value
    result=model.load_state_dict(state,strict=False)
    if result.missing_keys or result.unexpected_keys:
        raise ValueError('Pretrained keys mismatch: '+str(result))
    return dict(changed_predictors=mismatches,source_classes=80,classes=model.head.cls_out_channels)


def training_losses(strides=(8,16,32,64,128)):
    from heal.models.task_modules.fcos.target import DynamicFcosTarget
    from heal.models.losses.focal_loss import FocalLoss
    from heal.models.losses.giou_loss import GIoULoss
    from heal.models.losses.cross_entropy_loss import CrossEntropyLoss
    target=DynamicFcosTarget(strides=list(strides),cls_out_channels=6,
        background_label=6,topK=10,bbox_relu=True,
        loss_cls=FocalLoss(loss_name='cls',num_classes=7,reduction='none'),
        loss_reg=GIoULoss(loss_name='reg',loss_weight=3.,reduction='none'))
    return target,FocalLoss(loss_name='cls',num_classes=7),GIoULoss(loss_name='reg'),CrossEntropyLoss(loss_name='centerness',use_sigmoid=True)


def known_object_centers(predictions,labels,strides,fraction):
    """FCOS grid points inside the central fraction of a supplied object box.

    This is an optional training heuristic for partially annotated sources.
    It does not label unannotated background or add/change source boxes.
    """
    if not 0<fraction<=1:raise ValueError('Expected center fraction in (0,1]')
    from heal.models.task_modules.fcos.target import get_points
    levels=predictions[0]
    points=torch.cat(get_points([value.shape[-2:]for value in levels],strides,
        torch.float32,levels[0].device))
    masks=[]
    for boxes in labels['gt_bboxes']:
        if not len(boxes):
            masks.append(torch.zeros(len(points),dtype=torch.bool,device=points.device));continue
        center=(boxes[:,:2]+boxes[:,2:])/2
        half=(boxes[:,2:]-boxes[:,:2])*fraction/2
        inside=((points[None,:,:]>=center[:,None,:]-half[:,None,:])&
                (points[None,:,:]<=center[:,None,:]+half[:,None,:])).all(-1).any(0)
        masks.append(inside)
    return torch.stack(masks).reshape(-1)


def supervised_loss(predictions, labels, supervision, modules,exclusive_positives=False,known_center_negative_fraction=0.):
    """FCOS targets flatten images first, levels second; mask in that order."""
    target,classification,regression,centerness=modules
    cls,reg,ctr=target(labels,predictions)
    points=sum(v.shape[-1]*v.shape[-2] for v in predictions[0])
    mask=supervision[:,None,:].expand(-1,points,-1).reshape(-1,6)
    if exclusive_positives:
        # A matched, annotated object has one known class. Other classes are
        # valid negatives at that positive point, even in a partial-label source.
        # Unmatched/background points still ignore unannotated classes.
        positive=(cls['target']>=0)&(cls['target']<6)&(cls['weight']>0)
        mask=mask.clone();mask[positive]=1
    if known_center_negative_fraction:
        # At an annotated object's center, competing labels are negatives even
        # when a dynamic matcher did not select this particular grid point.
        # Unannotated regions retain exactly the source supervision mask.
        centers=known_object_centers(predictions,labels,target.strides,known_center_negative_fraction)
        mask=mask.clone();mask[centers&(cls['weight']>0)]=1
    cls['weight']=cls['weight'][:,None]*mask
    return dict(**classification(**cls),**regression(**reg),**centerness(**ctr))
