#!/usr/bin/env python3
"""Known foreground classes suppress other classes; unknown background is ignored."""
import json
from pathlib import Path
import torch
from native_float import load_modules,training_losses,supervised_loss

load_modules(Path(__file__).resolve().parents[2]/'runtime/fcos_selftest_20261107/Heal-main')
modules=training_losses();modules[0].strides=[8]
logits=torch.zeros(2,6,2,2,requires_grad=True)
predictions=([logits],[torch.ones(2,4,2,2,requires_grad=True)],[torch.zeros(2,1,2,2,requires_grad=True)])
labels=dict(gt_bboxes=[torch.tensor([[0.,0.,8.,8.]]),torch.tensor([[0.,0.,8.,8.]])],gt_classes=[torch.tensor([0]),torch.tensor([1])])
supervision=torch.zeros(2,6);supervision[0,0]=1;supervision[1,1]=1
loss=supervised_loss(predictions,labels,supervision,modules,exclusive_positives=True)['cls'];loss.backward()
for b,c in [(0,0),(1,1)]:
    assert logits.grad[b,c,0,0]<0
    for other in set(range(6))-{c}:
        assert logits.grad[b,other,0,0]>0
        assert logits.grad[b,other,0,1]==0
        assert logits.grad[b,other,1,0]==0
        assert logits.grad[b,other,1,1]==0
print(json.dumps(dict(passed=True,known_object_other_class_gradients='positive (suppresses wrong classes)',unannotated_background_gradients='zero',flatten_order='two images, separate supervised classes')))
