#!/usr/bin/env python3
"""Count GT boxes containing no FCOS grid point after full-view resizing.

HEAL's dynamic matcher only accepts points strictly inside a GT box. This
audit measures that geometric condition, not actual dynamic matches, model
recall or an accuracy upper bound. Augmented training crops are not measured.
"""
import argparse
import collections
import hashlib
import importlib
import json
from pathlib import Path

import numpy as np
import torch

from native_float import load_modules
from prepare_dpx import CLASSES, ROOT


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    source = ROOT/'runtime/fcos_selftest_20261107/Heal-main'
    load_modules(source)
    module = importlib.import_module('heal.models.task_modules.fcos.target')
    variants = {'official896': (896,(8,16,32,64,128)),
                'p2_896': (896,(4,8,16,32,64)),
                'official1280': (1280,(8,16,32,64,128)),
                'official1536': (1536,(8,16,32,64,128))}
    grids = {}
    for name,(size,strides) in variants.items():
        actual = module.get_points([(size//s,size//s) for s in strides],list(strides),torch.float32,torch.device('cpu'))
        grids[name] = []
        for stride,points in zip(strides,actual):
            coordinates = (np.arange(size//stride,dtype=np.float32)+.5)*stride
            xx,yy = np.meshgrid(coordinates,coordinates)
            expected = np.stack([xx.ravel(),yy.ravel()],axis=1)
            if not np.array_equal(expected,points.numpy()):
                raise ValueError('Analytic grid differs from actual HEAL get_points')
            grids[name].append(coordinates)
    reports = {}
    for split in ['train','val']:
        path = args.data/('instances_'+split+'.json')
        document = json.loads(path.read_text())
        images = {row['id']:row for row in document['images']}
        rows = []
        for annotation in document['annotations']:
            image = images[annotation['image_id']]
            x,y,w,h = annotation['bbox']
            row = dict(annotation_id=annotation['id'], image_id=image['id'], file_name=image['file_name'],
                category=CLASSES[annotation['category_id']-1], original_bbox=annotation['bbox'],variants={})
            for name,(size,strides) in variants.items():
                scale = min(size/image['width'],size/image['height'])
                sx = round(image['width']*scale)/image['width']
                sy = round(image['height']*scale)/image['height']
                # Match Samples' float32 source boxes and in-place scale
                # arithmetic, including points exactly on strict boundaries.
                box = np.array([x,y,x+w,y+h],np.float32)
                box *= np.array([sx,sy,sx,sy])
                counts = [int(np.count_nonzero((v>box[0])&(v<box[2]))*np.count_nonzero((v>box[1])&(v<box[3]))) for v in grids[name]]
                row['variants'][name] = dict(bbox=box.tolist(),short_side_px=float(min(w*sx,h*sy)),
                    candidate_points_by_stride=dict(zip(map(str,strides),counts)),total_candidate_points=sum(counts))
            rows.append(row)
        summary = {}
        for name in variants:
            summary[name] = {}
            for category in CLASSES:
                chosen = [row['variants'][name] for row in rows if row['category']==category]
                zero = sum(row['total_candidate_points']==0 for row in chosen)
                summary[name][category] = dict(objects=len(chosen),without_inside_grid_point=zero,
                    fraction=zero/max(1,len(chosen)))
        reports[split] = dict(annotations_sha256=sha(path),summary=summary,objects=rows)
        print(json.dumps(dict(split=split,summary=summary)),flush=True)
    report = dict(reports=reports,data_manifest_sha256=sha(args.data/'manifest.json'),
        matcher_source_sha256=sha(module.__file__),source_sha256=sha(__file__),actual_HEAL_points_exact=True,
        scope='Full-view geometry on training/validation only; matcher strictly inside-GT prerequisite. No predictions, new labels, actual augmentation statistics, test access, training changes or accuracy upper-bound claim. Larger grids are analysis hypotheses, not exported/compiled models.')
    (args.output/'audit.json').write_text(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
