"""Private 18-output FCOS/center binding and CPU decoding; no Torch dependency."""
import copy

import numpy as np

from fcos_tensor import FcosBinding

AUXILIARY_NAMES = ('small_heatmap_s4', 'small_offset_s4', 'small_log_size_s4')


class FcosCenterBinding:
    def __init__(self, metadata):
        outputs = metadata['outputs']
        names = [value['name'] for value in outputs]
        if len(outputs) != 18 or any(names.count(name) != 1 for name in AUXILIARY_NAMES):
            raise ValueError('Expected actual main15 plus named trained center3 outputs')
        self.main_indices = [i for i, value in enumerate(outputs) if value['name'] not in AUXILIARY_NAMES]
        main_metadata = dict(metadata, outputs=[outputs[i] for i in self.main_indices])
        self.main = FcosBinding(main_metadata, 6)
        self.input_size = self.main.input_size
        self.strides = self.main.strides
        cells = self.input_size // 4
        self.auxiliary = []
        for name, channels in zip(AUXILIARY_NAMES, (2, 4, 4)):
            index = names.index(name)
            shape = outputs[index]['shape']
            if shape == [1, channels, cells, cells]:
                axis = 1
            elif shape == [1, cells, cells, channels]:
                axis = 3
            else:
                raise ValueError('Actual trained-center output geometry differs: ' + str(outputs[index]))
            self.auxiliary.append(dict(index=index, name=name, shape=shape, axis=axis))

    def inputs(self, nv12):
        return self.main.inputs(nv12)

    def normalize_outputs(self, values):
        if len(values) != 18:
            raise ValueError('Actual center model output count changed')
        main = self.main.normalize_outputs([values[i] for i in self.main_indices])
        auxiliary = []
        for spec in self.auxiliary:
            value = values[spec['index']]
            if list(value.shape) != spec['shape'] or not np.isfinite(value).all():
                raise ValueError('Invalid actual trained-center tensor')
            auxiliary.append(value if spec['axis'] == 1 else value.transpose(0, 3, 1, 2))
        return main, auxiliary


class ResidentFcosCenterTensor:
    def __init__(self, library, model, model_name, model_sha256):
        from native_tensor import TensorEngine
        self.engine = TensorEngine(library, model, model_name, model_sha256)
        try:
            self.binding = FcosCenterBinding(self.engine.metadata)
        except Exception:
            self.engine.close()
            raise
        self.metadata = self.engine.metadata

    def infer(self, nv12):
        values, timing = self.engine.infer(self.binding.inputs(nv12))
        main, auxiliary = self.binding.normalize_outputs(values)
        return main, auxiliary, timing

    def close(self):
        self.engine.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def decode_center(outputs, scale, valid_size, original_size, stride=4,
                  minimum_score=.05, maximum_object_side=160., maximum=100):
    """Same trained heatmap/offset/size equations, with stable equal-score order."""
    heatmap, offset, log_size = [np.asarray(value) for value in outputs]
    if heatmap.ndim == 4:
        if heatmap.shape[0] != 1 or offset.shape[0] != 1 or log_size.shape[0] != 1:
            raise ValueError('Expected batch-one center output')
        heatmap, offset, log_size = heatmap[0], offset[0], log_size[0]
    if (heatmap.ndim != 3 or heatmap.shape[0] != 2 or offset.shape != (4, *heatmap.shape[1:])
            or offset.shape != log_size.shape or not all(np.isfinite(v).all() for v in [heatmap, offset, log_size])):
        raise ValueError('Expected finite2class/4offset/4size trained-center outputs')
    probability = (1. / (1. + np.exp(-heatmap.astype(np.float64)))).astype(np.float32)
    _, height, width = probability.shape
    padded = np.pad(probability, ((0, 0), (1, 1), (1, 1)), constant_values=-np.inf)
    pooled = np.maximum.reduce([padded[:, y:y+height, x:x+width] for y in range(3) for x in range(3)])
    peaks = probability * (probability == pooled)
    flat = peaks.reshape(-1)
    # Equal-score ordering is explicitly stable. Torch topk leaves ties
    # unspecified; fixed-val controls compare numeric detections and AP.
    candidates = np.flatnonzero(flat >= minimum_score)
    candidates = candidates[np.argsort(-flat[candidates], kind='stable')][:maximum]
    sx, sy = scale
    valid_width, valid_height = valid_size
    source_width, source_height = original_size
    result = []
    for index in candidates:
        category, point = divmod(int(index), height * width)
        iy, ix = divmod(point, width)
        first = category * 2
        dx, dy = offset[first:first+2, iy, ix].tolist()
        dimensions = np.exp(np.clip(log_size[first:first+2, iy, ix], -8, 8)).tolist()
        box_width, box_height = dimensions[0] * stride, dimensions[1] * stride
        cx, cy = (ix + .5 + dx) * stride, (iy + .5 + dy) * stride
        if not (0 <= cx < valid_width and 0 <= cy < valid_height) or max(box_width, box_height) > maximum_object_side:
            continue
        box = np.clip([(cx-box_width/2)/sx, (cy-box_height/2)/sy,
            (cx+box_width/2)/sx, (cy+box_height/2)/sy], [0,0,0,0], [source_width,source_height]*2)
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        result.append(dict(class_id=category, confidence=float(flat[index]), bbox_original=box.tolist(),
            detection_source='frozen_fcos_center_aux'))
    return result


def merge_center_predictions(original, additions, scale, specialist=False):
    """Retain all four nonfocus classes and the existing .6 focus NMS recipe."""
    result = copy.deepcopy([row for row in original if row['class_id'] not in [0, 1]])
    sx, sy = scale
    for category in [0, 1]:
        existing = []
        for row in original:
            if row['class_id'] == category:
                x, y, right, bottom = row['bbox_original']
                if not specialist or max((right-x)*sx, (bottom-y)*sy) > 160.:
                    existing.append(copy.deepcopy(row))
        pending = existing + copy.deepcopy([row for row in additions if row['class_id'] == category])
        pending.sort(key=lambda row:-row['confidence'])
        count = 0
        while pending and count < 100:
            chosen = pending.pop(0)
            result.append(chosen)
            count += 1
            if pending:
                box = np.asarray(chosen['bbox_original'])
                others = np.asarray([v['bbox_original'] for v in pending])
                intersection = np.prod(np.maximum(0, np.minimum(box[2:], others[:,2:])-np.maximum(box[:2], others[:,:2])),axis=1)
                union = np.prod(np.maximum(0,box[2:]-box[:2])) + np.prod(np.maximum(0,others[:,2:]-others[:,:2]),axis=1) - intersection
                ious = intersection/np.maximum(union,1e-12)
                pending = [row for row,iou in zip(pending,ious) if iou <= .6]
    return result
