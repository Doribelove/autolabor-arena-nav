"""NumPy FCOS decoding matching HEAL FCOSDecoder's configured operations.

Reference: user-provided HEAL archive 7177dbfe..., fcos/decoder.py and
configs/fcos_efficientnetb3/model.py. This module does not import training code.
Input tensors are dequantized CHW, ordered cls[5], ltrb[5], centerness[5].
"""
import numpy as np

SIZES = (112, 56, 28, 14, 7)
STRIDES = (8, 16, 32, 64, 128)


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -80., 80.)))


def _top_locations(ranking, maximum):
    """Same stable top-K as a full sort, including equal-score boundaries."""
    if len(ranking)<=maximum:
        return np.argsort(-ranking,kind='stable')
    boundary=np.partition(ranking,len(ranking)-maximum)[len(ranking)-maximum]
    above=np.flatnonzero(ranking>boundary)
    equal=np.flatnonzero(ranking==boundary)[:maximum-len(above)]
    chosen=np.concatenate((above,equal))
    return chosen[np.argsort(-ranking[chosen],kind='stable')]


def decode(outputs, threshold=.05, nms_iou=.6, maximum=100, class_ids=None,
           min_confidence=0., nms_pre=1000, strides=STRIDES, input_size=896):
    """HEAL class-score gate, location top-K, sqrt fusion and per-class NMS.

    min_confidence is a separate application threshold on the returned score.
    class_ids restricts task outputs, without changing the all-class top-K.
    """
    if len(outputs) != 15 or not 0 < threshold < 1 or not 0 <= min_confidence < 1:
        raise ValueError('Invalid FCOS score contract')
    if not 0 < nms_iou < 1 or maximum < 1 or nms_pre < 1:
        raise ValueError('Invalid FCOS NMS contract')
    if tuple(strides) not in (STRIDES,(4,8,16,32,64)):
        raise ValueError('Unsupported FCOS pyramid strides')
    if isinstance(input_size,bool) or not isinstance(input_size,(int,np.integer)) or input_size<max(strides) or input_size%max(strides):
        raise ValueError('FCOS input size must be a positive multiple of the largest stride')
    sizes=tuple(input_size//s for s in strides)
    classes = outputs[0].shape[0]
    for i, value in enumerate(outputs):
        expected = (classes if i < 5 else 4 if i < 10 else 1, sizes[i % 5], sizes[i % 5])
        if value.shape != expected or not np.isfinite(value).all():
            raise ValueError('Malformed FCOS tensor %d' % i)
    allowed = np.arange(classes) if class_ids is None else np.asarray(class_ids, dtype=int)
    if allowed.ndim != 1 or not len(allowed) or len(set(allowed.tolist())) != len(allowed) or np.any((allowed < 0) | (allowed >= classes)):
        raise ValueError('Invalid FCOS class subset')
    candidate_boxes, candidate_scores, candidate_labels = [], [], []
    for level, (size, stride) in enumerate(zip(sizes, strides)):
        scores = sigmoid(outputs[level]).reshape(classes, -1).T
        center = sigmoid(outputs[10+level]).reshape(-1)
        joint = scores * center[:, None]
        ranking = joint.max(axis=1)
        # Stable order makes equal-score fixtures reproducible. Torch topk does
        # not specify an equal-score order; non-tied results match it.
        points = _top_locations(ranking,nms_pre)
        class_scores = scores[points][:, allowed]
        fused = np.sqrt(joint[points][:, allowed])
        rows, columns = np.nonzero((class_scores > threshold) & (fused >= min_confidence))
        chosen = points[rows]
        distances = np.maximum(outputs[5+level].reshape(4, -1)[:, chosen].T, 0.) * stride
        x, y = (chosen % size + .5) * stride, (chosen // size + .5) * stride
        boxes = np.column_stack((x-distances[:, 0], y-distances[:, 1],
                                 x+distances[:, 2], y+distances[:, 3]))
        candidate_boxes.append(np.clip(boxes, 0., float(input_size)))
        candidate_scores.append(fused[rows, columns])
        candidate_labels.append(allowed[columns])
    boxes = np.concatenate(candidate_boxes)
    scores = np.concatenate(candidate_scores)
    labels = np.concatenate(candidate_labels)
    areas = np.prod(np.maximum(boxes[:, 2:]-boxes[:, :2], 0), axis=1)
    order = np.argsort(-scores, kind='stable')
    kept = []
    while len(order) and len(kept) < maximum:
        i = order[0]
        kept.append(dict(class_id=int(labels[i]), confidence=float(scores[i]), bbox_model_px=boxes[i].tolist()))
        rest = order[1:]
        intersection = np.prod(np.maximum(0, np.minimum(boxes[i, 2:], boxes[rest, 2:])-
                                             np.maximum(boxes[i, :2], boxes[rest, :2])), axis=1)
        iou = intersection / np.maximum(areas[i]+areas[rest]-intersection, 1e-12)
        order = rest[(labels[rest] != labels[i]) | (iou <= nms_iou)]
    return kept
