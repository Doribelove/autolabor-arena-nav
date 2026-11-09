"""Private six-way foreground competition experiment; original FCOS decoder stays intact."""
import numpy as np

from surround.fcos_decode import sigmoid, _top_locations


def decode_closed(outputs, input_size=1280, strides=(8, 16, 32, 64, 128),
                  probability_weighted=True, threshold=.05, nms_pre=1000, maximum=100, nms_iou=.6):
    if len(outputs) != 15 or tuple(strides) != (8, 16, 32, 64, 128):
        raise ValueError('Expected the unchanged five-level main FCOS outputs')
    sizes = [input_size // stride for stride in strides]
    for index, value in enumerate(outputs):
        expected = (6 if index < 5 else 4 if index < 10 else 1, sizes[index % 5], sizes[index % 5])
        if value.shape != expected or not np.isfinite(value).all():
            raise ValueError('Actual six-way tensor/geometry mismatch')
    boxes, scores, labels = [], [], []
    for level, (size, stride) in enumerate(zip(sizes, strides)):
        logits = outputs[level].reshape(6, -1).T
        winner = logits.argmax(1)
        maximum_logit = logits.max(1)
        foreground = sigmoid(maximum_logit)
        center = sigmoid(outputs[10 + level]).reshape(-1)
        score = np.sqrt(foreground * center)
        if probability_weighted:
            # The six probabilities are conditional on a foreground candidate.
            # Preserve the original sigmoid class-score gate as well; background
            # is not promoted just because a six-way softmax sums to one.
            winner_probability = 1. / np.exp(logits - maximum_logit[:, None]).sum(1)
            score = score * winner_probability
        points = _top_locations(score, nms_pre)
        points = points[foreground[points] > threshold]
        distances = np.maximum(outputs[5 + level].reshape(4, -1)[:, points].T, 0.) * stride
        x, y = (points % size + .5) * stride, (points // size + .5) * stride
        boxes.append(np.clip(np.column_stack([x - distances[:, 0], y - distances[:, 1],
            x + distances[:, 2], y + distances[:, 3]]), 0., float(input_size)))
        scores.append(score[points])
        labels.append(winner[points])
    boxes, scores, labels = np.concatenate(boxes), np.concatenate(scores), np.concatenate(labels)
    area = np.maximum(boxes[:, 2:] - boxes[:, :2], 0.).prod(1)
    order, result = np.argsort(-scores, kind='stable'), []
    while len(order) and len(result) < maximum:
        i = order[0]
        result.append(dict(class_id=int(labels[i]), confidence=float(scores[i]), bbox_model_px=boxes[i].tolist()))
        pending = order[1:]
        intersection = np.maximum(0., np.minimum(boxes[i, 2:], boxes[pending, 2:])
            - np.maximum(boxes[i, :2], boxes[pending, :2])).prod(1)
        iou = intersection / np.maximum(area[i] + area[pending] - intersection, 1e-12)
        order = pending[iou <= nms_iou]
    return result
