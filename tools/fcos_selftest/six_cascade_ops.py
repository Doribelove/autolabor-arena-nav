"""Six-way output decoding shared by saved-image float and BPU evaluations."""
import copy

import numpy as np

CLASSES = ['cigarette', 'paper', 'leaf', 'stone', 'bottle', 'person']


def candidates(predictions, minimum_confidence=.05, maximum=0):
    indices = sorted((i for i, value in enumerate(predictions)
                      if value['confidence'] >= minimum_confidence),
                     key=lambda i: (-predictions[i]['confidence'], i))
    return indices[:maximum] if maximum else indices


def reclassify(detection, probability):
    probability = np.asarray(probability, dtype=np.float32)
    if probability.shape != (6,) or not np.isfinite(probability).all():
        raise ValueError('Expected six finite class probabilities')
    category = int(probability.argmax())
    result = copy.deepcopy(detection)
    result.update(detector_class_id=detection['class_id'], detector_confidence=detection['confidence'],
                  class_id=category, class_name=CLASSES[category], is_trash=category != 5,
                  six_class_probabilities=probability.tolist(),
                  confidence=float(detection['confidence'] * probability[category]))
    return result


def unique_objects(predictions):
    pending = sorted(predictions, key=lambda row: -row['confidence'])
    result = []
    while pending and len(result) < 100:
        chosen = pending.pop(0)
        result.append(chosen)
        if pending:
            a = np.asarray(chosen['bbox_original'])
            b = np.asarray([row['bbox_original'] for row in pending])
            extent = np.maximum(0, np.minimum(a[2:], b[:, 2:]) - np.maximum(a[:2], b[:, :2]))
            intersection = extent[:, 0] * extent[:, 1]
            area_a = np.prod(np.maximum(0, a[2:] - a[:2]))
            area_b = np.prod(np.maximum(0, b[:, 2:] - b[:, :2]), axis=1)
            iou = intersection / np.maximum(area_a + area_b - intersection, 1e-9)
            pending = [row for row, value in zip(pending, iou) if value <= .6]
    return result
