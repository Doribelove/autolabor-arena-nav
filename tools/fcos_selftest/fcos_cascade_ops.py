"""CPU geometry/NV12/decoding for saved-input BPU detector+refiner runs."""
import math

import cv2
import numpy as np


def nv12_bytes(bgr):
    height, width = bgr.shape[:2]
    count = height * width
    planar = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    payload = np.empty(count * 3 // 2, np.uint8)
    payload[:count] = planar[:count]
    payload[count::2] = planar[count:count * 5 // 4]
    payload[count + 1::2] = planar[count * 5 // 4:]
    return payload.tobytes()


def prepare_main(bgr, size):
    height, width = bgr.shape[:2]
    scale = min(size / width, size / height)
    resized_width, resized_height = max(1, round(width * scale)), max(1, round(height * scale))
    canvas = np.zeros((size, size, 3), np.uint8)
    canvas[:resized_height, :resized_width] = cv2.resize(bgr, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)
    return nv12_bytes(canvas), dict(width=width, height=height,
        scale_x=resized_width / width, scale_y=resized_height / height)


def prepare_roi(bgr, box, context=1.4, size=224):
    """Pixel-exact inference crop corresponding to native_refiner.crop_tensor."""
    x, y, right, bottom = map(float, box)
    if not np.isfinite([x, y, right, bottom, context]).all() or right <= x or bottom <= y or context < 1:
        raise ValueError('Invalid actual proposal crop')
    side = max(24, math.ceil(max(right - x, bottom - y) * context))
    center_x, center_y = (x + right) / 2, (y + bottom) / 2
    left, top = math.floor(center_x - side / 2), math.floor(center_y - side / 2)
    source_left, source_top = max(0, left), max(0, top)
    source_right, source_bottom = min(bgr.shape[1], left + side), min(bgr.shape[0], top + side)
    if source_right <= source_left or source_bottom <= source_top:
        raise ValueError('Proposal is outside its source image')
    canvas = np.zeros((side, side, 3), np.uint8)
    target_x, target_y = source_left - left, source_top - top
    canvas[target_y:target_y + source_bottom - source_top, target_x:target_x + source_right - source_left] = bgr[source_top:source_bottom, source_left:source_right]
    return nv12_bytes(cv2.resize(canvas, (size, size), interpolation=cv2.INTER_LINEAR))


def map_detections(decoded, geometry):
    values = []
    width, height = geometry['width'], geometry['height']
    sx, sy = geometry['scale_x'], geometry['scale_y']
    for row in decoded:
        x, y, right, bottom = row['bbox_model_px']
        box = [min(width, max(0, x / sx)), min(height, max(0, y / sy)),
               min(width, max(0, right / sx)), min(height, max(0, bottom / sy))]
        if box[2] > box[0] and box[3] > box[1]:
            values.append(dict(class_id=row['class_id'], confidence=row['confidence'], bbox_original=box))
    return values
