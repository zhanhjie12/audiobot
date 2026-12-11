"""C05 detection postprocessing. Coordinates are always original image pixels.

The ONNX adapter passes decoded ``(class_id, confidence, x1, y1, x2, y2)``
rows in model-input pixels. Keeping this part independent of ROS and ONNX makes
the coordinate contract and NMS testable on a development computer.
"""
from __future__ import annotations

import math


def box_iou(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    intersection = max(0, right - left) * max(0, bottom - top)
    area_a = max(0, a[2] - a[0]) * max(0, a[3] - a[1])
    area_b = max(0, b[2] - b[0]) * max(0, b[3] - b[1])
    union = area_a + area_b - intersection
    return intersection / union if union else 0.0


def filter_detections(rows, image_width, image_height, input_width=320,
                      input_height=320, confidence=0.5, nms_iou=0.45):
    """Threshold, class-aware NMS, then scale boxes into the camera frame.

    This uses direct resize to the model input. A letterboxed model needs a
    corresponding inverse-letterbox adapter and must not use this function.
    """
    if any(not isinstance(v, (int, float)) or isinstance(v, bool) or
           not math.isfinite(v) or v <= 0 for v in
           (image_width, image_height, input_width, input_height)):
        raise ValueError('image/model dimensions must be positive and finite')
    if not 0 <= confidence <= 1 or not 0 <= nms_iou <= 1:
        raise ValueError('confidence and NMS IoU must be within [0, 1]')
    candidates = []
    for row in rows:
        if len(row) != 6:
            raise ValueError('detection row must contain class, score and four box coordinates')
        class_id, score, x1, y1, x2, y2 = row
        if (not isinstance(class_id, int) or class_id < 0 or
                any(not isinstance(v, (int, float)) or not math.isfinite(v)
                    for v in (score, x1, y1, x2, y2))):
            raise ValueError('invalid detection row')
        if score < confidence:
            continue
        box = (max(0, min(input_width, x1)), max(0, min(input_height, y1)),
               max(0, min(input_width, x2)), max(0, min(input_height, y2)))
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        candidates.append((class_id, float(score), box))
    candidates.sort(key=lambda item: item[1], reverse=True)
    kept = []
    for class_id, score, box in candidates:
        if any(other_class == class_id and box_iou(box, other_box) > nms_iou
               for other_class, _, other_box in kept):
            continue
        kept.append((class_id, score, box))
    return [{'class_id': class_id, 'confidence': score,
             'bbox': [box[0] * image_width / input_width,
                      box[1] * image_height / input_height,
                      box[2] * image_width / input_width,
                      box[3] * image_height / input_height]}
            for class_id, score, box in kept]
