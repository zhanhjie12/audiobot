"""Offline C05 confusion counts; never invents experimental measurements.

Input JSON: [{"scene_id":"01", "truth":[{"label":"cup","bbox":[x1,y1,x2,y2]}],
"predictions":[{"label":"cup","confidence":0.8,"bbox":[x1,y1,x2,y2]}]}].
Use predictions collected before a confidence threshold, after NMS.
"""
import argparse
import json
from pathlib import Path

from edge_gateway.vision_core import box_iou


def evaluate(scenes, thresholds=(.3, .5, .7), iou_threshold=.5):
    if len(scenes) < 20:
        raise ValueError('C05 acceptance requires at least 20 recorded scenes')
    if len({scene['scene_id'] for scene in scenes}) != len(scenes):
        raise ValueError('scene_id values must be unique')
    result = []
    for threshold in thresholds:
        tp = fp = fn = 0
        for scene in scenes:
            truth = list(scene['truth'])
            used = set()
            predictions = sorted((p for p in scene['predictions'] if p['confidence'] >= threshold),
                                 key=lambda p: p['confidence'], reverse=True)
            for prediction in predictions:
                matches = [(box_iou(prediction['bbox'], item['bbox']), index)
                           for index, item in enumerate(truth)
                           if index not in used and item['label'] == prediction['label']]
                score, index = max(matches, default=(0, -1))
                if score >= iou_threshold:
                    tp += 1
                    used.add(index)
                else:
                    fp += 1
            fn += len(truth) - len(used)
        result.append({'threshold': threshold, 'tp': tp, 'fp': fp, 'fn': fn,
                       'precision': tp / (tp + fp) if tp + fp else 0,
                       'recall': tp / (tp + fn) if tp + fn else 0})
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenes_json', type=Path)
    arguments = parser.parse_args()
    print(json.dumps(evaluate(json.loads(arguments.scenes_json.read_text(encoding='utf-8'))),
                     ensure_ascii=False, indent=2))
