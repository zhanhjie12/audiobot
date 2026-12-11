"""C06 camera-to-map projection and conservative landmark registration.

The one-metre range is a teaching assumption, not a depth measurement. Callers
must supply TF pose at the detection timestamp and the matching camera info.
"""
from __future__ import annotations

import json
import math
import os
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4


def project_pixel(u, image_width, camera_width, fx, cx, robot_x, robot_y,
                  robot_yaw, assumed_range_m=1.0, camera_forward_m=0.0,
                  camera_left_m=0.0):
    """Return map x/y and bearing, with leftward bearings positive."""
    values = (u, image_width, camera_width, fx, cx, robot_x, robot_y,
              robot_yaw, assumed_range_m, camera_forward_m, camera_left_m)
    if any(not isinstance(v, (int, float)) or isinstance(v, bool) or
           not math.isfinite(v) for v in values):
        raise ValueError('projection inputs must be finite numbers')
    if image_width <= 0 or camera_width != image_width or fx <= 0 or assumed_range_m <= 0:
        raise ValueError('camera_info width must match image and intrinsics/range must be positive')
    if not 0 <= u <= image_width:
        raise ValueError('detection centre lies outside the image')
    bearing = math.atan2(cx - u, fx)
    camera_x = robot_x + camera_forward_m * math.cos(robot_yaw) - camera_left_m * math.sin(robot_yaw)
    camera_y = robot_y + camera_forward_m * math.sin(robot_yaw) + camera_left_m * math.cos(robot_yaw)
    return (camera_x + assumed_range_m * math.cos(robot_yaw + bearing),
            camera_y + assumed_range_m * math.sin(robot_yaw + bearing), bearing)


def register_observation(objects, label, x, y, confidence, seen_at=None, merge_radius_m=1.0):
    """Merge with the nearest same-label landmark or append a new identity.

    A far-away moved object creates a new record; the old record remains until
    its freshness rule marks it stale. This avoids silently rewriting history.
    """
    if not isinstance(label, str) or not label.strip() or len(label) > 100:
        raise ValueError('label is required')
    if any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v)
           for v in (x, y, confidence, merge_radius_m)):
        raise ValueError('observation values must be finite')
    if not 0 <= confidence <= 1 or merge_radius_m <= 0:
        raise ValueError('confidence or merge radius invalid')
    stamp = seen_at or datetime.now(timezone.utc).isoformat()
    if datetime.fromisoformat(stamp.replace('Z', '+00:00')).tzinfo is None:
        raise ValueError('last_seen must include a timezone')
    match = min((obj for obj in objects if obj['label'] == label),
                key=lambda obj: math.hypot(obj['x'] - x, obj['y'] - y), default=None)
    if match is not None and math.hypot(match['x'] - x, match['y'] - y) <= merge_radius_m:
        count = match['n_obs']
        match.update(x=(match['x'] * count + x) / (count + 1),
                     y=(match['y'] * count + y) / (count + 1),
                     conf=max(match['conf'], confidence), n_obs=count + 1,
                     last_seen=stamp)
        return match
    record = {'target_id': uuid4().hex[:16], 'label': label, 'x': float(x),
              'y': float(y), 'conf': float(confidence), 'last_seen': stamp, 'n_obs': 1}
    objects.append(record)
    return record


def atomic_write_map(path, objects):
    """Publish a complete JSON snapshot without exposing half-written data."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix='.semantic-', suffix='.json', dir=destination.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            json.dump({'objects': objects}, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
