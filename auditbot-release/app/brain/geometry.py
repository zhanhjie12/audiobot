"""Geometry shared by the real adapter and offline regression tests."""
import math


def rotate_vector(q, v):
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid quaternion")
    x, y, z, w = (c / norm for c in q)
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def scan_match(scan, bearing, translation, quaternion, camera_origin=(0.0, 0.0, 0.0)):
    """Return base-frame range from valid, transformed laser echoes; no fake fallback."""
    if scan is None or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
        return None
    candidates = []
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment
        x, y, _ = rotate_vector(quaternion, (r * math.cos(a), r * math.sin(a), 0.0))
        x, y = x + translation[0], y + translation[1]
        angle = math.atan2(y - camera_origin[1], x - camera_origin[0])
        if abs(math.atan2(math.sin(angle - bearing), math.cos(angle - bearing))) <= math.radians(3):
            candidates.append((math.hypot(x, y), math.atan2(y, x)))
    return min(candidates) if candidates else None


def scan_range(scan, bearing, translation, quaternion):
    match = scan_match(scan, bearing, translation, quaternion)
    return match[0] if match is not None else None
