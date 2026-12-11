"""Allow slow routes time to finish without removing their overall deadline."""
import math


def navigation_budget(real, safety, distance, turn):
    minimum = float(real.get("navigation_timeout_s", 60))
    scale = float(real.get("navigation_time_scale", 0))
    if scale <= 0:
        return minimum
    maximum = float(real["navigation_max_timeout_s"])
    speed = float(safety["max_linear"])
    angular = float(safety["max_angular"])
    if not all(math.isfinite(v) for v in (minimum, maximum, scale, speed, angular, distance, turn)):
        raise ValueError("invalid navigation time budget")
    if minimum <= 0 or maximum < minimum or speed <= 0 or angular <= 0 or distance < 0:
        raise ValueError("invalid navigation time budget")
    travel = distance / min(.05, speed)
    rotation = abs(math.atan2(math.sin(turn), math.cos(turn))) / angular
    return min(maximum, math.ceil(max(minimum, scale * (travel + rotation) + 30)))
