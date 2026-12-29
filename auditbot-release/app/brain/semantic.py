"""Sparse map of stationary objects. Metric input must come from synchronized sensors."""
import math
from .deep_match import combined_cost, evidence


def calibrated(real):
    """Reject an enabled flag without usable pinhole and distortion parameters."""
    k = real.get("camera_intrinsics") or {}
    coeffs = k.get("distortion")
    values = [k.get(f) for f in ("width", "height", "fx", "fy", "cx", "cy")]
    return (real.get("vision_calibrated") is True and isinstance(coeffs, list)
            and len(coeffs) in (4, 5, 8, 12, 14)
            and all(type(x) in (int, float) and math.isfinite(x) for x in values + coeffs)
            and min(values) > 0 and k["cx"] < k["width"] and k["cy"] < k["height"])


def project(origin, ray, laser_xy):
    """Lift a horizontal laser return onto the camera centre ray, all in map frame."""
    if not all(isinstance(v, (tuple, list)) and len(v) == n and
               all(type(x) in (float, int) and math.isfinite(x) for x in v)
               for v, n in ((origin, 3), (ray, 3), (laser_xy, 2))):
        return None
    dx, dy = (laser_xy[i] - origin[i] for i in range(2))
    norm = math.hypot(*ray[:2])
    if norm < 1e-6 or not .08 <= math.hypot(dx, dy) <= 12:
        return None
    depth = (dx*ray[0] + dy*ray[1]) / norm
    lateral = abs(dx*ray[1] - dy*ray[0]) / norm
    if depth <= 0 or lateral > min(.15, depth * math.tan(math.radians(3))):
        return None
    xyz = [c + depth*r/norm for c, r in zip(origin, ray)]
    if not all(math.isfinite(x) for x in xyz) or not 0 <= xyz[2] <= 3:
        return None
    return [round(v, 4) for v in xyz]


def mean_point(points):
    return [round(sum(axis)/len(points), 4) for axis in zip(*points)]


def view_angle(point, a, b):
    """Change in viewing direction about the object, in degrees."""
    u, v = ([p-q for p, q in zip(point[:2], o[:2])] for o in (a, b))
    if min(math.hypot(*u), math.hypot(*v)) < .08:
        return 0.
    return round(math.degrees(math.atan2(abs(u[0]*v[1]-u[1]*v[0]), u[0]*v[0]+u[1]*v[1])), 2)


def landmarks(entries):
    """Rebuild from the latest unexpired evidence, with one vote per station."""
    groups = {}
    for entry in entries:
        if entry["status"] != "confirmed":
            continue
        for obj in entry.get("instances", []):
            if "xyz" not in obj:
                continue
            key = (entry["target"], obj["id"], obj["geometry_source"])
            groups.setdefault(key, []).append({
                "station": entry["station"], "observer": entry["observer_xy"],
                "xyz": obj["xyz"], "appearance": obj["appearance"], "seq": entry["audit_seq"],
                "stripes": obj.get("stripes"), "first_stripes": obj.get("first_stripes"),
                "deep": obj.get("deep"), "first_deep": obj.get("first_deep"),
                "snap": entry["snap"], "expires_at": entry["expires_at"]})
    result = []
    for (target, identifier, source), views in groups.items():
        point = mean_point([v["xyz"] for v in views])
        angle = max(view_angle(point, a["observer"], b["observer"]) for a in views for b in views)
        result.append({"id": identifier, "target": target, "xyz": point, "source": source,
                       "views": views, "angle_deg": angle, "multi_view": angle >= 12,
                       "spread_m": round(max(math.dist(v["xyz"], point) for v in views), 4)})
    return result


def appearance_distance(a, b):
    """Pool 3x3 RGB samples by channel, robust to left/right reversal and moderate exposure shifts."""
    def channels(rgb):
        return [sorted(rgb[i::3]) for i in range(3)]
    pooled = sum(abs(x-y) for u, v in zip(channels(a), channels(b)) for x, y in zip(u, v))/27
    chroma = sum(abs((sum(a[i::3])-sum(b[i::3]))/9 - (sum(a)-sum(b))/27) for i in range(3))/3
    return .55*pooled + 1.7*chroma


def stripe_distance(a, b):
    """Compare the vertical colour pattern and its adjacent gradients under mild exposure shifts."""
    # Distinguish neutral packaging from saturated stripes even when opposing hues
    # cancel in the whole-crop channel average.
    def saturation(bands):
        return sum(max(bands[i:i+3])-min(bands[i:i+3]) for i in range(0, 36, 3))/12
    low, high = sorted((saturation(a), saturation(b)))
    if low < 8 and high > 20:
        return math.inf
    delta = [x-y for x, y in zip(a, b)]
    bias = max(-32., min(32., sum(delta)/36))
    colour = sum(abs(d-bias) for d in delta)/36
    edges = sum(abs(x-y) for x, y in zip(delta[3:], delta))/33
    return .65*colour + .35*edges


def visual_cost(view, obj):
    if not all(o.get("stripes") and o.get("first_stripes") for o in (view, obj)):
        return appearance_distance(view["appearance"], obj["appearance"]) / 22
    # A uniform exposure change should not erase packaging identity. Keep chroma intact.
    a, b = view["appearance"], obj["appearance"]
    shift = (sum(a)-sum(b))/27
    if max(abs((sum(a[i::3])-sum(b[i::3]))/9 - shift) for i in range(3)) > 11:
        return math.inf
    bias = max(-40., min(40., shift))
    colour = appearance_distance(a, [v+bias for v in b])
    # Both current frames must agree with at least one frame from the same old viewpoint.
    def directed(a, b):
        return max(min(stripe_distance(a[k], b[j]) for j in ("first_stripes", "stripes"))
                   for k in ("first_stripes", "stripes"))
    shape = max(directed(view, obj), directed(obj, view))
    if shape > 25 or colour > 25:
        return math.inf
    return .5*colour/22 + .5*shape/25


def reidentify(objects, known, station, pose):
    """Reject spatial contradictions and non-unique assignments. Never force a nearest ID."""
    used = set()
    for obj in objects:
        if "xyz" not in obj:
            continue
        ranked = []
        for old in known:
            if old["source"] != obj["geometry_source"]:
                continue
            distance = max(math.dist(v["xyz"], obj["xyz"]) for v in old["views"])
            costs = [combined_cost(visual_cost(v, obj), evidence(v, obj)) for v in old["views"]]
            visual = min(costs)
            if distance <= .28 and abs(old["xyz"][2]-obj["xyz"][2]) <= .12 and visual <= 1:
                ranked.append((.45*distance/.28 + .55*visual, old["id"], old, costs))
            elif old["id"] == obj["id"]:
                return False
        ranked.sort(key=lambda r: r[0])
        if not ranked:
            continue
        if len(ranked) > 1 and ranked[1][0] - ranked[0][0] < .15:
            return False
        cost, identifier, old, costs = ranked[0]
        if identifier in used or (obj["previous_seq"] is not None and identifier != obj["id"]):
            return False
        used.add(identifier)
        other = [v for v, score in zip(old["views"], costs) if v["station"] != station and score <= 1]
        # A same-station observation must pass the existing image-space identity checks.
        if not other and obj["id"] != identifier:
            return False
        if other:
            best = max(other, key=lambda v: view_angle(old["xyz"], v["observer"], pose))
            angle = view_angle(old["xyz"], best["observer"], pose)
            metrics = evidence(best, obj)
            if metrics:
                obj["deep_match"] = metrics
            obj.update(id=identifier, previous_seq=best["seq"], matched_station=best["station"],
                       appearance_cost=round(combined_cost(visual_cost(best, obj), metrics), 4),
                       angle_deg=angle, match_cost=round(cost, 4), cross_view=angle >= 12)
    return len({o["id"] for o in objects}) == len(objects)


def rank_views(options, zones, points, wanted, approach_pose=None):
    """Choose another authorized vantage with useful parallax per metre travelled."""
    for option in options:
        name = option["station"]
        zone = zones[name]
        xy = [zone["x"] + zone["w"]/2, zone["y"] + zone["h"]/2]
        gain = 0.
        for obj in points:
            if wanted and obj["id"] != wanted:
                continue
            views = obj["views"]
            if any(v["station"] == name for v in views):
                continue
            angle = min(view_angle(obj["xyz"], xy, v["observer"]) for v in views)
            # The twin ends along +X. Nav2 uses the heading of the approach vector.
            yaw = 0.
            if approach_pose is not None:
                dx, dy = xy[0]-approach_pose[0], xy[1]-approach_pose[1]
                yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > .05 else approach_pose[2]
            distance = math.dist(xy, obj["xyz"][:2])
            forward = ((obj["xyz"][0]-xy[0])*math.cos(yaw)
                       + (obj["xyz"][1]-xy[1])*math.sin(yaw))/max(distance, .01)
            visibility = max(.05, forward) * min(1., 3/max(.1, distance))
            gain = max(gain, min(angle/60, 1.) * visibility)
        novelty = {"unknown": 1., "candidate": .55, "confirmed": .25, "not_seen": 0.}
        score = 5*gain + novelty[option["evidence"]] - .25*option["distance_m"]
        option.update(view_gain=round(gain, 4), score=round(score, 4))
    return sorted(options, key=lambda r: -r["score"])
