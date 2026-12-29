"""Station-local visual identities. No navigation goal can be made from a box."""
import math
import re
import unicodedata
from .semantic import mean_point, project


def validate_query(text):
    if not isinstance(text, str):
        raise ValueError("目标必须是名词短语")
    phrase = " ".join(unicodedata.normalize("NFKC", text).split())
    if not re.fullmatch(r"[\w][\w .-]{0,47}", phrase) or not any(c.isalnum() for c in phrase):
        raise ValueError("请提供 1 至 48 字的单个目标短语，例如 黄色瓶子")
    return phrase


def iou(a, b):
    x = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    y = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - x*y
    return x*y/union if union > 0 else 0


def detector_class(phrase, cfg):
    aliases = {"杯子": "cup", "水杯": "cup", "瓶子": "bottle", "水瓶": "bottle",
               "椅子": "chair", "书本": "book", "笔记本电脑": "laptop", "纸箱": "box",
               "机器人小车": "robot", "马克杯": "cup", "mug": "cup"}
    aliases.update(cfg["brain"].get("grounding_aliases", {}))
    classes = set(cfg["real"].get("class_names", {}).values())
    name = phrase.casefold()
    for suffix in sorted(set(aliases) | classes, key=len, reverse=True):
        label = aliases.get(suffix, suffix)
        if label in classes and (name == suffix or name.endswith(" " + suffix)
                                 or (not suffix.isascii() and name.endswith(suffix))):
            return label
    return None


def detector_box(d):
    b = d.get("bbox") or {}
    cx, cy, w, h = (b.get(k) for k in ("cx", "cy", "w", "h"))
    width, height = d.get("image_width"), d.get("image_height")
    if not all(type(x) in (float, int) and math.isfinite(x) and x > 0
               for x in (cx, cy, w, h, width, height)):
        return None
    box = [1000*(cx-w/2)/width, 1000*(cy-h/2)/height,
           1000*(cx+w/2)/width, 1000*(cy+h/2)/height]
    return box if min(box) >= 0 and max(box) <= 1000 else None


def audit_boxes(out, detections, cfg, phrase, *, simulated=False):
    cls = detector_class(phrase, cfg)
    objects = [dict(obj) for obj in out["objects"]]
    out = dict(out, objects=objects)
    hits = [d for d in detections if cls and d.get("cls") == cls
            and type(d.get("conf")) in (float, int)
            and cfg["brain"]["detector_min_conf"] <= d["conf"] <= 1]
    boxes = [detector_box(d) for d in hits]
    links = [[j for j, box in enumerate(boxes) if box and iou(o["box"], box) >= .35] for o in objects]
    matched = [indices[0] for indices in links if len(indices) == 1]
    agrees = len(set(matched)) == len(objects) and bool(objects)
    if cls and not objects and hits:
        verdict = "conflict"
    elif cls and objects and not agrees:
        verdict = "conflict"
    else:
        verdict = "consistent" if cls else "candidate"
    if agrees and (simulated or cfg["real"].get("vision_calibrated") is True):
        for obj, index in zip(objects, matched):
            hit = hits[index]
            if simulated != (hit.get("source") == "simulated_scan"):
                continue
            if all(type(hit.get(k)) in (float, int) and math.isfinite(hit[k])
                   for k in ("map_x", "map_y", "range", "bearing")) and hit["range"] > 0:
                xy = [hit["map_x"], hit["map_y"]]
                if not simulated:
                    obj["estimated_target_xy"] = xy
                xyz = project(hit.get("camera_origin"), hit.get("camera_ray"), xy)
                if xyz:
                    obj.update(frame_xyz=xyz, geometry_source="simulation" if simulated else "camera_scan")
    return {"verdict": verdict, "source": out["source"], "vlm": out, "detections": detections,
            "labels": [cls] if hits else [], "claims": [phrase] if objects else [],
            "supported": [phrase] if agrees else [], "rejected": [phrase] if verdict == "conflict" else [],
            "detector_class": cls, "box_matches": matched if agrees else []}


def same_view(xy, yaw, pose):
    if len(pose) < 3 or yaw is None or not all(math.isfinite(v) for v in pose[:3]):
        return False
    return math.dist(xy, pose[:2]) <= .2 and math.cos(yaw - pose[2]) >= math.cos(math.radians(12))


def similarity(a, b):
    overlap = iou(a["box"], b["box"])
    diff = sum(abs(x-y) for x, y in zip(a["appearance"], b["appearance"])) / 27
    if overlap < .38 or diff > 38:
        return 0
    return .7*overlap + .3*(1-diff/38)


def associate(previous, current):
    """Require mutual, unambiguous one-to-one matches, independent of list order."""
    def best(scores):
        ranked = sorted(((s, i) for i, s in enumerate(scores) if s), reverse=True)
        if not ranked or len(ranked) > 1 and ranked[0][0]-ranked[1][0] < .12:
            return None
        return ranked[0][1]

    scores = [[similarity(a, b) for a in previous] for b in current]
    matches = {}
    for j, row in enumerate(scores):
        i = best(row)
        if i is not None and best([r[i] for r in scores]) == j:
            matches[j] = i
    return matches


def review(first, second, history, seq, wanted=None):
    paired = associate(first, second)
    if not second or len(paired) != len(first) or len(paired) != len(second):
        return []
    prior1, prior2 = associate(history, first), associate(history, second)
    instances = []
    for j, obj in enumerate(second):
        i = paired[j]
        prior = prior2.get(j)
        if prior1.get(i) != prior:
            return []
        if prior is None and any(similarity(old, obj) or similarity(old, first[i]) for old in history):
            return []
        identifier = history[prior]["id"] if prior is not None else f"I{seq}-{j+1}"
        if "deep" in obj or "deep" in first[i]:
            from .deep_match import compatible_pair
            if not compatible_pair(first[i].get("deep"), obj.get("deep")):
                return []
            obj = dict(obj, first_deep=first[i]["deep"])
        if "stripes" in obj and "stripes" in first[i]:
            obj = dict(obj, first_stripes=first[i]["stripes"])
        if "frame_xyz" in obj and "frame_xyz" in first[i]:
            if (obj["geometry_source"] != first[i]["geometry_source"]
                    or math.dist(obj["frame_xyz"], first[i]["frame_xyz"]) > .15):
                return []
            obj = dict(obj, xyz=mean_point([obj["frame_xyz"], first[i]["frame_xyz"]]))
        instances.append({**obj, "id": identifier, "first_box": first[i]["box"],
                          "previous_seq": history[prior]["audit_seq"] if prior is not None else None})
    if wanted and not any(obj["id"] == wanted for obj in instances):
        return []
    return instances
