"""Deterministic inspection routes and frame-local visual evidence."""
import math
import re


_ROUTE = re.compile(
    r"(?:请|帮我)?(?:依次|按顺序|先)?(?:前往|去|到|巡检|巡视)"
    r"([A-Z][点区]?(?:(?:和|与|、|,|，|再去|然后去)[A-Z][点区]?)+)"
    r"[，,]?(?:各|分别|每处|每站|每个点)(?:拍一张照片|拍张照片|拍照)"
    r"(?:[，,]?(?:并|然后)?(?:分别)?汇报(?:每处|各处|每个点)?(?:看到了什么|看到的内容|所见)?)?[。！!]?"
)


def inspection_plan(instruction, cfg):
    text = re.sub(r"\s+", "", instruction).upper()
    match = _ROUTE.fullmatch(text)
    if not match:
        # Never let unsupported multi-stop photos become a single cached action.
        if ("巡检" in text or "各拍" in text or "分别拍" in text or
                ("拍" in text and len(re.findall("[A-Z][点区]", text)) > 1)):
            return [], [], "未完整识别巡检指令，请明确各站和动作"
        return None
    names = re.findall("[A-Z]", match[1])
    arena = cfg["arena"]
    if arena.get("task_focus"):
        return [], [], "单区任务模式不允许跨区巡检"
    missing = [n for n in names if n not in arena["zones"]]
    if missing:
        return [], [], "巡检点未登记：" + "、".join(missing)
    plan = []
    for name in names:
        z = arena["zones"][name]
        plan.append({"skill": "go_to", "params": {"x": z["x"] + z["w"]/2, "y": z["y"] + z["h"]/2}})
        plan.append({"skill": "capture_report", "params": {"question": f"{name} 点巡检：画面中看到了什么？只报告可见物体"}})
    return names, plan, "逐站停车拍照并独立汇报：" + " → ".join(names)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def target_location(detection, pose, zone, simulated=False):
    """Never use vehicle coordinates as object coordinates."""
    origin = f"从 {zone} 区观察" if zone else "从停车点观察"
    result = {"zone": zone, "observer_pose": list(pose), "method": "observer_only",
              "text": origin + "，目标方位未知，未测距"}
    box = detection.get("bbox") or {}
    width, cx = detection.get("image_width"), box.get("cx")
    if finite(width) and finite(cx) and width > 0 and 0 <= cx <= width:
        side = "左侧" if cx < width/3 else "右侧" if cx > width*2/3 else "中部"
        result.update(method="image", image_side=side, text=f"{origin}，目标在画面{side}，未测距")
    distance, angle = detection.get("range"), detection.get("bearing")
    if not (finite(distance) and distance > 0 and finite(angle) and abs(angle) <= math.pi):
        return result
    if simulated:
        x = pose[0] + distance*math.cos(pose[2]+angle)
        y = pose[1] + distance*math.sin(pose[2]+angle)
    else:
        x, y = detection.get("map_x"), detection.get("map_y")
        if not (finite(x) and finite(y)):
            return result
    side = "正前方" if abs(angle) < math.radians(5) else "左侧" if angle > 0 else "右侧"
    method = "孪生估计" if simulated else "同帧方位与雷达回波估计"
    result.update(method="simulated" if simulated else "camera_scan", map_x=round(x, 3),
                  map_y=round(y, 3), distance_m=round(distance, 3), bearing_rad=angle,
                  text=f"{origin}，目标在车头{side}约 {distance:.2f} m，地图约 ({x:.2f}, {y:.2f}) m（{method}）")
    return result


def cross_check(out, detections, threshold):
    """Compare category claims only. No inference of absence or verified colours."""
    labels = sorted({d["cls"] for d in detections if isinstance(d.get("cls"), str)
                     and finite(d.get("conf")) and threshold <= d["conf"] <= 1})
    source = out.get("source")
    objects = out.get("objects")
    valid = isinstance(objects, list) and all(
        isinstance(o, dict) and isinstance(o.get("name"), str) and o["name"].strip()
        for o in objects)
    claims = sorted({o["name"].strip().lower() for o in objects}) if valid else []
    supported = sorted(set(claims) & set(labels))
    rejected = sorted(set(claims) - set(labels))
    independent = source in ("vlm", "simulated")
    if not valid or not independent or out.get("uncertain") or (labels and not claims):
        verdict = "uncertain"
    elif rejected:
        verdict = "conflict"
    else:
        verdict = "consistent"
    return {"verdict": verdict, "labels": labels, "claims": claims,
            "supported": supported if independent and valid else [], "rejected": rejected,
            "source": source, "vlm": out, "detections": detections}
