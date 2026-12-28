"""Only a complete, explicit request can authorize a conditional visual route."""
from dataclasses import dataclass, field
import math
import re

REQUEST = re.compile(
    r"(?:请|帮我)?视觉寻物[：:]?(原地|(?:依次)?(?:去|到)([A-Z][点区]?(?:(?:、|和|，|,)[A-Z][点区]?)*))"
    r"(?:寻找|找)(水杯|杯子|瓶子|水瓶)[，,]?(?:找到后)?拍照复核[。！!]?"
)
NAMES = {"cup": "杯子", "bottle": "瓶子"}


@dataclass
class VisualTask:
    target: str
    route: list
    plan: list
    reason: str
    decisions: list = field(default_factory=list)
    index: int = 0
    confirmed: bool = False

    @property
    def station(self):
        return self.route[self.index]

    def decide(self, audit, verifying):
        """A coherent category observation can select only a pre-authorized branch."""
        target = self.target
        seen = target in audit["claims"]
        detected = target in audit["labels"]
        if (audit["source"] != "vlm" or audit["verdict"] != "consistent"
                or seen != detected or (seen and target not in audit["supported"])):
            return "unconfirmed" if verifying else "recapture"
        if verifying:
            return "confirmed" if seen else "unconfirmed"
        if seen:
            return "verify"
        return "advance" if self.index + 1 < len(self.route) else "not_found"


def visual_task(instruction, cfg):
    text = re.sub(r"\s+", "", instruction).upper()
    if "视觉寻物" not in text:
        return None

    def reject(reason):
        return VisualTask("", [], [], reason)

    match = REQUEST.fullmatch(text)
    if not match:
        return reject("请明确原地或指定点位，例如“视觉寻物：去A点和B点找杯子，拍照复核”")
    arena = cfg["arena"]
    if arena.get("task_focus"):
        return reject("当前限定展位不允许视觉寻物")
    route = re.findall("[A-Z]", match[2]) if match[2] else ["原地"]
    if len(route) != len(set(route)):
        return reject("请勿重复指定点位")
    target = "cup" if match[3] in ("水杯", "杯子") else "bottle"
    plan = []
    for station in route:
        if station != "原地":
            zone = arena["zones"].get(station)
            if not zone:
                return reject(f"未登记点位 {station}")
            goal = {"x": zone["x"] + zone["w"]/2, "y": zone["y"] + zone["h"]/2}
            if not all(math.isfinite(v) for v in goal.values()):
                return reject("点位坐标无效")
            plan.append({"skill": "go_to", "params": goal})
        plan.append({"skill": "capture_report", "params": {
            "question": f"{station} · 观察{NAMES[target]}，发现后原地拍照复核"}})
    return VisualTask(target, route, plan, " → ".join(route) + "，双帧确认后结束后续路线")
