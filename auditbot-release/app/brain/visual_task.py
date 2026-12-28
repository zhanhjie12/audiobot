"""Only a complete, explicit request can authorize a conditional visual route."""
from dataclasses import dataclass, field
import math
import re
from .instances import validate_query

ROUTE = r"[：:]?(原地|(?:(?:依次)?(?:去|到)|自主在)([A-Z][点区]?(?:(?:、|和|，|,)[A-Z][点区]?)*))(?:寻找|找)"
END = r"[，,]?(?:找到后)?拍照复核[。！!]?"
REQUEST = re.compile(r"(?:请|帮我)?视觉寻物" + ROUTE + r"(水杯|杯子|瓶子|水瓶)" + END)
LOCATE = re.compile(r"(?:请|帮我)?视觉定位" + ROUTE + r"「目标」(?:#(I[0-9]+-[0-9]+))?" + END)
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
    autonomous: bool = False
    authorized: tuple = ()
    rankings: list = field(default_factory=list)
    query: str = ""
    wanted: str = None
    provisional: bool = False

    @property
    def label(self):
        return self.query or NAMES[self.target]

    @property
    def cost(self):
        return 2 if self.query else 1

    @property
    def finished(self):
        return self.confirmed or self.provisional

    @property
    def station(self):
        return self.route[self.index]

    def ranked_plan(self, memory, pose, offset):
        """Permute complete pairs from the original plan, never use memory as a goal."""
        remaining = self.route[offset:]
        options = memory.rank(self.target, remaining, pose)
        order = [o["station"] for o in options]
        if not self.autonomous or sorted(order) != sorted(remaining) or not order:
            raise RuntimeError("自主重排超出原任务授权")
        steps = []
        for name in order:
            i = self.authorized.index(name) * 2
            steps.extend(self.plan[i:i+2])
        return steps, {"before": list(remaining), "order": order, "options": options}

    def decide(self, audit, verifying):
        """A coherent category observation can select only a pre-authorized branch."""
        target = self.target
        if self.query:
            seen = bool(audit["vlm"]["objects"])
            valid = audit["verdict"] in ("consistent", "candidate")
        else:
            seen = target in audit["claims"]
            valid = (audit["verdict"] == "consistent" and seen == (target in audit["labels"])
                     and (not seen or target in audit["supported"]))
        if audit["source"] != "vlm" or not valid:
            return "unconfirmed" if verifying else "recapture"
        if verifying:
            if seen:
                return "localized" if audit["verdict"] == "candidate" else "confirmed"
            if not self.autonomous or self.query:
                return "unconfirmed"
        if seen:
            return "verify"
        if self.index + 1 >= len(self.route):
            return "not_found"
        return "replan" if self.autonomous else "advance"


def visual_task(instruction, cfg):
    text = re.sub(r"\s+", "", instruction).upper()
    if "视觉寻物" not in text and "视觉定位" not in text:
        return None

    def reject(reason):
        return VisualTask("", [], [], reason)

    match = REQUEST.fullmatch(text)
    query, wanted = "", None
    if "视觉定位" in text:
        parts = re.fullmatch(r"([^「」]*)「([^「」]+)」([^「」]*)", instruction)
        match = parts and LOCATE.fullmatch(re.sub(r"\s+", "", parts[1]+"「目标」"+parts[3]).upper())
        if not match:
            return reject("请指定点位和目标，例如“视觉定位：原地找「黄色瓶子」，拍照复核”")
        try:
            query = validate_query(parts[2])
        except ValueError as exc:
            return reject(str(exc))
        wanted = match[3]
    if not match:
        return reject("请明确原地或指定点位，例如“视觉寻物：去A点和B点找杯子，拍照复核”")
    arena = cfg["arena"]
    if arena.get("task_focus"):
        return reject("当前限定展位不允许视觉寻物")
    route = re.findall("[A-Z]", match[2]) if match[2] else ["原地"]
    if len(route) != len(set(route)):
        return reject("请勿重复指定点位")
    target = "cup" if match[3] in ("水杯", "杯子") else "bottle"
    if query:
        if wanted and len(route) != 1:
            return reject("按编号复查只能指定一个观察点")
        target = "loc:" + query.casefold()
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
            "question": f"{station} · 观察{query or NAMES[target]}，发现后原地拍照复核"}})
    return VisualTask(target, route, plan, " → ".join(route) + "，双帧复核后结束后续路线",
                      autonomous=match[1].startswith("自主在"), authorized=tuple(route), query=query, wanted=wanted)
