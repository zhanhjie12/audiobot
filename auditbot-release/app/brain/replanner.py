"""Task-level recovery. Only explicit arena searches may change destinations."""
from dataclasses import dataclass, field
import math
import re

MAX_REPLANS = 2

# Do not infer permission to visit other zones from a single-zone command.
_SEARCH = re.compile(
    r"(?:请|帮我)?(?:从([A-Z])区开始[，,]?)?(?:在场地里|在场地内|全场|全区域|在整个场地)"
    r"(?:寻找|找到|搜寻|搜索|找)(红色|红)?(?:水杯|杯子|杯)"
    r"(?:[，,]?(?:并|然后)?(?:停车)?拍照)?(?:并?(?:报出|汇报)(?:它的)?(?:大概)?位置)?"
    r"([，,]?(?:然后)?(?:返回起点|返航))?[。！!]?"
)


def zone_steps(cfg, name, target):
    zone = cfg["arena"]["zones"][name]
    return [{"skill": "go_to", "params": {"x": zone["x"] + zone["w"]/2,
                                          "y": zone["y"] + zone["h"]/2}},
            {"skill": "scan_capture", "params": {"object": target}}]


def arena_search(instruction, cfg):
    """Return an authorized route independently of any cached or model output."""
    text = re.sub(r"\s+", "", instruction).upper()
    match = _SEARCH.fullmatch(text)
    if not match:
        if any(word in text for word in ("全场", "全区域", "在场地里", "在场地内", "在整个场地")):
            return [], [], "全场任务未能完整解析，请明确搜索对象与动作"
        return None
    arena = cfg["arena"]
    zones = list(arena["zones"])
    start, red, home = match.groups()
    if not zones or arena.get("task_focus") or (start and start not in zones):
        return [], [], "没有可用的全场搜索路线或指定起点未登记"
    if start:
        zones = zones[zones.index(start):] + zones[:zones.index(start)]
    target = "red_cup" if red else "cup"
    plan = zone_steps(cfg, zones[0], target)
    if home:
        plan.append({"skill": "go_home", "params": {}})
    return zones, plan, f"全场搜索，从 {zones[0]} 区开始，按登记顺序换区，最多重规划两次"


def usable_charge(value):
    return (type(value) in (int, float) and math.isfinite(value)
            and 15 <= value <= 100)


def nav_failure_code(status, aborted_status, error_code):
    # Require a terminal Nav2 result. Never classify by message substrings.
    if status == aborted_status and error_code in (105, 106, 208):
        return "PATH_BLOCKED"
    return None


@dataclass
class Recovery:
    zones: list[str] = field(default_factory=list)
    index: int = 0
    attempts: int = 0
    completed: list[dict] = field(default_factory=list)
    failures: list[dict] = field(default_factory=list)
    searched: list[str] = field(default_factory=list)

    @property
    def zone(self):
        return self.zones[self.index] if self.zones else None

    def propose(self, cfg, remaining, code):
        """Keep the unexecuted tail, never replay a completed action."""
        if self.attempts >= MAX_REPLANS:
            return None
        skill = remaining[0]["skill"]
        if code == "VLM_CONFLICT" and skill == "capture_report":
            return remaining, "原地重新拍摄并复核"
        if code == "PHOTO_UNCONFIRMED" and skill == "scan_capture":
            return remaining, "原地等待新帧，不再旋转"
        if code == "PATH_BLOCKED" and skill == "go_to":
            if not self.zones:
                return remaining, "保持目标不变，重新请求 Nav2 计算路径"
            # Only the lead go_to of an explicit search is interchangeable.
            if len(remaining) < 2 or remaining[1]["skill"] != "scan_capture":
                return None
            remaining = remaining[1:]
        elif code not in ("TARGET_NOT_FOUND", "TARGET_MOVED") or skill != "scan_capture":
            return None
        if self.index + 1 >= len(self.zones):
            return None
        self.index += 1
        replacement = zone_steps(cfg, self.zone, remaining[0]["params"]["object"])
        return replacement + remaining[1:], f"换到 {self.zone} 区搜索"
