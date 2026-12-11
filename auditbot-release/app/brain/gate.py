"""守门层：对 LLM 产出的计划做确定性校验。

第一性原理：LLM 是概率模型，幻觉不可根除；因此"能不能执行"这件事不能交给模型自己判断，
必须由一段不含任何随机性的代码处置。守门层只做五件事，每件都可被裁判逐条复核：
  1. 技能白名单        2. 参数类型与范围      3. 目标点在围栏内（含安全边距）
  4. 地标存在性        5. 步数上限
守门分两次：计划时静态守门（本文件），执行每一步前动态复核（mission.py 的前置条件）。
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

CHECK_NAMES = ["技能白名单", "参数类型与范围", "目标点在围栏内", "地标存在性", "步数上限"]


@dataclass
class GateResult:
    passed: bool
    checks: list[dict[str, Any]] = field(default_factory=list)   # [{name, ok, detail}]

    def summary(self) -> str:
        return "；".join(f"{c['name']}{'✓' if c['ok'] else '✗'}{('('+c['detail']+')') if c['detail'] else ''}" for c in self.checks)


def point_in_polygon(x: float, y: float, poly: list[list[float]]) -> bool:
    """射线法：点是否在多边形内。"""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xint = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1
            if x < xint:
                inside = not inside
    return inside


def dist_to_polygon_edge(x: float, y: float, poly: list[list[float]]) -> float:
    best = float("inf")
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy + 1e-12)))
        px, py = x1 + t * dx, y1 + t * dy
        best = min(best, ((x - px) ** 2 + (y - py) ** 2) ** 0.5)
    return best


def _check_type(val: Any, spec: dict[str, Any]) -> str | None:
    t = spec.get("type", "str")
    if t == "float":
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            return f"应为数值，得到 {type(val).__name__}"
        try:
            finite = math.isfinite(val)
        except (OverflowError, TypeError):
            finite = False
        if not finite:
            return "数值必须有限"
        if "min" in spec and val < spec["min"]:
            return f"{val} < 下限 {spec['min']}"
        if "max" in spec and val > spec["max"]:
            return f"{val} > 上限 {spec['max']}"
        if "abs_min" in spec and abs(val) < spec["abs_min"]:
            return f"绝对值 {abs(val)} < 下限 {spec['abs_min']}"
    elif t == "str":
        if not isinstance(val, str) or not val.strip():
            return "应为非空字符串"
        if "max_len" in spec and len(val) > spec["max_len"]:
            return f"长度 {len(val)} 超过 {spec['max_len']}"
    return None


def check_plan(plan: list[dict[str, Any]], cfg: dict[str, Any], landmarks: list[str] | None = None) -> GateResult:
    """对整份计划做静态守门。plan = [{"skill": str, "params": {...}}, ...]"""
    gate_cfg = cfg["gate"]
    skills = gate_cfg["skills"]
    fence = cfg["arena"]["fence"]
    margin = float(cfg["arena"].get("fence_margin", 0.0))
    landmarks = list(landmarks or [])
    res = GateResult(passed=True)

    def add(name: str, ok: bool, detail: str = ""):
        res.checks.append({"name": name, "ok": ok, "detail": detail})
        if not ok:
            res.passed = False

    if not isinstance(plan, list) or not plan:
        for name in CHECK_NAMES:
            add(name, False, "计划为空或格式错误")
        return res

    # 1. 白名单
    malformed = [i + 1 for i, s in enumerate(plan)
                 if not isinstance(s, dict) or not isinstance(s.get("skill"), str)]
    if malformed:
        for name in CHECK_NAMES:
            add(name, False, f"步骤格式错误 {malformed}")
        return res
    bad = [s.get("skill") for s in plan if s.get("skill") not in skills]
    add(CHECK_NAMES[0], not bad, f"未知技能 {bad}" if bad else "")

    # 2. 参数类型与范围
    problems = []
    if any(s.get("skill")=="stop" for s in plan[:-1]):
        problems.append("停止必须是最后一步；停车后需重新解除并提交新任务")
    for i, s in enumerate(plan):
        spec = skills.get(s.get("skill"), {})
        params = s.get("params", {})
        if not isinstance(params, dict):
            problems.append(f"步{i+1}参数非对象"); continue
        if set(s) - {"skill", "params"}:
            problems.append(f"步{i+1}含未知字段")
        for k, pspec in spec.items():
            if k not in params:
                problems.append(f"步{i+1}缺参数 {k}"); continue
            err = _check_type(params[k], pspec)
            if err:
                problems.append(f"步{i+1}.{k}: {err}")
        extra = set(params) - set(spec)
        if extra:
            problems.append(f"步{i+1}多余参数 {list(map(str, extra))}")
    add(CHECK_NAMES[1], not problems, "; ".join(problems))

    # 3. 围栏
    outside = []
    for i, s in enumerate(plan):
        if s.get("skill") == "go_to" and isinstance(s.get("params"), dict):
            x, y = s["params"].get("x"), s["params"].get("y")
            if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                if not point_in_polygon(x, y, fence) or dist_to_polygon_edge(x, y, fence) < margin:
                    outside.append(f"步{i+1}({x},{y})")
    add(CHECK_NAMES[2], not outside, f"越界或贴边 {outside}" if outside else "")

    # 4. 地标存在性：approach 的目标须已在地标表，或其前有 rotate_scan（执行时再动态复核）
    missing = []
    seen_scan = False
    for i, s in enumerate(plan):
        if s.get("skill") == "rotate_scan":
            seen_scan = True
        if s.get("skill") == "approach" and isinstance(s.get("params"), dict):
            obj = s["params"].get("object")
            if obj not in landmarks and not seen_scan:
                missing.append(f"步{i+1} {obj}")
    add(CHECK_NAMES[3], not missing, f"地标未知且无前置扫描 {missing}" if missing else "")

    # 5. 步数
    add(CHECK_NAMES[4], len(plan) <= gate_cfg["max_steps"], f"{len(plan)} > {gate_cfg['max_steps']}" if len(plan) > gate_cfg["max_steps"] else "")
    return res
