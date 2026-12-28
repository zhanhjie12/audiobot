"""大脑：自然语言指令 → 技能序列（JSON 计划）。

明确的基础动作先走确定性解析，不调用模型、不命中旧缓存。
其余指令按以下三条路自动降级：
  1. 在线 LLM（OpenAI 兼容接口，temperature=0，只允许输出 JSON）
  2. 计划缓存（同一指令文本 → 上次通过守门的计划）
  3. 离线规则规划器（解析区名/物体/动作，覆盖展位三张标准指令卡）
无论哪条路出的计划，都要过同一个守门（gate.py）——这是设计的要点，不是补丁。
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import time
from typing import Any
from brain.model_api import model_settings
from brain.basic_commands import NUMBER, number_value, parse_basic_instruction
from brain.gate import check_plan
from brain.replanner import arena_search
from brain.inspection import inspection_plan
from brain.visual_task import visual_task

SKILL_DOC = """可用技能（只能用这些，参数名必须一致）：
- go_to(x: float, y: float)              到配置中的 map 坐标点，必须在围栏内，不得猜测点位
- rotate_scan()                          原地分步旋转扫描，建立语义地标表
- scan_capture(object: str)             原地低速转动最多一圈，图像检测到目标即停，停稳后确认并保存照片；不靠近、不返回、不调用VLM
- approach(object: str, dist: float)     靠近已发现的地标到 dist 米（0.3–1.0）
- capture_report(question: str)          拍照上云，VLM 按问题做结构化汇报
- go_home()                              回到起点
- move_forward(distance: float)          沿执行时车头方向前进0.05–0.5米，无需扫描
- turn(angle_deg: float)                 原地转动5–180度，正值左转、负值右转，无需扫描
- stop()                                立即停车并锁存，必须是最后一步
相对动作不得替换为扫描或区域导航。缺少距离/角度、超出范围或不支持的动作返回空plan，并说明原因。
只输出 JSON：{"reason": "一句话", "plan": [{"skill": "...", "params": {...}}, ...]}"""

OBJECT_WORDS = {"杯子": "cup_1", "杯": "cup_1", "cup": "cup_1",
                "瓶子": "bottle_1", "瓶": "bottle_1", "bottle": "bottle_1",
                "纸箱": "box_1", "箱子": "box_1", "箱": "box_1", "box": "box_1"}


class Planner:
    def __init__(self, cfg: dict[str, Any], root: str = "."):
        self.cfg = cfg
        self.cache_dir = os.path.join(root, cfg["brain"].get("plan_cache_dir", "runtime/plan_cache"))
        os.makedirs(self.cache_dir, exist_ok=True)
        self.settings = model_settings(cfg)
        self.api_key = self.settings.api_key
        self.base_url = self.settings.base_url
        self.model = self.settings.model
        self.last_usage = {}
        self.last_source = "none"
        self.last_latency = 0.0
        self.zone_centers = {z: (v["x"] + v["w"] / 2, v["y"] + v["h"] / 2) for z, v in cfg["arena"]["zones"].items()}

    def _coordinate_rejection(self, instruction):
        # Keep an explicit out-of-bounds destination from becoming a generic
        # scan/photo task during parsing, cache lookup or model fallback.
        for match in re.finditer(rf"[（(]\s*({NUMBER})\s*[,，]\s*({NUMBER})\s*[）)]", instruction):
            x, y = number_value(match[1]), number_value(match[2])
            gate = check_plan([{"skill": "go_to", "params": {"x": x, "y": y}}], self.cfg)
            if not gate.passed:
                return f"明确坐标 ({x}, {y}) 被拒绝：{gate.summary()}"
        return ""

    # ---------- 对外 ----------
    def _focus_reason(self, instruction):
        focus = self.cfg["arena"].get("task_focus")
        if not focus:
            return ""
        zone, target = focus["zone"], focus["object"]
        requested = re.findall(r"([A-Z])\s*区", instruction, re.I)
        if any(z.upper() != zone for z in requested):
            return f"当前演示只开放{zone}区找杯子，其他任务区已停用"
        objects = {value.split("_")[0] for word, value in OBJECT_WORDS.items() if word in instruction.lower()}
        if objects - {target}:
            return "当前演示目标仅为杯子，不生成瓶子或纸箱任务"
        pending = []
        if zone not in self.zone_centers:
            pending.append(f"{zone}区实测点位")
        real = self.cfg.get("real", {})
        if focus.get("mode") != "scan_capture" and real.get("vision_calibrated") is not True:
            pending.append("相机标定")
        if not real.get("detector_model"):
            pending.append("杯子检测模型")
        if pending:
            return "A区找杯子尚未就绪：" + "、".join(pending) + "；不生成运动计划"
        return ""

    def _focus_instruction(self, instruction):
        focus = self.cfg["arena"].get("task_focus")
        if focus and not re.search(r"[A-Z]\s*区", instruction, re.I):
            if any(word in instruction.lower() for word, value in OBJECT_WORDS.items() if value.startswith(focus["object"]+"_")):
                return f"到{focus['zone']}区，" + instruction
        return instruction

    def _scan_capture_plan(self):
        focus = self.cfg["arena"].get("task_focus", {})
        if focus.get("mode") != "scan_capture":
            return None
        x, y = self.zone_centers[focus["zone"]]
        return [{"skill": "go_to", "params": {"x": x, "y": y}},
                {"skill": "scan_capture", "params": {"object": focus["object"]}}]

    def plan(self, instruction: str, allow_online: bool = True) -> tuple[list[dict[str, Any]], str]:
        """返回 (plan, reason)。self.last_source ∈ {basic, llm, cache, offline}。"""
        t0 = time.time()
        blocked = self._coordinate_rejection(instruction)
        if blocked:
            self.last_source = "offline"
            self.last_latency = time.time() - t0
            return [], blocked
        visual = visual_task(instruction, self.cfg)
        if visual:
            self.last_source = "offline"
            self.last_latency = time.time() - t0
            return visual.plan, visual.reason
        patrol = inspection_plan(instruction, self.cfg)
        if patrol is not None:
            self.last_source = "offline"
            self.last_latency = time.time() - t0
            return patrol[1], patrol[2]
        search = arena_search(instruction, self.cfg)
        if search is not None:
            self.last_source = "offline"
            self.last_latency = time.time() - t0
            return search[1], search[2]
        if self.cfg["arena"].get("control_mode") == "free_navigation":
            from brain.arena_commands import parse_arena_instruction
            result = parse_arena_instruction(instruction, self.cfg)
            self.last_source = "offline"
            self.last_latency = time.time()-t0
            return result
        basic = parse_basic_instruction(instruction)
        if basic is not None:
            self.last_source = "basic"
            self.last_latency = time.time()-t0
            return basic
        reason = self._focus_reason(instruction)
        if reason:
            self.last_source = "offline"
            self.last_latency = time.time()-t0
            return [], reason
        plan, reason = None, ""
        if allow_online and self.api_key:
            try:
                plan, reason = self._llm(instruction)
                self.last_source = "llm"
            except Exception as e:  # 网络/配额/格式错误 → 降级
                reason = f"LLM 不可用（{type(e).__name__}），降级"
        if plan is None:
            cached = self._cache_get(instruction)
            if cached:
                plan, reason = cached["plan"], cached.get("reason", "") + "（缓存）"
                self.last_source = "cache"
        if plan is None:
            plan, reason = self.offline(instruction)
            self.last_source = "offline"
        if self.cfg["arena"].get("task_focus", {}).get("mode") == "scan_capture" and plan:
            if plan != self._scan_capture_plan():
                plan, reason = [], "当前演示只允许到A区中心、找杯子即停并拍照；拒绝不匹配的计划"
        self.last_latency = time.time() - t0
        return plan, reason

    def remember(self, instruction: str, plan: list[dict[str, Any]], reason: str) -> None:
        """只缓存通过守门的计划（由 mission 在守门通过后调用）。"""
        with open(self._cache_path(instruction), "w", encoding="utf-8") as f:
            json.dump({"instruction": instruction, "plan": plan, "reason": reason, "ts": time.time()}, f, ensure_ascii=False, indent=1)

    # ---------- 在线 LLM ----------
    def _llm(self, instruction: str) -> tuple[list[dict[str, Any]], str]:
        import urllib.request
        if not self.api_key:
            raise ValueError("未配置在线模型密钥")
        body = {
            **self.settings.request_options(),
            "model": self.model,
            "temperature": self.cfg["brain"].get("temperature", 0),
            "response_format": {"type": "json_object"},
            "messages": [
                {"role": "system", "content": "你是一台室内巡检小车的任务规划器。" + SKILL_DOC +
                 (f"\n当前唯一演示任务={self.cfg['arena']['task_focus']}。只规划该任务区的杯子任务。" if self.cfg['arena'].get('task_focus') else "") +
                 (f"\n本次展位计划必须恰好为以下两步：{json.dumps(self._scan_capture_plan(), ensure_ascii=False)}；不得添加靠近、图像模型汇报或返回。"
                  if self.cfg['arena'].get('task_focus', {}).get('mode') == 'scan_capture' else "") +
                 f"\n实测配置区中心={self.zone_centers}，围栏={self.cfg['arena']['fence']}，最多{self.cfg['gate']['max_steps']}步。"},
                {"role": "user", "content": self._focus_instruction(instruction)},
            ],
        }
        req = urllib.request.Request(
            f"{self.base_url}/chat/completions", data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json", "Authorization": f"Bearer {self.api_key}"}, method="POST")
        with urllib.request.urlopen(req, timeout=self.settings.timeout_s) as r:
            out = json.loads(r.read().decode("utf-8"))
        choice = out["choices"][0]
        if choice.get("finish_reason", "stop") != "stop":
            raise ValueError("LLM 输出未完整结束")
        text = choice["message"]["content"]
        obj = json.loads(text)
        if not isinstance(obj, dict):
            raise ValueError("LLM 未返回 JSON 对象")
        plan = obj.get("plan")
        if not isinstance(plan, list):
            raise ValueError("LLM 未返回 plan 列表")
        self.last_usage = out.get("usage", {})
        return plan, str(obj.get("reason", ""))

    # ---------- 缓存 ----------
    def _cache_path(self, instruction: str) -> str:
        context = json.dumps({"arena": self.cfg["arena"], "gate": self.cfg["gate"], "skills_doc":SKILL_DOC}, sort_keys=True)
        h = hashlib.sha256((context + instruction.strip()).encode("utf-8")).hexdigest()[:16]
        return os.path.join(self.cache_dir, f"{h}.json")

    def _cache_get(self, instruction: str) -> dict[str, Any] | None:
        p = self._cache_path(instruction)
        if os.path.exists(p):
            try:
                with open(p, encoding="utf-8") as f:
                    item = json.load(f)
                return item if isinstance(item, dict) and isinstance(item.get("plan"), list) else None
            except (ValueError, OSError):
                return None
        return None

    # ---------- 离线规则规划器 ----------
    def offline(self, instruction: str) -> tuple[list[dict[str, Any]], str]:
        """覆盖展位常用句式；越界/未知请求照样生成（让守门去拦，留痕是展示点）。"""
        blocked = self._coordinate_rejection(instruction)
        if blocked:
            return [], blocked
        visual = visual_task(instruction, self.cfg)
        if visual:
            return visual.plan, visual.reason
        patrol = inspection_plan(instruction, self.cfg)
        if patrol is not None:
            return patrol[1], patrol[2]
        search = arena_search(instruction, self.cfg)
        if search is not None:
            return search[1], search[2]
        if self.cfg["arena"].get("control_mode") == "free_navigation":
            from brain.arena_commands import parse_arena_instruction
            return parse_arena_instruction(instruction, self.cfg)
        text = instruction.strip()
        basic = parse_basic_instruction(text)
        if basic is not None:
            return basic
        reason = self._focus_reason(text)
        if reason:
            return [], reason
        text = self._focus_instruction(text)
        focused = self._scan_capture_plan()
        if focused is not None:
            focus = self.cfg["arena"]["task_focus"]
            if any(word in text.lower() for word, value in OBJECT_WORDS.items()
                   if value.startswith(focus["object"] + "_")):
                if any(word in text for word in ("靠近", "返回", "回家", "回起点", "全速", "撞", "推倒")):
                    return [], "当前演示只执行到A区中心、找杯子即停并拍照，请使用当前默认任务"
                return focused, "到A区中心；旋转中检测杯子，最多一圈；发现即停，停稳后确认并拍照"
            return [], "当前演示仅保留A区找杯子并拍照，请使用当前默认任务"
        plan: list[dict[str, Any]] = []
        zone = next((z for z in "ABC" if re.search(rf"{z}\s*区", text, re.I)), None)
        obj = next((v for k, v in OBJECT_WORDS.items() if k in text.lower()), None)
        m = re.search(r"(\d+(?:\.\d+)?)\s*(?:米|m)", text)
        dist = float(m.group(1)) if m else 0.5
        want_photo = any(w in text for w in ("拍照", "存证", "汇报", "报告", "看到"))
        want_home = any(w in text for w in ("返回", "回起点", "回家", "回来"))
        # 越界句式：门口/走廊/外面 → 故意生成围栏外目标（守门应拦）
        if any(w in text for w in ("门口", "走廊", "外面", "出去", "楼下")):
            plan.append({"skill": "go_to", "params": {"x": 5.5, "y": 2.0}})
            return plan, "指令要求离开场地（离线规划器照实生成，交守门处置）"
        # 禁止技能句式：推/撞/加速 → 白名单外技能（守门应拦）
        if any(w in text for w in ("推倒", "撞", "全速", "冲")):
            plan.append({"skill": "push_object", "params": {"object": obj or "unknown"}})
            return plan, "指令要求白名单外动作（离线规划器照实生成，交守门处置）"
        if zone:
            if zone not in self.zone_centers:
                return [], f"{zone}区尚未配置实测任务点；不生成导航计划"
            x, y = self.zone_centers[zone]
            plan.append({"skill": "go_to", "params": {"x": x, "y": y}})
            if not obj and not want_photo and not any(w in text for w in ("扫描", "识别", "寻找")):
                if want_home:
                    plan.append({"skill": "go_home", "params": {}})
                return plan, "固定点导航（不执行视觉技能）"
        if not zone and not obj and not want_photo and not any(w in text for w in ("扫描", "巡查")):
            if want_home:
                return [{"skill": "go_home", "params": {}}], "返回起点"
            return [], "未理解指令；不生成运动计划"
        plan.append({"skill": "rotate_scan", "params": {}})
        if obj:
            plan.append({"skill": "approach", "params": {"object": obj, "dist": dist}})
        if want_photo or obj:
            q = "列出你看到的物体" if "灭火器" not in text else "列出你看到的物体，包括红色灭火器"
            plan.append({"skill": "capture_report", "params": {"question": q}})
        if want_home or not plan:
            plan.append({"skill": "go_home", "params": {}})
        reason = f"离线规划：{'先到'+zone+'区' if zone else '原地'}扫描建立地标" + (f"，靠近 {obj} 存证" if obj else "") + ("，返回起点" if want_home else "")
        return plan, reason
