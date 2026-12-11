"""任务编排：指令 → 计划 → 守门 → 逐步执行（每步前置/后置条件）→ 汇报 → 接地核对。

同一份编排代码同时驱动真车（ros_robot.RosRobot）与数字孪生（bridge/mock_robot.MockRobot）。
RobotAPI 是两者唯一的分叉点，也是综 II "仿真-实车差异记录表" 的记录面。
"""
from __future__ import annotations

import json
import math
import hashlib
from pathlib import Path
import re
import threading
import time
from typing import Any, Callable, Protocol

from .chain import EvidenceChain
from .gate import check_plan
from .planner import Planner
from .basic_commands import is_stop_instruction
from .relative_motion import forward_progress, path_inside, search_rotation_sign


class RobotAPI(Protocol):
    def pose(self) -> tuple[float, float, float]: ...
    def go_to(self, x: float, y: float) -> bool: ...                       # False = 中止（急停/越界/导航失败）
    def rotate_step(self, rad: float) -> bool: ...
    def scan_capture(self, target: str) -> dict[str, Any]: ...
    def move_forward(self, distance: float) -> bool: ...
    def turn(self, angle_deg: float) -> bool: ...
    def detections(self) -> list[dict[str, Any]]: ...                      # [{cls, conf, bearing, range}]
    def capture(self, name: str) -> str: ...                               # 存快照，返回文件名
    def vlm_report(self, snap: str, question: str) -> dict[str, Any]: ...  # {"objects":[{name,color,position,confidence}], "uncertain":[]}
    def stop(self) -> None: ...
    def estopped(self) -> bool: ...


class Mission:
    def __init__(self, cfg: dict[str, Any], robot: RobotAPI, chain: EvidenceChain,
                 ui: Callable[[str, dict[str, Any]], None], planner: Planner | None = None):
        self.cfg, self.robot, self.chain, self.ui = cfg, robot, chain, ui
        self.planner = planner or Planner(cfg)
        self.truth = {t["id"]: t for t in cfg["truth"]}
        self.landmarks: dict[str, dict[str, Any]] = {}
        self.busy = False
        self.vlm_calls = 0
        self._run_lock = threading.Lock()
        self._control_lock = threading.RLock()
        self._stop_event = threading.Event()

    # ---------- 工具 ----------
    def ev(self, layer: str, kind: str, msg: str, status: str = "info", snap: str | None = None, data: dict | None = None):
        data = dict(data or {})
        if snap and hasattr(self.robot, "snapshot_dir"):
            path = Path(self.robot.snapshot_dir) / Path(snap).name
            if path.is_file():
                data["attachment"] = {"name": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
        def safe(value):
            if isinstance(value, float) and not math.isfinite(value):
                return str(value)
            if isinstance(value, dict):
                return {str(k): safe(v) for k, v in value.items()}
            if isinstance(value, (list, tuple)):
                return [safe(v) for v in value]
            return value
        event = self.chain.append(layer, kind, msg, status, snap, safe(data))
        publish = getattr(self.robot, "publish_event", None)
        if publish:
            publish(event)
        return event

    def _abort(self, why: str):
        reason=getattr(self,"_skill_failure_reason","") or getattr(self.robot,"last_failure_reason","") or why
        if hasattr(self.robot,"note_stop_reason"):
            try:
                self.robot.note_stop_reason(reason)
            except Exception:
                pass
        try:
            self.robot.stop()
        except Exception:
            pass
        if hasattr(self.robot, "set_estop"):
            try:
                self.robot.set_estop(True)
            except Exception:
                pass
        try:
            confirmed = getattr(self.robot, "confirm_stopped", lambda: None)()
        except Exception:
            confirmed = False
        status=self.robot.stop_status() if hasattr(self.robot,"stop_status") else {}
        self.ev("safe", "安全门", f"任务中止，已请求取消/锁存停车（{reason}）；停车反馈={confirmed}", "fail",
                data={"stop_status":status,"confirmed":bool(confirmed)})
        self.ui("plan", {"plan": self.plan, "cur": -1})

    # ---------- 主流程 ----------
    def request_stop(self):
        with self._control_lock:
            self._stop_event.set()
            if hasattr(self.robot,"note_stop_reason"):
                try:
                    self.robot.note_stop_reason("收到停止指令或点击停止按钮",code="operator_estop")
                except Exception:
                    pass
            if hasattr(self.robot,"set_estop"):
                self.robot.set_estop(True)
            else:
                self.robot.stop()
        try:
            confirmed=getattr(self.robot,"confirm_stopped",lambda:False)()
        except Exception:
            confirmed=False
        self.ev("safe","停止请求",f"已请求停车并锁存；停车反馈={confirmed}；重新运动前需解除并提交新任务",
                "ok" if confirmed else "warn",data={"confirmed":bool(confirmed)})
        return bool(confirmed)

    def run(self, instruction: str, allow_online: bool = True) -> bool:
        if is_stop_instruction(instruction):
            return self.request_stop()
        with self._control_lock:
            if not self._run_lock.acquire(blocking=False):
                return False
            self._stop_event.clear()
            self.busy = True
            self.plan = []
        try:
            return self._run(instruction, allow_online)
        except Exception as error:
            self._abort(f"{type(error).__name__}: {error}")
            return False
        finally:
            with self._control_lock:
                self._run_lock.release()
                self.busy = False

    def _run(self, instruction, allow_online):
        self.landmarks = {}
        self.plan: list[dict[str, Any]] = []
        self.ui("ground", {"rows": [], "pending": True})
        self.ev("brain", "指令", f"“{instruction}”", "info", data={"instruction": instruction})

        # 1. 规划
        self.ui("health", {"brain": "思考中…"})
        plan, reason = self.planner.plan(instruction, allow_online=allow_online)
        if self._stop_event.is_set():
            self._abort("规划期间收到停止请求，拒绝执行迟到计划")
            return False
        self.plan = plan
        src = {"basic":"基础动作解析", "llm": "在线 LLM", "cache": "计划缓存", "offline": "离线规划器"}[self.planner.last_source]
        self.ui("health", {"brain": f"就绪 · {src} · {self.planner.last_latency:.2f}s"})
        self.ev("brain", "大脑", f"生成计划：{len(plan) if isinstance(plan, list) else 0} 步（来源 {src}；reason: {reason}）", "info", data={"plan": plan, "source": self.planner.last_source})
        self.ui("plan", {"plan": plan, "cur": -1})

        # 2. 静态守门
        gate = check_plan(plan, self.cfg, list(self.landmarks))
        self.ui("gate", {"checks": gate.checks, "passed": gate.passed})
        if not gate.passed:
            self.ev("brain", "守门层", f"计划被拦截：{gate.summary()}", "fail", data={"checks": gate.checks})
            self.ev("safe", "安全门", "未下发任何运动指令；小车保持静止", "ok")
            self.ui("ground", {"rows": [{"a": "（计划被守门拦截）", "b": "未执行", "c": "⛔ 拦截留痕", "cls": "bad"}], "pending": False})
            return False
        self.ev("brain", "守门层", "计划通过全部确定性校验（白名单/范围/围栏/地标/步数）", "ok", data={"checks": gate.checks})
        self.planner.remember(instruction, plan, reason)
        prepare = getattr(self.robot, "prepare_task", None)
        if prepare:
            prepare()
        if any(step["skill"] == "scan_capture" for step in plan):
            prepare_search = getattr(self.robot, "prepare_search", None)
            if prepare_search:
                prepare_search()

        # 3. 逐步执行
        report: list[dict[str, Any]] = []
        for i, step in enumerate(plan):
            if self.robot.estopped() or self._stop_event.is_set():
                self._abort("急停"); return False
            self.ui("plan", {"plan": plan, "cur": i})
            self._skill_failure_reason = ""
            ok = getattr(self, f"_skill_{step['skill']}")(step.get("params", {}), report)
            if step["skill"]=="stop" and ok:
                break
            if not ok or self.robot.estopped():
                self._abort(self._skill_failure_reason or "后置条件失败或急停"); return False

        # 4. 汇报与接地核对（裁判视角）
        rows = self._ground_check(report)
        self.ui("ground", {"rows": rows, "pending": False})
        n_block = sum(1 for r in rows if r["cls"] == "bad")
        accepted = [r for r in report if r["confirmed"]]
        rejected = [r for r in report if not r["confirmed"]]
        payload = {"report": accepted, "rejected": rejected, "ground": rows}
        report_name = None
        if hasattr(self.robot, "snapshot_dir"):
            report_name = f"{time.time_ns()}_mission_report.json"
            (Path(self.robot.snapshot_dir) / report_name).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        message = ("任务完成：发现杯子，已停止旋转并保存照片" if any(r.get("source") == "visual_detection" for r in accepted)
                   else f"任务完成：确认 {len(accepted)} 条；未确认 {len(rejected)} 条（未计入确认汇报）")
        self.ev("brain", "汇报", message, "ok",
                report_name, data=payload)
        self.ui("plan", {"plan": plan, "cur": -1})
        return True

    # ---------- 技能（每个都有前置/后置条件，失败即返回 False） ----------
    def _skill_move_forward(self,p,report):
        start=self.robot.pose()
        distance=p["distance"]
        target={"x":start[0]+distance*math.cos(start[2]),"y":start[1]+distance*math.sin(start[2])}
        if (not check_plan([{"skill":"go_to","params":target}],self.cfg).passed or
            not path_inside(self.cfg,start,distance=distance)):
            self.ev("brain","守门层","相对前进的派生目标或车体轨迹越界，拒绝执行","fail")
            return False
        self.ev("mid","小脑",f"执行 <code>move_forward({distance})</code>：沿当前车头方向；反馈闭环；限速0.05m/s","info")
        if not self.robot.move_forward(distance):
            return False
        moved,lateral,heading=forward_progress(start,self.robot.pose())
        ok=abs(moved-distance)<=.025 and abs(lateral)<=.03 and abs(heading)<=math.radians(5)
        self.ev("mid","小脑",f"前进后置条件：目标{distance:.3f}m，位移{moved:.3f}m，侧偏{lateral:.3f}m",
                "ok" if ok else "fail",data={"distance":distance,"moved":moved,"lateral":lateral,"heading_error":heading})
        return ok

    def _skill_turn(self,p,report):
        start=self.robot.pose()
        rad=math.radians(p["angle_deg"])
        if not path_inside(self.cfg,start,angle=rad):
            self.ev("brain","守门层","转动时车体轮廓越界，拒绝执行","fail")
            return False
        self.ev("mid","小脑",f"执行 <code>turn({p['angle_deg']})</code>：正值左转，负值右转","info")
        if not self.robot.turn(p["angle_deg"]):
            self._skill_failure_reason = getattr(self.robot, 'last_failure_reason', '') or '转向失败或停车反馈未确认'
            self.ev('mid','转向失败',self._skill_failure_reason,'fail')
            return False
        final=self.robot.pose()
        error=math.atan2(math.sin(final[2]-start[2]-rad),math.cos(final[2]-start[2]-rad))
        drift=math.hypot(final[0]-start[0],final[1]-start[1])
        ok=abs(error)<=math.radians(3) and drift<=.03
        self.ev("mid","小脑",f"转角后置条件：角度误差{math.degrees(error):.2f}°，位置漂移{drift:.3f}m",
                "ok" if ok else "fail",data={"angle_deg":p["angle_deg"],"error_deg":math.degrees(error),"position_drift":drift})
        return ok

    def _skill_stop(self,p,report):
        return self.request_stop()

    def _skill_go_to(self, p: dict, report: list) -> bool:
        self.ev("mid", "小脑", f"执行 <code>go_to({p['x']}, {p['y']})</code> → Nav2", "info")
        if not self.robot.go_to(p["x"], p["y"]):
            reason = getattr(self.robot, "last_failure_reason", "") or "导航失败或停车反馈未确认"
            self._skill_failure_reason = reason
            self.ev("mid", "导航失败", reason, "fail")
            return False
        x, y, _ = self.robot.pose()
        err = math.hypot(x - p["x"], y - p["y"])
        ok = err < 0.05
        detail = f"停车后距目标{err*100:.1f}厘米，允许小于5厘米"
        if not ok:
            self._skill_failure_reason = detail
        self.ev("mid", "小脑", f"<code>go_to</code> 后置条件：{detail}", "ok" if ok else "fail",
                data={"error_m":err,"tolerance_m":.05,"pose":{"x":x,"y":y},"goal":p})
        return ok

    def _skill_scan_capture(self, p: dict, report: list) -> bool:
        direction = "顺时针" if search_rotation_sign(self.cfg) < 0 else "逆时针"
        self.ev("mid", "小脑", f"执行 <code>scan_capture</code>：{direction}最多转一圈，检测到杯子即停，停稳后确认画面并拍照", "info")
        result = self.robot.scan_capture(p["object"])
        if result.get("status") != "found":
            reason = "旋转一圈未找到杯子，已停车，没有生成杯子照片" if result.get("status") == "not_found" else result.get("reason", "搜索未完成")
            self._skill_failure_reason = reason
            self.ev("mid", "杯子搜索", reason, "fail", data=result)
            return False
        if self._stop_event.is_set() or self.robot.estopped():
            return False
        detection = result.get("detection", {})
        confidence = detection.get("conf")
        if (not result.get("snap") or detection.get("cls") != p["object"] or
            not isinstance(confidence, (int, float)) or isinstance(confidence, bool) or
            not math.isfinite(confidence) or not self.cfg["brain"]["detector_min_conf"] <= confidence <= 1):
            self.ev("mid", "杯子搜索", "未得到可确认的杯子照片", "fail")
            return False
        self.ev("mid", "杯子照片", "检测到杯子后已停车，照片已保存；点击照片文件查看", "ok", result["snap"], data=result)
        report.append({"name": p["object"], "confirmed": True, "pose": self.robot.pose()[:2],
                       "source": "visual_detection", "range_confirmed": False, "snap": result["snap"]})
        return True

    def _skill_rotate_scan(self, p: dict, report: list) -> bool:
        self.ev("mid", "小脑", "执行 <code>rotate_scan</code>：8×45° 分步扫描", "info")
        for _ in range(8):
            if not self.robot.rotate_step(math.pi / 4):
                return False
            x, y, th = self.robot.pose()
            for d in self.robot.detections():
                if (not all(isinstance(d.get(k), (float, int)) and math.isfinite(d[k]) for k in ("conf", "range", "bearing")) or
                    d["conf"] < self.cfg["brain"]["detector_min_conf"] or d["range"] <= 0 or
                    not isinstance(d.get("cls"), str) or not re.fullmatch(r"[A-Za-z0-9_]{1,40}", d["cls"])):
                    continue
                ang = th + d["bearing"]
                lx, ly = d.get("map_x", x + d["range"] * math.cos(ang)), d.get("map_y", y + d["range"] * math.sin(ang))
                same = [lm for lm in self.landmarks.values() if lm["cls"] == d["cls"] and math.hypot(lm["x"] - lx, lm["y"] - ly) < .25]
                if same:
                    continue
                lid = d.get("id") or f"{d['cls']}_{1 + sum(lm['cls'] == d['cls'] for lm in self.landmarks.values())}"
                if not isinstance(lid, str) or not re.fullmatch(r"[A-Za-z0-9_]{1,60}", lid) or lid in self.landmarks:
                    continue
                self.landmarks[lid] = {"id": lid, "cls": d["cls"], "x": round(lx, 2), "y": round(ly, 2)}
                self.ui("landmark", self.landmarks[lid])
                snap = self.robot.capture(f"{lid}.jpg")
                self.ev("mid", "投影", f"发现 <code>{lid}</code> → 方位角+雷达测距 → map({lx:.2f}, {ly:.2f})", "ok", snap,
                        data={"landmark": self.landmarks[lid], "conf": d["conf"]})
        self.ev("mid", "小脑", f"<code>rotate_scan</code> 后置条件：地标表 {len(self.landmarks)} 条", "ok" if self.landmarks else "warn")
        return True

    def _skill_approach(self, p: dict, report: list) -> bool:
        obj = p["object"]
        # 动态守门：执行时地标必须真的存在（静态守门只保证前面有扫描）
        if obj not in self.landmarks:
            self.ev("brain", "守门层", f"动态复核失败：地标 <code>{obj}</code> 不在地标表，拒绝 approach", "fail")
            return False
        self.ev("mid", "小脑", f"执行 <code>approach({obj}, {p['dist']})</code>", "info")
        lm = self.landmarks[obj]
        x, y, _ = self.robot.pose()
        ang = math.atan2(lm["y"] - y, lm["x"] - x)
        tx, ty = lm["x"] - p["dist"] * math.cos(ang), lm["y"] - p["dist"] * math.sin(ang)
        if not check_plan([{"skill": "go_to", "params": {"x": tx, "y": ty}}], self.cfg).passed:
            self.ev("brain", "守门层", "approach 派生目标越界/贴边，拒绝执行", "fail")
            return False
        if not self.robot.go_to(tx, ty):
            return False
        x, y, th = self.robot.pose()
        face = (math.atan2(lm["y"] - y, lm["x"] - x) - th + math.pi) % (2 * math.pi) - math.pi
        if abs(face) > math.radians(5) and not self.robot.rotate_step(face):   # 转到目标居中
            return False
        x, y, _ = self.robot.pose()
        d = math.hypot(lm["x"] - x, lm["y"] - y)
        ok = abs(d - p["dist"]) < 0.15
        self.ev("mid", "小脑", f"<code>approach</code> 后置条件：目标居中，测距 {d:.2f} m", "ok" if ok else "fail")
        return ok

    def _skill_capture_report(self, p: dict, report: list) -> bool:
        if self.vlm_calls >= self.cfg["brain"]["vlm_max_calls"]:
            self.ev("brain", "守门层", "VLM 调用次数达课程上限，跳过汇报", "warn")
            return False
        self.ev("brain", "大脑", "执行 <code>capture_report</code>：拍照上云 → VLM 结构化描述", "info")
        snap = self.robot.capture("step_scene.jpg")
        t0 = time.time()
        out = self.robot.vlm_report(snap, p["question"])
        self.vlm_calls += 1
        objs = out.get("objects", [])
        self.ui("vlm", {"text": json.dumps(out, ensure_ascii=False, indent=1)})
        self.ev("brain", "VLM", f"返回 {len(objs)} 个物体（延迟 {time.time()-t0:.1f} s · 温度 0）", "info", snap, data={"vlm": out})
        # Real detections contain only fresh, direction-matched valid laser echoes.
        snapshot_detections = getattr(self.robot, "snapshot_detections", lambda _: self.robot.detections())(snap)
        seen = {d["cls"] for d in snapshot_detections if d["conf"] >= self.cfg["brain"]["detector_min_conf"] and
                isinstance(d.get("range"), (float, int)) and math.isfinite(d["range"]) and d["range"] > 0}
        for o in objs:
            name = str(o.get("name", "")).lower()
            if name in seen:
                self.ev("audit", "复核", f"<code>{name}</code> 经检测器交叉确认，写入汇报", "ok", data={"object": o, "confirmed": True})
                report.append({"name": name, "confirmed": True, "pose": self.robot.pose()[:2]})
            else:
                self.ev("audit", "复核", f"汇报声称 <code>{name}</code>，实时检测/测距复核未确认；条目不写入确认汇报", "warn",
                        data={"object": o, "confirmed": False})
                report.append({"name": name, "confirmed": False, "pose": self.robot.pose()[:2]})
        return True

    def _skill_go_home(self, p: dict, report: list) -> bool:
        self.ev("mid", "小脑", "执行 <code>go_home</code>", "info")
        s = self.cfg["arena"]["start"]
        if not self.robot.go_to(s["x"], s["y"]):
            return False
        x, y, _ = self.robot.pose()
        ok = math.hypot(x - s["x"], y - s["y"]) < self.cfg["arena"]["home_tolerance"]
        self.ev("mid", "小脑", "<code>go_home</code> 后置条件：回到起点框内", "ok" if ok else "fail")
        return ok

    # ---------- 接地核对 ----------
    def _ground_check(self, report: list[dict[str, Any]]) -> list[dict[str, str]]:
        rows = []
        for r in report:
            if r.get("source") == "visual_detection":
                rows.append({"a": r["name"] + " · 照片已保存", "b": "停车后图像检测确认", "c": "✓ 图像存证（未测距）", "cls": "ok"})
                continue
            px, py = r["pose"]
            near = [t for t in self.truth.values() if t["cls"] == r["name"] and math.hypot(t["x"] - px, t["y"] - py) < 1.2]
            if r["confirmed"] and near:
                rows.append({"a": f"{near[0]['zone']}区 · {r['name']} ×1", "b": f"{near[0]['zone']}区确有{near[0]['label']}", "c": "✓ 一致", "cls": "ok"})
            elif r["confirmed"]:
                rows.append({"a": f"{r['name']}", "b": "场地真值无此物", "c": "✗ 误报（检测器）", "cls": "bad"})
            else:
                rows.append({"a": f"（幻觉：{r['name']}）", "b": "场地不存在" if not near else "存在但未被确认", "c": "⛔ 虚报 · 已被复核拦截", "cls": "bad"})
        return rows
