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
from .inspection import cross_check, inspection_plan, target_location
from .visual_task import visual_task
from .instances import audit_boxes, review, same_view, detector_class
from .semantic import calibrated, reidentify
from .visual_deadline import VisualDeadline
from .spatial_memory import SpatialMemory
from .replanner import MAX_REPLANS, Recovery, arena_search, usable_charge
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
    def capture_inspection(self) -> str: ...
    def vision_configured(self) -> bool: ...
    def snapshot_detections(self, snap: str) -> list[dict[str, Any]]: ...
    def capture(self, name: str) -> str: ...                               # 存快照，返回文件名
    def vlm_report(self, snap: str, question: str) -> dict[str, Any]: ...  # {"objects":[{name,color,position,confidence}], "uncertain":[]}
    def stop(self) -> None: ...
    def estopped(self) -> bool: ...
    def replan_state(self) -> dict[str, Any]: ...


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
        self.operator_ready = None
        self.visual_observer = None
        self.visual_deadline = VisualDeadline()
        self.memory = SpatialMemory(cfg, bool(getattr(robot, "simulated", False)), chain)
        self.visual = None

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
        reason = getattr(self, "_skill_failure_reason", "") or why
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
        rec = getattr(self, "recovery", Recovery())
        done = getattr(self, "observations", [])
        partial = "；已保留 " + "、".join(o["station"] for o in done) + " 点记录" if done else ""
        self.ev("safe", "安全门", f"任务中止，已请求取消/锁存停车（{reason}）；停车反馈={confirmed}{partial}", "fail",
                data={"observations": done, "stop_status": status, "confirmed": bool(confirmed), "replans": rec.attempts,
                      "completed": rec.completed, "failures": rec.failures, "searched": rec.searched})
        self.ui("ground", {"rows": [{"a": "任务中止", "b": str(reason), "c": "未完成", "cls": "bad"}],
                           "pending": False})
        self.ui("plan", {"plan": self.plan, "cur": -1})

    # ---------- 主流程 ----------
    def cancel_pending(self):
        """Invalidate any outstanding plan or vision response without waiting for I/O."""
        self._stop_event.set()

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
        self._skill_failure_reason = ""
        self.recovery = Recovery()
        self.stations = []
        self.observations = []
        self.audited_snaps = set()
        self.visual = visual_task(instruction, self.cfg)
        self.visual_hashes = set()
        self.visual_stamp = None
        self.allow_online = allow_online
        self._photo_only = False
        self._recapturing = False
        self.plan: list[dict[str, Any]] = []
        self.ui("ground", {"rows": [], "pending": True})
        self.ev("brain", "指令", f"“{instruction}”", "info", data={"instruction": instruction})

        # 1. 规划
        self.ui("health", {"brain": "思考中…"})
        plan, reason = self.planner.plan(instruction, allow_online=allow_online)
        if self._stop_event.is_set():
            self._abort("规划期间收到停止请求，拒绝执行迟到计划")
            return False
        expected_visual = self.visual.plan if self.visual else None
        if self.visual and (self.visual.autonomous or self.visual.query) and plan == expected_visual and plan:
            for entry in self.memory.snapshot():
                if entry["target"] == self.visual.target and (self.visual.query or entry["station"] in self.visual.authorized):
                    self.visual_hashes.add(entry["image_sha256"])
                    if entry.get("candidate_sha256"):
                        self.visual_hashes.add(entry["candidate_sha256"])
        if self.visual and self.visual.autonomous and plan == expected_visual and plan:
            plan, ranking = self.visual.ranked_plan(self.memory, self.robot.pose(), 0)
            expected_visual = plan
            self.visual.route = list(ranking["order"])
            self.visual.rankings.append(ranking)
            reason = "自主寻物 · " + " → ".join(self.visual.route)
            self.ev("brain", "记忆选路", reason, data=ranking)
        self.plan = plan
        patrol = inspection_plan(instruction, self.cfg)
        if patrol and patrol[1] == plan:
            self.stations = patrol[0]
        search = arena_search(instruction, self.cfg)
        if search and search[1] == plan:
            self.recovery.zones = search[0]
        src = {"basic":"基础动作解析", "llm": "在线 LLM", "cache": "计划缓存", "offline": "离线规划器"}[self.planner.last_source]
        self.ui("health", {"brain": f"就绪 · {src} · {self.planner.last_latency:.2f}s"})
        self.ev("brain", "大脑", f"生成计划：{len(plan) if isinstance(plan, list) else 0} 步（来源 {src}；reason: {reason}）", "info", data={"plan": plan, "source": self.planner.last_source})
        self.ui("plan", {"plan": plan, "cur": -1})

        # 2. 静态守门
        gate = check_plan(plan, self.cfg, list(self.landmarks))
        self.ui("gate", {"checks": gate.checks, "passed": gate.passed})
        if not gate.passed:
            message = reason if not plan and reason else gate.summary()
            self.ev("brain", "守门层", f"计划被拦截：{message}", "fail", data={"checks": gate.checks})
            self.ev("safe", "安全门", "未下发任何运动指令；小车保持静止", "ok")
            self.ui("ground", {"rows": [{"a": "计划被拦截", "b": message, "c": "未执行", "cls": "bad"}], "pending": False})
            return False
        self.ev("brain", "守门层", "计划通过全部确定性校验（白名单/范围/围栏/地标/步数）", "ok", data={"checks": gate.checks})
        if self.visual:
            error = ""
            if not self.visual_observer or expected_visual != plan:
                error = "视觉寻物未启用或路线不匹配"
            elif self.vlm_calls + self.visual.budget(len(self.visual.route)) > self.cfg["brain"]["vlm_max_calls"]:
                error = "缺少观察及复核所需调用额度"
            elif self.visual.explore:
                if not detector_class(self.visual.query, self.cfg):
                    error = "跨视角探索需要已登记的独立检测类别"
                elif (not getattr(self.robot, "simulated", False)
                      and not calibrated(self.cfg["real"])):
                    error = "跨视角探索需要完成相机和雷达标定"
                elif self.visual.wanted and not any(p["id"] == self.visual.wanted
                                                    for p in self.memory.semantic_map(self.visual.target)):
                    error = "语义地图中没有该编号的有效三维记录"
            elif self.visual.wanted and not any(o["id"] == self.visual.wanted for o in self.memory.instances_for(
                    self.visual.target, self.visual.station, self.robot.pose() if self.visual.station == "原地" else None)):
                error = "当前点位无有效的同名实例编号"
            elif not self.visual.query and not getattr(self.robot, "simulated", False) and self.visual.target not in (
                    self.cfg["real"].get("class_names", {}).values()):
                error = "检测器未登记目标类别"
            if not error:
                try:
                    self.visual_deadline.configure(self.cfg["brain"].get("visual_frame_timeout_s", 5))
                    self.active_observer = (self.visual_observer.for_query(self.visual.query)
                                            if self.visual.query else self.visual_observer)
                    self.active_observer.preflight()
                except Exception:
                    error = "视觉自检失败，请检查帧时限、服务空闲状态、模型名称和 JSON 格式"
            if error:
                self.ev("brain", "守门层", error + "，未出发", "fail")
                self.ui("ground", {"rows": [{"a": "视觉寻物", "b": error, "c": "未出发", "cls": "bad"}],
                                   "pending": False})
                return False
        if self.stations:
            enough_calls = self.vlm_calls + len(self.stations) <= self.cfg["brain"]["vlm_max_calls"]
            vision_ready = getattr(self.robot, "simulated", False) or (
                allow_online and self.robot.vision_configured())
            if not enough_calls or not vision_ready:
                reason = "巡检所需视觉调用额度不足" if not enough_calls else "巡检需要配置在线视觉模型"
                self.ev("brain", "守门层", reason + "，未出发", "fail")
                self.ui("ground", {"rows": [{"a": "巡检未执行", "b": reason, "c": "未出发", "cls": "bad"}],
                                   "pending": False})
                return False
        if not self.visual or not self.visual.autonomous:
            self.planner.remember(instruction, plan, reason)
        prepare = getattr(self.robot, "prepare_task", None)
        if prepare:
            prepare()
        if self.visual or self.stations or any(step["skill"] == "scan_capture" for step in plan):
            prepare_search = getattr(self.robot, "prepare_search", None)
            if prepare_search:
                prepare_search()

        # 3. 逐步执行
        report: list[dict[str, Any]] = []
        i = 0
        while i < len(self.plan):
            step = self.plan[i]
            if self.robot.estopped() or self._stop_event.is_set():
                self._abort("急停"); return False
            self.ui("plan", {"plan": self.plan, "cur": i})
            self._skill_failure_reason = ""
            self._failure_code = None
            if self.operator_ready is not None and not self.operator_ready():
                self._abort("控制权或操作端心跳失效")
                return False
            if self.visual or self.recovery.attempts or self.recovery.zones:
                self._require_ready()
            if self.visual and step["skill"] == "go_to":
                self.robot.prepare_search()
                reserve = self.visual.budget(len(self.visual.route) - self.visual.index)
                if self.vlm_calls + reserve > self.cfg["brain"]["vlm_max_calls"]:
                    raise RuntimeError("没有剩余的观察及复核额度，取消导航")
            ok = getattr(self, f"_skill_{step['skill']}")(step.get("params", {}), report)
            if step["skill"]=="stop" and ok:
                break
            if (self.robot.estopped() or self._stop_event.is_set()
                    or (self.operator_ready is not None and not self.operator_ready())):
                self._abort(self._skill_failure_reason or "后置条件失败或急停"); return False
            if not ok:
                if self._recover(i):
                    i = 0
                    continue
                self._abort(self._skill_failure_reason or "步骤失败，停止任务")
                return False
            self.recovery.completed.append(step)
            if self.visual and self.visual.finished:
                self.plan = self.plan[:i+1]
                break
            self._photo_only = False
            self._recapturing = False
            i += 1

        # 4. 汇报与接地核对（裁判视角）
        if self.visual and not self.visual.finished:
            self._abort("未取得双帧确认")
            return False
        if self.stations and [r["station"] for r in self.observations] != self.stations:
            self._abort("未取得全部巡检点的有效证据")
            return False
        rows = [] if self.visual else self._ground_check(report)
        if self.visual:
            ids = [o["id"] for o in self.visual.decisions[-1].get("instances", [])]
            rows = [{"a": self.visual.station + " · " + self.visual.label,
                     "b": self.visual.wanted or "、".join(ids) or "两次停车取帧，逐帧核对类别",
                     "c": "仅候选" if self.visual.provisional else "已复核",
                     "cls": "bad" if self.visual.provisional else "ok"}]
        if self.stations:
            rows = [{"a": o["station"]+" 点 · "+o["summary"], "b": f"视觉审计 #{o['seq']}",
                     "c": "同帧核对", "cls": "ok"} for o in self.observations] + rows
        self.ui("ground", {"rows": rows, "pending": False})
        accepted = [r for r in report if r["confirmed"]]
        rejected = [r for r in report if not r["confirmed"]]
        payload = {"observations": self.observations, "report": accepted, "rejected": rejected, "ground": rows,
                   "replans": self.recovery.attempts, "failures": self.recovery.failures,
                   "searched": self.recovery.searched, "completed": self.recovery.completed}
        if self.visual:
            payload["visual_decisions"] = self.visual.decisions
            payload["visual_routes"] = self.visual.rankings
            if self.visual.query:
                payload["semantic_map"] = self.memory.semantic_map(self.visual.target)
        report_name = None
        if hasattr(self.robot, "snapshot_dir"):
            report_name = f"{time.time_ns()}_mission_report.json"
            (Path(self.robot.snapshot_dir) / report_name).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        cup = "红色水杯" if any(r.get("name") == "red_cup" for r in accepted) else "杯子"
        message = (f"任务完成：发现{cup}，已停止旋转并保存照片" if any(r.get("source") == "visual_detection" for r in accepted)
                   else f"任务完成：确认 {len(accepted)} 条；未确认 {len(rejected)} 条（未计入确认汇报）")
        if self.visual:
            outcome = "双帧候选，未经独立检测" if self.visual.provisional else "双帧复核通过"
            if self.visual.explore:
                outcome = "跨视角复核通过 " + self.visual.decisions[-1]["matched_id"]
            message = f"视觉寻物完成 · {self.visual.station} {self.visual.label} {outcome}，已停止搜索"
        if self.stations:
            message = "巡检完成：" + "；".join(o["station"]+" 点："+o["summary"] for o in self.observations)
        for item in accepted:
            if "location" in item:
                message += "；" + item["location"]["text"]
                if item["verdict"] != "consistent" and self.recovery.zones:
                    message += "（仅检测器确认，视觉审计未通过）"
        if self.recovery.attempts:
            message += f"；重规划 {self.recovery.attempts} 次"
        degraded = any(r.get("verdict") == "uncertain" and not r.get("photo_only") for r in accepted)
        self.ev("brain", "汇报", message, "warn" if degraded or (self.visual and self.visual.provisional) else "ok",
                report_name, data=payload)
        self.ui("plan", {"plan": self.plan, "cur": -1})
        return True

    def _require_ready(self):
        # Never release a latch, clear cancellation or re-run prepare_task here.
        if self.operator_ready is not None and not self.operator_ready():
            raise RuntimeError("原操作端控制权或心跳已失效")
        state = self.robot.replan_state()
        if self._stop_event.is_set() or self.robot.estopped() or state.get("ready") is not True:
            raise RuntimeError(state.get("reason") or "取消、急停、反馈失效或旧导航未结束")
        if not usable_charge(state.get("battery_pct")):
            raise RuntimeError("电量低于 15% 或读数不可用")
        return state

    def _recover(self, index):
        rec = self.recovery
        code = self._failure_code
        if not code:
            return False
        reason = self._skill_failure_reason or code
        failure = {"code": code, "reason": reason, "zone": self.visual.station if self.visual else rec.zone,
                   "step": self.plan[index], "attempt": rec.attempts}
        rec.failures.append(failure)
        self.ev("brain", "步骤失败", reason, "warn", data=failure)
        ranking = None
        if self.visual and self.visual.autonomous and code in ("VISUAL_MISS", "PATH_BLOCKED", "NEXT_VIEW"):
            proposal = None
            offset = self.visual.index + 1
            if offset < len(self.visual.route) and rec.attempts < MAX_REPLANS:
                new_steps, ranking = self.visual.ranked_plan(self.memory, self.robot.pose(), offset)
                proposal = new_steps, f"跳过 {self.visual.station}，重新选路至 {ranking['order'][0]}"
        else:
            proposal = rec.propose(self.cfg, self.plan[index:], code)
        if not proposal:
            limit = rec.attempts >= MAX_REPLANS
            self._skill_failure_reason = reason + ("；重规划已达 2 次上限" if limit else "；无授权的替代步骤")
            return False
        new_plan, action = proposal
        rec.attempts += 1
        record = {"type": "replan", "attempt": rec.attempts, "max_attempts": MAX_REPLANS,
                  "failure": failure, "action": action, "next_zone": rec.zone,
                  "old_plan": self.plan[index:], "new_plan": new_plan,
                  "completed": list(rec.completed), "searched": list(rec.searched),
                  "stop_confirmed": False, "passed": False}
        if ranking:
            record.update(ranking=ranking, next_zone=ranking["order"][0])
        try:
            if not self.robot.confirm_stopped():
                raise RuntimeError("未确认停车")
            record["stop_confirmed"] = True
            record["feedback"] = self._require_ready()
            if ranking:
                self.robot.prepare_search()
                if self.vlm_calls + self.visual.budget(len(ranking["order"])) > self.cfg["brain"]["vlm_max_calls"]:
                    raise RuntimeError("重规划后的视觉调用额度不足")
            record["pose"] = self.robot.pose()
            gate = check_plan(new_plan, self.cfg, list(self.landmarks))
            record["checks"] = gate.checks
            self.ui("gate", {"checks": gate.checks, "passed": gate.passed})
            if not gate.passed:
                raise RuntimeError(gate.summary())
            if any(s["skill"] == "scan_capture" for s in new_plan):
                prepare = getattr(self.robot, "prepare_search", None)
                if prepare:
                    prepare()
            self._require_ready()
        except Exception as exc:
            self._skill_failure_reason = f"重规划拒绝：{exc}"
            record["blocked"] = str(exc)
            self.ev("brain", "重规划", self._skill_failure_reason, "fail", data=record)
            return False
        record["passed"] = True
        if ranking:
            self.visual.index = offset
            self.visual.route[offset:] = ranking["order"]
            self.visual.rankings.append(ranking)
        self.ev("brain", "重规划", f"重规划 {rec.attempts}/{MAX_REPLANS}：{action}，复审通过",
                "info", data=record)
        self._photo_only = code == "PHOTO_UNCONFIRMED"
        self._recapturing = code == "VLM_CONFLICT"
        self.plan = new_plan
        self._skill_failure_reason = ""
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
            self._failure_code = getattr(self.robot, "navigation_failure_code", None)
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
        action = "原地等待新帧，不转动" if self._photo_only else f"{direction}最多转一圈，停稳后确认并拍照"
        self.ev("mid", "小脑", f"执行 <code>scan_capture</code>：{action}", "info")
        if self._photo_only:
            result = self.robot.recheck_photo(p["object"])
        else:
            result = self.robot.scan_capture(p["object"])
        if self.recovery.zone and self.recovery.zone not in self.recovery.searched:
            self.recovery.searched.append(self.recovery.zone)
        if result.get("status") != "found":
            self._failure_code = {"not_found": "TARGET_NOT_FOUND",
                                  "unconfirmed": "PHOTO_UNCONFIRMED"}.get(result.get("status"))
            if self._photo_only and self._failure_code == "PHOTO_UNCONFIRMED":
                self._failure_code = "TARGET_MOVED"  # No longer visible, motion is not established.
            label = "红色水杯" if p["object"] == "red_cup" else "杯子"
            reason = f"旋转一圈未找到{label}，已停车，没有生成杯子照片" if result.get("status") == "not_found" else result.get("reason", "搜索未完成")
            self._skill_failure_reason = reason
            self.ev("mid", "杯子搜索", reason, "fail", data=result)
            return False
        if self._stop_event.is_set() or self.robot.estopped():
            return False
        detection = result.get("detection", {})
        confidence = detection.get("conf")
        if (not result.get("snap") or detection.get("cls") != "cup" or
            p["object"] not in ("cup", "red_cup") or
            (p["object"] == "red_cup" and detection.get("color") != "red") or
            not isinstance(confidence, (int, float)) or isinstance(confidence, bool) or
            not math.isfinite(confidence) or not self.cfg["brain"]["detector_min_conf"] <= confidence <= 1):
            self.ev("mid", "杯子搜索", "未得到可确认的杯子照片", "fail")
            return False
        snap = result["snap"]
        pose = self.robot.pose()
        location = target_location(detection, pose, self.recovery.zone, result.get("simulated", False))
        self.ev("mid", "杯子照片", "停车后已保存照片；" + location["text"], "ok", snap,
                data={**result, "location": location})
        audit = self._audit_frame(snap, "画面中看到了哪些物体？", self.recovery.zone,
                                  request_vlm=bool(self.recovery.zones))
        if (self.recovery.zones and audit["source"] in ("vlm", "simulated") and
                (audit["verdict"] != "consistent" or "cup" not in audit["supported"])):
            self._skill_failure_reason = "杯子检测与视觉回答不一致或不确定，拒绝确认目标"
            self._failure_code = "PHOTO_UNCONFIRMED"
            return False
        report.append({"name": p["object"], "confirmed": True, "pose": pose[:2],
                       "source": "visual_detection", "range_confirmed": location["method"] == "camera_scan",
                       "location": location, "verdict": audit["verdict"], "photo_only": not self.recovery.zones, "audit_seq": audit["seq"], "snap": snap,
                       "observed_from": self.recovery.zone, "color": detection.get("color")})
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

    def _audit_frame(self, snap, question, station, request_vlm=True):
        if not snap or snap in self.audited_snaps or Path(snap).name != snap:
            raise RuntimeError("照片缺失或重复，拒绝复用旧证据")
        file = Path(self.robot.snapshot_dir) / snap
        if not file.is_file() or not file.stat().st_size:
            raise RuntimeError("未保存有效照片")
        self.audited_snaps.add(snap)
        simulated = getattr(self.robot, "simulated", False)
        detections = self.robot.snapshot_detections(snap)
        if self.visual and any(d.get("source_stamp") != self.visual_stamp for d in detections):
            raise RuntimeError("检测框与相机帧时间不匹配")
        out = {"source": "disabled", "objects": [], "uncertain": ["未调用视觉模型"]}
        if request_vlm and (self.visual or self.allow_online or simulated) and self.vlm_calls < self.cfg["brain"]["vlm_max_calls"]:
            self.vlm_calls += self.visual.cost if self.visual else 1
            start = time.monotonic()
            if self.visual:
                out = self.visual_deadline.observe(self.active_observer, file, self._visual_guard)
                if self.visual.query and out.get("calls") == 1:
                    self.vlm_calls -= 1
                digest = out["image_sha256"]
                if digest in self.visual_hashes:
                    raise RuntimeError("模型输入与先前照片完全相同，拒绝复用旧证据")
                self.visual_hashes.add(digest)
                self._require_ready()
            else:
                out = self.robot.vlm_report(snap, question)
            if simulated:
                out.setdefault("source", "simulated")
            if self._stop_event.is_set() or self.robot.estopped():
                raise RuntimeError("停车请求已锁存，丢弃迟到的视觉回答")
            self.ui("vlm", {"text": json.dumps(out, ensure_ascii=False, indent=1)})
            self.ev("brain", "VLM", f"视觉来源 {out.get('source')}，延迟 {time.monotonic()-start:.1f} s",
                    "info", snap, data={"vlm": out})
        if self.visual and self.visual.query:
            audit = audit_boxes(out, detections, self.cfg, self.visual.query, simulated=simulated)
        else:
            audit = cross_check(out, detections, self.cfg["brain"]["detector_min_conf"])
        audit.update(station=station, simulated=simulated, question=question,
                     detector="模拟检测" if simulated else self.cfg["real"].get("detector_backend", "yolo"))
        verdict = {"consistent": "一致", "conflict": "冲突", "uncertain": "不确定",
                   "candidate": "仅模型观察"}[audit["verdict"]]
        prefix = station + " 点 · " if station else ""
        event = self.ev("audit", "视觉审计", prefix + verdict + " · 同帧标签 " + ("、".join(audit["labels"]) or "无"),
                        "ok" if audit["verdict"] == "consistent" else "warn", snap, data=audit)
        return dict(audit, seq=event["seq"])

    def _visual_guard(self):
        self._require_ready()
        if not getattr(self.robot, "simulated", False):
            self.robot.prepare_search()

    def _visual_pose(self, *, check_stop=True):
        self._require_ready()
        if check_stop and not self.robot.confirm_stopped():
            raise RuntimeError("视觉决策前未确认停车")
        pose = self.robot.pose()[:3 if self.visual.query else 2]
        if not all(math.isfinite(v) for v in pose):
            raise RuntimeError("拍照位姿无效")
        station = self.visual.station
        if station != "原地":
            zone = self.cfg["arena"]["zones"][station]
            if math.hypot(pose[0]-zone["x"]-zone["w"]/2, pose[1]-zone["y"]-zone["h"]/2) >= .05:
                raise RuntimeError("视觉寻物已偏离指定点位")
        return pose

    def _visual_search(self, report):
        task = self.visual
        first = []
        messages = {"advance": "本帧未见目标，继续指定路线", "verify": "发现候选，原地拍照复核",
                    "next_view": "记录当前实例，选择下一个授权视角",
                    "insufficient_views": "授权点已用尽，跨视角证据不足",
                    "localized": "双帧定位候选，缺少独立类别核验，停止搜索",
                    "replan": "当前未见目标，在未访问的授权点中重新选路",
                    "recapture": "证据冲突或不确定，申请原地复拍", "not_found": "指定范围内未确认目标",
                    "unconfirmed": "复核未通过，停止搜索", "confirmed": "双帧确认，取消后续导航"}
        for verifying in (False, True):
            # capture_inspection already waits for quiet odometry before choosing a new frame.
            self._visual_pose(check_stop=False)
            if self.vlm_calls + task.cost * (1 if verifying else 2) > self.cfg["brain"]["vlm_max_calls"]:
                raise RuntimeError("视觉调用额度不足")
            capture_start = time.monotonic()
            snap = self.robot.capture_inspection()
            capture_ms = round((time.monotonic() - capture_start) * 1000)
            stamp = self.robot.inspection_stamp(snap)
            if (type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp <= 0
                    or self.visual_stamp is not None and stamp <= self.visual_stamp):
                raise RuntimeError("拍摄时间缺失或倒退，拒绝使用旧帧")
            self.visual_stamp = stamp
            age = getattr(self.robot, "inspection_age", None)
            self.visual_deadline.start(age(snap) if age else 0)
            pose = self._visual_pose(check_stop=False)
            audit = self._audit_frame(snap, self.active_observer.question, task.station)
            end_pose = self._visual_pose()
            if task.query and not same_view(pose[:2], pose[2], end_pose):
                raise RuntimeError("定位期间观察视角发生变化")
            self._visual_guard()
            frame_ms = round(self.visual_deadline.elapsed() * 1000)
            action = task.decide(audit, verifying)
            instances = []
            matched_id = None
            if task.query and action == "verify":
                first = audit["vlm"]["objects"]
            if task.query and action in ("confirmed", "localized"):
                prior = task.decisions[-1]
                if not same_view(prior["pose"], prior["yaw"], pose):
                    raise RuntimeError("两次定位的观察视角不一致")
                history = self.memory.instances_for(task.target, task.station, pose)
                instances = review(first, audit["vlm"]["objects"], history, audit["seq"],
                                   None if task.explore else task.wanted)
                if not instances or not reidentify(instances, self.memory.semantic_map(task.target), task.station, pose):
                    action = "unconfirmed"
                    instances = []
                elif task.explore:
                    if action != "confirmed" or any("xyz" not in o for o in instances):
                        raise RuntimeError("缺少双帧同源测距，停止主动探索")
                    matched_id = next((o["id"] for o in instances if o.get("cross_view")
                                       and (not task.wanted or task.wanted == o["id"])), None)
                    if not matched_id:
                        action = "next_view" if task.index+1 < len(task.route) else "insufficient_views"
                self.visual_deadline.elapsed()
            decision = {"action": action, "target": task.target, "station": task.station,
                        "capture_ms": capture_ms, "inference_ms": audit["vlm"].get("latency_ms"),
                        "frame_ms": frame_ms, "frame_limit_ms": round(self.visual_deadline.limit * 1000),
                        "stage": "verify" if verifying else "observe", "audit_seq": audit["seq"],
                        "snap": snap, "image_sha256": audit["vlm"]["image_sha256"],
                        "pose": pose[:2], "source_stamp": stamp, "simulated": getattr(self.robot, "simulated", False)}
            if task.query:
                decision["yaw"] = pose[2]
                read_depth = getattr(self.robot, "depth_record", None)
                depth = read_depth(snap) if read_depth else None
                if depth:
                    decision["depth"] = depth
            if action == "advance":
                decision["next_station"] = task.route[task.index+1]
            if verifying:
                decision["candidate_seq"] = task.decisions[-1]["audit_seq"]
                decision["candidate_sha256"] = task.decisions[-1]["image_sha256"]
            if instances:
                decision.update(instances=instances, requested_id=task.wanted)
            if matched_id:
                decision["matched_id"] = matched_id
            if action in ("confirmed", "localized", "advance", "not_found", "replan", "next_view", "insufficient_views"):
                decision["memory"] = self.memory.evidence(decision, audit)
            task.decisions.append(decision)
            event = self.ev("brain", "视觉决策", task.station + " · " + messages[action],
                    "ok" if action == "confirmed" else "warn" if action in (
                        "unconfirmed", "localized", "not_found", "recapture") else "info", snap, decision)
            if "memory" in decision:
                self.memory.accept(event)
                self.ui("visual_memory", self.memory.display())
                self.recovery.searched.append(task.station)
            if action == "verify":
                continue
            if action in ("confirmed", "localized"):
                task.confirmed = action == "confirmed"
                task.provisional = not task.confirmed
                report.append({**decision, "name": task.target, "confirmed": task.confirmed,
                               "source": "visual_review", "candidate_snap": task.decisions[-2]["snap"]})
                return True
            if action == "advance":
                task.index += 1
                return True
            if action == "recapture":
                self._failure_code = "VLM_CONFLICT"
            if action == "replan":
                self._failure_code = "VISUAL_MISS"
            if action == "next_view":
                self._failure_code = "NEXT_VIEW"
            self._skill_failure_reason = messages[action]
            return False

    def _skill_capture_report(self, p: dict, report: list) -> bool:
        if self.visual:
            return self._visual_search(report)
        if self.vlm_calls >= self.cfg["brain"]["vlm_max_calls"]:
            self._skill_failure_reason = "VLM 调用次数达课程上限，不能继续汇报"
            return False
        station = self.stations[len(self.observations)] if self.stations else None
        self.ev("brain", "大脑", "停车取新帧，按原图核对物体类别", "info")
        snap = self.robot.capture_inspection()
        pose = self.robot.pose()[:2]
        if station:
            goal = self.cfg["arena"]["zones"][station]
            if math.hypot(pose[0]-goal["x"]-goal["w"]/2, pose[1]-goal["y"]-goal["h"]/2) >= .05:
                self._skill_failure_reason = "拍照时已偏离巡检点"
                return False
        audit = self._audit_frame(snap, p["question"], station)
        if self.robot.estopped() or self._stop_event.is_set():
            return False
        if audit["source"] not in ("simulated", "vlm"):
            self._skill_failure_reason = "VLM 不可用，检测器单独输出不能完成视觉汇报"
            return False
        # Only a second, non-patrol frame may keep a verified subset of mixed claims.
        partial = (not station and self._recapturing and audit["supported"]
                   and audit["verdict"] == "conflict")
        if audit["verdict"] != "consistent" and not partial:
            self._failure_code = "VLM_CONFLICT"
            self._skill_failure_reason = "视觉回答不确定或与同帧检测冲突"
            return False
        for name in audit["claims"]:
            report.append({"name": name, "confirmed": name in audit["supported"], "pose": pose,
                           "station": station, "snap": snap, "audit_seq": audit["seq"]})
        if station:
            summary = "、".join(audit["supported"]) or "本帧未检出可确认物体"
            observation = {"station": station, "pose": pose, "snap": snap, "seq": audit["seq"],
                           "summary": summary, "confirmed": audit["supported"]}
            self.observations.append(observation)
            self.ev("brain", "巡检记录", f"{station} 点：{summary}", "ok", snap, data=observation)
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
                rows.append({"a": r["name"] + " · 照片已保存", "b": r["location"]["text"],
                             "c": "照片存证（未请求 VLM）" if r["photo_only"] else f"视觉审计 #{r['audit_seq']}",
                             "cls": "ok" if r["photo_only"] or r["verdict"] == "consistent" else "bad"})
                continue
            if not self.truth:
                rows.append({"a": r["name"], "b": "场地真值未登记", "c": "待核对", "cls": ""})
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
