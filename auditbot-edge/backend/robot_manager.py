"""机器人领域服务：维护运行时状态、任务生命周期和 Gateway 协议状态机。

``RobotManager`` 是平台内存中的实时状态源，``Store`` 保存可恢复快照，
``AuditLedger`` 保存可验证证据。它同时驱动数字孪生与真实车，但真实车的执行结果只由
Gateway 回执推进，避免平台根据“命令已发送”误判动作已经完成。
"""

from __future__ import annotations

import asyncio
import math
import uuid
from copy import deepcopy
from datetime import datetime, timezone
from typing import Any

from fastapi import WebSocket

from robot_obstacles import demo_obstacles, nearest_obstacle_distance, normalize_obstacles

from .audit_ledger import AuditLedger
from .safety_gate import SafetyGate, SafetyViolation
from .store import Store, utc_now


LANDMARKS = {
    "A标志物": {"x": 3.2, "y": 2.1, "yaw": 1.57},
    "充电站": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    "出口": {"x": -3.4, "y": 2.8, "yaw": 3.14},
    "巡检点B": {"x": 2.6, "y": -2.4, "yaw": -1.57},
}
MAP_ID = "term2-demo-v1"


class RobotManager:
    """统一管理机器人注册、任务下发、遥测合并、仿真推进和审计记录。"""

    def __init__(
        self,
        store: Store,
        ledger: AuditLedger | None = None,
        safety_gate: SafetyGate | None = None,
    ):
        self.store = store
        self.ledger = ledger or AuditLedger(store.db_path)
        self.safety_gate = safety_gate or SafetyGate()
        # robots/paths 是前端快照的数据源；连接与待确认命令仅属于当前进程，重启即失效。
        self.robots: dict[str, dict[str, Any]] = {}
        self.paths: dict[str, list[dict[str, float]]] = {}
        self.active_tasks: dict[str, str] = {}
        self.gateway_connections: dict[str, WebSocket] = {}
        self.pending_commands: dict[str, dict[str, Any]] = {}
        self._tick = 0
        self._load()

    def _load(self) -> None:
        """从 SQLite 恢复机器人快照，并补齐旧版本缺失的状态字段。"""
        for robot in self.store.list_robots():
            self._normalize_state(robot)
            self.robots[robot["id"]] = robot
            pose = robot["state"].get("pose", {"x": 0.0, "y": 0.0})
            self.paths[robot["id"]] = [{"x": pose["x"], "y": pose["y"]}]
            self._persist(robot["id"])
        if not self.ledger.list(1):
            self.ledger.append(None, "platform", "BOOT", "控制平台初始化完成", "ok")

    @staticmethod
    def _normalize_state(robot: dict[str, Any]) -> None:
        """给历史快照补默认结构，避免前端和安全门处理大量版本分支。"""
        state = robot.setdefault("state", {})
        state.setdefault("health", {"localization": "UNKNOWN", "navigation": "UNKNOWN", "sensors": "UNKNOWN"})
        state.setdefault(
            "safety",
            {
                "estop_latched": state.get("system_state") == "EMERGENCY_STOP",
                "gate_state": "LOCKED" if state.get("system_state") == "EMERGENCY_STOP" else "ARMED",
                "heartbeat_age_ms": 0 if robot.get("simulated") else 9999,
                "speed_limit": 0.25,
                "fence_enabled": True,
                "control_owner": "local-platform",
            },
        )
        state.setdefault(
            "layers",
            {
                "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE" if state.get("connected") else "OFFLINE", "detail": "底盘控制"},
                "edge": {"name": "树莓派 5 小脑", "status": "ONLINE" if state.get("connected") else "OFFLINE", "detail": "ROS 2 / Nav2"},
                "cloud": {"name": "云端大脑", "status": "FALLBACK", "detail": "本地规则规划器"},
            },
        )
        state.setdefault(
            "hardware",
            {"controller": "ESP32-S3", "edge": "Raspberry Pi 5 8GB", "firmware": "unknown"},
        )
        state.setdefault("network", {"transport": "WiFi", "protocol": "WebSocket", "rssi": None})
        state.setdefault("map_id", MAP_ID)
        state.setdefault("landmarks", deepcopy(LANDMARKS))
        state.setdefault("diagnostics", {})
        state.setdefault("latest_report", None)
        # last_seen 表示控制链路最近有任何消息（含 heartbeat）；last_telemetry_at
        # 只表示完整遥测帧时间。旧数据库只有 last_seen，迁移时用它作为一次性回退值。
        state.setdefault("last_telemetry_at", state.get("last_seen"))
        # 旧数据库没有实体字段时给数字孪生补演示地图；实车绝不套用演示物体。
        if robot.get("simulated"):
            state["obstacles"] = normalize_obstacles(state.get("obstacles", demo_obstacles()))
            state["obstacle_source"] = "simulation"
            state["nearest_obstacle"] = nearest_obstacle_distance(state.get("pose", {}), state["obstacles"])
        else:
            # 持久化数据仅作为历史快照；新会话/完整遥测会重新建立实体来源。
            state["obstacles"] = normalize_obstacles(state.get("obstacles"))
            if state.get("obstacle_source") not in {"telemetry", "simulation"}:
                state.update({"obstacles": [], "obstacle_source": "unavailable"})

    def list_robots(self) -> list[dict[str, Any]]:
        return [self._public_robot(robot_id) for robot_id in self.robots]

    def get_robot(self, robot_id: str) -> dict[str, Any] | None:
        if robot_id not in self.robots:
            return None
        return self._public_robot(robot_id)

    def _public_robot(self, robot_id: str) -> dict[str, Any]:
        """生成不会泄露内部引用的机器人视图，并实时计算真实车心跳年龄。"""
        robot = deepcopy(self.robots[robot_id])
        if not robot.get("simulated"):
            try:
                last_seen = datetime.fromisoformat(str(robot["state"].get("last_seen", "")))
                if last_seen.tzinfo is None:
                    last_seen = last_seen.replace(tzinfo=timezone.utc)
                age_ms = max(0, int((datetime.now(timezone.utc) - last_seen).total_seconds() * 1000))
            except (TypeError, ValueError):
                age_ms = 9999
            robot["state"].setdefault("safety", {})["heartbeat_age_ms"] = age_ms
        robot["path"] = self.paths.get(robot_id, [])[-120:]
        return robot

    def create_simulated_robot(self, robot_id: str, name: str) -> dict[str, Any]:
        """创建用于本地演示的数字孪生；同名 ID 已存在时返回现有实例。"""
        if robot_id in self.robots:
            return self._public_robot(robot_id)
        state = {
            "connected": True,
            "connection": "ONLINE",
            "system_state": "IDLE",
            "mode": "AUTONOMOUS",
            "battery": 100.0,
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "velocity": {"linear": 0.0, "angular": 0.0},
            "nearest_obstacle": None,
            "map_coverage": 12.0,
            "frontiers": 26,
            "latency_ms": 18,
            "mission": "等待任务",
            "goal": None,
            "health": {"localization": "GOOD", "navigation": "READY", "sensors": "GOOD"},
            "safety": {
                "estop_latched": False,
                "gate_state": "ARMED",
                "heartbeat_age_ms": 18,
                "speed_limit": 0.25,
                "fence_enabled": True,
                "control_owner": "local-platform",
            },
            "layers": {
                "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE", "detail": "模拟看门狗 500 ms"},
                "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "ROS 2 / Nav2 仿真"},
                "cloud": {"name": "云端大脑", "status": "FALLBACK", "detail": "本地规则规划器"},
            },
            "hardware": {"controller": "ESP32-S3", "edge": "Raspberry Pi 5 8GB", "firmware": "sim-1.0.0"},
            "network": {"transport": "WiFi", "protocol": "WebSocket", "rssi": -48},
            "map_id": MAP_ID,
            "landmarks": deepcopy(LANDMARKS),
            "diagnostics": {},
            "latest_report": None,
            "last_seen": utc_now(),
            "last_telemetry_at": utc_now(),
        }
        robot = {
            "id": robot_id,
            "name": name,
            "robot_type": "differential_drive",
            "state": state,
            "capabilities": [
                "telemetry",
                "navigation",
                "exploration",
                "mapping",
                "return_home",
                "inspection",
                "emergency_stop",
            ],
            "simulated": True,
            "updated_at": utc_now(),
        }
        self._normalize_state(robot)
        self.robots[robot_id] = robot
        self.paths[robot_id] = [{"x": 0.0, "y": 0.0}]
        self._persist(robot_id)
        self.store.add_event(robot_id, "info", "ROBOT_CONNECTED", f"{name} 已连接到平台。")
        self.ledger.append(robot_id, "gateway", "ROBOT_CONNECTED", f"{name} 已接入数字孪生", "ok")
        return self._public_robot(robot_id)

    def _persist(self, robot_id: str) -> None:
        robot = self.robots[robot_id]
        self.store.upsert_robot(
            robot_id,
            robot["name"],
            robot["robot_type"],
            robot["state"],
            robot["capabilities"],
            robot["simulated"],
        )

    async def execute_tool(
        self,
        robot_id: str,
        tool: str,
        arguments: dict[str, Any] | None = None,
        agent_id: str | None = "ops-agent",
        context: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """执行一个任务级工具，并返回下发结果、任务记录和安全门证据。

        处理顺序固定为：规范化参数 → 特殊安全动作 → 确定性 Gate → 创建任务 →
        发送 Gateway 命令 → 持久化。调用者不得绕过该入口直接向车端发送运动命令。
        """
        arguments = arguments or {}
        context = context or {}
        robot = self.robots.get(robot_id)
        if not robot:
            raise ValueError("机器人不存在")
        state = robot["state"]
        arguments = self._prepare_command_arguments(tool, arguments, state.get("map_id", MAP_ID))

        if tool == "get_robot_state":
            return {"ok": True, "robot": self._public_robot(robot_id)}

        # 急停不依赖普通 Gate：先在平台锁存并把速度归零，再尽力通知真实车。
        if tool == "stop_robot":
            state["safety"].update({"estop_latched": True, "gate_state": "LOCKED"})
            state.update(
                {
                    "system_state": "EMERGENCY_STOP",
                    "mission": "急停已锁存",
                    "goal": None,
                }
            )
            state["velocity"] = {"linear": 0.0, "angular": 0.0}
            self._finish_active_task(robot_id, "STOPPED", "收到停止指令")
            delivered = await self._forward_to_gateway(robot_id, tool, arguments)
            message = "数字孪生已停止并锁存急停。" if robot["simulated"] else (
                "急停指令已发送，等待底盘状态确认。" if delivered else "平台已锁存急停，但 Robot Gateway 当前离线。"
            )
            self.store.add_event(robot_id, "critical", "EMERGENCY_STOP", message)
            self.ledger.append(
                robot_id,
                "safety",
                "EMERGENCY_STOP",
                message,
                "critical",
                data={"delivered": delivered, "actor": context.get("source", "operator")},
            )
            state["last_seen"] = utc_now()
            self._persist(robot_id)
            return {
                "ok": robot["simulated"] or delivered,
                "tool": tool,
                "delivery": "SIMULATED" if robot["simulated"] else ("SENT" if delivered else "LOCAL_LATCH_ONLY"),
                "state": deepcopy(state),
            }

        # 急停复位要求设备在线且速度为零；HTTP 层还会额外要求控制租约。
        if tool == "reset_estop":
            if not state.get("connected"):
                raise ValueError("机器人离线，不能解除急停")
            velocity = state.get("velocity", {})
            if abs(float(velocity.get("linear", 0))) > 0.001 or abs(float(velocity.get("angular", 0))) > 0.001:
                raise ValueError("底盘仍在运动，拒绝解除急停")
            state["safety"].update({"estop_latched": False, "gate_state": "ARMED"})
            state.update({"system_state": "IDLE", "mission": "等待任务", "goal": None})
            delivered = await self._forward_to_gateway(robot_id, tool, arguments)
            self.store.add_event(robot_id, "warning", "ESTOP_RESET", "急停已由操作员复位。")
            self.ledger.append(robot_id, "safety", "ESTOP_RESET", "急停锁存已解除", "warn")
            self._persist(robot_id)
            return {
                "ok": robot["simulated"] or delivered,
                "tool": tool,
                "delivery": "SIMULATED" if robot["simulated"] else ("SENT" if delivered else "LOCAL_ONLY"),
                "state": deepcopy(state),
            }

        if not robot["simulated"] and robot_id not in self.gateway_connections:
            state.update({"connected": False, "connection": "OFFLINE", "system_state": "OFFLINE"})
        # Gate 的完整检查结果先写入证据链，使拒绝任务同样可追溯。
        gate = self.safety_gate.evaluate(self._public_robot(robot_id), tool, arguments)
        self.ledger.append(
            robot_id,
            "gate",
            "GATE_DECISION",
            "任务通过确定性安全门" if gate["passed"] else "任务被确定性安全门拒绝",
            "ok" if gate["passed"] else "blocked",
            data=gate,
        )
        if not gate["passed"]:
            failed = next(item for item in gate["checks"] if not item["passed"])
            self.store.add_event(robot_id, "warning", "GATE_REJECTED", f"{failed['label']}：{failed['detail']}")
            raise SafetyViolation(f"安全门拒绝任务：{failed['label']} · {failed['detail']}", gate)

        if robot_id in self.active_tasks:
            raise ValueError("机器人已有执行中的任务，请先停止当前任务")

        source = str(context.get("source", "operator"))
        request_text = str(context.get("request_text", ""))
        task: dict[str, Any] | None = None

        if tool == "start_exploration":
            self._require_capability(robot, "exploration")
            state.update({"system_state": "EXPLORATION", "mission": "自主探索与建图", "goal": None})
            title = "自主探索与建图"
            task = self.store.create_task(
                robot_id, agent_id, title, "目标覆盖率 90%",
                request_text=request_text or title,
                source=source,
                plan=self._build_plan(tool, arguments, title),
                gate=gate,
            )
            self.active_tasks[robot_id] = task["id"]
            self.store.add_event(robot_id, "info", "MISSION_STARTED", "开始自主探索任务。")

        elif tool in {"navigate_to", "navigate_to_landmark", "return_home", "run_inspection_mission"}:
            required_capability = (
                "inspection" if tool == "run_inspection_mission"
                else "return_home" if tool == "return_home"
                else "navigation"
            )
            self._require_capability(robot, required_capability)
            if tool == "return_home":
                goal = deepcopy(LANDMARKS["充电站"])
                title = "返回充电站"
            elif tool == "run_inspection_mission":
                goal = deepcopy(arguments["resolved_goal"])
                zone = str(arguments.get("zone") or arguments.get("landmark") or "目标区域")
                target = str(arguments.get("object") or "环境")
                title = f"巡检 {zone} · {target}"
            elif tool == "navigate_to_landmark":
                landmark = str(arguments.get("landmark", "")).strip()
                matched = self.resolve_landmark(landmark)
                if not matched:
                    raise ValueError(f"未找到标志物：{landmark}")
                name, goal = matched
                goal = deepcopy(goal)
                title = f"前往{name}"
            else:
                try:
                    goal = {
                        "x": float(arguments["x"]),
                        "y": float(arguments["y"]),
                        "yaw": float(arguments.get("yaw", 0.0)),
                    }
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError("导航目标需要有效的 x、y 坐标") from exc
                if abs(goal["x"]) > 10 or abs(goal["y"]) > 10:
                    raise ValueError("导航目标超出当前演示地图边界")
                title = f"导航至 ({goal['x']:.1f}, {goal['y']:.1f})"

            pose = state["pose"]
            goal["initial_distance"] = max(
                0.01, math.hypot(goal["x"] - pose["x"], goal["y"] - pose["y"])
            )
            state.update({"system_state": "INSPECTION" if tool == "run_inspection_mission" else "NAVIGATION", "mission": title, "goal": goal})
            if tool == "run_inspection_mission":
                state["inspection"] = {
                    "phase": "NAVIGATE",
                    "arguments": deepcopy(arguments),
                    "scan_started_tick": None,
                }
            task = self.store.create_task(
                robot_id, agent_id, title, "计划已通过 Gate，等待执行器",
                request_text=request_text or title,
                source=source,
                plan=self._build_plan(tool, arguments, title),
                gate=gate,
            )
            self.active_tasks[robot_id] = task["id"]
            self.store.add_event(robot_id, "info", "NAV_GOAL_ACCEPTED", f"{title}，目标已通过安全校验。")

        else:
            raise ValueError(f"未授权的工具：{tool}")

        # 对真实车，“发送成功”只表示 WebSocket 已接受消息；任务需等待 command_result 回执。
        delivered = await self._forward_to_gateway(robot_id, tool, arguments, task["id"] if task else None)
        if task and not robot["simulated"]:
            if delivered:
                self.store.update_task(task["id"], "PENDING_ACK", 0, "命令已发送，等待树莓派 Gateway 确认")
            else:
                self.store.update_task(task["id"], "FAILED", 0, "Robot Gateway 离线，命令未送达")
                self.active_tasks.pop(robot_id, None)
                state.update({"system_state": "OFFLINE", "mission": "任务未送达", "goal": None})
                state["velocity"] = {"linear": 0.0, "angular": 0.0}
        if task:
            self.ledger.append(
                robot_id,
                "mission",
                "MISSION_CREATED",
                task["title"],
                "ok" if robot["simulated"] or delivered else "fail",
                mission_id=task["id"],
                data={"source": source, "plan": task["plan"], "delivery": delivered},
            )
        state["last_seen"] = utc_now()
        self._persist(robot_id)
        return {
            "ok": robot["simulated"] or delivered,
            "tool": tool,
            "delivery": "SIMULATED" if robot["simulated"] else ("SENT" if delivered else "FAILED"),
            "task": self.store.get_task(task["id"]) if task else None,
            "gate": gate,
            "state": deepcopy(state),
        }

    @staticmethod
    def _require_capability(robot: dict[str, Any], capability: str) -> None:
        if capability not in robot["capabilities"]:
            raise ValueError(f"机器人不支持能力：{capability}")

    @staticmethod
    def resolve_landmark(query: str) -> tuple[str, dict[str, float]] | None:
        """把常见中文别名解析为平台登记的语义地标和地图坐标。"""
        normalized = query.lower().replace(" ", "")
        aliases = {
            "A标志物": ["a标志物", "a标志", "a区域", "a区", "标志物a"],
            "充电站": ["充电站", "充电桩", "起点", "原点"],
            "出口": ["出口", "大门", "门口"],
            "巡检点B": ["巡检点b", "b标志物", "b区域", "b区", "标志物b"],
        }
        for name, words in aliases.items():
            if any(word in normalized for word in words):
                return name, LANDMARKS[name]
        return None

    def _prepare_command_arguments(
        self,
        tool: str,
        arguments: dict[str, Any],
        map_id: str,
    ) -> dict[str, Any]:
        """附加地图版本和平台解析后的目标，供边缘端独立复核。"""
        prepared = deepcopy(arguments)
        prepared["map_id"] = str(prepared.get("map_id") or map_id or MAP_ID)
        goal: dict[str, float] | None = None
        landmark_name: str | None = None

        if tool == "navigate_to":
            try:
                goal = {
                    "x": float(prepared["x"]),
                    "y": float(prepared["y"]),
                    "yaw": float(prepared.get("yaw", 0.0)),
                }
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("导航目标需要有效的 x、y 坐标") from exc
        elif tool == "return_home":
            landmark_name, goal = "充电站", deepcopy(LANDMARKS["充电站"])
        elif tool in {"navigate_to_landmark", "run_inspection_mission"}:
            query = str(prepared.get("landmark") or prepared.get("zone") or "").strip()
            matched = self.resolve_landmark(query)
            if not matched and len(query) == 1 and query.upper() in {"A", "B"}:
                matched = self.resolve_landmark(f"{query.upper()}标志物")
            if not matched:
                raise ValueError(f"未找到标志物或巡检区域：{query or '未提供'}")
            landmark_name, goal = matched[0], deepcopy(matched[1])

        if goal is not None:
            prepared["resolved_goal"] = goal
        if landmark_name:
            prepared["landmark_id"] = landmark_name
        if tool == "run_inspection_mission":
            prepared.setdefault("zone", landmark_name or prepared.get("zone"))
            prepared.setdefault("object", "environment")
            prepared.setdefault("approach_distance", 0.5)
            prepared.setdefault("capture", True)
            prepared.setdefault("return_home", True)
        return prepared

    @staticmethod
    def _build_plan(tool: str, arguments: dict[str, Any], title: str) -> list[dict[str, Any]]:
        """生成面向监控和审计的可读步骤；实际动作仍由边缘执行器负责。"""
        if tool == "run_inspection_mission":
            steps = [
                {"step": 1, "skill": "validate_state", "label": "检查连接、定位、急停和地图版本", "status": "COMPLETED"},
                {"step": 2, "skill": "navigate_to", "label": "导航至巡检区域", "status": "RUNNING", "arguments": arguments.get("resolved_goal", {})},
                {"step": 3, "skill": "rotate_scan", "label": "旋转扫描并建立语义地标", "status": "PENDING"},
            ]
            if arguments.get("object") and arguments.get("object") != "environment":
                steps.append({"step": 4, "skill": "approach", "label": "靠近已确认目标", "status": "PENDING", "arguments": {"object": arguments.get("object"), "distance": arguments.get("approach_distance", 0.5)}})
            if arguments.get("capture", True):
                steps.append({"step": len(steps) + 1, "skill": "capture_report", "label": "拍照并生成结构化巡检报告", "status": "PENDING"})
            if arguments.get("return_home", True):
                steps.append({"step": len(steps) + 1, "skill": "return_home", "label": "返回安全起点", "status": "PENDING"})
            steps.append({"step": len(steps) + 1, "skill": "write_evidence", "label": "保存感知和执行证据", "status": "PENDING"})
            return steps
        skill_label = {
            "start_exploration": "启动前沿探索",
            "navigate_to": "执行坐标导航",
            "navigate_to_landmark": "解析标志物并导航",
            "return_home": "返回安全起点",
            "run_inspection_mission": "执行原子巡检任务",
        }.get(tool, title)
        return [
            {"step": 1, "skill": "validate_state", "label": "检查连接、定位与急停", "status": "COMPLETED"},
            {"step": 2, "skill": tool, "label": skill_label, "status": "RUNNING", "arguments": arguments},
            {"step": 3, "skill": "verify_result", "label": "验证到达与停止状态", "status": "PENDING"},
            {"step": 4, "skill": "write_evidence", "label": "写入审计证据", "status": "PENDING"},
        ]

    async def _forward_to_gateway(
        self,
        robot_id: str,
        tool: str,
        arguments: dict[str, Any],
        mission_id: str | None = None,
    ) -> bool:
        """经当前设备会话发送带唯一 ID 和有效期的协议 2.1 命令。"""
        if self.robots.get(robot_id, {}).get("simulated"):
            return True
        websocket = self.gateway_connections.get(robot_id)
        if websocket:
            command_id = f"cmd-{uuid.uuid4().hex[:12]}"
            payload = {
                "type": "command",
                "protocol_version": "2.1",
                "command_id": command_id,
                "mission_id": mission_id,
                "tool": tool,
                "arguments": arguments,
                "issued_at": utc_now(),
                "ttl_ms": 2000,
            }
            # 回执必须与这里记录的 robot_id/mission_id 对应，防止串车或过期结果污染任务。
            self.pending_commands[command_id] = {
                "robot_id": robot_id,
                "mission_id": mission_id,
                "tool": tool,
                "issued_at": payload["issued_at"],
            }
            try:
                await websocket.send_json(payload)
            except Exception:
                self.pending_commands.pop(command_id, None)
                return False
            return True
        return False

    def _finish_active_task(self, robot_id: str, status: str, detail: str) -> None:
        """结束机器人当前任务，并同步步骤状态、结果摘要和证据账本。"""
        task_id = self.active_tasks.pop(robot_id, None)
        if task_id:
            progress = 100.0 if status == "COMPLETED" else 0.0
            task = self.store.get_task(task_id)
            plan = deepcopy(task.get("plan", [])) if task else []
            for step in plan:
                if status == "COMPLETED":
                    step["status"] = "COMPLETED"
                elif step.get("status") == "RUNNING":
                    step["status"] = status
            self.store.update_task(
                task_id,
                status,
                progress,
                detail,
                plan=plan,
                result={"status": status, "detail": detail, "finished_at": utc_now()},
            )
            self.ledger.append(
                robot_id,
                "mission",
                "MISSION_FINISHED",
                detail,
                "ok" if status == "COMPLETED" else "warn",
                mission_id=task_id,
                data={"status": status},
            )

    def update_safety_policy(self, robot_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        robot = self.robots.get(robot_id)
        if not robot:
            raise ValueError("机器人不存在")
        safety = robot["state"]["safety"]
        if "speed_limit" in payload:
            safety["speed_limit"] = round(float(payload["speed_limit"]), 2)
        if "fence_enabled" in payload:
            safety["fence_enabled"] = bool(payload["fence_enabled"])
        self._persist(robot_id)
        self.store.add_event(robot_id, "warning", "SAFETY_POLICY_UPDATED", "本地安全策略已更新。")
        self.ledger.append(
            robot_id,
            "safety",
            "POLICY_UPDATED",
            "操作员更新本地速度或围栏策略",
            "warn",
            data=deepcopy(safety),
        )
        return deepcopy(safety)

    async def run_simulation(self) -> None:
        """以一秒为周期推进所有在线数字孪生，模拟遥测与任务状态变化。"""
        while True:
            await asyncio.sleep(1.0)
            self._tick += 1
            for robot_id, robot in list(self.robots.items()):
                if not robot["simulated"] or not robot["state"].get("connected"):
                    continue
                self._update_simulated_robot(robot_id)

    def _update_simulated_robot(self, robot_id: str) -> None:
        """推进单台数字孪生；该运动学仅用于 Web 联调，不代表真实控制算法。"""
        robot = self.robots[robot_id]
        state = robot["state"]
        pose = state["pose"]
        system_state = state["system_state"]

        state["latency_ms"] = int(20 + 7 * abs(math.sin(self._tick / 7 + len(robot_id))))
        sample_time = utc_now()
        state["last_seen"] = sample_time
        state["last_telemetry_at"] = sample_time

        if system_state == "EXPLORATION":
            state["velocity"] = {"linear": 0.18, "angular": round(0.18 * math.sin(self._tick / 5), 2)}
            pose["yaw"] += state["velocity"]["angular"]
            pose["x"] += math.cos(pose["yaw"]) * state["velocity"]["linear"]
            pose["y"] += math.sin(pose["yaw"]) * state["velocity"]["linear"]
            state["map_coverage"] = min(92.0, state["map_coverage"] + 0.28)
            state["frontiers"] = max(0, int((92.0 - state["map_coverage"]) / 3.2))
            task_id = self.active_tasks.get(robot_id)
            if task_id:
                progress = min(99.0, state["map_coverage"] / 92.0 * 100)
                self.store.update_task(task_id, "RUNNING", progress, "正在发现并导航至前沿区域")
            if state["map_coverage"] >= 92.0:
                state.update({"system_state": "FINISH", "mission": "探索完成"})
                state["velocity"] = {"linear": 0.0, "angular": 0.0}
                self._finish_active_task(robot_id, "COMPLETED", "地图覆盖率达到 92%")
                self.store.add_event(robot_id, "success", "MISSION_COMPLETED", "探索完成，地图覆盖率达到目标。")

        elif system_state == "INSPECTION":
            inspection = state.get("inspection") or {}
            phase = inspection.get("phase", "NAVIGATE")
            if phase in {"NAVIGATE", "RETURN"} and state.get("goal"):
                goal = state["goal"]
                dx, dy = goal["x"] - pose["x"], goal["y"] - pose["y"]
                distance = math.hypot(dx, dy)
                if distance <= 0.16:
                    pose.update({"x": goal["x"], "y": goal["y"], "yaw": goal.get("yaw", pose["yaw"])})
                    state["velocity"] = {"linear": 0.0, "angular": 0.0}
                    if phase == "NAVIGATE":
                        inspection.update({"phase": "SCAN", "scan_started_tick": self._tick})
                        state.update({"mission": "旋转扫描并复核目标", "goal": None})
                        task_id = self.active_tasks.get(robot_id)
                        if task_id:
                            self.store.update_task(task_id, "RUNNING", 45, "已到达巡检区域，正在扫描")
                    else:
                        self._complete_simulated_inspection(robot_id)
                else:
                    step = min(0.18, distance)
                    pose["yaw"] = math.atan2(dy, dx)
                    pose["x"] += dx / distance * step
                    pose["y"] += dy / distance * step
                    state["velocity"] = {"linear": round(step, 2), "angular": 0.0}
                    task_id = self.active_tasks.get(robot_id)
                    if task_id:
                        base, span = (0.0, 40.0) if phase == "NAVIGATE" else (72.0, 27.0)
                        progress = base + span * max(0.0, 1 - distance / max(float(goal.get("initial_distance", distance)), 0.01))
                        self.store.update_task(task_id, "RUNNING", progress, "正在导航至巡检区域" if phase == "NAVIGATE" else "巡检完成，正在返航")
            elif phase == "SCAN":
                state["velocity"] = {"linear": 0.0, "angular": 0.35}
                if self._tick - int(inspection.get("scan_started_tick") or self._tick) >= 3:
                    args = inspection.get("arguments") or {}
                    landmark_id = str(args.get("landmark_id") or args.get("zone") or "inspection_target")
                    state.setdefault("landmarks", {})[landmark_id] = {
                        "x": round(pose["x"], 3), "y": round(pose["y"], 3),
                        "label": str(args.get("object") or "environment"), "confidence": 0.92,
                    }
                    state["latest_report"] = {
                        "summary": f"{landmark_id} 巡检完成",
                        "objects": [{"name": str(args.get("object") or "environment"), "confirmed": True}],
                        "source": "digital-twin",
                    }
                    state["velocity"] = {"linear": 0.0, "angular": 0.0}
                    if args.get("return_home", True):
                        home = deepcopy(LANDMARKS["充电站"])
                        home["initial_distance"] = max(0.01, math.hypot(home["x"] - pose["x"], home["y"] - pose["y"]))
                        inspection["phase"] = "RETURN"
                        state.update({"mission": "巡检完成，返回充电站", "goal": home})
                        task_id = self.active_tasks.get(robot_id)
                        if task_id:
                            self.store.update_task(task_id, "RUNNING", 72, "感知报告已生成，正在返航")
                    else:
                        self._complete_simulated_inspection(robot_id)

        elif system_state == "NAVIGATION" and state.get("goal"):
            goal = state["goal"]
            dx, dy = goal["x"] - pose["x"], goal["y"] - pose["y"]
            distance = math.hypot(dx, dy)
            if distance <= 0.16:
                pose.update({"x": goal["x"], "y": goal["y"], "yaw": goal.get("yaw", pose["yaw"])})
                state.update({"system_state": "IDLE", "mission": "目标已到达", "goal": None})
                state["velocity"] = {"linear": 0.0, "angular": 0.0}
                self._finish_active_task(robot_id, "COMPLETED", "Nav2 报告目标到达")
                self.store.add_event(robot_id, "success", "NAVIGATION_SUCCEEDED", "机器人已到达导航目标。")
            else:
                step = min(0.22, distance)
                pose["yaw"] = math.atan2(dy, dx)
                pose["x"] += dx / distance * step
                pose["y"] += dy / distance * step
                state["velocity"] = {"linear": round(step, 2), "angular": 0.0}
                progress = (1 - distance / goal["initial_distance"]) * 100
                task_id = self.active_tasks.get(robot_id)
                if task_id:
                    self.store.update_task(task_id, "RUNNING", max(0.0, progress), "本地 Nav2 正在执行路径")

        else:
            state["velocity"] = {"linear": 0.0, "angular": 0.0}

        if system_state in {"EXPLORATION", "NAVIGATION", "INSPECTION"}:
            state["battery"] = max(0.0, state["battery"] - 0.03)
            path = self.paths.setdefault(robot_id, [])
            path.append({"x": round(pose["x"], 3), "y": round(pose["y"], 3)})
            if len(path) > 300:
                del path[:-300]

        # 必须在本帧位姿推进后计算，避免地图上的车和距离指标相差一个仿真周期。
        state["nearest_obstacle"] = nearest_obstacle_distance(pose, state["obstacles"])
        self._persist(robot_id)

    def _complete_simulated_inspection(self, robot_id: str) -> None:
        state = self.robots[robot_id]["state"]
        task_id = self.active_tasks.get(robot_id)
        report = deepcopy(state.get("latest_report") or {"summary": "巡检完成", "objects": []})
        state.update({"system_state": "IDLE", "mission": "巡检完成", "goal": None})
        state["velocity"] = {"linear": 0.0, "angular": 0.0}
        self._finish_active_task(robot_id, "COMPLETED", str(report.get("summary", "巡检任务完成")))
        if task_id:
            task = self.store.get_task(task_id)
            self.store.update_task(
                task_id,
                "COMPLETED",
                100,
                str(report.get("summary", "巡检任务完成")),
                plan=task.get("plan", []) if task else [],
                result={"status": "SUCCEEDED", "detail": report.get("summary"), "report": report},
            )
        self.store.add_event(robot_id, "success", "INSPECTION_SUCCEEDED", str(report.get("summary", "巡检任务完成")))
        self.ledger.append(robot_id, "mission", "INSPECTION_REPORT", str(report.get("summary", "巡检任务完成")), "ok", mission_id=task_id, data=report)

    async def attach_gateway(self, robot_id: str, websocket: WebSocket) -> None:
        """登记最新 Gateway 会话；同一 robot_id 的新连接会替换旧连接。"""
        self.gateway_connections[robot_id] = websocket
        if robot_id in self.robots:
            state = self.robots[robot_id]["state"]
            state.update({"connected": True, "connection": "ONLINE", "last_seen": utc_now()})
            state["safety"]["heartbeat_age_ms"] = 0
            self._persist(robot_id)
        self.ledger.append(robot_id, "gateway", "SESSION_OPEN", "Robot Gateway 会话已建立", "ok")

    def detach_gateway(self, robot_id: str, websocket: WebSocket | None = None) -> None:
        """仅清理指定的当前会话，并把真实车置为安全离线状态。"""
        current = self.gateway_connections.get(robot_id)
        # 旧连接的 finally 可能晚于新连接执行，身份检查可避免误删刚建立的新会话。
        if websocket is not None and current is not websocket:
            return
        self.gateway_connections.pop(robot_id, None)
        for command_id, pending in list(self.pending_commands.items()):
            if pending.get("robot_id") == robot_id:
                self.pending_commands.pop(command_id, None)
        if robot_id in self.robots and not self.robots[robot_id]["simulated"]:
            state = self.robots[robot_id]["state"]
            state.update({"connected": False, "connection": "OFFLINE", "system_state": "OFFLINE"})
            state["velocity"] = {"linear": 0.0, "angular": 0.0}
            state["safety"].update({"gate_state": "LOCKED", "heartbeat_age_ms": 9999})
            for layer in ("stem", "edge"):
                state.get("layers", {}).get(layer, {})["status"] = "OFFLINE"
            self._persist(robot_id)
            self.store.add_event(robot_id, "warning", "ROBOT_DISCONNECTED", "Robot Gateway 连接已断开。")
            self._finish_active_task(robot_id, "INTERRUPTED", "Robot Gateway 连接中断")
        self.ledger.append(robot_id, "gateway", "SESSION_CLOSED", "Robot Gateway 会话已断开", "warn")

    def ingest_gateway_message(self, robot_id: str, message: dict[str, Any]) -> dict[str, Any]:
        """合并一条车端协议消息，并推进注册、遥测或任务回执状态机。

        ``hello`` 可注册新车；``telemetry`` 只允许覆盖白名单状态字段；
        ``command_result`` 必须匹配待确认命令与任务归属。所有成功合并都会持久化快照。
        """
        message_type = message.get("type")
        if message_type == "hello":
            if robot_id not in self.robots:
                state = {
                    "connected": True,
                    "connection": "ONLINE",
                    "system_state": "IDLE",
                    "mode": "AUTONOMOUS",
                    "battery": 100.0,
                    "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                    "velocity": {"linear": 0.0, "angular": 0.0},
                    "nearest_obstacle": None,
                    "obstacles": [],
                    "obstacle_source": "unavailable",
                    "map_coverage": 0.0,
                    "frontiers": 0,
                    "latency_ms": 0,
                    "mission": "等待任务",
                    "goal": None,
                    "health": {"localization": "UNKNOWN", "navigation": "UNKNOWN", "sensors": "UNKNOWN"},
                    "safety": {
                        "estop_latched": bool(message.get("estop_latched", False)),
                        "gate_state": "ARMED",
                        "heartbeat_age_ms": 0,
                        "speed_limit": 0.25,
                        "fence_enabled": True,
                        "control_owner": "local-platform",
                    },
                    "layers": {
                        "stem": {"name": "ESP32-S3 脑干", "status": "UNKNOWN", "detail": "等待遥测"},
                        "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "Gateway 已连接"},
                        "cloud": {"name": "云端大脑", "status": "FALLBACK", "detail": "本地规划可用"},
                    },
                    "hardware": message.get("hardware", {"controller": "ESP32-S3", "edge": "Raspberry Pi 5 8GB", "firmware": "unknown"}),
                    "network": message.get("network", {"transport": "WiFi", "protocol": "WSS", "rssi": None}),
                    "protocol_version": message.get("protocol_version", "1.0"),
                    "map_id": message.get("map_id", MAP_ID),
                    "landmarks": deepcopy(message.get("landmarks") or LANDMARKS),
                    "diagnostics": message.get("diagnostics", {}),
                    "latest_report": None,
                    "boot_id": message.get("boot_id"),
                    "last_seen": utc_now(),
                    # hello 只证明 Gateway 已连通，不能冒充速度/电量等完整遥测。
                    "last_telemetry_at": None,
                }
                self.robots[robot_id] = {
                    "id": robot_id,
                    "name": message.get("name", robot_id),
                    "robot_type": message.get("robot_type", "unknown"),
                    "state": state,
                    "capabilities": message.get("capabilities", ["telemetry"]),
                    "simulated": False,
                    "updated_at": utc_now(),
                }
                self.paths[robot_id] = []
                self.store.add_event(robot_id, "info", "ROBOT_REGISTERED", "新机器人已通过 Gateway 注册。")
                self.ledger.append(robot_id, "gateway", "ROBOT_REGISTERED", "真实机器人完成能力注册", "ok", data=message)
            else:
                robot = self.robots[robot_id]
                robot["name"] = message.get("name", robot["name"])
                robot["robot_type"] = message.get("robot_type", robot["robot_type"])
                robot["capabilities"] = message.get("capabilities", robot["capabilities"])
                state = robot["state"]
                state.update({
                    "connected": True,
                    "connection": "ONLINE",
                    "system_state": "IDLE" if state.get("system_state") == "OFFLINE" else state.get("system_state", "IDLE"),
                    "last_seen": utc_now(),
                    "protocol_version": message.get("protocol_version", state.get("protocol_version", "1.0")),
                    "map_id": message.get("map_id", state.get("map_id", MAP_ID)),
                    "boot_id": message.get("boot_id", state.get("boot_id")),
                })
                state["safety"]["heartbeat_age_ms"] = 0
                # 重连握手不能证明旧实体仍然有效，尤其新会话可能使用另一张地图。
                state.update({"obstacles": [], "obstacle_source": "unavailable"})
        elif message_type == "telemetry" and robot_id in self.robots:
            # 明确白名单，防止设备消息覆盖 id、capabilities、simulated 等平台元数据。
            allowed = {
                "system_state",
                "mode",
                "battery",
                "pose",
                "velocity",
                "nearest_obstacle",
                "map_coverage",
                "frontiers",
                "latency_ms",
                "mission",
                "goal",
                "health",
                "safety",
                "layers",
                "hardware",
                "network",
                "map_id",
                "landmarks",
                "diagnostics",
                "latest_report",
            }
            state = self.robots[robot_id]["state"]
            for key in allowed:
                if key in message:
                    state[key] = message[key]
            # 实体采用完整帧语义，省略/非数组表示本帧不可用，[] 则是明确的空观测。
            # 来源仅供 UI 说明，不能改变 simulated 身份或绕过安全门。最近激光距离
            # 仍使用设备自己的 nearest_obstacle，不能用不完整的感知实体覆盖它。
            has_obstacles = isinstance(message.get("obstacles"), list)
            state["obstacles"] = normalize_obstacles(message.get("obstacles"))
            state["obstacle_source"] = (
                "simulation" if message.get("obstacle_source") == "simulation" else "telemetry"
            ) if has_obstacles else "unavailable"
            sample_time = utc_now()
            state.update({
                "connected": True,
                "connection": "ONLINE",
                "last_seen": sample_time,
                "last_telemetry_at": sample_time,
            })
            pose = state.get("pose")
            if isinstance(pose, dict) and "x" in pose and "y" in pose:
                self.paths.setdefault(robot_id, []).append({"x": pose["x"], "y": pose["y"]})
                self.paths[robot_id] = self.paths[robot_id][-300:]
        elif message_type == "heartbeat" and robot_id in self.robots:
            state = self.robots[robot_id]["state"]
            # 心跳只更新链路活性；保留 last_telemetry_at 才能识别“连接在线但
            # 传感器遥测循环卡死”的半故障状态。
            state.update({"connected": True, "connection": "ONLINE", "last_seen": utc_now()})
            state["safety"]["heartbeat_age_ms"] = 0
        elif message_type == "landmark" and robot_id in self.robots:
            landmark = message.get("landmark") if isinstance(message.get("landmark"), dict) else message
            landmark_id = str(landmark.get("id") or landmark.get("name") or "").strip()
            if landmark_id:
                self.robots[robot_id]["state"].setdefault("landmarks", {})[landmark_id] = {
                    key: landmark[key]
                    for key in ("x", "y", "yaw", "label", "class", "confidence")
                    if key in landmark
                }
                self.store.add_event(robot_id, "info", "LANDMARK_UPDATED", f"边缘端确认地标 {landmark_id}。")
                self.ledger.append(robot_id, "perception", "LANDMARK", f"确认地标 {landmark_id}", "ok", data=message)
        elif message_type == "diagnostic" and robot_id in self.robots:
            state = self.robots[robot_id]["state"]
            state["diagnostics"] = deepcopy(message.get("checks") or message.get("diagnostics") or {})
            if isinstance(message.get("health"), dict):
                state["health"].update(message["health"])
            self.ledger.append(robot_id, "edge", "DIAGNOSTIC", str(message.get("summary", "边缘诊断已更新")), str(message.get("status", "info")), data=message)
        elif message_type == "evidence_event" and robot_id in self.robots:
            mission_id = str(message.get("mission_id")) if message.get("mission_id") else None
            detail = str(message.get("message") or message.get("detail") or "边缘执行证据")
            self.ledger.append(
                robot_id,
                str(message.get("layer", "edge")),
                str(message.get("kind", "EDGE_EVENT")),
                detail,
                str(message.get("status", "info")),
                mission_id=mission_id,
                data=message.get("data") if isinstance(message.get("data"), dict) else message,
            )
            self.store.add_event(robot_id, str(message.get("severity", "info")), str(message.get("kind", "EDGE_EVENT")), detail)
        elif message_type == "command_result" and robot_id in self.robots:
            mission_id = message.get("mission_id")
            command_id = str(message.get("command_id") or "")
            pending = self.pending_commands.get(command_id) if command_id else None
            # 已知 command_id 的回执必须同时匹配机器人和任务；异常回执只记证据，不改状态。
            if pending and (pending.get("robot_id") != robot_id or pending.get("mission_id") != mission_id):
                self.ledger.append(
                    robot_id, "executor", "COMMAND_RESULT_REJECTED",
                    "回执与已下发命令不匹配", "blocked",
                    mission_id=str(mission_id) if mission_id else None, data=message,
                )
                return self._public_robot(robot_id)
            lifecycle = str(message.get("status", "UNKNOWN")).upper()
            status_map = {
                "ACCEPTED": "RUNNING",
                "STARTED": "RUNNING",
                "SUCCEEDED": "COMPLETED",
                "FAILED": "FAILED",
                "REJECTED": "REJECTED",
                "CANCELLED": "CANCELLED",
                "INTERRUPTED": "INTERRUPTED",
                "STOPPED": "STOPPED",
            }
            task = self.store.get_task(str(mission_id)) if mission_id else None
            if task and task.get("robot_id") == robot_id:
                task_status = status_map.get(lifecycle, lifecycle)
                progress = 100.0 if task_status == "COMPLETED" else float(message.get("progress", 0))
                plan = deepcopy(task.get("plan", []))
                if task_status == "COMPLETED":
                    for step in plan:
                        step["status"] = "COMPLETED"
                elif task_status in {"FAILED", "REJECTED", "CANCELLED", "INTERRUPTED", "STOPPED"}:
                    for step in plan:
                        if step.get("status") == "RUNNING":
                            step["status"] = task_status
                self.store.update_task(
                    str(mission_id), task_status, progress,
                    str(message.get("detail", lifecycle)),
                    plan=plan,
                    result=message,
                )
                if task_status in {"COMPLETED", "FAILED", "REJECTED", "CANCELLED", "INTERRUPTED", "STOPPED"}:
                    self.active_tasks.pop(robot_id, None)
                if isinstance(message.get("report"), dict):
                    self.robots[robot_id]["state"]["latest_report"] = deepcopy(message["report"])
            elif task and task.get("robot_id") != robot_id:
                self.ledger.append(
                    robot_id, "executor", "COMMAND_RESULT_REJECTED",
                    "回执机器人与任务归属不一致", "blocked",
                    mission_id=str(mission_id), data=message,
                )
                return self._public_robot(robot_id)
            if lifecycle in {"SUCCEEDED", "FAILED", "REJECTED", "CANCELLED", "INTERRUPTED", "STOPPED"} and command_id:
                self.pending_commands.pop(command_id, None)
            self.ledger.append(
                robot_id, "executor", "COMMAND_RESULT",
                str(message.get("detail", lifecycle)),
                "ok" if lifecycle in {"ACCEPTED", "STARTED", "SUCCEEDED"} else "warn",
                mission_id=str(mission_id) if mission_id else None,
                data=message,
            )
        if robot_id in self.robots:
            self._persist(robot_id)
            return self._public_robot(robot_id)
        raise ValueError("Gateway hello 消息无效")
