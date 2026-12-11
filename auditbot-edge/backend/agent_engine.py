"""自然语言 Agent 层：把用户意图收敛为少量、可审计的任务级工具调用。

云端 LLM 只参与意图理解和工具选择，不能生成电机 PWM 或连续速度。所有运动工具在
执行前仍由 ``RobotManager`` 和 ``SafetyGate`` 使用真实遥测做确定性复核；未配置模型
或模型调用失败时，本地规则路由器提供可离线运行的核心能力。
"""

from __future__ import annotations

import asyncio
import json
import re
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from typing import Any

from .robot_manager import RobotManager
from .safety_gate import MOTION_TOOLS, SafetyViolation
from .store import Store


TOOL_DEFINITIONS = [
    {
        "type": "function",
        "function": {
            "name": "get_robot_state",
            "description": "读取机器人当前状态、位置、电量和任务",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "start_exploration",
            "description": "开始自主探索与建图",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "navigate_to",
            "description": "导航到地图坐标",
            "parameters": {
                "type": "object",
                "properties": {
                    "x": {"type": "number"},
                    "y": {"type": "number"},
                    "yaw": {"type": "number"},
                },
                "required": ["x", "y"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "navigate_to_landmark",
            "description": "导航到已登记的语义标志物，可用名称：A标志物、充电站、出口、巡检点B",
            "parameters": {
                "type": "object",
                "properties": {"landmark": {"type": "string"}},
                "required": ["landmark"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "run_inspection_mission",
            "description": "执行一个原子巡检任务：前往区域、旋转扫描、可选靠近目标、拍照汇报并返航",
            "parameters": {
                "type": "object",
                "properties": {
                    "zone": {"type": "string", "description": "A标志物、巡检点B、出口等已登记区域"},
                    "object": {"type": "string", "description": "需要检查的物体或 environment"},
                    "approach_distance": {"type": "number", "minimum": 0.3, "maximum": 1.0},
                    "capture": {"type": "boolean"},
                    "return_home": {"type": "boolean"},
                },
                "required": ["zone"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "return_home",
            "description": "返回充电站或起点",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "stop_robot",
            "description": "立即安全停止机器人",
            "parameters": {"type": "object", "properties": {}},
        },
    },
]


class AgentEngine:
    """协调模型、离线规则路由与机器人任务工具的轻量 Agent 运行时。"""

    def __init__(self, store: Store, robot_manager: RobotManager):
        self.store = store
        self.robot_manager = robot_manager
        self.config: dict[str, Any] = {
            "provider": "OpenAI compatible",
            "base_url": "https://api.openai.com/v1",
            "model": "",
            "api_key": "",
        }

    def status(self) -> dict[str, Any]:
        """返回可公开给前端的配置摘要，始终不返回 API Key 本身。"""
        return {
            "configured": bool(self.config["api_key"] and self.config["model"]),
            "provider": self.config["provider"],
            "base_url": self.config["base_url"],
            "model": self.config["model"],
            "key_present": bool(self.config["api_key"]),
            "fallback": "local-rule-router",
        }

    def configure(self, payload: dict[str, Any]) -> dict[str, Any]:
        """更新内存中的 OpenAI 兼容接口配置，并拒绝非 HTTP(S) 地址。"""
        if "base_url" in payload:
            base_url = str(payload["base_url"]).strip()
            parsed = urllib.parse.urlparse(base_url)
            if parsed.scheme not in {"http", "https"} or not parsed.hostname:
                raise ValueError("API Base URL 必须是有效的 HTTP/HTTPS 地址")
        for key in ("provider", "base_url", "model"):
            if key in payload:
                self.config[key] = str(payload[key]).strip()
        if payload.get("api_key"):
            self.config["api_key"] = str(payload["api_key"]).strip()
        return self.status()

    def diagnose(self, robot_id: str, agent_id: str = "ops-agent") -> dict[str, Any]:
        """基于已接收遥测生成确定性只读诊断，不调用模型也不触发运动。"""
        agent = self.store.get_agent(agent_id)
        if not agent or not agent["enabled"]:
            raise ValueError("Agent 不存在或未启用")
        robot = self.robot_manager.get_robot(robot_id)
        if not robot:
            raise ValueError("机器人不存在")

        state = robot.get("state", {})
        health = state.get("health", {})
        safety = state.get("safety", {})
        layers = state.get("layers", {})

        try:
            last_seen = datetime.fromisoformat(str(state.get("last_seen", "")))
            if last_seen.tzinfo is None:
                last_seen = last_seen.replace(tzinfo=timezone.utc)
            telemetry_age_s = max(0.0, (datetime.now(timezone.utc) - last_seen).total_seconds())
        except (TypeError, ValueError):
            telemetry_age_s = float("inf")

        def healthy(value: Any) -> bool:
            return str(value or "").upper() in {"GOOD", "READY", "OK", "ONLINE", "ARMED", "ACTIVE"}

        battery = float(state.get("battery", 0) or 0)
        obstacle_value = state.get("nearest_obstacle")
        try:
            obstacle = float(obstacle_value)
        except (TypeError, ValueError):
            obstacle = float("inf")

        checks = [
            {
                "id": "connection", "label": "设备连接",
                "passed": bool(state.get("connected")) and telemetry_age_s <= 3,
                "value": "在线" if bool(state.get("connected")) and telemetry_age_s <= 3 else "离线或遥测过期",
                "severity": "critical",
            },
            {
                "id": "localization", "label": "定位",
                "passed": healthy(health.get("localization")),
                "value": str(health.get("localization", "UNKNOWN")), "severity": "critical",
            },
            {
                "id": "navigation", "label": "导航",
                "passed": healthy(health.get("navigation")),
                "value": str(health.get("navigation", "UNKNOWN")), "severity": "warning",
            },
            {
                "id": "sensors", "label": "传感器",
                "passed": healthy(health.get("sensors")),
                "value": str(health.get("sensors", "UNKNOWN")), "severity": "warning",
            },
            {
                "id": "safety", "label": "安全门",
                "passed": not bool(safety.get("estop_latched")) and healthy(safety.get("gate_state")),
                "value": "急停锁存" if safety.get("estop_latched") else str(safety.get("gate_state", "UNKNOWN")),
                "severity": "critical",
            },
            {
                "id": "stem", "label": "ESP32-S3",
                "passed": healthy(layers.get("stem", {}).get("status")),
                "value": str(layers.get("stem", {}).get("status", "UNKNOWN")), "severity": "critical",
            },
            {
                "id": "battery", "label": "电池",
                "passed": battery >= 15, "value": f"{battery:.1f}%", "severity": "warning",
            },
            {
                "id": "obstacle", "label": "障碍距离",
                "passed": obstacle >= 0.35,
                "value": "未知" if obstacle == float("inf") else f"{obstacle:.2f} m", "severity": "warning",
            },
        ]
        failed = [item for item in checks if not item["passed"]]
        level = "critical" if any(item["severity"] == "critical" for item in failed) else "warning" if failed else "ok"
        summary = {
            "ok": "状态正常，可以提交任务。",
            "warning": "小车可以通信，但存在需要关注的状态。",
            "critical": "检测到关键异常，运动任务应保持锁定。",
        }[level]
        recommendations: list[str] = []
        recommendation_map = {
            "connection": "检查树莓派 Gateway 与 WiFi",
            "localization": "重新定位并检查 map→odom TF",
            "navigation": "确认 Nav2 已进入 ACTIVE",
            "sensors": "检查雷达、相机和 IMU",
            "safety": "确认现场安全后人工复位急停",
            "stem": "检查 ESP32-S3 串口与硬件看门狗",
            "battery": "先返回充电站或更换电池",
            "obstacle": "清理近距离障碍后再执行任务",
        }
        for item in failed:
            recommendation = recommendation_map.get(item["id"])
            if recommendation:
                recommendations.append(recommendation)

        pose = state.get("pose", {})
        return {
            "robot_id": robot_id,
            "robot_name": robot.get("name", robot_id),
            "agent_id": agent_id,
            "agent_name": agent.get("name", agent_id),
            "level": level,
            "summary": summary,
            "checks": checks,
            "recommendations": recommendations,
            "facts": {
                "pose": pose,
                "battery": battery,
                "nearest_obstacle": None if obstacle == float("inf") else obstacle,
                "system_state": state.get("system_state"),
                "telemetry_age_s": None if telemetry_age_s == float("inf") else round(telemetry_age_s, 3),
            },
            "checked_at": datetime.now(timezone.utc).isoformat(),
            "source": "deterministic-edge-diagnosis",
        }

    async def chat(self, message: str, robot_id: str, agent_id: str) -> dict[str, Any]:
        """选择云端模型或本地规则路由，并在云端故障时保留可用的控制路径。"""
        agent = self.store.get_agent(agent_id)
        if not agent or not agent["enabled"]:
            raise ValueError("Agent 不存在或未启用")
        robot = self.robot_manager.get_robot(robot_id)
        if not robot:
            raise ValueError("机器人不存在")

        if self.status()["configured"]:
            try:
                return await self._chat_with_llm(message, robot_id, agent)
            except SafetyViolation:
                raise
            except ValueError:
                raise
            except Exception as exc:
                # 网络、供应商协议等非业务异常可降级；安全拒绝和参数错误必须原样返回。
                fallback = await self._local_router(message, robot_id, agent_id)
                fallback["notice"] = f"云端模型调用失败，已切换本地路由：{exc}"
                return fallback
        return await self._local_router(message, robot_id, agent_id)

    async def _chat_with_llm(
        self, message: str, robot_id: str, agent: dict[str, Any]
    ) -> dict[str, Any]:
        """调用兼容 Chat Completions 的模型，并执行经白名单及安全门验证的工具。"""
        robot = self.robot_manager.get_robot(robot_id)
        state = robot["state"] if robot else {}
        state_summary = json.dumps(
            {
                "id": robot_id,
                "system_state": state.get("system_state"),
                "battery": state.get("battery"),
                "pose": state.get("pose"),
                "health": state.get("health"),
                "safety": state.get("safety"),
                "capabilities": robot.get("capabilities", []) if robot else [],
            },
            ensure_ascii=False,
        )
        payload = {
            "model": self.config["model"],
            "messages": [
                {
                    "role": "system",
                    "content": (
                        agent["prompt"]
                        + "\n你只能调用提供的工具，不得生成速度指令。停止指令优先执行。"
                        + f"\n当前机器人状态：{state_summary}"
                    ),
                },
                {"role": "user", "content": message},
            ],
            "tools": TOOL_DEFINITIONS,
            "tool_choice": "auto",
            "temperature": 0,
        }
        response = await asyncio.to_thread(self._post_chat_completion, payload)
        choice = response["choices"][0]["message"]
        tool_calls = choice.get("tool_calls") or []
        prepared: list[dict[str, Any]] = []
        for tool_call in tool_calls:
            function = tool_call.get("function", {})
            name = function.get("name", "")
            if name not in agent["tools"]:
                raise ValueError(f"Agent 未授权使用工具：{name}")
            try:
                args = json.loads(function.get("arguments") or "{}")
            except json.JSONDecodeError:
                args = {}
            prepared.append({"tool": name, "arguments": args})

        # 单轮只允许一个运动技能，避免模型把多个目标作为并发动作提交给同一底盘。
        if sum(1 for action in prepared if action["tool"] in MOTION_TOOLS) > 1:
            raise ValueError("单次计划包含多个运动技能，已拒绝自动执行")
        robot_snapshot = self.robot_manager.get_robot(robot_id)
        # 先对整份计划做预检，再执行任何动作，防止执行到一半才发现后续工具不安全。
        for action in prepared:
            if action["tool"] not in {"get_robot_state", "stop_robot"}:
                self.robot_manager.safety_gate.require(
                    robot_snapshot or {}, action["tool"], action["arguments"]
                )

        executed: list[dict[str, Any]] = []
        for action in prepared:
            name, args = action["tool"], action["arguments"]
            result = await self.robot_manager.execute_tool(
                robot_id,
                name,
                args,
                agent["id"],
                context={"source": "cloud-llm", "request_text": message},
            )
            task = result.get("task") or {}
            executed.append({
                "tool": name,
                "arguments": args,
                "ok": result["ok"],
                "delivery": result.get("delivery"),
                "task_id": task.get("id"),
                "task_status": task.get("status"),
                "gate": result.get("gate"),
            })

        content = choice.get("content") or ""
        if executed and not content:
            content = self._tool_acknowledgement(executed)
        mission_id = next((item.get("task_id") for item in executed if item.get("task_id")), None)
        return {
            "reply": content,
            "actions": executed,
            "mission_id": mission_id,
            "source": "cloud-llm",
            "model": self.config["model"],
        }

    def _post_chat_completion(self, payload: dict[str, Any]) -> dict[str, Any]:
        """执行阻塞式 HTTP 请求；调用方通过 ``asyncio.to_thread`` 隔离事件循环。"""
        endpoint = self.config["base_url"].rstrip("/") + "/chat/completions"
        request = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Authorization": f"Bearer {self.config['api_key']}",
                "Content-Type": "application/json",
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(request, timeout=35) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")[:240]
            raise RuntimeError(f"LLM API {exc.code}: {detail}") from exc

    async def _local_router(self, message: str, robot_id: str, agent_id: str) -> dict[str, Any]:
        """用明确的中文关键词解析常见任务，作为离线和云端故障时的回退路由。"""
        text = message.strip().lower()
        action: dict[str, Any] | None = None

        if any(word in text for word in ("急停", "立即停止", "马上停止", "停止小车")):
            action = {"tool": "stop_robot", "arguments": {}}
        elif any(word in text for word in ("检测", "检查", "诊断", "自检")):
            diagnosis = self.diagnose(robot_id, agent_id)
            return {
                "reply": diagnosis["summary"],
                "actions": [],
                "diagnosis": diagnosis,
                "mission_id": None,
                "source": "deterministic-edge-diagnosis",
                "model": "本地状态诊断器",
            }
        elif any(word in text for word in ("开始探索", "自主探索", "开始建图", "探索场地")):
            action = {"tool": "start_exploration", "arguments": {}}
        elif any(word in text for word in ("巡查", "巡检", "扫描区域", "检查区域")):
            landmark = self.robot_manager.resolve_landmark(text)
            if landmark:
                object_aliases = {
                    "杯子": "cup", "瓶子": "bottle", "纸箱": "box",
                    "灭火器": "fire_extinguisher",
                }
                target = next((value for key, value in object_aliases.items() if key in text), "environment")
                distance_match = re.search(r"(0\.[3-9]|1(?:\.0)?)\s*(?:米|m)", text)
                action = {
                    "tool": "run_inspection_mission",
                    "arguments": {
                        "zone": landmark[0],
                        "object": target,
                        "approach_distance": float(distance_match.group(1)) if distance_match else 0.5,
                        "capture": any(word in text for word in ("拍照", "报告", "汇报", "存证")) or target != "environment",
                        "return_home": any(word in text for word in ("返回", "返航", "回起点", "回来")),
                    },
                }
        elif any(word in text for word in ("返回起点", "返航", "回充电站", "返回充电")):
            action = {"tool": "return_home", "arguments": {}}
        elif any(word in text for word in ("前往", "去", "导航到", "到达")):
            landmark = self.robot_manager.resolve_landmark(text)
            if landmark:
                action = {"tool": "navigate_to_landmark", "arguments": {"landmark": landmark[0]}}
            else:
                numbers = re.findall(r"-?\d+(?:\.\d+)?", text)
                if len(numbers) >= 2:
                    action = {
                        "tool": "navigate_to",
                        "arguments": {"x": float(numbers[0]), "y": float(numbers[1])},
                    }

        if action:
            agent = self.store.get_agent(agent_id)
            if not agent or action["tool"] not in agent.get("tools", []):
                raise ValueError(f"Agent 未授权使用工具：{action['tool']}")
            result = await self.robot_manager.execute_tool(
                robot_id,
                action["tool"],
                action["arguments"],
                agent_id,
                context={"source": "local-rule-router", "request_text": message},
            )
            task = result.get("task") or {}
            return {
                "reply": self._tool_acknowledgement([action]),
                "actions": [{
                    **action,
                    "ok": result["ok"],
                    "delivery": result.get("delivery"),
                    "task_id": task.get("id"),
                    "task_status": task.get("status"),
                    "gate": result.get("gate"),
                }],
                "mission_id": task.get("id"),
                "source": "local-rule-router",
                "model": "离线规则引擎",
            }

        robot = self.robot_manager.get_robot(robot_id)
        if any(word in text for word in ("状态", "在哪", "位置", "电量", "怎么样", "进度")):
            state = robot["state"]  # type: ignore[index]
            pose = state["pose"]
            reply = (
                f"{robot['name']} 当前处于 {state['system_state']}，位置 "
                f"({pose['x']:.2f}, {pose['y']:.2f})，电量 {state['battery']:.1f}%，"
                f"地图覆盖率 {state['map_coverage']:.1f}%，最近障碍 {state['nearest_obstacle']} 米。"
            )
        else:
            reply = (
                "我可以查询状态、执行区域巡检、开始探索、前往 A 标志物/出口/巡检点B、返回充电站或安全停止。"
                "配置云端模型后，我还能理解更复杂的组合任务。"
            )
        return {
            "reply": reply,
            "actions": [],
            "mission_id": None,
            "source": "local-rule-router",
            "model": "离线规则引擎",
        }

    @staticmethod
    def _tool_acknowledgement(actions: list[dict[str, Any]]) -> str:
        names = {
            "stop_robot": "已下发安全停止指令。",
            "start_exploration": "已启动自主探索与建图任务。",
            "return_home": "已规划返回充电站。",
            "navigate_to": "导航目标已通过校验并下发。",
            "navigate_to_landmark": "已解析标志物并下发导航目标。",
            "run_inspection_mission": "巡检计划已通过校验并作为一个原子任务下发。",
            "get_robot_state": "已读取机器人状态。",
        }
        return " ".join(names.get(item["tool"], f"已执行 {item['tool']}。") for item in actions)
