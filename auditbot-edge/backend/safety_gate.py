"""平台侧确定性安全门。

该层只根据结构化任务参数和最近一次车端状态做准入判断，不依赖 LLM。树莓派和
ESP32-S3 仍需保留各自的近障、限速、心跳与硬件急停保护，形成分层防护。
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any


MOTION_TOOLS = {
    "start_exploration",
    "navigate_to",
    "navigate_to_landmark",
    "run_inspection_mission",
    "return_home",
}

CAPABILITY_BY_TOOL = {
    "start_exploration": "exploration",
    "navigate_to": "navigation",
    "navigate_to_landmark": "navigation",
    "run_inspection_mission": "inspection",
    "return_home": "return_home",
}


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


@dataclass(slots=True)
class SafetyViolation(ValueError):
    """携带完整 Gate 判定证据的业务异常，供 API 返回和审计展示。"""

    message: str
    gate: dict[str, Any]

    def __str__(self) -> str:
        return self.message


class SafetyGate:
    """在运动任务下发前执行可重复、可解释的任务级安全检查。"""

    def __init__(self, workspace_limit: float = 4.0, heartbeat_limit_ms: int = 800):
        self.workspace_limit = workspace_limit
        self.heartbeat_limit_ms = heartbeat_limit_ms

    @staticmethod
    def _check(check_id: str, label: str, passed: bool, detail: str) -> dict[str, Any]:
        return {"id": check_id, "label": label, "passed": passed, "detail": detail}

    def evaluate(
        self,
        robot: dict[str, Any],
        tool: str,
        arguments: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """返回全部检查项；调用方可记录完整证据，而不只得到首个失败原因。"""
        arguments = arguments or {}
        state = robot.get("state", {})
        safety = state.get("safety", {})
        health = state.get("health", {})
        checks: list[dict[str, Any]] = []

        # 以下检查按“通信与急停 → 能力与健康 → 环境与地图”的顺序组织，便于排障。
        connected = bool(state.get("connected"))
        checks.append(self._check("connection", "设备连接", connected, "Gateway 在线" if connected else "Gateway 已离线"))

        not_latched = not bool(safety.get("estop_latched"))
        checks.append(self._check("estop", "急停锁存", not_latched, "未触发" if not_latched else "急停已锁存，需人工复位"))

        local_gate = str(safety.get("gate_state", "UNKNOWN")).upper()
        local_gate_ok = tool not in MOTION_TOOLS or local_gate in {"ARMED", "READY", "PASS", "ACTIVE"}
        checks.append(
            self._check(
                "local_gate",
                "边缘安全门",
                local_gate_ok,
                local_gate if local_gate_ok else f"边缘安全门状态为 {local_gate}",
            )
        )

        capability = CAPABILITY_BY_TOOL.get(tool)
        capability_ok = not capability or capability in robot.get("capabilities", [])
        checks.append(
            self._check(
                "capability",
                "能力白名单",
                capability_ok,
                "允许任务级技能" if capability_ok else f"缺少 {capability} 能力",
            )
        )

        localization_needed = tool in MOTION_TOOLS
        localization = str(health.get("localization", "UNKNOWN")).upper()
        localization_ok = not localization_needed or localization in {"GOOD", "READY"}
        checks.append(
            self._check(
                "localization",
                "定位状态",
                localization_ok,
                localization if localization_needed else "该指令无需定位",
            )
        )

        battery = float(state.get("battery") or 0)
        battery_ok = tool not in MOTION_TOOLS or battery >= 10.0
        checks.append(
            self._check(
                "battery",
                "剩余电量",
                battery_ok,
                f"{battery:.1f}%" if battery_ok else f"{battery:.1f}%：低于运动任务阈值",
            )
        )

        heartbeat_age = int(safety.get("heartbeat_age_ms", 0) or 0)
        heartbeat_ok = robot.get("simulated", False) or heartbeat_age <= self.heartbeat_limit_ms
        checks.append(
            self._check(
                "heartbeat",
                "本地心跳",
                heartbeat_ok,
                "数字孪生" if robot.get("simulated", False) else f"{heartbeat_age} ms",
            )
        )

        obstacle = state.get("nearest_obstacle")
        try:
            obstacle_m = float(obstacle)
        except (TypeError, ValueError):
            obstacle_m = float("inf")
        obstacle_ok = tool not in MOTION_TOOLS or obstacle_m >= 0.25
        checks.append(
            self._check(
                "obstacle",
                "近障保护",
                obstacle_ok,
                "距离未知，交由边缘雷达 Gate" if obstacle_m == float("inf") else f"最近障碍 {obstacle_m:.2f} m",
            )
        )

        fence_ok = True
        fence_detail = "目标位于电子围栏内"
        if safety.get("fence_enabled", True) is False:
            fence_detail = "电子围栏已由本地策略关闭"
        elif tool in MOTION_TOOLS:
            try:
                goal = arguments.get("resolved_goal") or arguments
                if "x" in goal and "y" in goal:
                    x, y = float(goal["x"]), float(goal["y"])
                    fence_ok = abs(x) <= self.workspace_limit and abs(y) <= self.workspace_limit
                    fence_detail = f"目标 ({x:.2f}, {y:.2f})" if fence_ok else "目标超出演示场地边界"
                elif tool == "start_exploration":
                    fence_detail = "探索边界由边缘地图配置复核"
                else:
                    fence_ok = False
                    fence_detail = "缺少平台解析后的目标坐标"
            except (TypeError, ValueError):
                fence_ok = False
                fence_detail = "坐标格式无效"
        checks.append(self._check("fence", "电子围栏", fence_ok, fence_detail))

        expected_map = str(state.get("map_id") or "")
        # 地图版本随命令一起下发，避免平台坐标被误用到车端的另一张地图。
        command_map = str(arguments.get("map_id") or expected_map)
        map_ok = not expected_map or command_map == expected_map
        checks.append(
            self._check(
                "map",
                "地图版本",
                map_ok,
                command_map if map_ok else f"平台 {command_map} 与车端 {expected_map} 不一致",
            )
        )

        passed = all(item["passed"] for item in checks)
        return {
            "passed": passed,
            "policy": "strict-local-gate",
            "tool": tool,
            "evaluated_at": _now(),
            "checks": checks,
        }

    def require(
        self,
        robot: dict[str, Any],
        tool: str,
        arguments: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """要求 Gate 全部通过，否则抛出包含首个失败项和完整判定的异常。"""
        gate = self.evaluate(robot, tool, arguments)
        if gate["passed"]:
            return gate
        failed = next(item for item in gate["checks"] if not item["passed"])
        raise SafetyViolation(f"安全门拒绝任务：{failed['label']} · {failed['detail']}", gate)
