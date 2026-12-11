from __future__ import annotations

import asyncio
import math
import time
from copy import deepcopy
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Protocol

from robot_obstacles import demo_obstacles, nearest_obstacle_distance

from .config import EdgeConfig


ProgressCallback = Callable[[float, str], Awaitable[None]]


@dataclass(slots=True)
class ExecutionOutcome:
    """Adapter 执行结果；Runtime 会把附带证据和地标转换为 Gateway 事件。"""

    ok: bool
    detail: str
    report: dict[str, Any] | None = None
    landmarks: list[dict[str, Any]] = field(default_factory=list)
    evidence: list[dict[str, Any]] = field(default_factory=list)


class RobotAdapter(Protocol):
    """Runtime 与具体底盘实现之间的最小接口。

    Mock 和 ROS 2 实现遵循同一协议，使上层命令幂等、安全检查、审计上报无需
    了解底盘驱动细节。``snapshot`` 必须快速且不得阻塞事件循环。
    """

    capabilities: set[str]

    def snapshot(self) -> dict[str, Any]: ...
    async def execute(
        self,
        tool: str,
        arguments: dict[str, Any],
        progress: ProgressCallback,
        cancel: asyncio.Event,
    ) -> ExecutionOutcome: ...
    async def emergency_stop(self) -> ExecutionOutcome: ...
    async def reset_estop(self) -> ExecutionOutcome: ...
    async def close(self) -> None: ...


class MockRobotAdapter:
    """用于联调完整 Gateway 流程的确定性数字孪生。

    它保留和实车 Adapter 一致的状态结构，因此前端、平台和安全门可以在没有
    ROS 2/ESP32 硬件时完成端到端验证。这里的速度和电量仅是测试数据。
    """

    def __init__(self, config: EdgeConfig, *, step_s: float = 0.03):
        self.config = config
        self.step_s = step_s
        self.capabilities = set(config.capabilities) | {"telemetry", "navigation", "return_home", "inspection", "emergency_stop"}
        self._state: dict[str, Any] = {
            "system_state": "IDLE",
            "mode": "AUTONOMOUS",
            "battery": 87.0,
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "velocity": {"linear": 0.0, "angular": 0.0},
            "nearest_obstacle": None,
            "obstacles": demo_obstacles(),
            "obstacle_source": "simulation",
            "map_coverage": 0.0,
            "frontiers": 0,
            "latency_ms": 4,
            "mission": "等待任务",
            "goal": None,
            "health": {
                "localization": "GOOD", "navigation": "READY", "sensors": "GOOD",
                "pose_age_ms": 0, "scan_age_ms": 0,
            },
            "safety": {
                "estop_latched": False, "hardware_estop": False, "gate_state": "ARMED",
                "heartbeat_age_ms": 0, "stem_age_ms": 0, "speed_limit": 0.25,
                "fence_enabled": True, "control_owner": "edge-gateway",
            },
            "layers": {
                "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE", "detail": "Mock watchdog armed"},
                "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "Edge Gateway mock"},
                "cloud": {"name": "平台大脑", "status": "ONLINE", "detail": "Gateway connected"},
            },
            "map_id": config.map_id,
            "landmarks": deepcopy(config.landmarks),
            "diagnostics": {},
            "latest_report": None,
        }
        self._last_update = time.monotonic()

    def snapshot(self) -> dict[str, Any]:
        """返回深拷贝，防止 Runtime 或测试意外修改 Adapter 内部状态。"""
        state = deepcopy(self._state)
        # Mock 的物体固定在世界坐标；按当前帧位姿计算距离，演示来源随遥测显式上报。
        state["nearest_obstacle"] = nearest_obstacle_distance(state["pose"], state["obstacles"])
        age_ms = max(0, int((time.monotonic() - self._last_update) * 1000))
        state["health"]["pose_age_ms"] = min(age_ms, 50)
        state["health"]["scan_age_ms"] = min(age_ms, 50)
        state["safety"]["stem_age_ms"] = min(age_ms, 50)
        state["safety"]["heartbeat_age_ms"] = 0
        return state

    async def _navigate(
        self,
        goal: dict[str, Any],
        progress: ProgressCallback,
        cancel: asyncio.Event,
        *,
        start_progress: float = 5.0,
        end_progress: float = 90.0,
        label: str = "Nav2 正在导航",
    ) -> bool:
        """分步推进模拟位姿，并在每一步检查取消信号和急停锁存。"""
        pose = self._state["pose"]
        gx, gy, gyaw = float(goal["x"]), float(goal["y"]), float(goal.get("yaw", 0.0))
        distance0 = max(0.01, math.hypot(gx - pose["x"], gy - pose["y"]))
        self._state.update({"system_state": "NAVIGATION", "goal": {"x": gx, "y": gy, "yaw": gyaw}})
        while True:
            if cancel.is_set() or self._state["safety"]["estop_latched"]:
                self._state["velocity"] = {"linear": 0.0, "angular": 0.0}
                return False
            dx, dy = gx - pose["x"], gy - pose["y"]
            distance = math.hypot(dx, dy)
            if distance <= 0.04:
                pose.update({"x": gx, "y": gy, "yaw": gyaw})
                self._state["velocity"] = {"linear": 0.0, "angular": 0.0}
                self._last_update = time.monotonic()
                await progress(end_progress, f"{label}：目标已到达")
                return True
            step = min(0.18, distance)
            pose["yaw"] = math.atan2(dy, dx)
            pose["x"] += dx / distance * step
            pose["y"] += dy / distance * step
            self._state["velocity"] = {"linear": step, "angular": 0.0}
            self._state["battery"] = max(0.0, self._state["battery"] - 0.01)
            self._last_update = time.monotonic()
            pct = start_progress + (end_progress - start_progress) * max(0.0, 1 - distance / distance0)
            await progress(pct, label)
            await asyncio.sleep(self.step_s)

    async def execute(
        self,
        tool: str,
        arguments: dict[str, Any],
        progress: ProgressCallback,
        cancel: asyncio.Event,
    ) -> ExecutionOutcome:
        """把平台工具名映射为模拟导航、巡检或探索流程。"""
        self._state["mission"] = tool
        if tool in {"navigate_to", "navigate_to_landmark", "return_home"}:
            goal = arguments.get("resolved_goal") or arguments
            ok = await self._navigate(goal, progress, cancel)
            self._state.update({"system_state": "IDLE" if ok else "EMERGENCY_STOP", "goal": None, "mission": "目标已到达" if ok else "任务已中断"})
            return ExecutionOutcome(ok, "Nav2 报告目标到达" if ok else "导航被急停或取消")

        if tool == "run_inspection_mission":
            # 巡检被设计为原子任务：前往区域、旋转扫描、生成证据，按需返航。
            goal = arguments.get("resolved_goal") or {}
            if not await self._navigate(goal, progress, cancel, start_progress=3, end_progress=42, label="前往巡检区域"):
                return ExecutionOutcome(False, "巡检导航被急停或取消")
            self._state.update({"system_state": "INSPECTION", "goal": None, "mission": "旋转扫描"})
            await progress(52, "旋转扫描并建立语义地标")
            for _ in range(4):
                if cancel.is_set() or self._state["safety"]["estop_latched"]:
                    return ExecutionOutcome(False, "扫描被急停或取消")
                self._state["velocity"] = {"linear": 0.0, "angular": 0.35}
                await asyncio.sleep(self.step_s)
            self._state["velocity"] = {"linear": 0.0, "angular": 0.0}
            landmark_id = str(arguments.get("landmark_id") or arguments.get("zone") or "inspection_target")
            target = str(arguments.get("object") or "environment")
            landmark = {
                "id": landmark_id,
                "x": self._state["pose"]["x"],
                "y": self._state["pose"]["y"],
                "label": target,
                "class": target,
                "confidence": 0.93,
            }
            self._state["landmarks"][landmark_id] = {key: value for key, value in landmark.items() if key != "id"}
            report = {
                "summary": f"{landmark_id} 巡检完成，{target} 已由边缘检测器确认",
                "objects": [{"name": target, "confirmed": True, "confidence": 0.93}],
                "map_id": self.config.map_id,
                "source": "edge-mock",
            }
            self._state["latest_report"] = report
            await progress(70, "感知结果已复核并生成报告")
            if arguments.get("return_home", True):
                if not await self._navigate(self.config.home, progress, cancel, start_progress=72, end_progress=98, label="巡检完成，正在返航"):
                    return ExecutionOutcome(False, "返航被急停或取消", report=report, landmarks=[landmark])
            self._state.update({"system_state": "IDLE", "mission": "巡检完成", "goal": None})
            return ExecutionOutcome(
                True,
                report["summary"],
                report=report,
                landmarks=[landmark],
                evidence=[{"kind": "PERCEPTION_CONFIRMED", "message": report["summary"], "status": "ok", "data": report}],
            )

        if tool == "start_exploration" and "exploration" in self.capabilities:
            self._state.update({"system_state": "EXPLORATION", "mission": "自主探索"})
            for step in range(1, 11):
                if cancel.is_set() or self._state["safety"]["estop_latched"]:
                    return ExecutionOutcome(False, "探索被急停或取消")
                self._state["map_coverage"] = min(92.0, self._state["map_coverage"] + 9.2)
                await progress(step * 10, "正在执行前沿探索")
                await asyncio.sleep(self.step_s)
            self._state.update({"system_state": "IDLE", "mission": "探索完成"})
            return ExecutionOutcome(True, "地图覆盖率达到 92%")

        return ExecutionOutcome(False, f"Mock Adapter 不支持工具：{tool}")

    async def emergency_stop(self) -> ExecutionOutcome:
        """立即将模拟速度归零并锁存急停，复位前拒绝后续运动。"""
        self._state["safety"].update({"estop_latched": True, "gate_state": "LOCKED"})
        self._state.update({"system_state": "EMERGENCY_STOP", "mission": "急停已锁存", "goal": None})
        self._state["velocity"] = {"linear": 0.0, "angular": 0.0}
        self._last_update = time.monotonic()
        return ExecutionOutcome(True, "边缘急停已锁存，底盘速度已归零")

    async def reset_estop(self) -> ExecutionOutcome:
        """模拟实车复位规则：物理急停仍按下时禁止软件复位。"""
        if self._state["safety"].get("hardware_estop"):
            return ExecutionOutcome(False, "物理急停仍处于按下状态")
        self._state["safety"].update({"estop_latched": False, "gate_state": "ARMED"})
        self._state.update({"system_state": "IDLE", "mission": "等待任务"})
        return ExecutionOutcome(True, "边缘急停已复位")

    async def close(self) -> None:
        """关闭 Adapter 时保证最终速度为零。"""
        self._state["velocity"] = {"linear": 0.0, "angular": 0.0}
