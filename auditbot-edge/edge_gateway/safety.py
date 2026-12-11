from __future__ import annotations

import math
from datetime import datetime, timezone
from typing import Any

from .config import EdgeConfig


MOTION_TOOLS = {
    "start_exploration",
    "navigate_to",
    "navigate_to_landmark",
    "return_home",
    "run_inspection_mission",
}


def point_in_polygon(x: float, y: float, polygon: list[list[float]]) -> bool:
    """用射线交点奇偶规则判断二维目标是否位于电子围栏内。"""
    inside = False
    for index, (x1, y1) in enumerate(polygon):
        x2, y2 = polygon[(index + 1) % len(polygon)]
        if (y1 > y) != (y2 > y):
            intersection = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1
            if x < intersection:
                inside = not inside
    return inside


def distance_to_edges(x: float, y: float, polygon: list[list[float]]) -> float:
    """计算目标到围栏各线段的最短距离，用于保留安全边距。"""
    best = float("inf")
    for index, (x1, y1) in enumerate(polygon):
        x2, y2 = polygon[(index + 1) % len(polygon)]
        dx, dy = x2 - x1, y2 - y1
        length_sq = dx * dx + dy * dy
        t = 0.0 if length_sq == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / length_sq))
        px, py = x1 + t * dx, y1 + t * dy
        best = min(best, math.hypot(x - px, y - py))
    return best


def command_expired(command: dict[str, Any], *, now: datetime | None = None) -> bool:
    """按平台签发时间和 TTL 判断命令是否仍可执行。

    时间戳、TTL 缺失或格式异常时一律视为过期。允许最多 5 秒时钟漂移，超过
    该范围的未来命令也拒绝，避免设备时钟错误让命令长期有效。
    """
    try:
        ttl_ms = int(command.get("ttl_ms", 0) or 0)
    except (TypeError, ValueError, OverflowError):
        return True
    issued_at = command.get("issued_at")
    if ttl_ms <= 0 or not issued_at:
        return True
    try:
        issued = datetime.fromisoformat(str(issued_at).replace("Z", "+00:00"))
        if issued.tzinfo is None:
            issued = issued.replace(tzinfo=timezone.utc)
    except ValueError:
        return True
    current = now or datetime.now(timezone.utc)
    if current.tzinfo is None:
        current = current.replace(tzinfo=timezone.utc)
    age_ms = (current - issued).total_seconds() * 1000
    # 过大的未来时间会让命令在平台与边缘时钟配置错误时近似“永不过期”。
    return age_ms < -5000 or age_ms > ttl_ms


class EdgeSafetyGate:
    """树莓派在动作执行前运行的失效关闭安全门。

    安全判定只使用本地最新传感器状态。平台或 LLM 的判断属于上层建议，不能
    覆盖急停、数据新鲜度、低电量、近障、地图版本和电子围栏检查。
    """

    def __init__(self, config: EdgeConfig):
        self.config = config

    @staticmethod
    def _check(check_id: str, label: str, passed: bool, detail: str) -> dict[str, Any]:
        return {"id": check_id, "label": label, "passed": bool(passed), "detail": detail}

    @staticmethod
    def _age_ms(value: Any) -> float:
        """Parse an age while preserving a valid, freshly sampled value of zero."""
        try:
            return float(value) if value is not None else 999999.0
        except (TypeError, ValueError):
            return 999999.0

    def evaluate(self, tool: str, arguments: dict[str, Any], snapshot: dict[str, Any]) -> dict[str, Any]:
        """返回每项检查的可审计结果；任一运动检查失败即整体拒绝。"""
        checks: list[dict[str, Any]] = []
        motion = tool in MOTION_TOOLS
        safety = snapshot.get("safety") or {}
        health = snapshot.get("health") or {}
        layers = snapshot.get("layers") or {}

        # 非运动工具仍可读取诊断，因此各运动约束都通过 ``not motion`` 放行只读操作。
        estop_clear = not bool(safety.get("estop_latched")) and not bool(safety.get("hardware_estop"))
        checks.append(self._check("estop", "急停状态", not motion or estop_clear, "已释放" if estop_clear else "软件或硬件急停已锁存"))

        gate_state = str(safety.get("gate_state", "UNKNOWN")).upper()
        gate_ready = gate_state in {"ARMED", "READY", "PASS", "ACTIVE"}
        checks.append(self._check("gate", "本地安全门", not motion or gate_ready, gate_state))

        stem = layers.get("stem") or {}
        stem_online = str(stem.get("status", "UNKNOWN")).upper() == "ONLINE"
        stem_age = self._age_ms(safety.get("stem_age_ms"))
        stem_ready = stem_online and stem_age <= self.config.stem_timeout_s * 1000
        checks.append(self._check("stem", "ESP32-S3", not motion or stem_ready, f"{stem.get('status', 'UNKNOWN')} · {stem_age:.0f} ms"))

        localization = str(health.get("localization", "UNKNOWN")).upper()
        pose_age = self._age_ms(health.get("pose_age_ms"))
        localization_ready = localization in {"GOOD", "READY"} and pose_age <= self.config.pose_timeout_s * 1000
        checks.append(self._check("localization", "定位有效性", not motion or localization_ready, f"{localization} · {pose_age:.0f} ms"))

        sensors = str(health.get("sensors", "UNKNOWN")).upper()
        scan_age = self._age_ms(health.get("scan_age_ms"))
        sensors_ready = sensors in {"GOOD", "READY"} and scan_age <= self.config.scan_timeout_s * 1000
        checks.append(self._check("sensors", "雷达有效性", not motion or sensors_ready, f"{sensors} · {scan_age:.0f} ms"))

        navigation = str(health.get("navigation", "UNKNOWN")).upper()
        navigation_ready = navigation in {"GOOD", "READY", "ACTIVE"}
        checks.append(self._check("navigation", "Nav2 状态", not motion or navigation_ready, navigation))

        battery = float(snapshot.get("battery", 0) or 0)
        checks.append(self._check("battery", "剩余电量", not motion or battery >= self.config.min_battery, f"{battery:.1f}%"))

        obstacle = snapshot.get("nearest_obstacle")
        try:
            obstacle_m = float(obstacle)
        except (TypeError, ValueError):
            obstacle_m = -1.0
        obstacle_ready = obstacle_m >= self.config.min_obstacle_m
        checks.append(self._check("obstacle", "近障保护", not motion or obstacle_ready, "无有效雷达距离" if obstacle_m < 0 else f"{obstacle_m:.2f} m"))

        command_map = str(arguments.get("map_id") or "")
        map_ok = command_map == self.config.map_id
        checks.append(self._check("map", "地图版本", not motion or map_ok, command_map or "未提供 map_id"))

        target_ok = True
        target_detail = "无固定目标"
        goal = arguments.get("resolved_goal")
        if tool == "navigate_to" and not isinstance(goal, dict):
            goal = arguments
        if motion and tool != "start_exploration":
            try:
                x, y = float(goal["x"]), float(goal["y"])
                inside = point_in_polygon(x, y, self.config.fence)
                margin = distance_to_edges(x, y, self.config.fence)
                target_ok = inside and margin >= self.config.fence_margin_m
                target_detail = f"({x:.2f}, {y:.2f}) · 边距 {margin:.2f} m"
            except (KeyError, TypeError, ValueError):
                target_ok = False
                target_detail = "缺少 resolved_goal"
        checks.append(self._check("fence", "电子围栏", target_ok, target_detail))

        return {
            "passed": all(item["passed"] for item in checks),
            "policy": "edge-fail-closed-v1",
            "tool": tool,
            "checks": checks,
        }

    def reset_allowed(self, snapshot: dict[str, Any]) -> tuple[bool, str]:
        """急停复位前确认物理按钮释放、底盘静止且 ESP32 在线。"""
        velocity = snapshot.get("velocity") or {}
        moving = abs(float(velocity.get("linear", 0) or 0)) > 0.001 or abs(float(velocity.get("angular", 0) or 0)) > 0.001
        safety = snapshot.get("safety") or {}
        if bool(safety.get("hardware_estop")):
            return False, "物理急停仍处于按下状态"
        if moving:
            return False, "底盘仍在运动"
        stem = (snapshot.get("layers") or {}).get("stem") or {}
        if str(stem.get("status", "UNKNOWN")).upper() != "ONLINE":
            return False, "ESP32-S3 未在线"
        return True, "满足本地复位条件"
