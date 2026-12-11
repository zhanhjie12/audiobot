from __future__ import annotations

import os
import socket
import uuid
from copy import deepcopy
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit


# 这些坐标是演示地图的默认语义地标。实车部署时应在 edge.yaml 中覆盖，且
# map_id 必须与平台和 Nav2 当前加载的地图一致，否则安全门会拒绝导航命令。
DEFAULT_LANDMARKS: dict[str, dict[str, float]] = {
    "A标志物": {"x": 3.2, "y": 2.1, "yaw": 1.57},
    "充电站": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    "出口": {"x": -3.4, "y": 2.8, "yaw": 3.14},
    "巡检点B": {"x": 2.6, "y": -2.4, "yaw": -1.57},
}


@dataclass(slots=True)
class EdgeConfig:
    """Robot Gateway 的单一配置模型。

    配置优先级为：代码默认值 < YAML < 环境变量 < 命令行覆盖。网络身份、
    上报频率、运动上限和安全超时都集中在这里，避免 ROS 节点与 Gateway
    各自维护一套互相漂移的参数。
    """

    # 平台连接与设备身份。
    robot_id: str = "auditbot-real-001"
    name: str = "AuditBot 实车 01"
    server_url: str = "ws://127.0.0.1:8000"
    token: str = ""
    mode: str = "mock"
    map_id: str = "term2-demo-v1"
    protocol_version: str = "2.1"
    # 上报与断线重连节奏。心跳频率通常高于完整遥测，便于快速判离线。
    telemetry_hz: float = 2.0
    heartbeat_hz: float = 4.0
    reconnect_max_s: float = 20.0
    # 运动前的本地安全阈值；云端即使误发命令也不能绕过这些约束。
    min_battery: float = 10.0
    min_obstacle_m: float = 0.25
    max_linear: float = 0.25
    max_angular: float = 1.0
    pose_timeout_s: float = 0.8
    scan_timeout_s: float = 1.0
    stem_timeout_s: float = 0.8
    # 电子围栏与地图语义配置，坐标单位为米，yaw 单位为弧度。
    fence_margin_m: float = 0.15
    fence: list[list[float]] = field(
        default_factory=lambda: [[-4.0, -4.0], [4.0, -4.0], [4.0, 4.0], [-4.0, 4.0]]
    )
    home: dict[str, float] = field(default_factory=lambda: deepcopy(DEFAULT_LANDMARKS["充电站"]))
    landmarks: dict[str, dict[str, float]] = field(default_factory=lambda: deepcopy(DEFAULT_LANDMARKS))
    capabilities: list[str] = field(
        default_factory=lambda: [
            "telemetry", "navigation", "return_home", "inspection", "emergency_stop"
        ]
    )
    boot_id: str = field(default_factory=lambda: f"{socket.gethostname()}-{uuid.uuid4().hex[:10]}")

    def websocket_url(self) -> str:
        """生成实车连接地址，并对 token 做 URL 查询参数编码。

        ``server_url`` 可写平台根地址，也可直接写包含 ``{robot_id}`` 的完整
        WebSocket 路径，便于反向代理场景自定义路由。
        """
        raw = self.server_url.strip().rstrip("/")
        if "{robot_id}" in raw:
            raw = raw.format(robot_id=self.robot_id)
        elif "/ws/robot/" not in raw:
            raw = f"{raw}/ws/robot/{self.robot_id}"
        parts = urlsplit(raw)
        query = dict(parse_qsl(parts.query, keep_blank_values=True))
        if self.token:
            query["token"] = self.token
        return urlunsplit((parts.scheme, parts.netloc, parts.path, urlencode(query), parts.fragment))

    def hello(self, *, estop_latched: bool = False) -> dict[str, Any]:
        """构造首帧握手，向平台声明硬件、能力、地图和急停状态。"""
        return {
            "type": "hello",
            "protocol_version": self.protocol_version,
            "boot_id": self.boot_id,
            "name": self.name,
            "robot_type": "differential_drive",
            "hardware": {
                "edge": "Raspberry Pi 5 8GB",
                "controller": "ESP32-S3",
                "firmware": os.getenv("AUDITBOT_FIRMWARE", "unknown"),
            },
            "network": {"transport": "WiFi", "protocol": "WSS" if self.websocket_url().startswith("wss://") else "WS"},
            "capabilities": list(self.capabilities),
            "map_id": self.map_id,
            "landmarks": deepcopy(self.landmarks),
            "estop_latched": bool(estop_latched),
        }


def _merge_config(config: EdgeConfig, data: dict[str, Any]) -> EdgeConfig:
    """只合并模型已声明的字段，忽略 YAML 中的扩展键。"""
    for key, value in data.items():
        if hasattr(config, key) and value is not None:
            setattr(config, key, value)
    return config


def load_config(path: str | Path | None = None, **overrides: Any) -> EdgeConfig:
    """按默认值、YAML、环境变量、显式覆盖的顺序加载并校验配置。"""
    config = EdgeConfig()
    if path:
        import yaml

        with Path(path).open(encoding="utf-8") as stream:
            loaded = yaml.safe_load(stream) or {}
        if not isinstance(loaded, dict):
            raise ValueError("边缘配置必须是 YAML 对象")
        _merge_config(config, loaded)

    env = {
        "robot_id": os.getenv("AUDITBOT_ROBOT_ID"),
        "name": os.getenv("AUDITBOT_ROBOT_NAME"),
        "server_url": os.getenv("AUDITBOT_SERVER_URL"),
        "token": os.getenv("ROBOT_GATEWAY_TOKEN"),
        "mode": os.getenv("AUDITBOT_EDGE_MODE"),
        "map_id": os.getenv("AUDITBOT_MAP_ID"),
    }
    _merge_config(config, {key: value for key, value in env.items() if value not in (None, "")})
    _merge_config(config, {key: value for key, value in overrides.items() if value is not None})

    # 在进程启动阶段尽早拒绝危险或不可工作的配置，而不是连接后静默失败。
    if config.mode not in {"mock", "ros2"}:
        raise ValueError("mode 必须是 mock 或 ros2")
    if config.telemetry_hz <= 0 or config.heartbeat_hz <= 0:
        raise ValueError("遥测和心跳频率必须大于 0")
    if not config.robot_id or any(ch not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for ch in config.robot_id):
        raise ValueError("robot_id 只能包含字母、数字、下划线和连字符")
    return config
