from __future__ import annotations

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String

from edge_gateway.config import load_config
from edge_gateway.safety import distance_to_edges, point_in_polygon


class SafetyGateNode(Node):
    """把 ``/cmd_vel_raw`` 过滤为 ``/cmd_vel_safe`` 的独立失效关闭节点。

    电机串口桥只订阅安全输出。即使 Gateway、Nav2 或 Agent 误发速度，只要
    心跳、定位、雷达、急停或电子围栏任一条件异常，此节点就持续发布零速度。
    """

    def __init__(self) -> None:
        super().__init__("auditbot_safety_gate")
        self.declare_parameter("config", os.getenv("AUDITBOT_EDGE_CONFIG", ""))
        config_path = str(self.get_parameter("config").value or "") or None
        self.config = load_config(config_path)
        self.estop_latched = False
        self.hardware_estop = False
        self.last_heartbeat = 0.0
        self.last_pose = 0.0
        self.last_scan = 0.0
        self.pose: tuple[float, float, float] | None = None
        self.pose_covariance = float("inf")
        self.nearest_obstacle: float | None = None
        self.last_command = Twist()
        self.last_reason = "startup"
        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, "/cmd_vel_raw", self.on_command, 10)
        self.create_subscription(Bool, "/estop", self.on_estop, 10)
        self.create_subscription(Bool, "/estop_hw", self.on_hardware_estop, 10)
        self.create_subscription(Empty, "/agent/heartbeat", self.on_heartbeat, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, best_effort)
        self.safe_velocity = self.create_publisher(Twist, "/cmd_vel_safe", 10)
        self.state = self.create_publisher(String, "/safety/state", 10)
        # 20 Hz 定时复查可覆盖“最后一条速度后上游静默”的情况，不能只在新命令
        # 到来时做安全判断。
        self.create_timer(0.05, self.tick)

    def on_estop(self, message: Bool) -> None:
        """急停置位立即生效；解除时还要求上次命令为零且物理急停已释放。"""
        if bool(message.data):
            self.estop_latched = True
            self.safe_velocity.publish(Twist())
            return
        stationary = abs(self.last_command.linear.x) <= 0.001 and abs(self.last_command.angular.z) <= 0.001
        if stationary and not self.hardware_estop:
            self.estop_latched = False

    def on_hardware_estop(self, message: Bool) -> None:
        """物理急停是最高优先级输入，一旦触发同时锁存软件急停。"""
        self.hardware_estop = bool(message.data)
        if self.hardware_estop:
            self.estop_latched = True
            self.safe_velocity.publish(Twist())

    def on_heartbeat(self, _: Empty) -> None:
        self.last_heartbeat = time.monotonic()

    def on_pose(self, message: PoseWithCovarianceStamped) -> None:
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1 - 2 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        self.pose = (float(position.x), float(position.y), yaw)
        self.pose_covariance = float(message.pose.covariance[0])
        self.last_pose = time.monotonic()

    def on_scan(self, message: LaserScan) -> None:
        """记录最近障碍距离和接收时刻，空扫描也会被视为无效。"""
        values = [float(value) for value in message.ranges if math.isfinite(value) and message.range_min < value < message.range_max]
        self.nearest_obstacle = min(values) if values else None
        self.last_scan = time.monotonic()

    def blocked(self, command: Twist | None = None) -> str:
        """返回首个阻断原因；空字符串表示当前速度命令可以通过。"""
        command = command or self.last_command
        now = time.monotonic()
        moving = abs(command.linear.x) > 0.001 or abs(command.angular.z) > 0.001
        if self.estop_latched or self.hardware_estop:
            return "estop"
        if now - self.last_heartbeat > 0.5:
            return "heartbeat_lost"
        if moving and (self.pose is None or now - self.last_pose > self.config.pose_timeout_s or self.pose_covariance > 0.5):
            return "localization_invalid"
        if moving and (self.last_scan == 0 or now - self.last_scan > 1.0 or self.nearest_obstacle is None):
            return "scan_invalid"
        if moving and self.nearest_obstacle is not None and self.nearest_obstacle < self.config.min_obstacle_m:
            return "obstacle"
        if moving and self.pose is not None:
            # 用 0.6 秒短期前向投影提前拦截即将越界的直线运动。
            x, y, yaw = self.pose
            horizon = 0.6
            nx = x + command.linear.x * horizon * math.cos(yaw)
            ny = y + command.linear.x * horizon * math.sin(yaw)
            if not point_in_polygon(nx, ny, self.config.fence) or distance_to_edges(nx, ny, self.config.fence) < self.config.fence_margin_m:
                return "fence"
        return ""

    def on_command(self, command: Twist) -> None:
        """执行安全判断和速度限幅，再发布唯一允许送往 ESP32 的速度主题。"""
        self.last_command = command
        reason = self.blocked(command)
        output = Twist()
        if not reason:
            output.linear.x = max(-self.config.max_linear, min(self.config.max_linear, float(command.linear.x)))
            output.angular.z = max(-self.config.max_angular, min(self.config.max_angular, float(command.angular.z)))
        self.safe_velocity.publish(output)
        if reason != self.last_reason:
            self.get_logger().warning(f"Safety gate: {reason or 'pass'}")
            self.last_reason = reason

    def tick(self) -> None:
        """周期性执行看门狗停车，并发布可被 Gateway 采集的安全诊断。"""
        reason = self.blocked()
        if reason:
            self.safe_velocity.publish(Twist())
        now = time.monotonic()
        payload = {
            "gate_state": "LOCKED" if reason else "ARMED",
            "block": reason,
            "estop": self.estop_latched,
            "hardware_estop": self.hardware_estop,
            "heartbeat_age_ms": int((now - self.last_heartbeat) * 1000) if self.last_heartbeat else 999999,
            "pose_age_ms": int((now - self.last_pose) * 1000) if self.last_pose else 999999,
            "scan_age_ms": int((now - self.last_scan) * 1000) if self.last_scan else 999999,
            "nearest_obstacle": self.nearest_obstacle,
        }
        self.state.publish(String(data=json.dumps(payload, ensure_ascii=False, separators=(",", ":"))))


def main() -> None:
    rclpy.init()
    node = SafetyGateNode()
    try:
        rclpy.spin(node)
    finally:
        node.safe_velocity.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
