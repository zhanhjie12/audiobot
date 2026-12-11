from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from copy import deepcopy
from typing import Any

from .adapters import ExecutionOutcome, ProgressCallback
from .config import EdgeConfig


# 开发机通常没有 ROS 2 Python 包。延迟导入并设置能力标志，保证 Web 平台、
# Mock Gateway 和单元测试仍可在 Windows 上导入本模块；只有选择 ros2 模式时
# 才给出明确的运行错误。
try:
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState, LaserScan
    from std_msgs.msg import Bool, Empty, String

    try:
        from vision_msgs.msg import Detection2DArray
    except ImportError:
        Detection2DArray = None
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]


def _yaw(q: Any) -> float:
    """将 ROS 四元数转换为平面差速车使用的偏航角（弧度）。"""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


if ROS_AVAILABLE:
    class _EdgeNode(Node):
        """采集 ROS 状态并向 Nav2/安全门发布动作的内部节点。

        回调由 rclpy 专用线程驱动；Gateway 事件循环只读取轻量快照或通过
        ``asyncio.to_thread`` 调用阻塞动作，避免网络心跳被 Nav2 等待阻塞。
        """

        def __init__(self, config: EdgeConfig):
            super().__init__("auditbot_edge_gateway")
            self.config = config
            self.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            self.velocity = {"linear": 0.0, "angular": 0.0}
            self.pose_t = 0.0
            self.odom_t = 0.0
            self.scan_t = 0.0
            self.stem_t = 0.0
            self.nearest_obstacle: float | None = None
            self.battery = 0.0
            self.localization_covariance = float("inf")
            self.estop_latched = False
            self.hardware_estop = False
            self.safety_state: dict[str, Any] = {"gate_state": "LOCKED"}
            self.stem_state: dict[str, Any] = {}
            self.detections: list[dict[str, Any]] = []
            self.active_goal: Any = None
            # 雷达、里程计和电池是高频状态，使用 BEST_EFFORT 避免弱 WiFi/算力
            # 紧张时堆积旧样本；急停与安全状态仍使用可靠的默认 QoS。
            best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, 10)
            self.create_subscription(Odometry, "/odom", self._on_odom, best_effort)
            self.create_subscription(LaserScan, "/scan", self._on_scan, best_effort)
            self.create_subscription(BatteryState, "/battery_state", self._on_battery, best_effort)
            self.create_subscription(String, "/stem/state", self._on_stem, 10)
            self.create_subscription(String, "/safety/state", self._on_safety, 10)
            self.create_subscription(Bool, "/estop_hw", self._on_hardware_estop, 10)
            if Detection2DArray is not None:
                self.create_subscription(Detection2DArray, "/detections", self._on_detections, 10)
            self.raw_cmd = self.create_publisher(Twist, "/cmd_vel_raw", 10)
            self.estop_pub = self.create_publisher(Bool, "/estop", 10)
            self.heartbeat_pub = self.create_publisher(Empty, "/agent/heartbeat", 10)
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.create_timer(0.1, lambda: self.heartbeat_pub.publish(Empty()))

        def _on_pose(self, message: Any) -> None:
            p, q = message.pose.pose.position, message.pose.pose.orientation
            self.pose = {"x": float(p.x), "y": float(p.y), "yaw": _yaw(q)}
            self.localization_covariance = float(message.pose.covariance[0])
            self.pose_t = time.monotonic()

        def _on_odom(self, message: Any) -> None:
            self.velocity = {
                "linear": float(message.twist.twist.linear.x),
                "angular": float(message.twist.twist.angular.z),
            }
            self.odom_t = time.monotonic()

        def _on_scan(self, message: Any) -> None:
            """过滤 NaN/Inf 和量程外读数，只保留当前最近有效障碍距离。"""
            valid = [float(value) for value in message.ranges if math.isfinite(value) and message.range_min < value < message.range_max]
            self.nearest_obstacle = min(valid) if valid else None
            self.scan_t = time.monotonic()

        def _on_battery(self, message: Any) -> None:
            """优先采用驱动提供的百分比，缺失时按双节锂电电压粗略换算。"""
            if math.isfinite(float(message.percentage)) and float(message.percentage) >= 0:
                self.battery = float(message.percentage) * 100.0
            elif math.isfinite(float(message.voltage)):
                self.battery = max(0.0, min(100.0, (float(message.voltage) - 6.4) / (8.4 - 6.4) * 100.0))

        def _on_stem(self, message: Any) -> None:
            """接收串口桥发布的 ESP32 在线状态和看门狗年龄。"""
            try:
                self.stem_state = json.loads(message.data)
            except (json.JSONDecodeError, TypeError):
                self.stem_state = {"detail": str(message.data)}
            self.stem_t = time.monotonic()

        def _on_safety(self, message: Any) -> None:
            """同步独立安全节点的门状态；无效 JSON 按锁定处理。"""
            try:
                self.safety_state = json.loads(message.data)
            except (json.JSONDecodeError, TypeError):
                self.safety_state = {"gate_state": "LOCKED", "detail": "invalid safety state"}
            self.estop_latched = bool(self.safety_state.get("estop", self.estop_latched))

        def _on_hardware_estop(self, message: Any) -> None:
            self.hardware_estop = bool(message.data)
            if self.hardware_estop:
                self.estop_latched = True

        def _on_detections(self, message: Any) -> None:
            found: list[dict[str, Any]] = []
            for detection in message.detections:
                if not detection.results:
                    continue
                result = max(detection.results, key=lambda item: float(item.hypothesis.score))
                found.append({"class": str(result.hypothesis.class_id), "confidence": float(result.hypothesis.score)})
            self.detections = found

        def snapshot(self) -> dict[str, Any]:
            """汇总 Web 平台需要的单一状态快照，并计算各传感器数据年龄。"""
            now = time.monotonic()
            pose_age_ms = int((now - self.pose_t) * 1000) if self.pose_t else 999999
            stem_topic_age_ms = int((now - self.stem_t) * 1000) if self.stem_t else 999999
            try:
                stem_rx_age_ms = int(self.stem_state.get("rx_age_ms", 999999))
            except (TypeError, ValueError):
                stem_rx_age_ms = 999999
            stem_age_ms = max(stem_topic_age_ms, stem_rx_age_ms)
            stem_connected = bool(self.stem_state.get("connected")) and stem_age_ms <= self.config.stem_timeout_s * 1000
            scan_age_ms = int((now - self.scan_t) * 1000) if self.scan_t else 999999
            localization = "GOOD" if pose_age_ms <= self.config.pose_timeout_s * 1000 and self.localization_covariance <= 0.5 else "LOST"
            sensors = "GOOD" if scan_age_ms <= 1000 else "STALE"
            nav_ready = self.nav.server_is_ready()
            explicit_gate = self.safety_state.get("gate_state")
            block_reason = self.safety_state.get("block")
            gate_state = str(explicit_gate or ("ARMED" if block_reason in {None, ""} else "LOCKED"))
            return {
                "system_state": "EMERGENCY_STOP" if self.estop_latched else "IDLE",
                "mode": "AUTONOMOUS",
                "battery": round(self.battery, 1),
                "pose": deepcopy(self.pose),
                "velocity": deepcopy(self.velocity),
                "nearest_obstacle": self.nearest_obstacle,
                "map_coverage": 0.0,
                "frontiers": 0,
                # 真正的 WebSocket RTT 由 EdgeRuntime 的 ACK 计时覆盖；这里保留
                # None 作为“尚未测量”，避免把占位 0 当作真实网络质量。
                "latency_ms": None,
                "mission": "等待任务",
                "goal": None,
                "health": {
                    "localization": localization,
                    "navigation": "READY" if nav_ready else "NOT_READY",
                    "sensors": sensors,
                    "pose_age_ms": pose_age_ms,
                    "scan_age_ms": scan_age_ms,
                },
                "safety": {
                    "estop_latched": self.estop_latched,
                    "hardware_estop": self.hardware_estop,
                    "gate_state": gate_state.upper(),
                    "heartbeat_age_ms": 0,
                    "stem_age_ms": stem_age_ms,
                    "speed_limit": self.config.max_linear,
                    "fence_enabled": True,
                    "control_owner": "edge-gateway",
                },
                "layers": {
                    "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE" if stem_connected else "OFFLINE", "detail": json.dumps(self.stem_state, ensure_ascii=False)[:160]},
                    "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "ROS 2 / Nav2"},
                    "cloud": {"name": "平台大脑", "status": "ONLINE", "detail": "Gateway connected"},
                },
                "map_id": self.config.map_id,
                "landmarks": deepcopy(self.config.landmarks),
                "diagnostics": {"detections": len(self.detections), "scan_age_ms": scan_age_ms},
                "latest_report": None,
            }

        def navigate_blocking(self, goal: dict[str, Any], cancel: asyncio.Event) -> tuple[bool, str]:
            """阻塞等待一个 Nav2 目标，期间持续响应取消和急停。"""
            if not self.nav.wait_for_server(timeout_sec=3.0):
                return False, "Nav2 action server 不可达"
            request = NavigateToPose.Goal()
            request.pose = PoseStamped()
            request.pose.header.frame_id = "map"
            request.pose.header.stamp = self.get_clock().now().to_msg()
            request.pose.pose.position.x = float(goal["x"])
            request.pose.pose.position.y = float(goal["y"])
            yaw = float(goal.get("yaw", 0.0))
            request.pose.pose.orientation.z = math.sin(yaw / 2)
            request.pose.pose.orientation.w = math.cos(yaw / 2)
            future = self.nav.send_goal_async(request)
            while not future.done():
                if cancel.is_set() or self.estop_latched or self.hardware_estop:
                    return False, "目标发送前被急停或取消"
                time.sleep(0.03)
            handle = future.result()
            if not handle.accepted:
                return False, "Nav2 拒绝目标"
            self.active_goal = handle
            result_future = handle.get_result_async()
            while not result_future.done():
                if cancel.is_set() or self.estop_latched or self.hardware_estop:
                    handle.cancel_goal_async()
                    self.raw_cmd.publish(Twist())
                    return False, "导航被急停或取消"
                time.sleep(0.05)
            self.active_goal = None
            ok = result_future.result().status == GoalStatus.STATUS_SUCCEEDED
            return ok, "Nav2 报告目标到达" if ok else "Nav2 导航失败"

        def rotate_blocking(self, angle: float, cancel: asyncio.Event) -> bool:
            """经 ``/cmd_vel_raw`` 原地旋转；命令仍必须通过独立安全门节点。"""
            if self.pose_t == 0:
                return False
            start = self.pose["yaw"]
            target = (start + angle + math.pi) % (2 * math.pi) - math.pi
            angular = 0.45 if angle >= 0 else -0.45
            deadline = time.monotonic() + abs(angle / angular) + 2.0
            command = Twist()
            command.angular.z = angular
            reached = False
            while time.monotonic() < deadline:
                if cancel.is_set() or self.estop_latched or self.hardware_estop:
                    break
                error = (target - self.pose["yaw"] + math.pi) % (2 * math.pi) - math.pi
                if abs(error) <= math.radians(4):
                    reached = True
                    break
                self.raw_cmd.publish(command)
                time.sleep(0.05)
            self.raw_cmd.publish(Twist())
            return reached

        def stop(self, latch: bool = True) -> None:
            """发布零速度、锁存软件急停并取消活动 Nav2 目标。"""
            self.estop_latched = self.estop_latched or latch
            self.estop_pub.publish(Bool(data=self.estop_latched))
            self.raw_cmd.publish(Twist())
            if self.active_goal is not None:
                self.active_goal.cancel_goal_async()


class Ros2RobotAdapter:
    """把 Runtime 的工具调用适配为 ROS 2/Nav2 动作。

    导航和巡检运行在工作线程，WebSocket 心跳仍留在 asyncio 事件循环中。
    所有速度先发布到 ``/cmd_vel_raw``，再由 safety_gate_node 过滤到
    ``/cmd_vel_safe``，Gateway 本身不会直连电机。
    """

    def __init__(self, config: EdgeConfig):
        if not ROS_AVAILABLE:
            raise RuntimeError("ROS 2 Python packages are unavailable; source ROS 2 Jazzy before using --mode ros2")
        if not rclpy.ok():
            rclpy.init()
        self.config = config
        self.node = _EdgeNode(config)
        self.capabilities = set(config.capabilities) - {"exploration"}
        self._spin = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._spin.start()

    def snapshot(self) -> dict[str, Any]:
        return self.node.snapshot()

    async def execute(
        self,
        tool: str,
        arguments: dict[str, Any],
        progress: ProgressCallback,
        cancel: asyncio.Event,
    ) -> ExecutionOutcome:
        """执行已通过 Runtime 安全检查的导航或原子巡检任务。"""
        goal = arguments.get("resolved_goal") or arguments
        if tool in {"navigate_to", "navigate_to_landmark", "return_home"}:
            await progress(5, "Nav2 正在接受目标")
            ok, detail = await asyncio.to_thread(self.node.navigate_blocking, goal, cancel)
            await progress(98 if ok else 0, detail)
            return ExecutionOutcome(ok, detail)

        if tool == "run_inspection_mission":
            # 八次 45° 小步旋转便于每一步检查取消，比一次开环旋转整圈更安全。
            await progress(5, "Nav2 正在前往巡检区域")
            ok, detail = await asyncio.to_thread(self.node.navigate_blocking, goal, cancel)
            if not ok:
                return ExecutionOutcome(False, detail)
            await progress(45, "已到达巡检区域，开始旋转扫描")
            for index in range(8):
                if not await asyncio.to_thread(self.node.rotate_blocking, math.pi / 4, cancel):
                    return ExecutionOutcome(False, "扫描旋转未达到目标角或被安全门中断")
                await progress(45 + (index + 1) * 3, f"扫描 {index + 1}/8")
            detections = deepcopy(self.node.detections)
            target = str(arguments.get("object") or "environment")
            confirmed = target == "environment" or any(item.get("class") == target and float(item.get("confidence", 0)) >= 0.6 for item in detections)
            report = {
                "summary": f"巡检完成，目标 {target} {'已确认' if confirmed else '未确认'}",
                "objects": detections,
                "target": target,
                "confirmed": confirmed,
                "map_id": self.config.map_id,
                "source": "edge-ros2",
            }
            await progress(72, "检测结果已生成")
            if arguments.get("return_home", True):
                ok, detail = await asyncio.to_thread(self.node.navigate_blocking, self.config.home, cancel)
                if not ok:
                    return ExecutionOutcome(False, f"巡检完成但返航失败：{detail}", report=report)
            landmark = {
                "id": str(arguments.get("landmark_id") or arguments.get("zone") or "inspection_target"),
                "x": float(goal["x"]), "y": float(goal["y"]), "label": target,
                "class": target, "confidence": max([float(item.get("confidence", 0)) for item in detections] or [0.0]),
            }
            return ExecutionOutcome(
                True,
                report["summary"],
                report=report,
                landmarks=[landmark],
                evidence=[{"kind": "INSPECTION_REPORT", "message": report["summary"], "status": "ok" if confirmed else "warn", "data": report}],
            )

        return ExecutionOutcome(False, f"ROS2 Adapter 不支持工具：{tool}")

    async def emergency_stop(self) -> ExecutionOutcome:
        """本地锁存急停并取消 Nav2；不依赖平台继续在线。"""
        self.node.stop(True)
        return ExecutionOutcome(True, "树莓派急停已锁存，Nav2 目标已取消")

    async def reset_estop(self) -> ExecutionOutcome:
        """只有硬件急停释放且里程计显示静止时才解除软件锁存。"""
        snapshot = self.node.snapshot()
        if snapshot["safety"]["hardware_estop"]:
            return ExecutionOutcome(False, "物理急停仍处于按下状态")
        velocity = snapshot["velocity"]
        if abs(float(velocity["linear"])) > 0.001 or abs(float(velocity["angular"])) > 0.001:
            return ExecutionOutcome(False, "底盘仍在运动")
        self.node.estop_latched = False
        self.node.estop_pub.publish(Bool(data=False))
        return ExecutionOutcome(True, "树莓派急停已复位")

    async def close(self) -> None:
        """停车、销毁节点并关闭本进程创建的 ROS 上下文。"""
        self.node.stop(True)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
