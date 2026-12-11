from __future__ import annotations

import json
import math
import threading
import time
import zlib
from typing import Any

import rclpy
import serial
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """把 ESP32 的平面航向角转换成 ROS 姿态四元数。"""
    message = Quaternion()
    message.z, message.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return message


def crc32_payload(payload: dict[str, Any]) -> str:
    """对字段排序后的紧凑 JSON 计算 CRC32，须与 ESP32 固件算法一致。"""
    body = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return f"{zlib.crc32(body) & 0xFFFFFFFF:08x}"


class SerialBridgeNode(Node):
    """ESP32-S3 与 ROS 2 之间的换行 JSON 串口桥。

    树莓派通过 USB 串口（默认 ``/dev/ttyUSB0``、115200 波特）发送安全限速后的
    ``vx/wz``，接收里程计、IMU 和电压。TCP 8000 只用于树莓派连接 Web 平台，
    ESP32 本身不直接暴露网络端口。
    """

    def __init__(self) -> None:
        super().__init__("auditbot_serial_bridge")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("use_crc", False)
        self.declare_parameter("battery_empty_v", 6.4)
        self.declare_parameter("battery_full_v", 8.4)
        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.use_crc = bool(self.get_parameter("use_crc").value)
        self.serial: serial.Serial | None = None
        self.serial_lock = threading.Lock()
        self.sequence = 0
        self.last_command = Twist()
        self.last_command_t = 0.0
        self.last_rx_t = 0.0
        self.rx_count = 0
        self.rx_window_t = time.monotonic()
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom = self.create_publisher(Odometry, "/odom", best_effort)
        self.imu = self.create_publisher(Imu, "/imu/data_raw", best_effort)
        self.battery = self.create_publisher(BatteryState, "/battery_state", best_effort)
        self.state = self.create_publisher(String, "/stem/state", 10)
        self.tf = TransformBroadcaster(self)
        # 只订阅独立安全门的输出，禁止绕过 /cmd_vel_raw -> /cmd_vel_safe 链路。
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_command, 10)
        self.create_timer(0.1, self.keepalive)
        threading.Thread(target=self.reader, daemon=True).start()

    def ensure_serial(self) -> bool:
        """按需打开串口；失败后由读取线程重试，不让 ROS 节点直接退出。"""
        if self.serial and self.serial.is_open:
            return True
        try:
            self.serial = serial.Serial(self.port, self.baud, timeout=0.05)
            self.get_logger().info(f"ESP32 serial connected: {self.port} @ {self.baud}")
            return True
        except serial.SerialException as exc:
            self.get_logger().warning(f"ESP32 serial unavailable: {exc}")
            self.serial = None
            return False

    def send(self, command: Twist) -> None:
        """发送一帧带序号的底盘命令，可按部署配置附加 CRC32。"""
        if not self.ensure_serial():
            return
        self.sequence += 1
        payload: dict[str, Any] = {
            "T": 1,
            "seq": self.sequence,
            "vx": round(float(command.linear.x), 3),
            "wz": round(float(command.angular.z), 3),
        }
        if self.use_crc:
            payload["crc32"] = crc32_payload(payload)
        try:
            with self.serial_lock:
                assert self.serial is not None
                self.serial.write((json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8"))
        except serial.SerialException:
            self.serial = None

    def on_command(self, command: Twist) -> None:
        self.last_command = command
        self.last_command_t = time.monotonic()
        self.send(command)

    def keepalive(self) -> None:
        """重发新鲜命令，并在上游停止更新后主动发一次零速度。

        ESP32 固件仍应实现自己的硬件看门狗；这里的 keepalive 是第一层超时保护。
        """
        age = time.monotonic() - self.last_command_t if self.last_command_t else float("inf")
        if age <= 0.5:
            self.send(self.last_command)
        elif age <= 0.7:
            self.send(Twist())
        now = time.monotonic()
        hz = self.rx_count / max(now - self.rx_window_t, 1e-6)
        payload = {
            "connected": bool(self.serial and self.serial.is_open),
            "odom_hz": round(hz, 1),
            "rx_age_ms": int((now - self.last_rx_t) * 1000) if self.last_rx_t else 999999,
            "cmd_age_ms": int(age * 1000) if math.isfinite(age) else 999999,
            "watchdog": "armed",
        }
        self.state.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        if now - self.rx_window_t >= 2.0:
            self.rx_count, self.rx_window_t = 0, now

    def reader(self) -> None:
        """后台读取 ESP32 状态帧；坏帧丢弃，串口异常时回到重连循环。"""
        while rclpy.ok():
            if not self.ensure_serial():
                time.sleep(1.0)
                continue
            try:
                assert self.serial is not None
                raw = self.serial.readline()
                if not raw:
                    continue
                message = json.loads(raw.decode("utf-8").strip())
                if message.get("T") != 1001:
                    continue
                if self.use_crc:
                    supplied = str(message.pop("crc32", ""))
                    if supplied.lower() != crc32_payload(message):
                        continue
                self.publish_state(message)
            except (serial.SerialException, UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
                if isinstance(exc, serial.SerialException):
                    self.serial = None

    def publish_state(self, message: dict[str, Any]) -> None:
        """把一帧底盘状态转换成 odom、TF、IMU 和电池 ROS 消息。"""
        self.rx_count += 1
        self.last_rx_t = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = float(message["x"]), float(message["y"]), float(message["th"])
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_footprint"
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = quaternion_from_yaw(yaw)
        odom.twist.twist.linear.x = float(message.get("vx", 0))
        odom.twist.twist.angular.z = float(message.get("wz", 0))
        self.odom.publish(odom)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, "base_footprint"
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
        imu.linear_acceleration.x = float(message.get("ax", 0))
        imu.linear_acceleration.y = float(message.get("ay", 0))
        imu.angular_velocity.z = float(message.get("gz", 0))
        imu.orientation_covariance[0] = -1.0
        self.imu.publish(imu)

        # 默认电压范围按 2S 锂电设置，实车应通过 ROS 参数按电池化学体系标定。
        voltage = float(message.get("v", 0))
        empty = float(self.get_parameter("battery_empty_v").value)
        full = float(self.get_parameter("battery_full_v").value)
        battery = BatteryState()
        battery.header.stamp = stamp
        battery.voltage = voltage
        battery.percentage = max(0.0, min(1.0, (voltage - empty) / max(full - empty, 0.1)))
        self.battery.publish(battery)

    def shutdown(self) -> None:
        """退出前发送零速度并关闭串口句柄。"""
        self.send(Twist())
        if self.serial:
            self.serial.close()


def main() -> None:
    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
