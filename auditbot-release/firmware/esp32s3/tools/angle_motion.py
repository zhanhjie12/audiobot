#!/usr/bin/env python3
"""Rotate to a relative IMU yaw angle, then stop safely.

The command speed is bounded and published continuously.  The target angle is
measured from the first fresh IMU orientation, so an absolute heading is not
required.  A stale MCU status, stale IMU, lost subscriber, scheduling gap, or
timeout aborts and latches the software emergency stop.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String


STATUS_MAX_AGE = 1.5
IMU_MAX_AGE = 0.25
MAX_COMMAND_GAP = 0.25


def arguments(argv=None):
    parser = argparse.ArgumentParser(
        description="使用 IMU z 轴角速度积分闭环旋转；不会自动解除急停。")
    parser.add_argument("--angle-deg", type=float, required=True,
                        help="目标相对旋转角，正值逆时针，负值顺时针")
    parser.add_argument("--wz", type=float, default=0.30,
                        help="旋转速度大小，rad/s（方向由 angle-deg 决定）")
    parser.add_argument("--tolerance-deg", type=float, default=2.0,
                        help="停止角度容差，度")
    parser.add_argument("--rate", type=float, default=10.0,
                        help="发布频率，10–20 Hz")
    parser.add_argument("--timeout", type=float, default=15.0,
                        help="最大旋转时间，秒")
    parser.add_argument("--connect-timeout", type=float, default=10.0,
                        help="等待控制板和 IMU 的最大时间，秒")
    parser.add_argument("--log", type=Path,
                        help="JSON记录路径；已有文件不会覆盖")
    parser.add_argument("--append-log", action="store_true",
                        help="将本次记录追加到同一个 JSON 文件（与 --log 一起使用）")
    args = parser.parse_args(argv)
    if args.append_log and args.log is None:
        parser.error("--append-log 必须与 --log 一起使用")
    for name in ("angle_deg", "wz", "tolerance_deg", "rate", "timeout",
                 "connect_timeout"):
        if not math.isfinite(getattr(args, name)):
            parser.error(f"{name} 必须为有限数值")
    if args.angle_deg == 0:
        parser.error("angle-deg 不能为零")
    if args.wz <= 0 or args.tolerance_deg < 0 or args.timeout <= 0:
        parser.error("wz、timeout 必须大于零，tolerance-deg 不能为负数")
    if not 10 <= args.rate <= 20:
        parser.error("rate 必须在 10–20 Hz 范围内")

    main = Path(__file__).resolve().parents[1] / "main"
    headers = (main / "mecanum_geometry.h").read_text() + "\n" + (
        main / "drive_controller.h").read_text()

    def define(name):
        match = re.search(r"^#define\s+" + name + r"\s+([0-9.]+)\s*$",
                          headers, re.M)
        if match is None:
            parser.error(f"无法读取固件参数 {name}")
        return float(match.group(1))

    if args.wz > define("DRIVE_MAX_ANGULAR_RADPS"):
        parser.error("wz 超出固件限幅")
    turn = (define("HALF_LENGTH_M") + define("HALF_WIDTH_M")) * args.wz
    if turn / define("WHEEL_RADIUS_M") > define("DRIVE_MAX_WHEEL_RADPS"):
        parser.error("旋转速度超出轮速限幅")
    return args


class AngleMotionError(RuntimeError):
    pass


class AngleMotion(Node):
    def __init__(self, args):
        super().__init__("angle_motion")
        self.args = args
        self.status = None
        self.status_at = -math.inf
        self.gyro_z = None
        self.imu_at = -math.inf
        self.last_gyro_at = None
        self.relative_yaw = 0.0
        self.gyro_bias = 0.0
        self.calibrating = False
        self.integrating = False
        self.calibration_samples = []
        self.interrupted = 0
        self.started_at = None
        self.last_command_at = None
        self.report = {
            "target_angle_deg": args.angle_deg,
            "command_wz_rad_s": math.copysign(args.wz, args.angle_deg),
            "tolerance_deg": args.tolerance_deg,
            "rate_hz": args.rate,
            "command_count": 0,
            "max_command_gap_s": 0.0,
            "elapsed_s": None,
            "measured_angle_deg": None,
            "gyro_bias_dps": None,
            "stop_confirmed": False,
        }
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.command_pub = self.create_publisher(Twist, "/cmd_vel", best_effort)
        self.stop_pub = self.create_publisher(Bool, "/emergency_stop", reliable)
        self.status_sub = self.create_subscription(
            String, "/motor_status", self.receive_status, best_effort)
        self.imu_sub = self.create_subscription(Imu, "/imu", self.receive_imu,
                                                best_effort)

    def receive_status(self, message):
        try:
            status = json.loads(message.data)
        except (ValueError, TypeError):
            return
        required = {"ready": bool, "estop": bool, "key1": bool,
                    "fault": str, "driver_error": int, "active": bool}
        if not isinstance(status, dict) or any(
                type(status.get(key)) is not kind for key, kind in required.items()):
            return
        self.status = status
        self.status_at = time.monotonic()

    def receive_imu(self, message):
        gyro_z = message.angular_velocity.z
        if not math.isfinite(gyro_z):
            return
        now = time.monotonic()
        if self.calibrating:
            self.calibration_samples.append(gyro_z)
        if self.integrating and self.last_gyro_at is not None:
            dt = now - self.last_gyro_at
            if 0.0 < dt <= 0.1:
                self.relative_yaw += (gyro_z - self.gyro_bias) * dt
        self.last_gyro_at = now
        self.gyro_z = gyro_z
        self.imu_at = now

    def signal_received(self, number, _frame):
        self.interrupted = number

    def check_status(self):
        if self.interrupted:
            raise AngleMotionError("收到中断信号")
        now = time.monotonic()
        if self.status is None or now - self.status_at > STATUS_MAX_AGE:
            raise AngleMotionError("控制板状态已断流")
        if self.gyro_z is None or now - self.imu_at > IMU_MAX_AGE:
            raise AngleMotionError("IMU 数据已断流")
        s = self.status
        if not s["ready"] or s["fault"] != "none" or s["driver_error"] != 0:
            raise AngleMotionError(f"控制板未就绪或故障：{s['fault']}")
        if s["estop"] or s["key1"]:
            raise AngleMotionError("急停已锁存或 KEY1 被按下；请手动确认并解除后重试")
        if self.count_publishers("/cmd_vel") != 1:
            raise AngleMotionError("检测到其他 /cmd_vel 发布者；请先退出 teleop/速度发布进程")
        if self.command_pub.get_subscription_count() == 0:
            raise AngleMotionError("/cmd_vel 订阅者已断开")

    def connect(self):
        print("等待控制板、IMU 和速度订阅者；尚未发送运动指令…", flush=True)
        began = time.monotonic()
        while time.monotonic() - began < self.args.connect_timeout:
            if self.interrupted:
                raise AngleMotionError("收到中断信号")
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if (self.status is not None and now - self.status_at <= STATUS_MAX_AGE and
                    self.gyro_z is not None and now - self.imu_at <= IMU_MAX_AGE and
                    self.command_pub.get_subscription_count() > 0 and
                    self.stop_pub.get_subscription_count() > 0):
                self.check_status()
                if self.status["active"]:
                    raise AngleMotionError("控制板仍有活动速度指令，请先停车")
                self.report["connection_wait_s"] = now - began
                self.report["initial_battery_v"] = self.status.get("battery_v")
                return
        raise AngleMotionError("连接超时：请检查 Agent、串口、IMU 和控制板 RESET")

    def calibrate_gyro(self):
        """Estimate z gyro bias while the chassis remains still."""
        print("请保持车体静止，正在校准 IMU z 轴零偏（1 秒）…", flush=True)
        self.calibration_samples = []
        self.calibrating = True
        began = time.monotonic()
        while time.monotonic() - began < 1.0:
            self.check_status()
            rclpy.spin_once(self, timeout_sec=0.02)
        self.calibrating = False
        if len(self.calibration_samples) < 20:
            raise AngleMotionError("IMU 零偏校准样本不足")
        self.gyro_bias = sum(self.calibration_samples) / len(self.calibration_samples)
        self.report["gyro_bias_dps"] = math.degrees(self.gyro_bias)
        print(f"IMU 零偏：{self.report['gyro_bias_dps']:.4f} deg/s", flush=True)

    def run_motion(self):
        self.connect()
        self.calibrate_gyro()
        self.relative_yaw = 0.0
        self.last_gyro_at = time.monotonic()
        self.integrating = True
        target = math.radians(abs(self.args.angle_deg))
        direction = math.copysign(1.0, self.args.angle_deg)
        tolerance = math.radians(self.args.tolerance_deg)
        command = Twist()
        command.angular.z = math.copysign(self.args.wz, self.args.angle_deg)
        print(f"开始：目标 {self.args.angle_deg:g}°，wz={command.angular.z:g} rad/s，"
              f"容差 ±{self.args.tolerance_deg:g}°", flush=True)
        period = 1.0 / self.args.rate
        next_command = time.monotonic()
        deadline = next_command + self.args.timeout
        while True:
            self.check_status()
            now = time.monotonic()
            progress = direction * self.relative_yaw
            if progress >= target - tolerance:
                self.report["measured_angle_deg"] = math.degrees(self.relative_yaw)
                self.integrating = False
                return
            if now >= deadline:
                self.report["measured_angle_deg"] = math.degrees(self.relative_yaw)
                self.integrating = False
                raise AngleMotionError("旋转超时，未达到目标角度")
            if self.last_command_at is not None and now - self.last_command_at > MAX_COMMAND_GAP:
                raise AngleMotionError("主机调度延迟过大，速度发布间隔超过 250ms")
            if now >= next_command:
                if self.started_at is None:
                    self.started_at = now
                if self.last_command_at is not None:
                    self.report["max_command_gap_s"] = max(
                        self.report["max_command_gap_s"], now - self.last_command_at)
                self.command_pub.publish(command)
                self.last_command_at = now
                self.report["command_count"] += 1
                slots = math.floor((now - self.started_at) / period) + 1
                next_command = self.started_at + slots * period
            rclpy.spin_once(self, timeout_sec=max(0.0, min(0.02,
                next_command - time.monotonic(), deadline - time.monotonic())))

    def finish(self, aborted):
        if self.started_at is None:
            return
        self.integrating = False
        zero = Twist()
        first_zero = time.monotonic()
        self.command_pub.publish(zero)
        self.report["elapsed_s"] = first_zero - self.started_at
        if self.report["measured_angle_deg"] is None:
            self.report["measured_angle_deg"] = math.degrees(self.relative_yaw)
        end = first_zero + 1.5
        next_stop = first_zero
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_stop:
                self.command_pub.publish(zero)
                if aborted:
                    self.stop_pub.publish(Bool(data=True))
                next_stop = now + 0.1
            rclpy.spin_once(self, timeout_sec=0.02)
            if (self.status_at > first_zero and not self.status["active"] and
                    (not aborted or self.status["estop"])):
                self.report["stop_confirmed"] = True
                return
        print("未收到停车状态确认；MCU仍有300ms指令超时保护，请检查连接。", flush=True)


def main(argv=None):
    args = arguments(argv)
    log = None
    prior_logs = []
    try:
        if args.log and args.append_log:
            if args.log.exists():
                data = json.loads(args.log.read_text(encoding="utf-8"))
                if isinstance(data, list):
                    prior_logs = data
                elif isinstance(data, dict):
                    prior_logs = [data]
                else:
                    raise ValueError("已有日志必须是 JSON 对象或数组")
        elif args.log:
            log = args.log.open("x", encoding="utf-8")
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f"无法准备日志，尚未发送运动指令：{error}", file=sys.stderr)
        return 2
    node = None
    handlers = {}
    code = 0
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = AngleMotion(args)
        for number in (signal.SIGINT, signal.SIGTERM):
            handlers[number] = signal.signal(number, node.signal_received)
        try:
            node.run_motion()
            node.report["outcome"] = "completed"
        except AngleMotionError as error:
            code = 128 + node.interrupted if node.interrupted else 1
            node.report.update(outcome="aborted", reason=str(error))
            print(f"停止：{error}", flush=True)
        except Exception as error:
            code = 1
            node.report.update(outcome="aborted", reason=str(error))
            print(f"异常停止：{error}", flush=True)
        finally:
            node.finish(aborted=code != 0)
        if node.started_at is not None and not node.report["stop_confirmed"]:
            code = code or 1
            if node.report["outcome"] == "completed":
                node.report["outcome"] = "stop_unconfirmed"
        print(json.dumps(node.report, ensure_ascii=False, indent=2), flush=True)
        if args.log and args.append_log:
            tmp = args.log.with_name(args.log.name + ".tmp")
            tmp.write_text(json.dumps(prior_logs + [node.report],
                                      ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
            os.replace(tmp, args.log)
        elif log:
            json.dump(node.report, log, ensure_ascii=False, indent=2)
            log.write("\n")
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for number, handler in handlers.items():
            signal.signal(number, handler)
        if log:
            log.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
