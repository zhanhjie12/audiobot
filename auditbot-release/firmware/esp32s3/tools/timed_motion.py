#!/usr/bin/env python3
"""Publish a bounded velocity command after a fresh MCU handshake."""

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
from std_msgs.msg import Bool, String


STATUS_MAX_AGE = 1.5  # MCU publishes motor_status at 2 Hz.
MAX_COMMAND_GAP = 0.25  # Stop before the MCU's 300 ms command watchdog.


def arguments(argv=None):
    parser = argparse.ArgumentParser(
        description="连接后开始计时，定时发布 /cmd_vel；不会自动解除急停。")
    parser.add_argument("--vx", type=float, default=0.0, help="前进速度，m/s")
    parser.add_argument("--vy", type=float, default=0.0, help="向左速度，m/s")
    parser.add_argument("--wz", type=float, default=0.0, help="逆时针转速，rad/s")
    parser.add_argument("--duration", type=float, required=True, help="发布持续时间，秒")
    parser.add_argument("--rate", type=float, default=10.0, help="发布频率，10–20 Hz")
    parser.add_argument("--connect-timeout", type=float, default=10.0,
                        help="等待控制板的最大时间，秒")
    parser.add_argument("--log", type=Path, help="JSON记录路径；已有文件不会覆盖")
    parser.add_argument("--append-log", action="store_true",
                        help="将本次记录追加到同一个 JSON 文件（与 --log 一起使用）")
    args = parser.parse_args(argv)
    if args.append_log and args.log is None:
        parser.error("--append-log 必须与 --log 一起使用")
    for name in ("vx", "vy", "wz", "duration", "rate", "connect_timeout"):
        if not math.isfinite(getattr(args, name)):
            parser.error(f"{name} 必须为有限数值")
    if args.duration <= 0 or args.connect_timeout <= 0:
        parser.error("duration 和 connect-timeout 必须大于零")
    if not 10 <= args.rate <= 20:
        parser.error("rate 必须在 10–20 Hz 范围内")

    # Use the repository's geometry and firmware limits, without silently scaling.
    main = Path(__file__).resolve().parents[1] / "main"
    headers = (main / "mecanum_geometry.h").read_text() + "\n" + (
        main / "drive_controller.h").read_text()

    def define(name):
        match = re.search(r"^#define\s+" + name + r"\s+([0-9.]+)\s*$", headers, re.M)
        if match is None:
            parser.error(f"无法读取固件参数 {name}")
        return float(match.group(1))

    if math.hypot(args.vx, args.vy) > define("DRIVE_MAX_LINEAR_MPS"):
        parser.error("平移速度超出固件限幅")
    if abs(args.wz) > define("DRIVE_MAX_ANGULAR_RADPS"):
        parser.error("转速超出固件限幅")
    turn = (define("HALF_LENGTH_M") + define("HALF_WIDTH_M")) * args.wz
    wheel_peak = max(abs(args.vx - args.vy - turn),
                     abs(args.vx + args.vy - turn),
                     abs(args.vx + args.vy + turn),
                     abs(args.vx - args.vy + turn)) / define("WHEEL_RADIUS_M")
    if wheel_peak > define("DRIVE_MAX_WHEEL_RADPS"):
        parser.error("组合指令超出轮速限幅；请降低平移或旋转速度")
    return args


class MotionError(RuntimeError):
    pass


class TimedMotion(Node):
    def __init__(self, args):
        super().__init__("timed_motion")
        self.args = args
        self.status = None
        self.status_at = -math.inf
        self.interrupted = 0
        self.started_at = None
        self.last_command_at = None
        self.report = {"vx": args.vx, "vy": args.vy, "wz": args.wz,
                       "requested_duration_s": args.duration, "rate_hz": args.rate,
                       "command_count": 0, "max_command_gap_s": 0.0,
                       "elapsed_s": None, "stop_confirmed": False}
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.command_pub = self.create_publisher(Twist, "/cmd_vel", best_effort)
        self.stop_pub = self.create_publisher(Bool, "/emergency_stop", reliable)
        self.status_sub = self.create_subscription(
            String, "/motor_status", self.receive_status, best_effort)

    def receive_status(self, message):
        try:
            status = json.loads(message.data)
        except (ValueError, TypeError):
            return
        required = {"ready": bool, "estop": bool, "key1": bool,
                    "fault": str, "driver_error": int, "active": bool}
        if not isinstance(status, dict) or any(
                type(status.get(key)) is not kind for key, kind in required.items()):
            return  # Invalid telemetry must not refresh the heartbeat.
        self.status = status
        self.status_at = time.monotonic()

    def signal_received(self, number, _frame):
        self.interrupted = number

    def check_status(self):
        if self.interrupted:
            raise MotionError("收到中断信号")
        if self.status is None or time.monotonic() - self.status_at > STATUS_MAX_AGE:
            raise MotionError("控制板状态已断流")
        s = self.status
        if not s["ready"] or s["fault"] != "none" or s["driver_error"] != 0:
            raise MotionError(f"控制板未就绪或故障：{s['fault']}")
        if s["estop"] or s["key1"]:
            raise MotionError("急停已锁存或 KEY1 被按下；请手动确认并解除后重试")
        if self.count_publishers("/cmd_vel") != 1:
            raise MotionError("检测到其他 /cmd_vel 发布者；请先退出 teleop/速度发布进程")
        if self.command_pub.get_subscription_count() == 0:
            raise MotionError("/cmd_vel 订阅者已断开")

    def connect(self):
        print("等待控制板状态和速度订阅者；尚未发送运动指令…", flush=True)
        began = time.monotonic()
        while time.monotonic() - began < self.args.connect_timeout:
            if self.interrupted:
                raise MotionError("收到中断信号")
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.status is not None and
                    time.monotonic() - self.status_at <= STATUS_MAX_AGE and
                    self.command_pub.get_subscription_count() > 0 and
                    self.stop_pub.get_subscription_count() > 0):
                self.check_status()
                if self.status["active"]:
                    raise MotionError("控制板仍有活动速度指令，请先停车")
                self.report["connection_wait_s"] = time.monotonic() - began
                self.report["initial_battery_v"] = self.status.get("battery_v")
                return
        raise MotionError("连接超时：请检查 Agent、串口和控制板 RESET")

    def run_motion(self):
        self.connect()
        command = Twist()
        command.linear.x, command.linear.y = self.args.vx, self.args.vy
        command.angular.z = self.args.wz
        print(f"开始：vx={self.args.vx:g}, vy={self.args.vy:g} m/s，"
              f"wz={self.args.wz:g} rad/s，持续 {self.args.duration:g} 秒", flush=True)
        period = 1.0 / self.args.rate
        next_command = time.monotonic()
        while True:
            self.check_status()
            now = time.monotonic()
            if self.last_command_at is not None and now - self.last_command_at > MAX_COMMAND_GAP:
                raise MotionError("主机调度延迟过大，速度发布间隔超过 250ms")
            if self.started_at is not None and now >= self.started_at + self.args.duration:
                return
            if now >= next_command:
                if self.started_at is None:
                    self.started_at = now
                if self.last_command_at is not None:
                    self.report["max_command_gap_s"] = max(
                        self.report["max_command_gap_s"], now - self.last_command_at)
                self.command_pub.publish(command)
                self.last_command_at = now
                self.report["command_count"] += 1
                # Skip missed slots; do not burst delayed commands.
                slots = math.floor((now - self.started_at) / period) + 1
                next_command = self.started_at + slots * period
            deadline = self.started_at + self.args.duration
            rclpy.spin_once(self, timeout_sec=max(0.0, min(
                0.02, next_command - time.monotonic(), deadline - time.monotonic())))

    def finish(self, aborted):
        if self.started_at is None:
            return  # A failed preflight must not take over another controller.
        zero = Twist()
        first_zero = time.monotonic()
        self.command_pub.publish(zero)
        self.report["elapsed_s"] = first_zero - self.started_at
        self.report["timing_error_ms"] = (
            self.report["elapsed_s"] - self.args.duration) * 1000
        end = first_zero + 1.5
        next_stop = first_zero
        # Keep the ROS context alive on SIGINT/SIGTERM so stop packets can be sent.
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
    # Validate the log path before any command. Never overwrite a prior experiment.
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
        node = TimedMotion(args)
        for number in (signal.SIGINT, signal.SIGTERM):
            handlers[number] = signal.signal(number, node.signal_received)
        try:
            node.run_motion()
            node.report["outcome"] = "completed"
        except MotionError as error:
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
