"""ROS integration tests against a fake MCU in an isolated ROS domain."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String


SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "timed_motion.py"
TEST_DOMAIN = "87"


class FakeBoard(Node):
    def __init__(self):
        super().__init__("timed_motion_fake_board")
        self.created_at = time.monotonic()
        self.status_delay = 0.0
        self.estop = False
        self.active = False
        self.drop_status_after_motion = False
        self.motion_seen = threading.Event()
        self.commands = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command_sub = self.create_subscription(Twist, "/cmd_vel", self.command, qos)
        self.stop_sub = self.create_subscription(Bool, "/emergency_stop", self.stop, 1)
        self.status_pub = self.create_publisher(String, "/motor_status", 1)
        self.timer = self.create_timer(0.5, self.status)  # Same 2 Hz as real firmware.

    def command(self, message):
        moving = any((message.linear.x, message.linear.y, message.angular.z))
        self.commands.append((time.monotonic(), moving))
        self.active = moving and not self.estop
        if moving:
            self.motion_seen.set()

    def stop(self, message):
        self.estop = message.data
        if message.data:
            self.active = False

    def status(self):
        if time.monotonic() - self.created_at < self.status_delay:
            return
        if self.drop_status_after_motion and self.motion_seen.is_set():
            return
        self.status_pub.publish(String(data=json.dumps({
            "ready": True, "estop": self.estop, "key1": False,
            "fault": "none", "driver_error": 0, "active": self.active,
            "battery_v": 7.5})))


class TimedMotionTests(unittest.TestCase):
    def setUp(self):
        # Neither the fake board nor commands are visible to the real Agent.
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO,
                   domain_id=int(TEST_DOMAIN))
        self.board = FakeBoard()
        self.quit = threading.Event()
        self.process = None
        self.temp_dir = tempfile.TemporaryDirectory()
        self.thread = threading.Thread(target=self.spin)
        self.thread.start()

    def spin(self):
        while not self.quit.is_set():
            rclpy.spin_once(self.board, timeout_sec=0.02)

    def tearDown(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.quit.set()
        self.thread.join(timeout=3)
        self.board.destroy_node()
        rclpy.shutdown()
        self.temp_dir.cleanup()

    def launch(self, *args):
        env = dict(os.environ, ROS_DOMAIN_ID=TEST_DOMAIN, PYTHONUNBUFFERED="1")
        self.process = subprocess.Popen(
            [sys.executable, str(SCRIPT), *args], env=env,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def result(self):
        output, _ = self.process.communicate(timeout=12)
        report = json.loads(output[output.index("{\n"):])
        return self.process.returncode, report, output

    def test_discovery_is_not_part_of_motion_duration_and_zero_is_sent(self):
        self.board.status_delay = float("inf")
        log_path = Path(self.temp_dir.name) / "run.json"
        self.launch("--vx", "0.1", "--duration", "0.6", "--log", str(log_path))
        # Delay telemetry after the child has initialized, so Python startup
        # cannot accidentally consume the delay being tested.
        until = time.monotonic() + 5
        while self.board.status_pub.get_subscription_count() == 0 and time.monotonic() < until:
            time.sleep(0.02)
        self.assertGreater(self.board.status_pub.get_subscription_count(), 0)
        self.board.status_delay = time.monotonic() - self.board.created_at + 0.8
        code, report, output = self.result()
        self.assertEqual(code, 0, output)
        self.assertGreaterEqual(report["connection_wait_s"], 0.7)
        self.assertGreaterEqual(report["elapsed_s"], 0.6)
        self.assertLess(report["elapsed_s"], 0.85)
        self.assertTrue(report["stop_confirmed"])
        self.assertGreaterEqual(report["command_count"], 5)
        first = next(at for at, moving in self.board.commands if moving)
        zero = next(at for at, moving in self.board.commands if not moving and at >= first)
        self.assertGreater(zero - first, 0.5)
        self.assertLess(zero - first, 0.9)
        self.assertFalse(self.board.commands[-1][1])
        self.assertFalse(self.board.estop)
        self.assertEqual(json.loads(log_path.read_text()), report)

    def test_estop_prevents_start_and_is_never_released(self):
        self.board.estop = True
        self.launch("--vx", "0.1", "--duration", "0.6")
        code, report, output = self.result()
        self.assertEqual(code, 1, output)
        self.assertIn("急停", report["reason"])
        self.assertEqual(self.board.commands, [])
        self.assertTrue(self.board.estop)

    def test_ctrl_c_sends_zero_and_latches_estop(self):
        self.launch("--vx", "0.1", "--duration", "5")
        self.assertTrue(self.board.motion_seen.wait(6))
        self.process.send_signal(signal.SIGINT)
        code, report, output = self.result()
        self.assertEqual(code, 130, output)
        self.assertTrue(report["stop_confirmed"])
        self.assertFalse(self.board.commands[-1][1])
        self.assertTrue(self.board.estop)

    def test_status_dropout_aborts_before_deadline(self):
        self.board.drop_status_after_motion = True
        self.launch("--vx", "0.1", "--duration", "4")
        code, report, output = self.result()
        self.assertEqual(code, 1, output)
        self.assertIn("断流", report["reason"])
        self.assertLess(report["elapsed_s"], 2)
        self.assertFalse(report["stop_confirmed"])
        self.assertTrue(self.board.estop)
        self.assertFalse(self.board.commands[-1][1])

    def test_scheduling_pause_aborts_instead_of_resuming(self):
        # A pause extending beyond the deadline must also count as a timing error.
        self.launch("--vx", "0.1", "--duration", "0.2")
        self.assertTrue(self.board.motion_seen.wait(6))
        self.process.send_signal(signal.SIGSTOP)
        try:
            time.sleep(0.35)
        finally:
            self.process.send_signal(signal.SIGCONT)
        code, report, output = self.result()
        self.assertEqual(code, 1, output)
        self.assertIn("250ms", report["reason"])
        self.assertTrue(report["stop_confirmed"])
        self.assertTrue(self.board.estop)
        self.assertFalse(self.board.commands[-1][1])

    def test_other_velocity_publisher_prevents_start(self):
        other = self.board.create_publisher(Twist, "/cmd_vel", 1)
        try:
            self.launch("--vx", "0.1", "--duration", "0.6")
            code, report, output = self.result()
            self.assertEqual(code, 1, output)
            self.assertIn("其他", report["reason"])
            self.assertEqual(self.board.commands, [])
        finally:
            self.board.destroy_publisher(other)

    def test_invalid_parameters_do_not_publish(self):
        for args in (("--duration", "nan"), ("--duration", "0"),
                     ("--duration", "1", "--vx", "0.3"),
                     ("--duration", "1", "--rate", "2"),
                     ("--duration", "1", "--vx", "0.2", "--wz", "1")):
            with self.subTest(args=args):
                self.launch(*args)
                output, _ = self.process.communicate(timeout=5)
                self.assertEqual(self.process.returncode, 2, output)
        self.assertEqual(self.board.commands, [])

    def test_existing_log_is_preserved_and_prevents_start(self):
        log_path = Path(self.temp_dir.name) / "existing.json"
        log_path.write_text("previous experiment\n")
        self.launch("--vx", "0.1", "--duration", "0.6", "--log", str(log_path))
        output, _ = self.process.communicate(timeout=5)
        self.assertEqual(self.process.returncode, 2, output)
        self.assertEqual(log_path.read_text(), "previous experiment\n")
        self.assertEqual(self.board.commands, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
