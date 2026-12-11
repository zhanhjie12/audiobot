"""Only authorized /cmd_vel publisher; connect the UI stop to MCU's latch."""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener
from safety.policy import SafetyPolicy, Velocity
from safety.diagnostics import localization_issue, tf_issue, stream_issue, reason_issue, issue


def yaw(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("invalid quaternion")
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class SafetyGate(Node):
    def __init__(self, cfg=None):
        super().__init__("safety_gate")
        if cfg is None:
            cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "brain/config.yaml").read_text())
        self.policy = SafetyPolicy(cfg)
        self.localization_valid = False
        self.localization_diagnostic = reason_issue("localization_unavailable")
        self.release_deadline = 0.0
        self.last_reason = ""
        self.last_stop_reason = ""
        self.invalid_motor_packets = 0
        self.last_stop_sent = 0.0
        self.last_ownership_check = 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Twist, "/cmd_vel_raw", self.on_cmd, qos)
        self.create_subscription(Bool, "/estop", self.on_estop, qos)
        self.create_subscription(Empty, "/agent/heartbeat", lambda _: self.policy.sample("brain", time.monotonic()), qos)
        self.create_subscription(Empty, "/agent/operator_heartbeat", lambda _: self.policy.sample("operator", time.monotonic()), qos)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_localization, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "/motor_status", self.on_motor, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "/cmd_vel", qos)
        self.stop_pub = self.create_publisher(Bool, "/emergency_stop", qos)
        self.state_pub = self.create_publisher(String, "/safety/state", 10)
        self.create_timer(.05, self.tick)

    def valid_stamp(self, stamp, max_age):
        age = self.get_clock().now().nanoseconds / 1e9 - stamp.sec - stamp.nanosec / 1e9
        return -.1 <= age <= max_age

    def on_localization(self, msg):
        self.localization_diagnostic = localization_issue(msg,self.get_clock().now().nanoseconds/1e9,self.policy.s)
        self.localization_valid = self.localization_diagnostic is None

    def on_odom(self, msg):
        v = msg.twist.twist
        valid = (msg.header.frame_id == "odom" and msg.child_frame_id == "base_link" and
                 self.valid_stamp(msg.header.stamp, self.policy.s.get("odom_timeout_s", .3)) and
                 all(math.isfinite(x) for x in (v.linear.x, v.linear.y, v.angular.z)))
        diagnostic=None
        if not valid:
            diagnostic=stream_issue("odom",time.monotonic(),msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                time.monotonic(),self.get_clock().now().nanoseconds/1e9,self.policy.s.get("odom_timeout_s",.3))
            diagnostic=diagnostic or issue("odom_invalid","里程计数据无效",
                f"frame={msg.header.frame_id!r}，child_frame={msg.child_frame_id!r}；要求 odom→base_link 且速度有限",
                "检查底盘里程计坐标系和数据，恢复有效反馈后再解除。")
        self.policy.sample("odom", time.monotonic(), valid,diagnostic)

    def on_scan(self, msg):
        valid = (msg.header.frame_id == "laser" and
                 self.valid_stamp(msg.header.stamp, self.policy.s.get("scan_timeout_s", .5)) and
                 any(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges))
        diagnostic=None
        if not valid:
            diagnostic=stream_issue("scan",time.monotonic(),msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                time.monotonic(),self.get_clock().now().nanoseconds/1e9,self.policy.s.get("scan_timeout_s",.5))
            diagnostic=diagnostic or issue("scan_invalid","雷达扫描无效",
                f"frame={msg.header.frame_id!r}；要求 laser 坐标系且至少有一个量程内的有效回波",
                "检查雷达连接、遮挡和扫描数据，恢复后再解除。")
        self.policy.sample("scan", time.monotonic(), valid,diagnostic)

    def on_motor(self, msg):
        try:
            motor = json.loads(msg.data)
            valid = isinstance(motor, dict) and all(k in motor for k in ("ready", "fault", "estop", "key1"))
            valid = valid and all(type(motor[k]) is bool for k in ("ready", "estop", "key1")) and isinstance(motor["fault"], str)
            if not valid:
                motor = {}
        except (ValueError, TypeError):
            motor, valid = {}, False
        if not valid:
            # Keep the last valid sample and its ORIGINAL time. One corrupt
            # packet is not a timeout; sustained loss still expires normally.
            self.invalid_motor_packets = getattr(self, 'invalid_motor_packets', 0) + 1
            return
        self.policy.motor = motor
        if valid and not motor.get("estop"):
            self.policy.releasing = False
        self.policy.sample("motor", time.monotonic(), valid)
        if motor.get("key1") or (motor.get("estop") and time.monotonic() > self.release_deadline):
            self.policy.latch("physical_estop" if motor.get("key1") else "motor_estop")

    def update_pose(self):
        valid = False
        diagnostic=getattr(self,"localization_diagnostic",None) or reason_issue("localization_unavailable")
        if self.localization_valid:
            try:
                map_odom = self.buffer.lookup_transform("map", "odom", rclpy.time.Time())
                tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time())
                t, q = tf.transform.translation, tf.transform.rotation
                map_age = self.get_clock().now().nanoseconds / 1e9 - map_odom.header.stamp.sec - map_odom.header.stamp.nanosec / 1e9
                pose_age=self.get_clock().now().nanoseconds/1e9-tf.header.stamp.sec-tf.header.stamp.nanosec/1e9
                diagnostic=tf_issue(map_age,pose_age,self.policy.s.get("pose_timeout_s",.5))
                valid = diagnostic is None
                self.policy.pose = (t.x, t.y, yaw(q))
                valid = valid and all(math.isfinite(x) for x in self.policy.pose)
                if not valid and diagnostic is None:
                    diagnostic=issue("pose_invalid","TF位姿无效","map→base_link 包含无效位置或朝向",
                        "保持急停，检查定位和底盘TF数据。")
            except Exception as error:
                valid = False
                diagnostic=issue("tf_unavailable","定位TF不可用",f"map→odom 或 map→base_link 查询失败：{str(error)[:240]}",
                    "保持急停，检查AMCL初始化、节点状态和TF连接。")
        self.policy.sample("pose", time.monotonic(), valid,diagnostic if not valid else None)

    def on_estop(self, msg):
        if msg.data:
            self.policy.latch("operator_estop")
            self.stop_pub.publish(Bool(data=True))
        elif self.policy.reset(time.monotonic()):
            self.release_deadline = time.monotonic() + 1.5
            self.stop_pub.publish(Bool(data=False))
        self.pub.publish(Twist())

    def on_cmd(self, tw):
        values = (tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.x, tw.angular.y, tw.angular.z)
        if not all(math.isfinite(v) for v in values) or any(abs(v) > 1e-9 for v in (tw.linear.z, tw.angular.x, tw.angular.y)):
            self.policy.latch("invalid_command")
        else:
            self.policy.receive(Velocity(tw.linear.x, tw.linear.y, tw.angular.z), time.monotonic())
        self.output()

    def output(self):
        now = time.monotonic()
        command, reason = self.policy.evaluate(now)
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = command.x, command.y, command.yaw
        self.pub.publish(tw)
        if self.policy.estop and now - self.last_stop_sent > .2:
            self.stop_pub.publish(Bool(data=True))
            self.last_stop_sent = now
        if reason != self.last_reason:
            self.get_logger().info(f"safety: {reason or 'pass'}")
            self.last_reason = reason
        ready_reason = self.policy.prerequisites(now, resetting=True)
        current_diagnostic=self.policy.explain(ready_reason,now) if ready_reason else None
        stop_diagnostic=self.policy.stop_snapshot.get("diagnostic") or (self.policy.explain(self.policy.stop_reason,now) if self.policy.stop_reason else None)
        if self.policy.stop_reason != self.last_stop_reason:
            if self.policy.stop_reason:
                self.get_logger().warning("stop cause: " + json.dumps({
                    "reason": self.policy.stop_reason, **self.policy.stop_snapshot}))
            self.last_stop_reason = self.policy.stop_reason
        self.state_pub.publish(String(data=json.dumps({
            "estop": self.policy.estop, "block": reason, "ready": not ready_reason,
            "ready_reason": ready_reason, "motor_estop": self.policy.motor.get("estop", True),
            "stop_reason": self.policy.stop_reason, "stop_snapshot": self.policy.stop_snapshot,
            "stop_diagnostic": stop_diagnostic, "current_diagnostic": current_diagnostic,
            "invalid_motor_packets": self.invalid_motor_packets,
        })))

    def tick(self):
        self.update_pose()
        now = time.monotonic()
        if now - self.last_ownership_check > .2:
            eps = self.get_publishers_info_by_topic("/cmd_vel")
            self.policy.output_owned = len(eps) == 1 and eps[0].node_name == self.get_name()
            if not self.policy.output_owned:
                self.policy.latch("cmd_vel_has_other_publishers")
            self.last_ownership_check = now
        self.output()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(Path(__file__).resolve().parents[1] / "brain/config.yaml"))
    args = parser.parse_args()
    from brain.configuration import load_config
    cfg = load_config(args.config)
    rclpy.init()
    n = SafetyGate(cfg)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            n.stop_pub.publish(Bool(data=True))
            n.pub.publish(Twist())
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
