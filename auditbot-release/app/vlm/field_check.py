"""Read-only ROS field check: no motion, control claims, snapshot files or latch changes."""
import argparse
from collections import deque
import json
import time

from brain.configuration import APP_ROOT, load_config
from brain.replanner import usable_charge
from brain.visual_deadline import VisualDeadline
from .core import settings
from .observer import LocalObserver


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class Streams:
    def __init__(self, cfg):
        self.images = deque(maxlen=30)
        self.detections = deque(maxlen=30)
        self.battery = None
        self.image_limit = cfg["real"].get("image_timeout_s", 1)
        self.detect_limit = cfg["real"].get("detection_timeout_s", 1)
        self.count = 0

    def image(self, msg):
        t = stamp(msg)
        if msg.data and t > 0 and (not self.images or t > self.images[-1][0]):
            self.images.append((t, bytes(msg.data)))
            self.count += 1

    def detector(self, msg):
        if msg.header.frame_id == "camera_optical_frame":
            self.detections.append(stamp(msg))

    def charge(self, msg):
        self.battery = msg

    def latest(self, now):
        if not self.images or not -.1 <= (now - self.images[-1][0]) / 1e9 <= self.image_limit:
            raise RuntimeError("未收到新鲜相机帧")
        matched = set(self.detections)
        for t, jpg in reversed(self.images):
            if t in matched and -.1 <= (now - t) / 1e9 <= self.detect_limit:
                return t, jpg
        raise RuntimeError("找不到时间戳完全一致的新鲜图像和检测消息")

    def battery_pct(self, now):
        b = self.battery
        if not b or not b.present or not -.1 <= (now-stamp(b))/1e9 <= 2 or not usable_charge(100*b.percentage):
            raise RuntimeError("电量反馈缺失、过期或不足 15%")
        return round(100*b.percentage, 1)


def check(node, spin, cfg, observer):
    from sensor_msgs.msg import CompressedImage, BatteryState
    from vision_msgs.msg import Detection2DArray
    from rclpy.qos import qos_profile_sensor_data

    streams = Streams(cfg)
    node.create_subscription(CompressedImage, "/image_raw/compressed", streams.image, qos_profile_sensor_data)
    node.create_subscription(Detection2DArray, "/detections", streams.detector, 10)
    node.create_subscription(BatteryState, "/battery_state", streams.charge, qos_profile_sensor_data)
    now = lambda: node.get_clock().now().nanoseconds
    deadline = VisualDeadline()
    deadline.configure(cfg["brain"].get("visual_frame_timeout_s", 5))
    start = time.monotonic()
    while time.monotonic() - start < 5:
        spin(node, timeout_sec=.05)
    hz = streams.count / (time.monotonic() - start)
    percent = streams.battery_pct(now())
    source, jpeg = streams.latest(now())
    deadline.start((now() - source)/1e9)

    def guard():
        # Drain callbacks while the model works without accepting a different frame.
        for _ in range(12):
            spin(node, timeout_sec=0)
        streams.latest(now())
        streams.battery_pct(now())

    result = deadline.observe(observer, jpeg, guard)
    return {"status": "ok", "camera_hz": round(hz, 1), "battery_pct": percent,
            "paired_stamp_ns": source, "model": result["model"], "inference_ms": result["latency_ms"],
            "frame_ms": round(deadline.elapsed()*1000), "limit_ms": round(1000*deadline.limit)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=APP_ROOT / "brain/config_exhibit.yaml")
    args = parser.parse_args()
    try:
        import rclpy
        config = load_config(args.config)
        observer = LocalObserver(settings())
        observer.preflight()
        rclpy.init(args=[])
        node = rclpy.create_node("auditbot_visual_check")
        try:
            print(json.dumps(check(node, rclpy.spin_once, config, observer), ensure_ascii=False))
        finally:
            node.destroy_node()
            rclpy.shutdown()
    except Exception as exc:
        parser.error(f"视觉联调检查未通过 · {exc}")


if __name__ == "__main__":
    main()
