"""Local camera detection -> Detection2DArray, preserving image source time."""
import argparse
import math
from pathlib import Path
import sys
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sensors.detection_models import DEPENDENCIES, create_predictor


class Detector(Node):
    def __init__(self, model_path, conf=.6, backend="yolo"):
        predict = create_predictor(backend, model_path, conf)
        super().__init__("auditbot_detector")
        self.predict = predict
        self.get_logger().info(f"Camera detection backend: {backend}")
        self.latest, self.last_stamp = None, None
        self.pub = self.create_publisher(Detection2DArray, "/detections", 1)
        self.create_subscription(CompressedImage, "/image_raw/compressed", self.receive, qos_profile_sensor_data)
        # Sample the latest image at up to 2 Hz. Never refresh its source stamp.
        self.create_timer(.5, self.detect)

    def receive(self, msg):
        self.latest = msg

    def detect(self):
        msg = self.latest
        if msg is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if stamp == self.last_stamp or not -.1 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= 1:
            return
        self.last_stamp = stamp
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        out = Detection2DArray()
        out.header = msg.header
        for (x1, y1, x2, y2), label, score in self.predict(frame):
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x, det.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            det.bbox.size_x, det.bbox.size_y = x2 - x1, y2 - y1
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = label
            result.hypothesis.score = score
            det.results = [result]
            out.detections.append(det)
        # Old inference results retain old stamps and will be rejected by the brain.
        self.pub.publish(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--backend", choices=DEPENDENCIES, default="yolo")
    parser.add_argument("--conf", type=float, default=.6, help="Minimum detection confidence (0, 1]")
    args = parser.parse_args()
    if not math.isfinite(args.conf) or not 0 < args.conf <= 1:
        parser.error("--conf must be finite and in (0, 1]")
    rclpy.init()
    node = None
    try:
        node = Detector(args.model, conf=args.conf, backend=args.backend)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
