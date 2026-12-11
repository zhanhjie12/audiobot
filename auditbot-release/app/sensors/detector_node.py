"""Optional local YOLO weights -> Detection2DArray, preserving image source time."""
import argparse
import math
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose


class Detector(Node):
    def __init__(self, model_path, conf=.6):
        super().__init__("auditbot_detector")
        if not Path(model_path).is_file():
            raise ValueError("provide existing local model weights; no model auto-download")
        import torch
        torch.set_num_threads(2)  # Leave CPU capacity for localization, safety and camera callbacks.
        from ultralytics import YOLO
        self.model, self.conf = YOLO(str(model_path)), conf
        self.latest, self.last_stamp = None, None
        self.pub = self.create_publisher(Detection2DArray, "/detections", 1)
        self.create_subscription(CompressedImage, "/image_raw/compressed", self.receive, qos_profile_sensor_data)
        # Small input leaves headroom for navigation; keep two results per
        # second so source timestamps stay within the brain's 1 s freshness limit.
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
        results = self.model.predict(frame, conf=self.conf, device="cpu", imgsz=320, max_det=10, verbose=False)
        out = Detection2DArray()
        out.header = msg.header
        for box in results[0].boxes:
            x1, y1, x2, y2 = map(float, box.xyxy[0])
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x, det.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            det.bbox.size_x, det.bbox.size_y = x2 - x1, y2 - y1
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = str(int(box.cls[0]))
            result.hypothesis.score = float(box.conf[0])
            det.results = [result]
            out.detections.append(det)
        # Old inference results retain old stamps and will be rejected by the brain.
        self.pub.publish(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--conf", type=float, default=.6, help="Minimum detection confidence (0, 1]")
    args = parser.parse_args()
    if not math.isfinite(args.conf) or not 0 < args.conf <= 1:
        parser.error("--conf must be finite and in (0, 1]")
    rclpy.init()
    node = None
    try:
        node = Detector(args.model, conf=args.conf)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
