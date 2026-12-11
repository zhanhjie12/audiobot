"""C05 ROS2 YOLO ONNX detector; run on the Raspberry Pi after ROS setup.

Expected export: Ultralytics-style raw detection output [1, 4+C, N] (or
[1, N, 4+C]), 320x320 RGB, normalized float input. NMS is done here.
Unsupported exports fail explicitly instead of publishing incorrect boxes.
"""
from __future__ import annotations

import time
from collections import deque

from edge_gateway.vision_core import filter_detections


def main():
    import cv2
    import numpy as np
    import onnxruntime as ort
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

    class Detector(Node):
        def __init__(self):
            super().__init__('robot_detector')
            self.declare_parameter('model_path', '')
            self.declare_parameter('labels', ['cup', 'person', 'chair'])
            self.declare_parameter('confidence', 0.5)
            self.declare_parameter('nms_iou', 0.45)
            model = self.get_parameter('model_path').value
            if not model:
                raise ValueError('model_path must point to a tested 320x320 YOLO ONNX export')
            self.labels = list(self.get_parameter('labels').value)
            self.confidence = float(self.get_parameter('confidence').value)
            self.nms_iou = float(self.get_parameter('nms_iou').value)
            self.session = ort.InferenceSession(model, providers=['CPUExecutionProvider'])
            inputs = self.session.get_inputs()
            if len(inputs) != 1 or list(inputs[0].shape[1:]) != [3, 320, 320]:
                raise ValueError('expected one NCHW 3x320x320 model input')
            self.input_name = inputs[0].name
            self.bridge = CvBridge()
            self.publisher = self.create_publisher(Detection2DArray, '/detections', 10)
            image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscription = self.create_subscription(Image, '/image_raw', self.on_image,
                                                         image_qos)
            self.times = deque()

        def on_image(self, image):
            frame = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
            height, width = frame.shape[:2]
            rgb = cv2.cvtColor(cv2.resize(frame, (320, 320)), cv2.COLOR_BGR2RGB)
            tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
            output = np.asarray(self.session.run(None, {self.input_name: tensor})[0])
            if output.ndim != 3 or output.shape[0] != 1:
                raise ValueError('unsupported ONNX detection output shape')
            rows = output[0]
            channels = 4 + len(self.labels)
            if rows.shape[0] == channels:
                rows = rows.T
            elif rows.shape[1] != channels:
                raise ValueError('model output classes do not match labels parameter')
            candidates = []
            for row in rows:
                class_id = int(np.argmax(row[4:]))
                score = float(row[4 + class_id])
                cx, cy, bw, bh = map(float, row[:4])
                candidates.append((class_id, score, cx - bw / 2, cy - bh / 2,
                                   cx + bw / 2, cy + bh / 2))
            result = Detection2DArray()
            result.header = image.header  # preserve the camera timestamp and frame
            for item in filter_detections(candidates, width, height, confidence=self.confidence,
                                          nms_iou=self.nms_iou):
                x1, y1, x2, y2 = item['bbox']
                detection = Detection2D()
                detection.header = image.header
                detection.bbox.center.position.x = (x1 + x2) / 2
                detection.bbox.center.position.y = (y1 + y2) / 2
                detection.bbox.size_x = x2 - x1
                detection.bbox.size_y = y2 - y1
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = self.labels[item['class_id']]
                hypothesis.hypothesis.score = item['confidence']
                detection.results.append(hypothesis)
                result.detections.append(detection)
            self.publisher.publish(result)
            now = time.monotonic()
            self.times.append(now)
            while self.times and now - self.times[0] > 30:
                self.times.popleft()
            if len(self.times) > 1 and len(self.times) % 30 == 0:
                self.get_logger().info(f'30-second rolling FPS: {(len(self.times)-1)/(now-self.times[0]):.2f}')

    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
