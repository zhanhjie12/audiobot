#!/usr/bin/env python3
"""Publish USB camera preview for AuditBot without assuming a mounting transform.

The camera's optical frame is intentionally unconnected to base_link until its
physical position and orientation are fixed and measured.
"""
from __future__ import annotations

import argparse
import os

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


DEFAULT_DEVICE = (
    "/dev/v4l/by-id/"
    "usb-2MP_USB_Camera_2MP_USB_Camera_04434000_P120800_SN0002-video-index0"
)


class UsbCamera(Node):
    def __init__(self, device: str, width: int, height: int, rate: float, quality: int):
        super().__init__("auditbot_usb_camera")
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {device}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.quality = quality
        self.failures = 0
        self.frames = 0
        self.pub = self.create_publisher(
            CompressedImage, "/image_raw/compressed",
            QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.timer = self.create_timer(1.0 / rate, self.publish_frame)
        self.get_logger().info(
            f"camera={os.path.realpath(device)} → /image_raw/compressed; "
            "camera_optical_frame is not calibrated to base_link"
        )

    def publish_frame(self) -> None:
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.failures += 1
            if self.failures >= 10:
                raise RuntimeError("camera failed to provide 10 consecutive frames")
            return
        self.failures = 0
        encoded, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not encoded:
            raise RuntimeError("JPEG encoding failed")
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        msg.format = "bgr8; jpeg compressed bgr8"
        msg.data = jpg.tobytes()
        self.pub.publish(msg)
        self.frames += 1

    def destroy_node(self) -> bool:
        self.cap.release()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=DEFAULT_DEVICE)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument("--quality", type=int, default=75)
    args = parser.parse_args()
    if args.width < 1 or args.height < 1 or not 0 < args.rate <= 30 or not 1 <= args.quality <= 100:
        parser.error("width/height must be positive, rate in (0,30], quality in [1,100]")
    rclpy.init()
    camera = None
    try:
        camera = UsbCamera(args.device, args.width, args.height, args.rate, args.quality)
        rclpy.spin(camera)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if camera is not None:
            camera.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
