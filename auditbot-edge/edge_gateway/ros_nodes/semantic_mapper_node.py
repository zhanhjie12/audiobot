"""C06 ROS2 semantic mapper: stamped detections + camera info + map TF.

Requires the detector's original-pixel boxes and a calibrated CameraInfo.
The range remains an explicit assumption until a depth sensor is connected.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from edge_gateway.semantic_mapping import atomic_write_map, project_pixel, register_observation


def _seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def main():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener, TransformException
    from vision_msgs.msg import Detection2DArray
    from visualization_msgs.msg import Marker, MarkerArray

    class Mapper(Node):
        def __init__(self):
            super().__init__('semantic_mapper')
            for name, value in [('map_path', 'data/semantic_map.json'), ('confidence', 0.5),
                                ('merge_radius_m', 1.0), ('assumed_range_m', 1.0),
                                ('camera_forward_m', 0.0), ('camera_left_m', 0.0)]:
                self.declare_parameter(name, value)
            self.path = Path(self.get_parameter('map_path').value)
            self.objects = []
            if self.path.exists():
                data = json.loads(self.path.read_text(encoding='utf-8'))
                if not isinstance(data, dict) or not isinstance(data.get('objects'), list):
                    raise ValueError('existing semantic map must contain an objects list')
                self.objects = data['objects']
            self.info = None
            self.image = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image, '/image_raw', self.on_image, image_qos)
            self.create_subscription(CameraInfo, '/camera_info', self.on_info, 10)
            self.create_subscription(Detection2DArray, '/detections', self.on_detections, 10)
            self.markers = self.create_publisher(MarkerArray, '/semantic_markers', 10)

        def on_image(self, message):
            self.image = message

        def on_info(self, message):
            self.info = message

        def on_detections(self, message):
            if self.info is None or self.image is None:
                self.get_logger().warn('waiting for /image_raw and /camera_info')
                return
            image, info = self.image, self.info
            stamp = _seconds(message.header.stamp)
            if (abs(stamp - _seconds(image.header.stamp)) > 0.1 or
                    abs(stamp - _seconds(info.header.stamp)) > 0.1 or
                    image.width != info.width or image.height != info.height):
                self.get_logger().warn('image/detection/camera_info timestamp or size mismatch')
                return
            fx, cx = float(info.k[0]), float(info.k[2])
            if fx <= 0 or not math.isfinite(fx) or not math.isfinite(cx):
                self.get_logger().warn('invalid camera intrinsics')
                return
            try:
                transform = self.tf_buffer.lookup_transform('map', 'base_link',
                    Time.from_msg(message.header.stamp), timeout=Duration(seconds=0.2))
            except TransformException as exc:
                self.get_logger().warn(f'map->base_link TF unavailable at detection time: {exc}')
                return
            translation = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            changed = False
            for detection in message.detections:
                if not detection.results:
                    continue
                best = max(detection.results, key=lambda item: item.hypothesis.score)
                score = float(best.hypothesis.score)
                if score < float(self.get_parameter('confidence').value):
                    continue
                u = float(detection.bbox.center.position.x)
                try:
                    x, y, _ = project_pixel(u, image.width, info.width, fx, cx,
                        translation.x, translation.y, yaw,
                        float(self.get_parameter('assumed_range_m').value),
                        float(self.get_parameter('camera_forward_m').value),
                        float(self.get_parameter('camera_left_m').value))
                    register_observation(self.objects, str(best.hypothesis.class_id), x, y,
                        score, merge_radius_m=float(self.get_parameter('merge_radius_m').value))
                    changed = True
                except ValueError as exc:
                    self.get_logger().warn(f'detection rejected: {exc}')
            if changed:
                atomic_write_map(self.path, self.objects)
                group = MarkerArray()
                for index, obj in enumerate(self.objects):
                    marker = Marker()
                    marker.header.frame_id = 'map'
                    marker.header.stamp = message.header.stamp
                    marker.ns = 'semantic_targets'
                    marker.id = index
                    marker.type = Marker.SPHERE
                    marker.action = Marker.ADD
                    marker.pose.position.x = obj['x']
                    marker.pose.position.y = obj['y']
                    marker.pose.orientation.w = 1.0
                    marker.scale.x = marker.scale.y = marker.scale.z = 0.15
                    marker.color.a = 1.0
                    marker.color.g = 0.8
                    marker.color.b = 1.0
                    group.markers.append(marker)
                self.markers.publish(group)

    rclpy.init()
    node = Mapper()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
