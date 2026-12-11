#!/usr/bin/env python3
"""Broadcast the MCU odometry pose with its original measurement timestamp."""
import math
import signal

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def odometry_transform(message):
    # Keep a single, documented tree. Reject unexpected frames rather than
    # silently attaching simulation/another robot to this physical base.
    if message.header.frame_id != 'odom' or message.child_frame_id != 'base_link':
        return None
    pose = message.pose.pose
    q = pose.orientation
    values = (pose.position.x, pose.position.y, pose.position.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        return None
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if norm < 1e-6:
        return None
    transform = TransformStamped()
    transform.header = message.header
    transform.child_frame_id = message.child_frame_id
    transform.transform.translation.x = pose.position.x
    transform.transform.translation.y = pose.position.y
    transform.transform.translation.z = pose.position.z
    transform.transform.rotation.x = q.x / norm
    transform.transform.rotation.y = q.y / norm
    transform.transform.rotation.z = q.z / norm
    transform.transform.rotation.w = q.w / norm
    return transform


class OdometryTF(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, '/odom', self.receive, qos_profile_sensor_data)
        self.get_logger().info('Broadcasting odom -> base_link from /odom; preserving MCU timestamps')

    def receive(self, message):
        transform = odometry_transform(message)
        if transform is not None:
            stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            skew_s = (self.get_clock().now().nanoseconds - stamp_ns) / 1_000_000_000
            if abs(skew_s) > 1.0:
                self.get_logger().warning(
                    f'/odom clock offset is {skew_s:.1f} s; press MCU RESET to '
                    'resynchronize with the Agent before combining TF with /scan',
                    throttle_duration_sec=5.0)
            self.broadcaster.sendTransform(transform)
        # No timer or extrapolation: a lost /odom stream must not acquire a new
        # timestamp and falsely appear alive to downstream consumers.


def main():
    rclpy.init()
    node = OdometryTF()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The terminal and launch can both deliver SIGINT. Finish releasing
        # ROS resources even when the second signal arrives during cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
