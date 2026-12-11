"""Verify odometry-to-TF on an isolated ROS domain, with no motor commands."""
import importlib.util
import math
from pathlib import Path
import time
import unittest

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

source = Path(__file__).resolve().parents[1] / 'scripts' / 'odom_to_tf.py'
spec = importlib.util.spec_from_file_location('odom_to_tf', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def odom():
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_link'
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456789
    msg.pose.pose.position.x = 0.7
    msg.pose.pose.position.y = -0.2
    msg.pose.pose.orientation.z = 2 * math.sin(math.pi / 4)
    msg.pose.pose.orientation.w = 2 * math.cos(math.pi / 4)
    return msg


class TransformTests(unittest.TestCase):
    def test_preserves_measurement_stamp_pose_and_normalizes_rotation(self):
        msg = odom()
        tf = module.odometry_transform(msg)
        self.assertEqual(tf.header, msg.header)
        self.assertEqual(tf.child_frame_id, 'base_link')
        self.assertEqual(tf.transform.translation.x, 0.7)
        self.assertEqual(tf.transform.translation.y, -0.2)
        self.assertAlmostEqual(tf.transform.rotation.z, math.sin(math.pi / 4))
        self.assertAlmostEqual(tf.transform.rotation.w, math.cos(math.pi / 4))

    def test_rejects_invalid_pose_and_wrong_frames(self):
        cases = [('frame', None), ('child', None), ('nan', math.nan),
                 ('inf', math.inf), ('zero_quaternion', None)]
        for case, value in cases:
            with self.subTest(case=case):
                msg = odom()
                if case == 'frame': msg.header.frame_id = 'map'
                elif case == 'child': msg.child_frame_id = 'base_footprint'
                elif case in ('nan', 'inf'): msg.pose.pose.position.x = value
                else:
                    msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = 0.0
                self.assertIsNone(module.odometry_transform(msg))

    def test_ros_delivery_changes_with_odom_and_stops_when_input_stops(self):
        rclpy.init(domain_id=89)
        node = module.OdometryTF()
        peer = rclpy.create_node('tf_test_peer')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(peer)
        received = []
        subscription = peer.create_subscription(
            TFMessage, '/tf', lambda m: received.extend(m.transforms), 10)
        pub = peer.create_publisher(Odometry, '/odom', qos_profile_sensor_data)

        def spin_for(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=0.02)

        try:
            until = time.monotonic() + 5
            while (pub.get_subscription_count() == 0 or
                   node.broadcaster.pub_tf.get_subscription_count() == 0):
                executor.spin_once(timeout_sec=0.02)
                self.assertLess(time.monotonic(), until, 'DDS discovery timeout')
            msg = odom()
            pub.publish(msg)
            spin_for(0.3)
            self.assertEqual(len(received), 1)
            self.assertEqual(received[-1].header.stamp, msg.header.stamp)
            msg.pose.pose.position.x = 1.2
            msg.header.stamp.sec = 124
            pub.publish(msg)
            spin_for(0.3)
            self.assertEqual(len(received), 2)
            self.assertEqual(received[-1].transform.translation.x, 1.2)
            self.assertEqual(received[-1].header.stamp, msg.header.stamp)
            spin_for(0.4)
            self.assertEqual(len(received), 2, 'No fabricated heartbeat TF')
        finally:
            executor.shutdown()
            peer.destroy_subscription(subscription)
            peer.destroy_node()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(verbosity=2)
