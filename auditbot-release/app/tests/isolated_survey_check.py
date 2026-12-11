"""Synthetic map/corner capture, Domain 92 only. Never connect to the real MCU."""
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
import time

if os.environ.get("ROS_DOMAIN_ID") != "92":
    raise SystemExit("This synthetic survey test requires ROS_DOMAIN_ID=92")

import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import TransformBroadcaster


def main():
    root = Path(__file__).resolve().parents[1]
    rclpy.init()
    node = rclpy.create_node("synthetic_survey_scene")
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    map_pub = node.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clicks = node.create_publisher(PointStamped, "/clicked_point", 10)
    tf = TransformBroadcaster(node)
    current = [.3, .3]
    def send():
        stamp = node.get_clock().now().to_msg()
        odom = Odometry(); odom.header.frame_id = "odom"; odom.child_frame_id = "base_link"
        odom.header.stamp = stamp; odom.pose.pose.orientation.w = 1.
        odom.pose.pose.position.x, odom.pose.pose.position.y = current
        odom_pub.publish(odom)
        scan = LaserScan(); scan.header.frame_id = "laser"; scan.header.stamp = stamp
        scan.angle_increment = .1; scan.range_min = .02; scan.range_max = 25.; scan.ranges = [2.]*63
        scan_pub.publish(scan)
        grid = OccupancyGrid(); grid.header.frame_id = "map"; grid.header.stamp = stamp
        grid.info.width = grid.info.height = 150; grid.info.resolution = .02
        grid.info.origin.orientation.w = 1.; grid.data = [0]*22500
        map_pub.publish(grid)
        transforms = []
        for parent, child, offset in (("map", "odom", (0., 0.)), ("odom", "base_link", current)):
            msg = TransformStamped(); msg.header.frame_id = parent; msg.child_frame_id = child; msg.header.stamp = stamp
            msg.transform.translation.x, msg.transform.translation.y = offset; msg.transform.rotation.w = 1.
            transforms.append(msg)
        tf.sendTransform(transforms)
    node.create_timer(.05, send)
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix="auditbot-survey-domain92-") as tmp:
            directory = Path(tmp)/"new_map"
            first = "--mark-home-first" in sys.argv
            process = subprocess.Popen([sys.executable, str(root/"launch/record_mapping_points.py"), "--output", str(directory)]+
                (["--mark-home-first"] if first else []), stdin=subprocess.PIPE,
                env=dict(os.environ, PYTHONUNBUFFERED="1"), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            lines = queue.Queue(); output = []
            def read():
                for line in process.stdout: lines.put(line)
            reader = threading.Thread(target=read, daemon=True); reader.start()
            deadline = time.monotonic()+35; pending = []; next_click = 0
            corners = [(0.,2.), (0.,0.), (2.,0.), (2.,2.)]
            while time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.02)
                while not lines.empty():
                    line = lines.get(); output.append(line)
                    if "原地停车并退出键盘节点" in line:
                        current[:] = [1.3, 1.3]
                        process.stdin.write("\n"); process.stdin.flush()
                    if "请先点击A角3次" in line:
                        pending = [point for point in corners for _ in range(3)]
                        next_click = time.monotonic()+.3
                if pending and time.monotonic() >= next_click:
                    point = pending.pop(0)
                    msg = PointStamped(); msg.header.frame_id = "map"; msg.header.stamp = node.get_clock().now().to_msg()
                    msg.point.x, msg.point.y = point
                    clicks.publish(msg); next_click = time.monotonic()+.3
            if process.poll() is None:
                process.terminate(); process.wait(timeout=3)
                raise AssertionError("Survey timed out: "+"".join(output))
            reader.join(timeout=1)
            while not lines.empty(): output.append(lines.get())
            assert process.returncode == 0, "".join(output)
            result = json.loads((directory/"points.json").read_text())
            assert result["corner_labels"] == ["A","B","C","D"]
            assert result["checks"]["nearest_home_corner"] == "B"
            assert abs(result["home"]["x"]-.3) < .001
            assert abs(result["home"]["y"]-.3) < .001
            if first:
                assert result["home_source"].startswith("startup")
                assert abs(result["capture_pose_map"][0]-1.3) < .001
            assert Path(result["map_yaml"]).is_file()
            assert result["arena_confirmed"] is False
            assert node.count_publishers("/cmd_vel") == 0
            print(json.dumps({"isolated_domain":92,"label_order_preserved":True,"real_tf_home_recorded":True,
                "same_session_map_saved":True,"nearest_home_corner":"B","velocity_publishers":0,
                "startup_home_preserved_without_return":first}))
    finally:
        if process and process.poll() is None: process.terminate(); process.wait(timeout=3)
        if process and process.stdout: process.stdout.close()
        if process and process.stdin: process.stdin.close()
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__": main()
