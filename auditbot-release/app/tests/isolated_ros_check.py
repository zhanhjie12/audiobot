#!/usr/bin/env python3
"""ROS safety integration with a synthetic MCU. Domain 91 only, never Domain 0."""
import copy
import json
import os
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
if os.environ.get("ROS_DOMAIN_ID") != "91":
    raise SystemExit("This synthetic control test requires ROS_DOMAIN_ID=91")
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String
from tf2_ros import TransformBroadcaster
import yaml
from safety.safety_gate_node import SafetyGate


def main():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "brain/config.yaml").read_text())
    cfg["real"].update(mounting_confirmed=True, arena_confirmed=True)
    rclpy.init()
    gate = SafetyGate(cfg)
    peer = rclpy.create_node("synthetic_mcu")
    executor = SingleThreadedExecutor()
    executor.add_node(gate); executor.add_node(peer)
    latest = {"state": {}, "speed": 0.0, "mcu_estop": True, "brain": True, "operator": True, "command": 0.0}
    pubs = {name:peer.create_publisher(kind, topic, 10) for name, kind, topic in (
        ("brain", Empty, "/agent/heartbeat"), ("operator", Empty, "/agent/operator_heartbeat"),
        ("raw", Twist, "/cmd_vel_raw"), ("estop", Bool, "/estop"),
        ("odom", Odometry, "/odom"), ("scan", LaserScan, "/scan"),
        ("pose", PoseWithCovarianceStamped, "/amcl_pose"), ("motor", String, "/motor_status"))}
    tf = TransformBroadcaster(peer)
    peer.create_subscription(String, "/safety/state", lambda m:latest.update(state=json.loads(m.data)), 10)
    peer.create_subscription(Twist, "/cmd_vel", lambda m:latest.update(speed=m.linear.x), 10)
    peer.create_subscription(Bool, "/emergency_stop", lambda m:latest.update(mcu_estop=m.data), 10)
    def send():
        stamp = peer.get_clock().now().to_msg()
        odom = Odometry(); odom.header.stamp=stamp; odom.header.frame_id="odom"; odom.child_frame_id="base_link"; odom.pose.pose.orientation.w=1.0
        pubs["odom"].publish(odom)
        scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id="laser";scan.angle_increment=.01;scan.range_min=.02;scan.range_max=25.0;scan.ranges=[2.0]
        pubs["scan"].publish(scan)
        pose=PoseWithCovarianceStamped();pose.header.stamp=stamp;pose.header.frame_id="map";pose.pose.pose.position.x=1.0;pose.pose.pose.position.y=1.0;pose.pose.pose.orientation.w=1.0
        pose.pose.covariance[0]=pose.pose.covariance[7]=pose.pose.covariance[35]=.001
        pubs["pose"].publish(pose)
        pubs["motor"].publish(String(data=json.dumps({"ready":True,"fault":"none","key1":False,"estop":latest["mcu_estop"]})))
        if latest["brain"]:pubs["brain"].publish(Empty())
        if latest["operator"]:pubs["operator"].publish(Empty())
        raw=Twist();raw.linear.x=latest["command"];pubs["raw"].publish(raw)
        transforms=[]
        for parent,child,offset in (("map","odom",1.0),("odom","base_link",0.0)):
            t=TransformStamped();t.header.stamp=stamp;t.header.frame_id=parent;t.child_frame_id=child;t.transform.translation.x=t.transform.translation.y=offset;t.transform.rotation.w=1.0;transforms.append(t)
        tf.sendTransform(transforms)
    peer.create_timer(.05,send)
    def wait_for(condition, seconds=4):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            if condition():return
        raise AssertionError(str(latest))
    def settle(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)
    try:
        wait_for(lambda:latest["state"].get("ready"))
        assert latest["state"]["estop"] and latest["speed"] == 0
        pubs["estop"].publish(Bool(data=False))
        wait_for(lambda:not latest["mcu_estop"] and not latest["state"].get("estop",True))
        settle(.15)
        assert latest["speed"] == 0
        latest["command"]=.05
        wait_for(lambda:latest["speed"] == .05)
        latest["operator"]=False
        wait_for(lambda:latest["state"].get("estop") and latest["mcu_estop"] and latest["speed"] == 0)
        print("PASS: operator heartbeat loss stops synthetic MCU and latches")
        latest["operator"]=True;latest["command"]=0.0;settle(.25)
        assert latest["state"]["estop"]
        pubs["estop"].publish(Bool(data=False))
        wait_for(lambda:not latest["mcu_estop"] and not latest["state"].get("estop",True))
        settle(.15);assert latest["speed"] == 0
        rogue=peer.create_publisher(Twist,"/cmd_vel",10)
        wait_for(lambda:latest["state"].get("estop") and latest["mcu_estop"])
        print("PASS: second cmd_vel publisher locks MCU even while stationary")
        peer.destroy_publisher(rogue)
        print("PASS: startup stop, explicit release, no old speed replay, TF and feedback readiness")
    finally:
        executor.remove_node(gate);executor.remove_node(peer)
        gate.destroy_node();peer.destroy_node();executor.shutdown();rclpy.try_shutdown()


if __name__ == "__main__":main()
