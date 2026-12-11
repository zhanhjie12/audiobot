"""Explicit S-point initialization; never releases estop or sends motion goals."""
import argparse
import json
import math
from pathlib import Path
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--at-s', required=True, action='store_true',
                        help='Confirm robot is physically at S with its original heading')
    args = parser.parse_args()
    cfg = yaml.safe_load((ROOT / 'brain/config_exhibit.yaml').read_text())
    with urllib.request.urlopen('http://127.0.0.1:5000/health', timeout=5) as response:
        health = json.load(response)
    if health.get('mode') != 'ros' or health.get('busy') or not health.get('estop'):
        raise RuntimeError('需要后端空闲且急停锁存；未发布位姿')
    rclpy.init()
    node = rclpy.create_node('auditbot_initialize_confirmed_s')
    samples = {}
    def receive(kind, message):
        if kind == 'motor':
            try:
                state = json.loads(message.data)
                if not isinstance(state, dict):
                    return
            except ValueError:
                # A damaged packet cannot refresh the last valid sample.
                return
        samples[kind] = (message, time.monotonic())
    node.create_subscription(Odometry, '/odom', lambda m: receive('odom', m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', lambda m: receive('scan', m), qos_profile_sensor_data)
    node.create_subscription(String, '/motor_status', lambda m: receive('motor', m), qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: receive('pose', m), 10)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    amcl = node.create_client(GetState, '/amcl/get_state')
    navigator = node.create_client(GetState, '/bt_navigator/get_state')
    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
    def lifecycle(client):
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f'ROS服务不可达：{client.srv_name}')
        future = client.call_async(GetState.Request())
        deadline = time.monotonic() + 4
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise RuntimeError(f'ROS服务无响应：{client.srv_name}')
        return future.result().current_state.label
    def ensure_stopped():
        message, received = samples.get('motor', (None, 0))
        if message is None or time.monotonic() - received > 1.5:
            raise RuntimeError('底盘状态未收到或过期；未发布位姿')
        motor = json.loads(message.data)
        if not motor.get('ready') or not motor.get('estop') or motor.get('active') or motor.get('fault') != 'none':
            raise RuntimeError('底盘未就绪或急停未锁存；未发布位姿')
        for kind, limit in [('odom', .3), ('scan', .5)]:
            message, received = samples.get(kind, (None, 0))
            if message is None or time.monotonic() - received > limit:
                raise RuntimeError(f'{kind}没有新鲜数据；未发布位姿')
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            age = node.get_clock().now().nanoseconds / 1e9 - stamp
            if not -.1 <= age <= limit:
                raise RuntimeError(f'{kind}时间偏差 {age:.3f} 秒；先检查时间同步/ESP32 RESET，未发布位姿')
        v = samples['odom'][0].twist.twist
        if not all(math.isfinite(x) for x in (v.linear.x, v.linear.y, v.angular.z)) or math.hypot(v.linear.x, v.linear.y) >= .01 or abs(v.angular.z) >= .02:
            raise RuntimeError('小车尚未停稳；未发布位姿')
        return motor['encoder_counts']
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            spin(.1)
            if all(k in samples for k in ('odom', 'scan', 'motor')) and pub.get_subscription_count():
                break
        if not pub.get_subscription_count() or lifecycle(amcl) != 'active':
            raise RuntimeError('AMCL尚未激活/未订阅初始位姿；未发布位姿')
        spin(.5)
        encoders = ensure_stopped()
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        # A slightly earlier stamp avoids extrapolating beyond the latest odom.
        message.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=.2)).to_msg()
        message.pose.pose.position.x = float(cfg['arena']['start']['x'])
        message.pose.pose.position.y = float(cfg['arena']['start']['y'])
        yaw = float(cfg['arena'].get('start_yaw', 0))
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        message.pose.covariance[0] = message.pose.covariance[7] = .01
        message.pose.covariance[35] = .03
        sent = time.monotonic()
        pub.publish(message)
        deadline = time.monotonic() + 35
        while time.monotonic() < deadline:
            spin(.5)
            if ensure_stopped() != encoders:
                raise RuntimeError('初始化期间编码器变化；需要重新确认现场位姿')
            pose, received = samples.get('pose', (None, 0))
            if pose is not None and received > sent and lifecycle(navigator) == 'active':
                p = pose.pose.pose.position
                print(json.dumps({'status': 'ready', 'amcl': 'active', 'bt_navigator': 'active',
                                  'pose': {'x': p.x, 'y': p.y}, 'estop': True,
                                  'motion_commands_sent': 0}, ensure_ascii=False))
                break
        else:
            raise RuntimeError('当前位姿或导航激活未在35秒内确认；保持急停')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
