"""Keep raw /scan; mask only a small disk strictly inside the measured robot body."""
import argparse
import copy
import json
import math
from pathlib import Path


def self_filter_geometry(cfg):
    radius = cfg.get("real", {}).get("scan_self_filter_radius_m", 0)
    if isinstance(radius, bool) or not isinstance(radius, (int, float)) or not math.isfinite(radius):
        raise ValueError("scan_self_filter_radius_m must be finite")
    if radius == 0:
        return None
    if not 0 < radius <= .06:
        raise ValueError("self-echo filter radius must be in (0, 0.06] m")
    mount, safety = cfg["real"]["laser_mount"], cfg["safety"]
    values = [mount[k] for k in ("x", "y", "yaw", "roll", "pitch")]
    values += [safety["footprint_length"], safety["footprint_width"]]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        raise ValueError("self-echo filter requires finite measured mounting and body dimensions")
    x, y, yaw, roll, pitch, length, width = values
    if abs(roll) > 1e-6 or abs(pitch) > 1e-6:
        raise ValueError("self-echo filter requires a horizontal laser")
    half_length, half_width = length/2 - .01, width/2 - .01
    # The ENTIRE filter disk must be at least 1 cm inside the physical body.
    if radius > min(half_length-abs(x), half_width-abs(y)):
        raise ValueError("self-echo filter disk crosses the inner body boundary")
    return radius, x, y, yaw, half_length, half_width


class SelfEchoFilter:
    def __init__(self, cfg):
        self.geometry = self_filter_geometry(cfg)
        if self.geometry is None:
            raise ValueError("self-echo filter is not enabled")
        self.removed_last = self.removed_total = 0

    def filter(self, message):
        if (message.header.frame_id != "laser" or
            not all(math.isfinite(v) for v in (message.angle_min, message.angle_increment,
                                               message.range_min, message.range_max)) or
            message.angle_increment <= 0 or not 0 <= message.range_min < message.range_max):
            raise ValueError("invalid raw laser scan geometry/frame")
        radius, x, y, yaw, half_length, half_width = self.geometry
        result = copy.deepcopy(message)
        self.removed_last = 0
        for i, r in enumerate(message.ranges):
            if not math.isfinite(r) or not message.range_min <= r <= min(radius, message.range_max):
                continue
            angle = message.angle_min + i*message.angle_increment + yaw
            px, py = x+r*math.cos(angle), y+r*math.sin(angle)
            if abs(px) < half_length and abs(py) < half_width:
                # NaN is ignored, never treated as a free ray behind the body.
                result.ranges[i] = math.nan
                self.removed_last += 1
        self.removed_total += self.removed_last
        return result


def main():
    import rclpy
    import yaml
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    engine = SelfEchoFilter(yaml.safe_load(Path(args.config).read_text()))
    rclpy.init()
    node = Node("auditbot_scan_self_filter")
    pub = node.create_publisher(LaserScan, "/scan_nav", qos_profile_sensor_data)
    status = node.create_publisher(String, "/scan_self_filter/state", 10)
    def receive(message):
        try:
            pub.publish(engine.filter(message))
        except ValueError as error:
            node.get_logger().error(str(error))
    node.create_subscription(LaserScan, "/scan", receive, qos_profile_sensor_data)
    node.create_timer(1., lambda: status.publish(String(data=json.dumps({
        "radius_m": engine.geometry[0], "removed_last": engine.removed_last,
        "removed_total": engine.removed_total}))))
    node.get_logger().info("/scan -> /scan_nav: self echoes <= 6 cm strictly inside measured body; source stamps preserved")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
