#!/usr/bin/env python3
"""Capture four labelled corners and real TF home, then save the same live map.

No velocity, emergency-stop, initialpose or goal publishers are created.
"""
import argparse
from collections import deque
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import select
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.arena_survey import LABELS, average_clicks, check_survey


def main():
    parser = argparse.ArgumentParser(description="同一次SLAM中采四角和起点，并保存新地图；不执行运动")
    parser.add_argument("--output", default=str(ROOT.parent/"maps"/("survey_"+datetime.now().strftime("%Y%m%d_%H%M%S"))))
    parser.add_argument("--mark-home-first", action="store_true", help="先在S处记录起点，保持工具运行；移动建图后原地停车、回车，再采四角，无需返回S")
    args = parser.parse_args()
    folder = Path(args.output).resolve()
    folder.mkdir(parents=True, exist_ok=False)
    import rclpy
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    from safety.safety_gate_node import yaw
    rclpy.init()
    node = rclpy.create_node("auditbot_mapping_survey")
    buffer = Buffer(); listener = TransformListener(buffer, node)
    samples = {}; poses = deque(maxlen=20)
    corners = []; raw = []; current = []; spreads = []
    endpoints = None; armed = False; failure = None
    initial_home = None

    def sample(kind, msg):
        samples[kind] = (time.monotonic(), msg)

    node.create_subscription(Odometry, "/odom", lambda m: sample("odom", m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", lambda m: sample("scan", m), qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, "/map", lambda m: sample("map", m),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def signature():
        result = []
        for topic in ("/map", "/odom"):
            eps = node.get_publishers_info_by_topic(topic)
            if len(eps) != 1:
                raise RuntimeError(topic+"需要唯一发布者")
            result.append(bytes(eps[0].endpoint_gid).hex())
        return result

    def ready(stationary=True):
        now = time.monotonic(); wall = node.get_clock().now().nanoseconds/1e9
        for kind, limit in (("odom", .5), ("scan", .7), ("map", 10)):
            if kind not in samples or now-samples[kind][0] > limit:
                raise RuntimeError(kind+"无新鲜数据")
            msg = samples[kind][1]
            age = wall-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9
            if not -.2 <= age <= limit:
                raise RuntimeError(kind+f"时间戳异常（{age:.1f}秒），采点前先对时")
        odom = samples["odom"][1]; velocity = odom.twist.twist
        if odom.header.frame_id != "odom" or odom.child_frame_id != "base_link" or samples["map"][1].header.frame_id != "map":
            raise RuntimeError("消息坐标系错误")
        speeds = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        if not all(math.isfinite(v) for v in speeds):
            raise RuntimeError("里程计速度无效")
        if stationary and not all(abs(v) < .01 for v in speeds):
            raise RuntimeError("请先停车，再采点")
        if stationary and (node.count_publishers("/cmd_vel") or node.count_publishers("/nav/cmd_vel")):
            raise RuntimeError("请先退出键盘遥控/自主控制节点，再采点")
        tf = buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        age = wall-tf.header.stamp.sec-tf.header.stamp.nanosec/1e9
        if not -.2 <= age <= .7:
            raise RuntimeError("map到base_link位姿时间戳异常")
        pos = (tf.transform.translation.x, tf.transform.translation.y, yaw(tf.transform.rotation))
        if not all(math.isfinite(v) for v in pos):
            raise RuntimeError("位姿无效")
        if stationary and poses and (math.dist(pos[:2], poses[0][:2]) > .03 or
            abs(math.atan2(math.sin(pos[2]-poses[0][2]), math.cos(pos[2]-poses[0][2]))) > math.radians(3)):
            raise RuntimeError("采点期间位姿变化超过3厘米或3度，请核对定位/静止状态并重新采点")
        if endpoints is not None and signature() != endpoints:
            raise RuntimeError("SLAM或底盘已重启，本轮数据不能混用")
        return pos

    def click(msg):
        nonlocal failure
        if not armed or len(corners) == 4:
            return
        try:
            ready()
            if msg.header.frame_id != "map":
                raise ValueError("RViz Fixed Frame必须是map")
            age = node.get_clock().now().nanoseconds/1e9-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9
            if not -1 <= age <= 2:
                raise ValueError("WSL采点时间不一致，请同步Windows/WSL时钟")
            point = [msg.point.x, msg.point.y]
            if not all(math.isfinite(v) for v in point):
                raise ValueError("点坐标无效")
            current.append(point)
            label = LABELS[len(corners)]
            print(f"{label} 第{len(current)}/3次：({point[0]:.3f}, {point[1]:.3f})", flush=True)
            if len(current) == 3:
                try: mean, spread = average_clicks(current)
                except ValueError as error:
                    print(str(error), flush=True); current.clear(); return
                corners.append(mean); raw.append(list(current)); spreads.append(spread); current.clear()
                if len(corners) < 4:
                    print("下一角："+LABELS[len(corners)]+"，请在同一角点击3次", flush=True)
        except ValueError as error:
            print("未接收："+str(error), flush=True)
        except Exception as error:
            failure = str(error)

    node.create_subscription(PointStamped, "/clicked_point", click, 10)

    def pose_mean():
        result = [sum(p[i] for p in poses)/len(poses) for i in (0, 1)]
        result.append(math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses)))
        return result

    def settle():
        began = time.monotonic(); poses.clear()
        while time.monotonic()-began < 20:
            rclpy.spin_once(node, timeout_sec=.1)
            try: pos = ready()
            except Exception:
                poses.clear(); continue
            poses.append(pos)
            if len(poses) == poses.maxlen:
                return
        ready()
        raise RuntimeError("无法得到持续稳定的TF")

    print("先将小车放在S处并对齐车头箭头，暂不启动键盘遥控；保持雷达和SLAM运行。" if args.mark_home_first else
          "将小车停在本次要记录的起点，退出键盘遥控；保持雷达和SLAM运行。", flush=True)
    try:
        settle()
        endpoints = signature()
        if args.mark_home_first:
            initial_home = pose_mean()
            initial_record = {"frame":"map", "home":initial_home, "publisher_gids":endpoints,
                              "source":"startup map->base_link TF", "arena_confirmed":False}
            (folder/"home_initial.json").write_text(json.dumps(initial_record, ensure_ascii=False, indent=2)+"\n")
            print(f"启动起点已记录：x={initial_home[0]:.3f}, y={initial_home[1]:.3f}, yaw={math.degrees(initial_home[2]):.1f}°", flush=True)
            print("现在可在另一个终端键盘建图，不要关闭本工具、重启SLAM或RESET底盘。", flush=True)
            print("建图完成后无需回到S；原地停车并退出键盘节点，再回本终端按Enter开始采角。", flush=True)
            while True:
                rclpy.spin_once(node, timeout_sec=.1)
                ready(stationary=False)
                if select.select([sys.stdin], [], [], 0)[0]:
                    if not sys.stdin.readline():
                        raise RuntimeError("输入已关闭；未完成采点")
                    break
            print("等待当前位置停稳；启动起点记录保持不变。", flush=True)
            settle()
        armed = True
        print("位姿就绪。A=左前，B=左后，C=右后，D=右前（以前方墙为前）。", flush=True)
        print("请先点击A角3次；选错角请Ctrl+C退出后重新开始。", flush=True)
        while len(corners) < 4:
            rclpy.spin_once(node, timeout_sec=.1)
            poses.append(ready())
            if failure: raise RuntimeError(failure)
        # A normal SLAM run keeps the same map frame while correcting its
        # trajectory. Preserve the recorded startup point; the *latest*
        # map->odom correction must not be applied to historic odometry.
        home = initial_home if initial_home is not None else pose_mean()
        summary = check_survey(corners, home)
        print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
        print("请用现场距离核对上面的最近角和各角距离；记录尚未用于实车配置。", flush=True)
        ready()
        # Keep receiving TF/sensors while the saver runs; otherwise queued TF
        # would appear stale after a successful save.
        with (folder/"map_save.log").open("w") as log:
            saver = subprocess.Popen(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(folder/"map"),
                "--ros-args", "-p", "save_map_timeout:=10.0"], stdout=log, stderr=subprocess.STDOUT)
            deadline = time.monotonic()+25
            try:
                while saver.poll() is None:
                    rclpy.spin_once(node, timeout_sec=.05)
                    ready()
                    if time.monotonic() > deadline:
                        raise RuntimeError("地图保存超时，查看map_save.log")
                if saver.returncode != 0:
                    raise RuntimeError("地图保存失败，查看map_save.log")
            finally:
                if saver.poll() is None:
                    saver.terminate()
                    try: saver.wait(timeout=2)
                    except subprocess.TimeoutExpired: saver.kill(); saver.wait()
        ready()
        import yaml
        map_file = folder/"map.yaml"
        image = map_file.parent/yaml.safe_load(map_file.read_text())["image"]
        report = {"frame":"map", "corner_labels":list(LABELS), "raw_clicks":raw, "corners":corners,
            "click_spread_m":spreads, "home":{"x":home[0], "y":home[1], "yaw_rad":home[2]},
            "home_source":"startup map->base_link TF, same SLAM session" if initial_home is not None else "live map->base_link TF, stationary",
            "capture_pose_map":pose_mean(), "checks":summary, "publisher_gids":endpoints,
            "map_yaml":str(map_file), "map_yaml_sha256":hashlib.sha256(map_file.read_bytes()).hexdigest(),
            "map_image_sha256":hashlib.sha256(image.read_bytes()).hexdigest(),
            "arena_confirmed":False, "motor_commands_sent":False}
        (folder/"points.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
        print("地图和点位已绑定保存："+str(folder/"points.json"), flush=True)
    finally:
        node.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    try: main()
    except KeyboardInterrupt: print("采点已取消，不更新场地配置。")
    except Exception as error: raise SystemExit("采点未完成："+str(error))
