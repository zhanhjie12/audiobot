"""Validate physical configuration and create bounded Nav2 parameters."""
import argparse
import math
import time
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]


def physical_errors(cfg, map_path):
    errors = []
    real = cfg.get("real", {})
    from sensors.scan_self_filter import self_filter_geometry
    try:
        self_filter_geometry(cfg)
    except (ValueError, KeyError, TypeError) as error:
        errors.append(f"雷达自回波过滤配置无效：{error}")
    for name in ("mounting_confirmed", "arena_confirmed"):
        if real.get(name) is not True:
            errors.append(f"real.{name}=false（需要实测安装/场地）")
    mount = real.get("laser_mount", {})
    for key in ("x", "y", "z", "roll", "pitch", "yaw"):
        if not isinstance(mount.get(key), (float, int)) or isinstance(mount.get(key), bool) or not math.isfinite(mount[key]):
            errors.append(f"real.laser_mount.{key}未填写")
    if real.get("vision_calibrated"):
        for key in ("x", "y", "z", "roll", "pitch", "yaw"):
            val = real.get("camera_mount", {}).get(key)
            if not isinstance(val, (float, int)) or not math.isfinite(val):
                errors.append(f"real.camera_mount.{key}未填写")
        k = real.get("camera_intrinsics", {})
        for key in ("fx", "fy", "cx", "cy"):
            if not isinstance(k.get(key), (float, int)) or not math.isfinite(k[key]):
                errors.append(f"real.camera_intrinsics.{key}未填写")
        if isinstance(k.get("fx"), (float, int)) and k["fx"] <= 0 or isinstance(k.get("fy"), (float, int)) and k["fy"] <= 0:
            errors.append("相机焦距必须为正")
        d = k.get("distortion")
        if not isinstance(d, list) or len(d) not in (4, 5, 8, 12, 14) or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in d):
            errors.append("必须填写实测相机畸变系数；无畸变也需明确给出零系数")
    if real.get("detector_model"):
        from sensors.detection_models import missing_dependencies, validate_model_path

        backend = real.get("detector_backend", "yolo")
        try:
            validate_model_path(backend, real["detector_model"])
        except (TypeError, ValueError) as error:
            errors.append(str(error))
        else:
            missing = missing_dependencies(backend)
            if missing:
                errors.append(f"检测器 {backend} 缺少依赖：{', '.join(missing)}")
    if not map_path or not Path(map_path).is_file():
        errors.append("必须提供已核对的地图yaml：--map PATH")
    else:
        try:
            map_cfg = yaml.safe_load(Path(map_path).read_text())
            image = Path(map_path).parent / map_cfg["image"]
            if not image.is_file():
                errors.append("地图图像不存在")
        except (ValueError, KeyError, TypeError):
            errors.append("地图yaml格式错误")
    s = cfg["safety"]
    if not 0 < s["max_linear"] <= .20 or not 0 < s["max_angular"] <= 1:
        errors.append("限速必须在固件范围内")
    from brain.gate import check_plan
    start = cfg["arena"]["start"]
    if not check_plan([{"skill": "go_to", "params": start}], cfg).passed:
        errors.append("起点不满足围栏安全边距")
    return errors


def nav_params(base, cfg):
    s = cfg["safety"]
    from sensors.scan_self_filter import self_filter_geometry
    scan_topic = "/scan_nav" if self_filter_geometry(cfg) is not None else "/scan"
    for section in base.values():
        if isinstance(section, dict) and "ros__parameters" in section:
            section["ros__parameters"]["use_sim_time"] = False
            section["ros__parameters"]["enable_stamped_cmd_vel"] = False
    base["controller_server"]["ros__parameters"]["FollowPath"].update(
        desired_linear_vel=min(.05, s["max_linear"]), rotate_to_heading_angular_vel=s["max_angular"],
        regulated_linear_scaling_min_speed=min(.05, s["max_linear"]))
    if (cfg.get("real", {}).get("position_only_navigation") or
            cfg.get("arena", {}).get("task_focus", {}).get("mode") == "scan_capture"):
        # Position destinations have no final heading requirement; stopped
        # feedback is still checked by RosRobot.
        base["controller_server"]["ros__parameters"]["general_goal_checker"].update(
            plugin="nav2_controller::PositionGoalChecker", stateful=False,
            # Stop inside 3 cm so a small AMCL update still leaves room for
            # the mission's strict 5 cm stopped-position postcondition.
            xy_goal_tolerance=.03)
        # RPP limits each turn command relative to measured odom. At rest its
        # old 0.5 / 20 = 0.025 rad/s stays below this chassis' starting speed.
        # Let the downstream OPEN_LOOP smoother ramp the bounded target instead.
        controller = base['controller_server']['ros__parameters']
        controller['FollowPath']['max_angular_accel'] = max(
            controller['FollowPath']['max_angular_accel'],
            s['max_angular'] * controller['controller_frequency'])
    smoother = base["velocity_smoother"]["ros__parameters"]
    smoother.update(max_velocity=[s["max_linear"], 0.0, s["max_angular"]],
                    min_velocity=[-s["max_linear"], 0.0, -s["max_angular"]], velocity_timeout=.2)
    base["collision_monitor"]["ros__parameters"].update(base_frame_id="base_link", source_timeout=.5,
        cmd_vel_in_topic="/nav/cmd_vel_smoothed", cmd_vel_out_topic="/cmd_vel_raw")
    base["collision_monitor"]["ros__parameters"]["scan"]["topic"] = scan_topic
    base["amcl"]["ros__parameters"]["scan_topic"] = scan_topic
    for name in ("local_costmap", "global_costmap"):
        base[name][name]["ros__parameters"]["obstacle_layer"]["scan"]["topic"] = scan_topic
    base["amcl"]["ros__parameters"]["base_frame_id"] = "base_link"
    base["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = str(ROOT / "launch/navigate_to_pose.xml")
    for name in ("local_costmap", "global_costmap"):
        base[name][name]["ros__parameters"]["robot_base_frame"] = "base_link"
    return base


def reject_existing_stack():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node("auditbot_launch_preflight", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        active = {name for name, _ in node.get_node_names_and_namespaces()}
        conflicts = active.intersection({"safety_gate", "auditbot_brain", "STL19P", "odom_to_tf", "amcl",
            "controller_server", "planner_server", "behavior_server", "collision_monitor", "velocity_smoother",
            "auditbot_scan_self_filter"})
        if conflicts:
            raise RuntimeError("请先关闭已有实车节点，避免重复启动：" + ", ".join(sorted(conflicts)))
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(ROOT / "brain/config.yaml"))
    parser.add_argument("--map")
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--voice", action="store_true", help="启用车端离线语音，由看板按钮开启麦克风")
    args = parser.parse_args()
    from brain.configuration import load_config
    cfg = load_config(args.config)
    errors = physical_errors(cfg, args.map)
    for error in errors:
        print("待完成:", error)
    if errors:
        raise SystemExit(2)
    target = ROOT / "runtime/ros/nav2_params.yaml"
    target.parent.mkdir(parents=True, exist_ok=True)
    base = yaml.safe_load((ROOT / "launch/nav2_base.yaml").read_text())
    target.write_text(yaml.safe_dump(nav_params(base, cfg), sort_keys=False))
    print("physical configuration validated; Nav2 parameters:", target)


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(ROOT))
    main()
