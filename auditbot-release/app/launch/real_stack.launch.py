"""Local Jazzy stack: every velocity source passes collision monitor and safety."""
from pathlib import Path
import importlib.util
import sys
import math
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def setup(context):
    config = LaunchConfiguration("config").perform(context)
    map_path = LaunchConfiguration("map").perform(context)
    spec = importlib.util.spec_from_file_location("prepare_real", ROOT / "launch/prepare_real.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    from brain.configuration import load_config
    cfg = load_config(config)
    errors = module.physical_errors(cfg, map_path)
    if errors:
        raise RuntimeError("; ".join(errors))
    module.reject_existing_stack()
    params = ROOT / "runtime/ros/nav2_params.yaml"
    params.parent.mkdir(parents=True, exist_ok=True)
    params.write_text(yaml.safe_dump(module.nav_params(yaml.safe_load((ROOT / "launch/nav2_base.yaml").read_text()), cfg), sort_keys=False))
    safety = ExecuteProcess(cmd=["python3", str(ROOT / "safety/safety_gate_node.py"), "--config", config], output="screen")
    camera = ExecuteProcess(cmd=["python3", str(ROOT / "sensors/usb_camera_node.py"), "--device", cfg["real"]["camera_device"]], output="screen")
    brain_cmd = ["python3", "-m", "bridge.web_bridge", "--ros", "--config", config]
    if LaunchConfiguration("vlm_agent").perform(context).lower() == "true":
        if not cfg["real"].get("detector_model"):
            raise RuntimeError("视觉寻物需要配置独立检测器 real.detector_model")
        brain_cmd.append("--vlm-agent")
    if LaunchConfiguration("voice").perform(context).lower()=="true":
        brain_cmd.extend(["--voice", "--host", "127.0.0.1"])
    brain = ExecuteProcess(cmd=brain_cmd, cwd=str(ROOT), output="screen")
    mount = cfg["real"]["laser_mount"]
    bringup = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(get_package_share_directory("robot_bringup")) / "launch/robot_bringup.launch.py")),
        launch_arguments={"port": cfg["real"]["laser_port"], **{"laser_" + k: str(v) for k, v in mount.items()}}.items())
    localization = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(get_package_share_directory("nav2_bringup")) / "launch/localization_launch.py")),
        # Jazzy localization_launch evaluates this value in a PythonExpression.
        launch_arguments={"map": map_path, "params_file": str(params), "use_sim_time": "false", "autostart": "true", "use_composition": "False"}.items())
    specs = [
        ("nav2_controller", "controller_server"), ("nav2_smoother", "smoother_server"),
        ("nav2_planner", "planner_server"), ("nav2_behaviors", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator"), ("nav2_waypoint_follower", "waypoint_follower"),
        ("nav2_velocity_smoother", "velocity_smoother"), ("nav2_collision_monitor", "collision_monitor"),
    ]
    nodes = []
    for package, executable in specs:
        remaps = []
        if executable in ("controller_server", "behavior_server", "velocity_smoother"):
            remaps = [("cmd_vel", "/nav/cmd_vel")]
        if executable == "velocity_smoother":
            remaps.append(("cmd_vel_smoothed", "/nav/cmd_vel_smoothed"))
        node = Node(package=package, executable=executable, name=executable, parameters=[str(params)],
                    remappings=remaps, output="screen")
        nodes.append(node)
    lifecycle = Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
        parameters=[{"autostart": False, "node_names": [name for _, name in specs]}], output="screen")
    # Wait for the operator's current AMCL pose before activating costmaps/controllers.
    pose_gate = ExecuteProcess(cmd=["python3", str(ROOT / "launch/wait_for_initial_pose.py")], output="screen")
    managed = [safety, camera, brain, *nodes, lifecycle]
    from sensors.scan_self_filter import self_filter_geometry
    scan_filters = []
    if self_filter_geometry(cfg) is not None:
        scan_filters = [ExecuteProcess(cmd=["python3", str(ROOT / "sensors/scan_self_filter.py"),
                                           "--config", config], output="screen")]
        managed.extend(scan_filters)
    if cfg["real"].get("detector_model"):
        detector = ExecuteProcess(cmd=["python3", str(ROOT / "sensors/detector_node.py"),
            "--model", str(cfg["real"]["detector_model"]),
            "--backend", cfg["real"].get("detector_backend", "yolo"),
            "--conf", str(cfg["brain"]["detector_min_conf"])], output="screen")
        managed.append(detector)
    handlers = [RegisterEventHandler(OnProcessExit(target_action=p,
        on_exit=[EmitEvent(event=Shutdown(reason="required AuditBot process exited"))])) for p in managed]
    camera_tf = []
    cm = cfg["real"].get("camera_mount", {})
    if all(type(cm.get(k)) in (int, float) and math.isfinite(cm[k]) for k in ("x", "y", "z", "roll", "pitch", "yaw")):
        camera_tf = [Node(package="tf2_ros", executable="static_transform_publisher", name="camera_mount_tf",
            arguments=["--x", str(cm["x"]), "--y", str(cm["y"]), "--z", str(cm["z"]),
                       "--roll", str(cm["roll"]), "--pitch", str(cm["pitch"]), "--yaw", str(cm["yaw"]),
                       "--frame-id", "base_link", "--child-frame-id", "camera_optical_frame"], output="screen")]
    extra = [detector] if cfg["real"].get("detector_model") else []
    return [*handlers, safety, bringup, *scan_filters, localization, *nodes, lifecycle, pose_gate, *camera_tf, camera, *extra, brain]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("config", default_value=str(ROOT / "brain/config.yaml")),
        DeclareLaunchArgument("vlm_agent", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("map"), DeclareLaunchArgument("voice", default_value="false"), OpaqueFunction(function=setup)])
