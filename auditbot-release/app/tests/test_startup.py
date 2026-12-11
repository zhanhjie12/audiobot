import copy
import importlib.util
from pathlib import Path
import sys
import os
import subprocess
import pytest
import xml.etree.ElementTree as ET
import yaml
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
spec = importlib.util.spec_from_file_location("prepare_real", ROOT / "launch/prepare_real.py")
module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
CFG = yaml.safe_load((ROOT / "brain/config.yaml").read_text())


def test_missing_physical_measurements_refuse_startup():
    missing = copy.deepcopy(CFG)
    missing["real"]["mounting_confirmed"] = False
    missing["real"]["laser_mount"]["yaw"] = None
    errors = module.physical_errors(missing, None)
    assert any("mounting_confirmed" in e for e in errors)
    assert any("laser_mount" in e for e in errors)
    assert any("地图" in e for e in errors)


def test_valid_measurements_and_velocity_routes(tmp_path):
    cfg=copy.deepcopy(CFG)
    cfg["real"].update(mounting_confirmed=True,arena_confirmed=True)
    cfg["real"]["laser_mount"]={"x":.1,"y":0,"z":.1,"roll":0,"pitch":0,"yaw":-1.5708}
    (tmp_path/"map.pgm").write_text("P2\n1 1\n255\n255\n")
    path=tmp_path/"map.yaml";path.write_text("image: map.pgm\nresolution: 0.02\n")
    assert module.physical_errors(cfg,str(path)) == []
    base=yaml.safe_load((ROOT/"launch/nav2_base.yaml").read_text())
    params=module.nav_params(base,cfg)
    monitor=params["collision_monitor"]["ros__parameters"]
    assert monitor["base_frame_id"] == "base_link"
    assert monitor["cmd_vel_out_topic"] == "/cmd_vel_raw"
    assert params["controller_server"]["ros__parameters"]["enable_stamped_cmd_vel"] is False
    assert params["velocity_smoother"]["ros__parameters"]["max_velocity"] == [.1,0,.3]
    tree=ET.parse(params["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"])
    assert tree.find('.//ComputePathToPose') is not None
    assert tree.find('.//FollowPath') is not None
    # Missing recovery action servers must not prevent navigation activation.
    actions={"Spin":"spin","Wait":"wait","BackUp":"backup","DriveOnHeading":"drive_on_heading"}
    enabled=params["behavior_server"]["ros__parameters"]["behavior_plugins"]
    for element in tree.iter():
        if element.tag in actions:
            assert actions[element.tag] in enabled


def test_launch_preflight_uses_own_context_and_detects_existing_stack():
    pytest.importorskip("rclpy")
    # Separate ROS domain: exercise real discovery without touching the car.
    code = '''
import importlib.util
import rclpy
from rclpy.context import Context
spec=importlib.util.spec_from_file_location("prepare_real", "launch/prepare_real.py")
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
assert not rclpy.ok()
module.reject_existing_stack()
assert not rclpy.ok()
context=Context();rclpy.init(args=[],context=context)
node=rclpy.create_node("odom_to_tf",context=context)
try:
    try:
        module.reject_existing_stack()
    except RuntimeError as exc:
        assert "odom_to_tf" in str(exc), str(exc)
    else:
        raise AssertionError("existing stack was not rejected")
finally:
    node.destroy_node();rclpy.shutdown(context=context)
'''
    result=subprocess.run([sys.executable,"-c",code],cwd=ROOT,
        env={**os.environ,"ROS_DOMAIN_ID":"92"},capture_output=True,text=True,timeout=20)
    assert result.returncode == 0, result.stdout + result.stderr


def test_navigation_waits_for_operator_supplied_pose():
    source = (ROOT / "launch/real_stack.launch.py").read_text()
    assert '"autostart": False' in source
    assert "wait_for_initial_pose.py" in source
    assert "does not invent or restore a pose" in (ROOT / "launch/wait_for_initial_pose.py").read_text()


def test_photo_mission_has_no_final_heading_requirement_and_keeps_limits():
    cfg = yaml.safe_load((ROOT / 'brain/config_exhibit.yaml').read_text())
    base = yaml.safe_load((ROOT / 'launch/nav2_base.yaml').read_text())
    params = module.nav_params(base, cfg)
    goal = params['controller_server']['ros__parameters']['general_goal_checker']
    assert goal['plugin'] == 'nav2_controller::PositionGoalChecker'
    assert goal['stateful'] is False
    assert goal['xy_goal_tolerance'] == .03
    assert params['collision_monitor']['ros__parameters']['FootprintApproach']['enabled']
    assert cfg['real']['navigation_timeout_s'] == 60
    assert cfg['real']['align_before_navigation'] is False
    from brain.planner import Planner
    from brain.gate import check_plan
    import tempfile
    with tempfile.TemporaryDirectory() as directory:
        planner=Planner(cfg,directory)
        plan,_=planner.offline('到A区中心，巡视后找到杯子，停车拍照')
        assert plan[0]['params']=={'x':.15,'y':1.}
        assert check_plan(plan,cfg).passed
    generic = module.nav_params(yaml.safe_load((ROOT / 'launch/nav2_base.yaml').read_text()), CFG)
    assert generic['controller_server']['ros__parameters']['general_goal_checker']['plugin'] == 'nav2_controller::SimpleGoalChecker'
