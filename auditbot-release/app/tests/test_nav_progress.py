"""Use the actual installed Nav2 C++ checker without any motor commands."""
from pathlib import Path
import os
import shutil
import subprocess
import importlib.util

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]


def test_installed_checker_accepts_rotation_but_rejects_stalls(tmp_path):
    prefix = Path("/opt/ros/jazzy")
    if not shutil.which("g++") or not (prefix / "lib/libpose_progress_checker.so").exists():
        pytest.skip("requires installed ROS Jazzy Nav2 and C++ compiler")
    spec = importlib.util.spec_from_file_location('prepare_real', ROOT / 'launch/prepare_real.py')
    prepare = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(prepare)
    cfg = yaml.safe_load((ROOT / 'brain/config_exhibit.yaml').read_text())
    params = prepare.nav_params(yaml.safe_load((ROOT / "launch/nav2_base.yaml").read_text()), cfg)
    checker = params["controller_server"]["ros__parameters"]["progress_checker"]
    assert checker["plugin"] == "nav2_controller::PoseProgressChecker"
    binary = tmp_path / "nav_progress_check"
    includes = [f"-I{prefix / 'include'}", "-I/usr/include/eigen3"]
    includes += [f"-I{path}" for path in (prefix / "include").iterdir() if path.is_dir()]
    build = subprocess.run(["g++", "-std=c++17", *includes,
        str(ROOT / "tests/nav_progress_check.cpp"), "-o", str(binary),
        f"-L{prefix / 'lib'}", f"-Wl,-rpath,{prefix / 'lib'}",
        "-lpose_progress_checker", "-lsimple_progress_checker", "-lrclcpp_lifecycle",
        "-lposition_goal_checker", "-lsimple_goal_checker",
        "-lnav2_regulated_pure_pursuit_controller",
        "-lrclcpp", "-lrcl", "-lrcutils", "-lrmw"], capture_output=True, text=True, timeout=60)
    assert build.returncode == 0, build.stdout + build.stderr
    env = {**os.environ, "ROS_DOMAIN_ID": "92"}
    goal_checker = params['controller_server']['ros__parameters']['general_goal_checker']
    assert goal_checker['plugin'] == 'nav2_controller::PositionGoalChecker' and goal_checker['stateful'] is False
    result = subprocess.run([str(binary), *[str(checker[key]) for key in
        ("required_movement_radius", "required_movement_angle", "movement_time_allowance")],
        str(goal_checker['xy_goal_tolerance']),
        str(params['controller_server']['ros__parameters']['FollowPath']['max_angular_accel']),
        str(params['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_angular_vel']),
        str(params['controller_server']['ros__parameters']['controller_frequency'])],
        env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "stalls and jitter rejected" in result.stdout
    assert "position reached without final heading; outside goal rejected" in result.stdout
    assert 'RPP stationary startup reproduced and fixed' in result.stdout
    smoother=params['velocity_smoother']['ros__parameters']
    assert smoother['feedback']=='OPEN_LOOP' and smoother['max_accel'][2]==.5
    assert smoother['max_velocity'][2]==.3
