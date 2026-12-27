"""Search/capture contract with synthetic feedback only; no ROS nodes or real movement."""
import json
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.chain import EvidenceChain, verify_file
from brain.gate import check_plan
from brain.mission import Mission
from brain.planner import Planner
from bridge.mock_robot import MockRobot


def exhibit():
    cfg = yaml.safe_load((ROOT / "brain/config_exhibit.yaml").read_text())
    # Legacy focused-mode coverage remains independent of the current live mode.
    cfg["arena"].pop("control_mode", None)
    cfg["arena"]["task_focus"] = {"zone": "A", "object": "cup", "mode": "scan_capture",
        "instruction": "到A区中心，巡视后找到杯子，停车拍照"}
    cfg["real"]["detector_model"] = "planning-fixture-only.pt"
    return cfg


def search_robot(monkeypatch, tmp_path, target_angle=.1, lose_after_stop=False, dropout=None, motion_sign=1):
    module = pytest.importorskip("brain.ros_robot")
    from nav_msgs.msg import Odometry
    robot = object.__new__(module.RosRobot)
    robot.cfg = exhibit()
    robot.real = robot.cfg["real"]
    robot.snapshot_dir = str(tmp_path)
    robot._captures = {}
    robot._cancelled = threading.Event()
    robot.navigation_clear = lambda: True
    robot._alive = lambda: not robot._cancelled.is_set()
    robot._fresh = lambda *args: True
    robot._odom = Odometry()
    robot._odom.pose.pose.position.x, robot._odom.pose.pose.position.y = .2, 1.
    robot._odom.pose.pose.orientation.w = 1.
    robot.pose = lambda: (.2, 1., state["yaw"])
    robot.latest_jpeg = lambda: b"current-image" if dropout != "camera" or state["time"] < 10.5 else None
    robot.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(state["time"] * 1e9)))
    robot.get_logger = lambda: SimpleNamespace(error=lambda *_: None)
    robot.stops = []
    def estop(on):
        robot.stops.append(on)
        robot._cancelled.set()
    robot.set_estop = estop
    commands = []
    state = {"time": 10., "yaw": 0., "angular": 0.}
    def publish(twist):
        commands.append(twist.angular.z)
        state["angular"] = twist.angular.z
        robot._odom.twist.twist.angular.z = twist.angular.z
    robot.cmd_pub = SimpleNamespace(publish=publish)
    robot._visual_frame = (9.99, 10., b"old-frame", ())
    def sleep(dt):
        state["time"] += dt
        state["yaw"] += motion_sign * state["angular"] * dt
        q = robot._odom.pose.pose.orientation
        q.z, q.w = math.sin(state["yaw"] / 2), math.cos(state["yaw"] / 2)
        if dropout == "operator" and state["time"] >= 10.1:
            robot._cancelled.set()
        if dropout == "detector" and state["time"] >= 10.2:
            return
        direction = -1 if robot.real.get("search_direction") == "clockwise" else 1
        visible = direction * state["yaw"] >= target_angle and (not lose_after_stop or abs(state["angular"]) > 0)
        detections = ({"cls": "cup", "conf": .9, "bbox": {"cx": 320, "cy": 240, "w": 80, "h": 120}},) if visible else ()
        robot._visual_frame = (state["time"], state["time"], ("frame@" + str(state["time"])).encode(), detections)
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: state["time"], sleep=sleep,
                                                      time_ns=lambda: int(state["time"] * 1e9)))
    return robot, state, commands


@pytest.mark.parametrize("direction,sign", [("clockwise", -1), ("counterclockwise", 1)])
def test_found_during_rotation_stops_then_saves_a_new_confirmed_frame(monkeypatch, tmp_path, direction, sign):
    robot, _, commands = search_robot(monkeypatch, tmp_path)
    robot.real["search_direction"] = direction
    result = robot.scan_capture("cup")
    assert result["status"] == "found", result
    assert 0 < result["turned_deg"] < 90
    assert result["source_stamp"] > result["trigger_stamp"]
    assert (tmp_path / result["snap"]).read_bytes() == ("frame@" + str(result["source_stamp"])).encode()
    assert robot.snapshot_detections(result["snap"])[0]["cls"] == "cup"
    assert result["direction"] == direction
    assert commands and commands[-1] == 0 and any(sign * w > 0 for w in commands)
    assert all(sign * w >= 0 for w in commands)
    first_zero = commands.index(0)
    assert all(w == 0 for w in commands[first_zero:])
    assert not robot.stops


@pytest.mark.parametrize("direction,sign", [("clockwise", -1), ("counterclockwise", 1)])
def test_not_found_stops_after_one_circle_and_creates_no_photo(monkeypatch, tmp_path, direction, sign):
    robot, state, commands = search_robot(monkeypatch, tmp_path, target_angle=10)
    robot.real["search_direction"] = direction
    result = robot.scan_capture("cup")
    assert result["status"] == "not_found", result
    assert 359 <= result["turned_deg"] <= 361
    assert 359 <= math.degrees(sign * state["yaw"]) <= 361
    assert all(sign * w >= 0 for w in commands)
    assert commands[-1] == 0 and not list(tmp_path.iterdir())


def test_wrong_actual_direction_still_cancels_clockwise_search(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path, target_angle=10, motion_sign=-1)
    result = robot.scan_capture("cup")
    assert result["status"] == "failed" and "搜索转向相反" in result["reason"]
    assert result["search"]["turned_deg"] < 0
    assert commands[-1] == 0 and robot.stops == [True]
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("fault,label", [("angle", "搜索转角跳变"), ("position", "搜索旋转位置漂移")])
def test_odometry_fault_names_the_actual_condition_and_records_measurement(monkeypatch, tmp_path, fault, label):
    robot, state, commands = search_robot(monkeypatch, tmp_path, target_angle=10)
    module = sys.modules["brain.ros_robot"]
    sleep = module.time.sleep
    def inject(dt):
        sleep(dt)
        if fault == "angle":
            state["yaw"] = -.25
            q = robot._odom.pose.pose.orientation
            q.z, q.w = math.sin(state["yaw"]/2), math.cos(state["yaw"]/2)
        else:
            robot._odom.pose.pose.position.x = .231
    monkeypatch.setattr(module.time, "sleep", inject)
    result = robot.scan_capture("cup")
    assert result["status"] == "failed" and label in result["reason"]
    if fault == "angle":
        assert result["search"]["sample_delta_deg"] == pytest.approx(math.degrees(-.25))
    else:
        assert result["search"]["drift_m"] == pytest.approx(.031)
        assert "3.1厘米" in result["reason"]
    assert commands[-1] == 0 and robot.stops == [True]
    assert not list(tmp_path.iterdir())


def test_plausible_rotation_during_delayed_loop_is_not_an_odometry_jump(monkeypatch, tmp_path):
    robot, state, commands = search_robot(monkeypatch, tmp_path)
    module = sys.modules["brain.ros_robot"]
    sleep = module.time.sleep
    def delayed(dt):
        sleep(.8 if state["time"] == 10 else dt)
    monkeypatch.setattr(module.time, "sleep", delayed)
    result = robot.scan_capture("cup")
    assert result["status"] == "found", result
    assert math.degrees(.2) < result["turned_deg"] < 90
    assert commands[-1] == 0 and not robot.stops


def test_drift_is_checked_even_while_waiting_for_detector(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path)
    module = sys.modules["brain.ros_robot"]
    sleep = module.time.sleep
    robot._visual_sample = lambda: None
    def drift(dt):
        sleep(dt)
        robot._odom.pose.pose.position.x = .231
    monkeypatch.setattr(module.time, "sleep", drift)
    result = robot.scan_capture("cup")
    assert "搜索旋转位置漂移" in result["reason"]
    assert not any(commands) and robot.stops == [True]


def test_search_timeout_records_actual_rotation_and_budget(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path, target_angle=10, motion_sign=0)
    result = robot.scan_capture("cup")
    assert result["status"] == "failed" and "搜索旋转超时" in result["reason"]
    assert "已顺时针转0.0°" in result["reason"]
    assert result["search"]["turned_deg"] == 0
    assert result["search"]["budget_s"] == pytest.approx(2*math.pi/.3+4)
    assert commands[-1] == 0 and robot.stops == [True]


def test_invalid_search_direction_never_moves_real_or_twin(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path)
    robot.real["search_direction"] = "invalid"
    result = robot.scan_capture("cup")
    assert result["status"] == "failed" and "search_direction" in result["reason"]
    assert not any(commands)
    twin = MockRobot(robot.cfg, str(tmp_path))
    before = twin.pose()
    assert twin.scan_capture("cup")["status"] == "failed"
    assert twin.pose() == before and twin.estopped()


def test_target_lost_after_stop_does_not_save_trigger_frame_as_photo(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path, lose_after_stop=True)
    result = robot.scan_capture("cup")
    assert result["status"] == "failed" and "停车后" in result["reason"]
    assert commands[-1] == 0 and robot.stops == [True]
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("stream", ["camera", "detector", "operator"])
def test_lost_feedback_or_operator_cancels_search_without_photo(monkeypatch, tmp_path, stream):
    robot, _, commands = search_robot(monkeypatch, tmp_path, target_angle=10, dropout=stream)
    result = robot.scan_capture("cup")
    assert result["status"] == "failed"
    assert commands[-1] == 0 and robot.stops == [True]
    assert not list(tmp_path.iterdir())


def test_old_target_detection_from_before_search_is_ignored(monkeypatch, tmp_path):
    robot, _, _ = search_robot(monkeypatch, tmp_path, target_angle=10)
    robot._visual_frame = (9.99, 10., b"old-frame", ({"cls": "cup", "conf": .95},))
    assert robot.scan_capture("cup")["status"] == "not_found"
    assert not list(tmp_path.iterdir())


def test_outside_rotation_footprint_never_publishes_rotation(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path)
    robot.pose = lambda: (-.14, 1., 0.)
    assert robot.scan_capture("cup")["status"] == "failed"
    assert not any(commands) and not list(tmp_path.iterdir())


def test_missing_detector_feedback_blocks_task_preparation_before_navigation(monkeypatch, tmp_path):
    robot, _, commands = search_robot(monkeypatch, tmp_path)
    robot._visual_frame = None
    robot.estopped = lambda: False
    robot.feedback_reason = lambda: ""
    with pytest.raises(RuntimeError, match="不启动导航"):
        robot.prepare_search()
    assert not commands


@pytest.mark.parametrize("source", ["llm", "cache"])
def test_old_or_online_approach_and_return_plan_cannot_enter_new_demo(tmp_path, source):
    cfg = exhibit()
    planner = Planner(cfg, str(tmp_path))
    text = cfg["arena"]["task_focus"]["instruction"]
    wrong = [{"skill": "go_to", "params": {"x": .2, "y": 1.}},
             {"skill": "rotate_scan", "params": {}}, {"skill": "go_home", "params": {}}]
    if source == "llm":
        planner.api_key = "test-only"
        planner._llm = lambda *_: (wrong, "fixture")
    else:
        planner.remember(text, wrong, "fixture")
    plan, reason = planner.plan(text, allow_online=source == "llm")
    assert not plan and "拒绝不匹配" in reason


def test_full_twin_mission_navigates_searches_and_saves_without_approach_vlm_or_home(monkeypatch, tmp_path):
    cfg = exhibit()
    # Synthetic image subject only; never written to the real exhibit truth configuration.
    cfg["truth"] = [{"id": "cup_1", "cls": "cup", "x": .45, "y": 1.25}]
    robot = MockRobot(cfg, str(tmp_path / "snaps"), speed=50)
    import bridge.mock_robot as module
    monkeypatch.setattr(module.time, "sleep", lambda _: None)
    robot.vlm_report = lambda *_: pytest.fail("photo demo must not call VLM")
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"))
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, str(tmp_path)))
    assert mission.run(cfg["arena"]["task_focus"]["instruction"], allow_online=False)
    assert [step["skill"] for step in mission.plan] == ["go_to", "scan_capture"]
    zone=cfg['arena']['zones']['A']
    assert math.hypot(robot.x-(zone['x']+zone['w']/2), robot.y-(zone['y']+zone['h']/2)) < .03
    assert mission.vlm_calls == 0
    events = [json.loads(line) for line in Path(chain.path).read_text().splitlines()]
    photo = next(e for e in events if e["kind"] == "杯子照片")
    assert photo["data"]["direction"] == "clockwise"
    assert "非实车照片" in (Path(robot.snapshot_dir) / photo["snap"]).read_text()
    assert all(row["cls"] == "ok" for row in events[-1]["data"]["ground"])
    assert verify_file(chain.path)["ok"]


def test_photo_download_and_path_traversal_protection(tmp_path):
    from bridge.web_bridge import create_runtime
    cfg = exhibit()
    robot = MockRobot(cfg, str(tmp_path / "snaps"))
    (Path(robot.snapshot_dir) / "cup.jpg").write_bytes(b"test-photo")
    (tmp_path / "private.txt").write_text("outside snapshots")
    app, _, _ = create_runtime(cfg, robot, root=tmp_path)
    client = app.test_client()
    assert client.get("/snapshots/cup.jpg").data == b"test-photo"
    assert client.get("/snapshots/../private.txt").status_code == 404


def test_no_cup_mission_reports_not_found_without_a_success_photo(monkeypatch, tmp_path):
    cfg = exhibit()
    robot = MockRobot(cfg, str(tmp_path / "snaps"), speed=50)
    import bridge.mock_robot as module
    monkeypatch.setattr(module.time, "sleep", lambda _: None)
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"))
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, str(tmp_path)))
    assert not mission.run(cfg["arena"]["task_focus"]["instruction"], allow_online=False)
    events = [json.loads(line) for line in Path(chain.path).read_text().splitlines()]
    assert "一圈未找到杯子" in events[-1]["msg"]
    assert not any(e["kind"] == "杯子照片" or "任务完成" in e["msg"] for e in events)
    assert robot.estopped() and not list(Path(robot.snapshot_dir).iterdir())


def test_station_capture_requires_new_matched_frame_after_stop(monkeypatch, tmp_path):
    robot, state, commands = search_robot(monkeypatch, tmp_path, target_angle=0.)
    snap = robot.capture_inspection()
    hits = robot.snapshot_detections(snap)
    assert hits[0]["source_stamp"] > 10.
    assert (tmp_path / snap).read_bytes() == ("frame@" + str(hits[0]["source_stamp"])).encode()
    assert not any(commands)


def test_station_rejects_unconfirmed_stop(monkeypatch, tmp_path):
    robot, _, _ = search_robot(monkeypatch, tmp_path)
    robot.confirm_stopped = lambda: False
    with pytest.raises(RuntimeError, match="停车未确认"):
        robot.capture_inspection()
    assert not list(tmp_path.iterdir())
