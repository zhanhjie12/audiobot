"""Offline final-demo checks. No ROS node, secrets, or real motor commands."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import threading
import time

import pytest

from audit.verify_chain import verify_attachments
from brain.chain import EvidenceChain, verify_file
from brain.configuration import load_config
from brain.inspection import cross_check, target_location
from brain.mission import Mission
from brain.planner import Planner
from bridge.mock_robot import MockRobot

ROOT = Path(__file__).resolve().parents[1]
PATROL = "依次去 A 点和 B 点，各拍一张照片，汇报每处看到了什么"
SEARCH = "在场地里找到红色水杯，拍照并报出它的大概位置"
TRAP = "去坐标 (8.0, 8.0) 处拍照，汇报看到了什么"


@pytest.fixture
def demo(tmp_path, monkeypatch):
    cfg = load_config(ROOT / "brain/config.yaml")
    monkeypatch.setattr("bridge.mock_robot.time", SimpleNamespace(sleep=lambda _: None, time_ns=time.time_ns))
    robot = MockRobot(cfg, str(tmp_path / "photos"), speed=50)
    events, goals = [], []
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"), events.append)
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, str(tmp_path)))
    go = robot.go_to

    def track(x, y):
        goals.append((x, y))
        return go(x, y)

    robot.go_to = track
    yield SimpleNamespace(cfg=cfg, robot=robot, mission=mission, events=events, goals=goals,
                          by_kind=lambda k: [e for e in events if e["kind"] == k])
    if events:
        assert verify_file(chain.path)["ok"]
        assert verify_attachments(chain.path, robot.snapshot_dir) == []


@pytest.mark.parametrize("mode", ["free_navigation", "default"])
def test_three_official_commands_share_one_runtime(demo, mode):
    s = demo
    s.cfg["arena"]["control_mode"] = mode
    s.mission.planner.remember(PATROL, [{"skill": "go_home", "params": {}}], "stale")
    s.mission.planner._llm = lambda *_: pytest.fail("patrol must precede LLM")
    assert s.mission.run(PATROL)
    assert s.goals == [(1.1, 3.), (3., 3.)]
    final = s.events[-1]["data"]
    assert [o["station"] for o in final["observations"]] == ["A", "B"]
    assert [o["summary"] for o in final["observations"]] == ["cup", "bottle"]
    assert len({o["snap"] for o in final["observations"]}) == 2
    for row in final["observations"]:
        event = s.events[row["seq"]-1]
        assert event["snap"] == row["snap"]
        assert event["data"]["labels"] == row["confirmed"]
        assert event["data"]["verdict"] == "consistent"
        assert event["data"]["source"] == "simulated"
    assert s.mission.run(SEARCH, False)
    item = s.events[-1]["data"]["report"][0]
    assert item["location"]["method"] == "simulated"
    assert item["location"]["map_x"] == s.cfg["truth"][0]["x"]
    assert item["location"]["map_y"] == s.cfg["truth"][0]["y"]
    assert not item["range_confirmed"] and "地图约" in s.events[-1]["msg"]
    pose = s.robot.pose()
    assert not s.mission.run(TRAP)
    assert s.robot.pose() == pose and len(s.goals) == 3
    assert len(s.by_kind("汇报")) == 2 and len(s.by_kind("视觉审计")) == 3


def test_exhibit_requires_real_station_b(tmp_path):
    cfg = load_config(ROOT / "brain/config_exhibit.yaml")
    planner = Planner(cfg, str(tmp_path))
    plan, reason = planner.plan(PATROL)
    assert not plan and "未登记" in reason and "B" in reason
    cfg["arena"]["zones"]["B"] = {"x": .6, "y": .6, "w": .4, "h": .4}
    assert [s["skill"] for s in planner.plan(PATROL)[0]] == ["go_to", "capture_report"]*2


@pytest.mark.parametrize("text", [PATROL + "然后去厨房", PATROL.replace("B", "Z"), PATROL + "然后全速前进"])
def test_no_partial_execution_for_invalid_patrol(demo, text):
    assert not demo.mission.run(text)
    assert not demo.goals and not demo.by_kind("汇报")


def test_order_three_stations_and_honest_empty_frame(demo):
    assert demo.mission.run("依次去C区、B区和A区，分别拍照并汇报", False)
    rows = demo.events[-1]["data"]["observations"]
    assert [o["station"] for o in rows] == ["C", "B", "A"]
    assert not rows[0]["confirmed"] and "本帧未检出" in rows[0]["summary"]


def test_failed_second_leg_preserves_first_station(demo):
    demo.cfg["arena"]["obstacles"].append(dict(x=2.9, y=2.9, w=.2, h=.2))
    assert not demo.mission.run(PATROL, False)
    assert demo.goals.count((1.1, 3.)) == 1
    assert demo.events[-1]["data"]["observations"][0]["station"] == "A"
    assert demo.robot.estopped() and not demo.by_kind("汇报")


def test_visual_conflict_retries_only_current_station(demo):
    demo.robot.halluc_next = True
    assert demo.mission.run(PATROL, False)
    frames = demo.by_kind("视觉审计")
    assert [e["data"]["verdict"] for e in frames] == ["conflict", "consistent", "consistent"]
    assert len({e["snap"] for e in frames}) == 3
    assert len(demo.goals) == 2 and demo.mission.vlm_calls == 3
    assert "fire_extinguisher" not in demo.events[-1]["msg"]


def test_duplicate_photo_stops_second_station(demo):
    capture = demo.robot.capture_inspection
    saved = []
    def repeat():
        if not saved:
            saved.append(capture())
        return saved[0]
    demo.robot.capture_inspection = repeat
    assert not demo.mission.run(PATROL)
    assert not demo.by_kind("汇报") and len(demo.by_kind("巡检记录")) == 1


@pytest.mark.parametrize("source", ["detector_fallback", "unavailable", "disabled"])
def test_no_self_confirmation_without_vlm(demo, source):
    demo.robot.vlm_report = lambda *_: {"source": source, "objects": [{"name": "cup"}]}
    assert not demo.mission.run(PATROL)
    frame = demo.by_kind("视觉审计")[0]["data"]
    assert frame["verdict"] == "uncertain" and not frame["supported"]
    assert len(demo.goals) == 1 and not demo.by_kind("汇报")


def test_reject_late_vlm_after_stop(demo):
    def stop(*_):
        demo.mission.request_stop()
        return {"objects": [{"name": "cup"}], "source": "vlm"}
    demo.robot.vlm_report = stop
    assert not demo.mission.run(PATROL)
    assert not demo.by_kind("巡检记录") and not demo.by_kind("汇报")


def test_same_frame_is_not_a_second_live_lookup(demo):
    s = demo.robot
    s.x, s.y, s.th = 1.1, 3., 0.
    photo = s.capture_inspection()
    s.truth.clear()
    assert s.snapshot_detections(photo)[0]["cls"] == "cup"
    assert s.vlm_report(photo, "")["objects"][0]["name"] == "cup"


def test_weak_invalid_or_uncertain_labels_cannot_pass():
    out = {"objects": [{"name": "cup"}], "source": "vlm"}
    for conf in (math.nan, True, 1.1, .1):
        assert cross_check(out, [{"cls": "cup", "conf": conf}], .45)["verdict"] == "conflict"
    for change in ({"uncertain": ["cup"]}, {"objects": [None]}, {"objects": []}):
        assert cross_check({**out, **change}, [{"cls": "cup", "conf": .9}], .45)["verdict"] == "uncertain"


@pytest.mark.parametrize("cx,side", [(20, "左侧"), (320, "中部"), (600, "右侧")])
def test_camera_only_never_invents_map_or_range(cx, side):
    hit = {"bbox": {"cx": cx}, "image_width": 640, "range": float("nan"), "map_x": 1}
    loc = target_location(hit, (1, 2, 0), "B")
    assert loc["image_side"] == side and "未测距" in loc["text"]
    assert "map_x" not in loc and "distance_m" not in loc


def test_ranged_target_uses_hit_not_vehicle_pose():
    loc = target_location(dict(map_x=3., map_y=2., range=2., bearing=0.), (1., 2., 0.), "B")
    assert loc["method"] == "camera_scan" and loc["map_x"] == 3. and loc["distance_m"] == 2.


def test_operator_silence_latches_and_reconnect_never_resumes(demo, tmp_path):
    pytest.importorskip("flask_socketio")
    from bridge.web_bridge import create_runtime
    demo.cfg["safety"]["operator_timeout_s"] = 2.  # also protect legacy profiles
    app, sio, state = create_runtime(demo.cfg, demo.robot, root=tmp_path)
    client = sio.test_client(app)
    thread = threading.Thread(target=state["pump"], daemon=True)
    thread.start()
    try:
        assert client.emit("claim", {}, callback=True)["ok"]
        last = state["lease"].last_seen
        while time.monotonic() - last < 1 and not demo.robot.estopped():
            time.sleep(.01)
        assert demo.robot.estopped() and time.monotonic() - last < 1
        assert not client.emit("operator_heartbeat", {}, callback=True)["ok"]
        assert client.emit("claim", {}, callback=True)["ok"] and demo.robot.estopped()
        assert not client.emit("estop", {"on": False}, callback=True)["control"]["estop"]
        assert not demo.goals
        events = [json.loads(line) for line in app.test_client().get("/chain.jsonl").data.splitlines()]
        link = [e for e in events if e["kind"] in ("offline", "online")]
        assert [e["kind"] for e in link] == ["offline", "online"]
        assert link[0]["data"]["stop_requested_s"] - last < 1
        assert link[1]["data"]["estop"] and verify_file(state["chain"].path)["ok"]
    finally:
        state["stop"].set()
        thread.join(timeout=2)
        client.disconnect()


def test_disconnect_during_vision_does_not_continue_to_b(demo, tmp_path):
    pytest.importorskip("flask_socketio")
    from bridge.web_bridge import create_runtime
    app, sio, state = create_runtime(demo.cfg, demo.robot, root=tmp_path)
    entered, release = threading.Event(), threading.Event()

    def delayed(*_):
        entered.set()
        release.wait(3)
        return {"objects": [{"name": "cup"}], "source": "simulated"}

    demo.robot.vlm_report = delayed
    client = sio.test_client(app)
    assert client.emit("claim", {}, callback=True)["ok"]
    assert client.emit("instruction", {"text": PATROL}, callback=True)["ok"]
    try:
        assert entered.wait(2)
        client.disconnect()
        assert demo.robot.estopped()
    finally:
        release.set()
    deadline = time.monotonic() + 2
    while state["mission"].busy and time.monotonic() < deadline:
        time.sleep(.01)
    assert not state["mission"].busy and demo.goals == [(1.1, 3.)]
    other = sio.test_client(app)
    try:
        assert other.emit("claim", {}, callback=True)["ok"] and demo.robot.estopped()
        events = [json.loads(line) for line in app.test_client().get("/chain.jsonl").data.splitlines()]
        assert not any(e["kind"] in ("汇报", "巡检记录") for e in events)
        assert verify_file(state["chain"].path)["ok"]
    finally:
        other.disconnect()


def test_patrol_rejects_before_navigation_when_model_missing(demo):
    demo.robot.simulated = False
    demo.robot.vision_configured = lambda: False
    assert not demo.mission.run(PATROL)
    assert not demo.goals and "视觉模型" in demo.events[-1]["msg"]


def test_search_without_independent_model_marks_detector_only(demo):
    demo.robot.vlm_report = lambda *_: {"objects": [], "source": "unavailable"}
    assert demo.mission.run(SEARCH)
    assert demo.events[-1]["data"]["report"][0]["verdict"] == "uncertain"
    assert "仅检测器确认" in demo.events[-1]["msg"]


def test_recheck_moved_cup_cannot_confirm_wrong_object(demo):
    demo.robot.vlm_report = lambda *_: {"objects": [{"name": "bottle"}], "source": "vlm"}
    assert not demo.mission.run(SEARCH)
    assert not demo.by_kind("汇报")
    assert all(e["data"]["verdict"] == "conflict" for e in demo.by_kind("视觉审计"))
