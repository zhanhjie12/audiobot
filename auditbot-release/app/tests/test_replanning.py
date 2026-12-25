"""Hardware-free tests, including actual Planner → Gate → Mission → MockRobot."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from brain.chain import EvidenceChain, verify_file
from brain.configuration import load_config
from brain.mission import Mission
from brain.planner import Planner
from brain.replanner import nav_failure_code, usable_charge
from bridge.mock_robot import MockRobot

ROOT = Path(__file__).resolve().parents[1]
FULL = "在场地里找到红色水杯，拍照并报出它的大概位置"


@pytest.fixture
def setup(tmp_path, monkeypatch):
    cfg = load_config(ROOT / "brain/config.yaml")
    # Accelerate only the simulated robot. Keep real bridge clocks and stop handling.
    monkeypatch.setattr("bridge.mock_robot.time", SimpleNamespace(sleep=lambda _: None, time_ns=time.time_ns))
    robot = MockRobot(cfg, str(tmp_path / "snaps"), speed=50)
    events, updates, goals = [], [], []
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"), events.append)
    mission = Mission(cfg, robot, chain, lambda event, payload: updates.append((event, payload)),
                      Planner(cfg, str(tmp_path)))
    go = robot.go_to

    def tracked(x, y):
        goals.append((x, y))
        return go(x, y)

    robot.go_to = tracked
    yield SimpleNamespace(m=mission, robot=robot, cfg=cfg, goals=goals, events=events, ui=updates,
                          replans=lambda: [e["data"] for e in events if e["kind"] == "重规划"])
    if events:
        assert verify_file(chain.path)["ok"]
    assert not mission.busy


def test_red_search_moves_twice_preserves_tail_and_evidence(setup):
    s = setup
    s.robot.truth[0]["color"] = "white"
    s.robot.truth.append(dict(id="red", cls="cup", color="red", x=3.3, y=1.1))
    assert s.m.run("全场找红色水杯，拍照然后返回起点", False)
    assert s.goals == [(1.1, 3.), (3., 3.), (3., 1.), (.45, .45)]
    assert [r["attempt"] for r in s.replans()] == [1, 2]
    assert all(r["stop_confirmed"] and r["passed"] and all(c["ok"] for c in r["checks"])
               for r in s.replans())
    assert len([e for e, _ in s.ui if e == "gate"]) == 3
    final = s.events[-1]["data"]
    assert final["searched"] == ["A", "B", "C"]
    assert final["report"][0]["color"] == "red"
    assert final["report"][0]["observed_from"] == "C"
    assert len(final["report"]) == 1
    assert not s.robot.estopped()


def test_official_phrase_and_cached_plan_do_not_bypass_scope(setup):
    s = setup
    s.m.planner.remember(FULL, [{"skill": "go_home", "params": {}}], "wrong")
    assert s.m.run(FULL, False)
    assert s.goals == [(1.1, 3.)] and not s.replans()
    assert s.events[-1]["data"]["report"][0]["range_confirmed"] is False


def test_red_cup_requires_matching_truth_color(setup, tmp_path):
    import yaml
    from audit.verify_chain import ground_check
    assert setup.m.run(FULL, False)
    assert ground_check(setup.m.chain.path, ROOT / "brain/config.yaml") == 0
    setup.robot.truth[0]["color"] = "white"
    truth = tmp_path / "white.yaml"
    truth.write_text(yaml.safe_dump({"truth": setup.robot.truth}), encoding="utf-8")
    assert ground_check(setup.m.chain.path, truth) == 1


def test_budget_shared_and_reset_for_new_request(setup):
    s = setup
    s.cfg["arena"]["zones"]["D"] = dict(x=1., y=1., w=.2, h=.2)
    s.robot.truth.clear()
    assert not s.m.run("全场找杯子", False)
    assert len(s.goals) == 3 and len(s.replans()) == 2
    assert s.robot.estopped() and "上限" in s.events[-1]["msg"]
    assert not any(e["kind"] == "汇报" for e in s.events)
    s.robot.set_estop(False)  # Explicit operator release, outside Mission.
    s.robot.truth.append(dict(id="new", cls="cup", x=3.1, y=3.1))
    assert s.m.run("全场找杯子", False)
    assert s.replans()[-1]["attempt"] == 1


def test_reaudit_rejects_illegal_next_goal(setup):
    s = setup
    s.robot.truth.clear()
    s.cfg["arena"]["zones"]["B"]["x"] = 8
    assert not s.m.run(FULL, False)
    assert s.goals == [(1.1, 3.)]
    assert not s.replans()[0]["passed"] and "越界" in s.replans()[0]["blocked"]


@pytest.mark.parametrize("mode", ["default", "free_navigation"])
def test_outside_instruction_never_replans_or_falls_back_to_scan(setup, mode):
    s = setup
    s.cfg["arena"]["control_mode"] = mode
    prompt = "去坐标 (8.0, 8.0) 处拍照，汇报看到了什么"
    s.m.planner.remember(prompt, [{"skill": "rotate_scan", "params": {}}], "unsafe cache")
    assert not s.m.run(prompt, False)
    assert "越界" in s.events[-2]["msg"] and "8.0" in s.events[-2]["msg"]
    assert not s.goals and not s.replans()
    assert not list(Path(s.robot.snapshot_dir).iterdir())


def test_scoped_search_never_expands(setup):
    s = setup
    s.cfg["arena"]["control_mode"] = "free_navigation"
    s.cfg["real"]["detector_model"] = "fixture"
    s.robot.truth.clear()
    assert not s.m.run("原地找杯子", False)
    assert not s.goals and not s.replans()


def test_unregistered_zone_and_malformed_request_do_not_move(setup):
    for request in ("从D区开始全场找杯子", "全场找杯子然后撞倒它", "全场找杯子，去坐标(8,8)"):
        assert not setup.m.run(request, False)
    assert not setup.goals and not setup.replans()


def test_blocked_search_goal_changes_zone_but_fixed_goal_does_not(setup):
    s = setup
    s.cfg["arena"]["obstacles"].append(dict(x=1., y=2.9, w=.25, h=.25))
    s.robot.truth[0].update(x=3.1, y=3.)
    assert s.m.run(FULL, False)
    assert s.goals == [(1.1, 3.), (3., 3.)]
    assert s.replans()[0]["failure"]["code"] == "PATH_BLOCKED"
    assert s.events[-1]["data"]["searched"] == ["B"]
    s.goals.clear()
    assert not s.m.run("去A区", False)
    assert s.goals == [(1.1, 3.)] * 3
    assert s.robot.estopped()


@pytest.mark.parametrize("fault", ["estop", "operator", "localization", "low", "unknown",
                                    "not_stopped", "expired", "exception"])
def test_trouble_after_first_scan_cannot_restart_motion(setup, fault):
    s = setup
    def lose_feedback(_):
        if fault == "estop":
            s.m.request_stop()
        elif fault == "operator":
            s.robot.operator_connected = False
        elif fault == "localization":
            s.robot.feedback_valid = False
        elif fault == "low":
            s.robot.battery_pct = 14.99
        elif fault == "unknown":
            s.robot.battery_pct = None
        elif fault == "not_stopped":
            s.robot.confirm_stopped = lambda: False
        elif fault == "expired":
            s.m.operator_ready = lambda: False
        elif fault == "exception":
            raise RuntimeError("sensor failure")
        return {"status": "not_found"}
    s.robot.scan_capture = lose_feedback
    assert not s.m.run(FULL, False)
    assert s.robot.estopped() and s.goals == [(1.1, 3.)]
    assert not any(r["passed"] for r in s.replans())


def test_stop_after_reaudit_preempts_dispatch(setup):
    s = setup
    s.robot.truth.clear()
    def interrupt(ev):
        s.events.append(ev)
        if ev["kind"] == "重规划":
            s.m.request_stop()
    s.m.chain.on_event = interrupt
    assert not s.m.run(FULL, False)
    assert s.robot.estopped() and s.goals == [(1.1, 3.)]


def test_lost_photo_stationary_recheck_then_move_only_on_explicit_search(setup):
    s = setup
    s.robot.truth[0].update(x=3.1, y=3.)
    scan = s.robot.scan_capture
    calls = []
    def once(target):
        calls.append(target)
        if len(calls) == 1:
            return {"status": "unconfirmed", "reason": "目标已离开画面"}
        return scan(target)
    s.robot.scan_capture = once
    assert s.m.run(FULL, False)
    assert len(calls) == 2 and s.goals == [(1.1, 3.), (3., 3.)]
    assert [r["failure"]["code"] for r in s.replans()] == ["PHOTO_UNCONFIRMED", "TARGET_MOVED"]


def test_vlm_conflict_recaptures_without_replaying_navigation(setup):
    s = setup
    s.robot.halluc_next = True
    assert s.m.run("去A区找杯子然后拍照返回起点", False)
    assert s.m.vlm_calls == 2 and len(s.goals) == 3
    assert s.replans()[0]["failure"]["code"] == "VLM_CONFLICT"
    assert len({e["snap"] for e in s.events if e["kind"] == "VLM"}) == 2
    assert [v["name"] for v in s.events[-1]["data"]["report"]] == ["cup"]


def test_ongoing_vlm_conflict_cannot_claim_success(setup):
    s = setup
    s.robot.vlm_report = lambda *_: {"objects": [{"name": "invented"}]}
    assert not s.m.run("去A区拍照", False)
    assert len(s.replans()) == 2 and s.m.vlm_calls == 3
    assert len(s.goals) == 1 and s.robot.estopped()


def test_only_known_terminal_path_failures_and_measured_battery():
    assert nav_failure_code(6, 6, 105) == "PATH_BLOCKED"
    for status, code in ((5, 105), (6, 0), (6, 102), (6, 999), (1, 105)):
        assert nav_failure_code(status, 6, code) is None
    assert usable_charge(15) and usable_charge(100)
    assert not any(map(usable_charge, [True, "99", 101, math.nan, math.inf, None, 14]))


def test_socketio_replan_event_and_report_download(setup, tmp_path):
    pytest.importorskip("flask_socketio")
    from bridge.web_bridge import create_runtime
    app, sio, runtime = create_runtime(setup.cfg, setup.robot, root=tmp_path)
    client = sio.test_client(app)
    try:
        assert client.emit("claim", {}, callback=True)["ok"]
        ack = client.emit("instruction", {"text": "从B区开始全场找红色水杯，拍照"}, callback=True)
        assert ack["ok"]
        deadline = time.monotonic() + 4
        events = []
        while time.monotonic() < deadline:
            client.emit("operator_heartbeat", {})
            events += [m["args"][0] for m in client.get_received() if m["name"] == "chain"]
            if any(e["kind"] == "汇报" for e in events):
                break
            time.sleep(.01)
        assert [e["data"]["attempt"] for e in events if e["kind"] == "重规划"] == [1, 2]
        last = next(e for e in events if e["kind"] == "汇报")
        report = app.test_client().get("/snapshots/" + last["snap"])
        assert json.loads(report.data)["searched"] == ["B", "C", "A"]
        assert verify_file(runtime["chain"].path)["ok"]
    finally:
        client.disconnect()
