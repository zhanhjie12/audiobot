"""Mission-level tests with synthetic, time-stamped camera/detector pairs."""
import hashlib
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from brain.chain import EvidenceChain, verify_file
from brain.configuration import APP_ROOT, load_config
from brain.mission import Mission
from brain.planner import Planner
from brain.visual_task import visual_task
from bridge.mock_robot import MockRobot
from vlm.observer import LocalObserver

TASK = "视觉寻物：去A点和B点找杯子，拍照复核"
HERE = "视觉寻物：原地找杯子，拍照复核"


@pytest.fixture
def rig(tmp_path):
    cfg = load_config(APP_ROOT / "brain/config.yaml")
    state = SimpleNamespace(frames=[], stamps=[], visits=[], events=[], ready=True,
                            connected=True, busy=False, hook=lambda: None)

    class Camera(MockRobot):
        simulated = False

        def prepare_search(self):
            if not state.connected:
                raise RuntimeError("相机断开")

        def go_to(self, x, y):
            state.visits.append((x, y))
            self.x, self.y = x, y
            return True

        def confirm_stopped(self):
            return not state.busy

        def capture_inspection(self):
            labels, claims, stamp, data = state.frames.pop(0)
            state.stamps.append(stamp)
            name = f"{len(state.stamps)}.jpg"
            (Path(self.snapshot_dir) / name).write_bytes(data)
            self._remember_frame(name, [{"cls": c, "conf": .89, "source_stamp": stamp} for c in labels])
            state.claims = claims
            return name

        def inspection_stamp(self, snap):
            return state.stamps[-1]

    class Observer:
        question = "描述可见物体"

        def preflight(self):
            if not state.ready:
                raise RuntimeError("不可用")

        def observe(self, path):
            state.hook()
            return {"objects": [{"name": c} for c in state.claims], "source": "vlm",
                    "image_sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "uncertain": []}

    def frame(labels="cup", claims=None, stamp=None, data=None):
        idx = len(state.frames)+1
        state.frames.append((labels.split(), (labels if claims is None else claims).split(),
                             idx if stamp is None else stamp, data or str(idx).encode()))

    robot = Camera(cfg, str(tmp_path / "snaps"))
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"), state.events.append)
    m = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, str(tmp_path)))
    m.visual_observer = Observer()
    m.operator_ready = lambda: robot.operator_connected
    state.m, state.cfg, state.robot, state.frame = m, cfg, robot, frame
    state.run = lambda task=TASK: m.run(task, allow_online=False)
    state.actions = lambda: [d["action"] for d in m.visual.decisions]
    yield state
    assert verify_file(state.m.chain.path)["ok"]


@pytest.mark.parametrize("instruction", [
    "视觉寻物：去Z点找杯子，拍照复核", "视觉寻物：去A点和A点找杯子，拍照复核",
    TASK + "然后前进10米", "视觉寻物：全场找水杯", "视觉寻物：去A点找红色杯子，拍照复核",
])
def test_invalid_never_falls_through(rig, instruction):
    assert not rig.m.planner.offline(instruction)[0]
    assert not rig.run(instruction)
    assert not rig.visits and not rig.stamps


def test_target_and_scope(rig):
    task = visual_task("视觉寻物：原地找水瓶，拍照复核", rig.cfg)
    assert task.target == "bottle" and [s["skill"] for s in task.plan] == ["capture_report"]
    rig.cfg["arena"]["task_focus"] = {"zone": "A", "object": "cup"}
    assert not rig.run()
    assert not rig.visits


@pytest.mark.parametrize("failure", ["model", "disabled", "charge", "camera", "budget", "fence", "labels"])
def test_block_before_move(rig, failure):
    if failure == "model":
        rig.ready = False
    if failure == "disabled":
        rig.m.visual_observer = None
    if failure == "charge":
        rig.robot.battery_pct = 14
    if failure == "camera":
        rig.connected = False
    if failure == "budget":
        rig.cfg["brain"]["vlm_max_calls"] = 2
    if failure == "fence":
        rig.cfg["arena"]["zones"]["B"]["x"] = 20
    if failure == "labels":
        rig.cfg["real"]["class_names"] = {}
    assert not rig.run()
    assert not rig.visits and not rig.stamps


def test_conditional_route(rig):
    rig.frame("bottle")
    rig.frame()
    rig.frame()
    assert rig.run()
    assert rig.actions() == ["advance", "verify", "confirmed"]
    assert len(rig.visits) == 2
    result = rig.events[-1]["data"]["report"][0]
    assert result["station"] == "B" and result["candidate_snap"] != result["snap"]
    assert result["candidate_seq"] < result["audit_seq"]


def test_retry_without_renavigation_and_early_finish(rig):
    rig.frame("cup", "")
    rig.frame()
    rig.frame()
    assert rig.run()
    assert rig.actions() == ["recapture", "verify", "confirmed"]
    assert len(rig.visits) == 1 and rig.m.recovery.attempts == 1


def test_bounded_conflict(rig):
    for _ in range(3):
        rig.frame("bottle", "cup")
    assert not rig.run()
    assert rig.m.recovery.attempts == 2 and len(rig.visits) == 1
    assert rig.robot.estopped() and rig.m.vlm_calls == 3


@pytest.mark.parametrize("fault", ["old_time", "duplicate", "lost", "disagree", "bad_stamp"])
def test_invalid_review_never_confirms(rig, fault):
    rig.frame()
    rig.frame("bottle" if fault == "lost" else "cup", "bottle" if fault == "disagree" else None,
              stamp={"old_time": 1, "bad_stamp": float("nan")}.get(fault),
              data=b"1" if fault == "duplicate" else None)
    assert not rig.run()
    assert rig.robot.estopped() and len(rig.visits) == 1
    assert not any(e["kind"] == "汇报" for e in rig.events)


@pytest.mark.parametrize("fault", ["operator", "cancel", "camera", "stop", "motion", "pose", "timeout"])
def test_late_response_cannot_authorize_next_station(rig, fault):
    rig.frame("bottle")

    def interrupt():
        if fault == "operator":
            rig.robot.operator_connected = False
        if fault == "cancel":
            rig.m.cancel_pending()
        if fault == "camera":
            rig.connected = False
        if fault == "stop":
            rig.m.request_stop()
        if fault == "motion":
            rig.busy = True
        if fault == "pose":
            rig.robot.x += .1
        if fault == "timeout":
            raise TimeoutError()

    rig.hook = interrupt
    assert not rig.run()
    assert rig.robot.estopped() and len(rig.visits) == 1 and rig.actions() == []


def test_no_target_does_not_extend_scope(rig):
    rig.frame("")
    assert not rig.run(HERE)
    assert rig.actions() == ["not_found"] and not rig.visits


def test_loopback_only():
    with pytest.raises(ValueError):
        LocalObserver(SimpleNamespace(base_url="https://example.com/v1"))


def test_detector_frame_must_match(rig):
    rig.frame()
    rig.robot.snapshot_detections = lambda _: [{"cls": "cup", "conf": .99, "source_stamp": .5}]
    assert not rig.run(HERE)
    assert rig.robot.estopped() and rig.m.vlm_calls == 0 and not rig.visits


def test_no_new_navigation_if_retry_consumed_budget(rig):
    rig.cfg["brain"]["vlm_max_calls"] = 3
    rig.frame("cup", "")
    rig.frame("bottle")
    assert not rig.run()
    assert len(rig.visits) == 1 and rig.m.vlm_calls == 2


@pytest.mark.parametrize("enabled", [False, True])
def test_dashboard_opt_in_and_decision_feed(rig, tmp_path, enabled):
    from bridge.web_bridge import create_runtime

    observer = rig.m.visual_observer if enabled else None
    app, sio, runtime = create_runtime(rig.cfg, rig.robot, mode="ros", root=tmp_path,
                                       visual_observer=observer)
    rig.m = runtime["mission"]
    client = sio.test_client(app)
    try:
        arena = next(e for e in client.get_received() if e["name"] == "arena")
        assert arena["args"][0]["visual_agent"] is enabled
        rig.frame()
        rig.frame()
        assert runtime["mission"].run(HERE, allow_online=False) is enabled
        events = [e["args"][0] for e in client.get_received() if e["name"] == "chain"]
        decisions = [e["data"]["action"] for e in events if e["kind"] == "视觉决策"]
        assert decisions == (["verify", "confirmed"] if enabled else [])
    finally:
        client.disconnect()


@pytest.mark.parametrize("reason", ["timeout", "camera", "operator", "cancel"])
def test_blocked_model_cannot_delay_stop_or_receive_another_task(rig, reason):
    release = threading.Event()
    started = threading.Event()
    rig.cfg["brain"]["visual_frame_timeout_s"] = .3 if reason == "timeout" else 5
    rig.frame("bottle")

    def stalled_http():
        started.set()
        release.wait(5)

    rig.hook = stalled_http
    thread = threading.Thread(target=rig.run)
    thread.start()
    try:
        assert started.wait(2)
        if reason == "camera":
            rig.connected = False
        elif reason == "operator":
            rig.robot.operator_connected = False
        elif reason == "cancel":
            rig.m.cancel_pending()
        thread.join(1.5)
        assert not thread.is_alive() and rig.robot.estopped()
        assert len(rig.visits) == 1 and not rig.actions()
        with pytest.raises(RuntimeError, match="尚未结束"):
            rig.m.visual_deadline.configure(5)
    finally:
        release.set()
        thread.join(2)
    rig.m.visual_deadline.pending.result(timeout=2)
    assert not any(e["kind"] in ("视觉决策", "汇报") for e in rig.events)


def test_stale_at_capture_never_reaches_model(rig):
    rig.frame()
    rig.robot.inspection_age = lambda _: 6
    assert not rig.run(HERE)
    assert rig.robot.estopped() and rig.m.visual_deadline.pending is None


def test_latency_recorded_after_confirmation(rig):
    rig.frame()
    rig.frame()
    assert rig.run(HERE)
    for decision in rig.m.visual.decisions:
        assert 0 <= decision["frame_ms"] < decision["frame_limit_ms"] == 5000
        assert decision["capture_ms"] >= 0
