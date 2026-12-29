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


AUTO = "视觉寻物：自主在C点、B点、A点找杯子，拍照复核"


def learn_a(rig):
    rig.frame(data=b"initial")
    rig.frame(data=b"second")
    assert rig.run("视觉寻物：去A点找杯子，拍照复核")
    rig.robot.x, rig.robot.y = .45, .45
    rig.visits.clear()


def test_restart_and_reroute(rig):
    from brain.spatial_memory import SpatialMemory

    learn_a(rig)
    rig.m.memory = SpatialMemory(rig.cfg, False, EvidenceChain(rig.m.chain.path))
    entry, = rig.m.memory.snapshot()
    assert entry["status"] == "confirmed" and entry["observer_xy"] == [1.1, 3.0]
    assert "estimated_target_xy" not in entry
    rig.frame("bottle")
    rig.frame()
    rig.frame()
    assert rig.run(AUTO)
    assert rig.visits == [(1.1, 3.0), (3.0, 3.0)]
    assert rig.actions() == ["replan", "verify", "confirmed"]
    first, second = rig.m.visual.rankings
    assert first["order"] == ["A", "C", "B"]
    assert second["before"] == ["C", "B"] and second["order"] == ["B", "C"]
    event, = [e["data"] for e in rig.events if e["kind"] == "重规划"]
    assert event["passed"] and event["stop_confirmed"] and event["next_zone"] == "B"
    assert event["failure"]["zone"] == "A" and event["searched"] == ["A"]
    assert {r["station"]: r["status"] for r in rig.m.memory.snapshot()} == {"A":"not_seen", "B":"confirmed"}


def test_scope_expiry_and_target_isolation(rig):
    from brain.spatial_memory import SpatialMemory

    learn_a(rig)
    memory = rig.m.memory
    entry, = memory.snapshot()
    assert memory.snapshot(entry["observed_at"] + 1800) == []
    assert memory.snapshot(entry["observed_at"] - 1) == []
    assert SpatialMemory(rig.cfg, True, rig.m.chain).snapshot() == []
    rig.cfg["brain"]["memory_site"] = "other"
    assert SpatialMemory(rig.cfg, False, rig.m.chain).snapshot() == []
    assert memory.rank("bottle", ["A", "C"], (.45, .45))[0]["station"] == "C"


@pytest.mark.parametrize("command", [
    "视觉寻物：依次去B点和A点找杯子，拍照复核",
    "视觉寻物：自主在B点找杯子，拍照复核",
])
def test_memory_cannot_extend_or_override_route(rig, command):
    learn_a(rig)
    rig.frame()
    rig.frame()
    assert rig.run(command)
    assert rig.visits == [(3., 3.)]


def test_memory_is_not_confirmation(rig):
    learn_a(rig)
    rig.frame(data=b"second")
    assert not rig.run(AUTO)
    assert rig.robot.estopped() and not rig.actions()
    assert len(rig.visits) == 1


def test_replan_when_target_disappears_between_frames(rig):
    rig.frame()
    rig.frame("bottle")
    rig.frame()
    rig.frame()
    assert rig.run(AUTO)
    assert rig.actions() == ["verify", "replan", "verify", "confirmed"]
    assert len(rig.visits) == 2
    miss, = [r for r in rig.m.memory.snapshot() if r["status"] == "not_seen"]
    assert rig.m.memory.snapshot(miss["observed_at"] + 301)[0]["status"] == "confirmed"


def test_disagreement_does_not_authorize_departure(rig):
    rig.frame()
    rig.frame("bottle", "cup")
    assert not rig.run(AUTO)
    assert rig.robot.estopped() and len(rig.visits) == 1
    assert rig.actions() == ["verify", "unconfirmed"] and not rig.m.memory.snapshot()


def test_path_blocked_does_not_erase_memory(rig):
    learn_a(rig)
    move = rig.robot.go_to

    def blocked(x, y):
        if not rig.visits:
            rig.visits.append((x, y))
            rig.robot.navigation_failure_code = "PATH_BLOCKED"
            return False
        return move(x, y)

    rig.robot.go_to = blocked
    rig.frame()
    rig.frame()
    assert rig.run(AUTO)
    assert rig.visits == [(1.1, 3.), (3., 1.)]
    assert len(rig.m.memory.snapshot()) == 2


@pytest.mark.parametrize("mode", ["unknown", "feedback", "budget"])
def test_autonomous_recovery_fail_closed(rig, mode):
    def fail(x, y):
        rig.visits.append((x, y))
        rig.robot.navigation_failure_code = "UNKNOWN" if mode == "unknown" else "PATH_BLOCKED"
        if mode == "feedback":
            rig.robot.feedback_valid = False
        if mode == "budget":
            rig.m.recovery.attempts = 2
        return False
    rig.robot.go_to = fail
    assert not rig.run(AUTO)
    assert rig.robot.estopped() and len(rig.visits) == 1 and not rig.stamps
    assert len(rig.m.visual.rankings) == 1


def test_spatial_location_only_from_unique_fused_detection(tmp_path):
    from brain.spatial_memory import SpatialMemory

    cfg = load_config(APP_ROOT / "brain/config.yaml")
    cfg["real"]["vision_calibrated"] = True
    memory = SpatialMemory(cfg, False, EvidenceChain(str(tmp_path / "chain.jsonl")))
    decision = {"station":"A", "target":"cup", "action":"confirmed", "pose":[1., 2.],
                "simulated":False, "candidate_sha256":"initial"}
    hit = {"cls":"cup", "conf":.95, "map_x":1.2, "map_y":2.4, "range":.45, "bearing":.2}
    audit = {"vlm":{"objects":[{"name":"cup", "position":"center"}]}, "detections":[hit]}
    entry = memory.evidence(decision, audit)
    assert entry["estimated_target_xy"] == [1.2, 2.4] and entry["image_side"] == "center"
    audit["detections"].append(hit)
    assert "estimated_target_xy" not in memory.evidence(decision, audit)


def test_all_stations_checked_once_then_stop(rig):
    for _ in range(3):
        rig.frame("")
    assert not rig.run(AUTO)
    assert rig.actions() == ["replan", "replan", "not_found"]
    assert len(set(rig.visits)) == 3 and rig.robot.estopped()
    assert rig.m.recovery.attempts == 2


LOCATE = "视觉定位：原地找「机器人小车」，拍照复核"


def enable_query(rig):
    observer = rig.m.visual_observer
    observer.for_query = lambda phrase: observer
    observe = observer.observe

    def locate(path):
        out = observe(path)
        for obj in out["objects"]:
            obj.update(box=[100, 100, 200, 200], appearance=[99]*27)
        out["calls"] = 2 if out["objects"] else 1
        return out
    observer.observe = locate


@pytest.mark.parametrize("bad", [
    LOCATE+"然后前进", LOCATE.replace("原地", "去Z点"), LOCATE.replace("小车", "小车，后退"),
    LOCATE.replace("」，", "」#I8-1，"), LOCATE.replace("原地", "去A和B").replace("」，", "」#I1-1，"),
])
def test_grounding_invalid_or_unknown_id(rig, bad):
    enable_query(rig)
    assert not rig.run(bad)
    assert not rig.stamps and not rig.visits


def test_open_candidate_never_enters_confirmed_report(rig):
    enable_query(rig)
    rig.frame("", "机器人小车")
    rig.frame("", "机器人小车")
    assert rig.run(LOCATE)
    assert rig.actions() == ["verify", "localized"]
    assert rig.m.vlm_calls == 4 and not rig.m.visual.confirmed
    payload = next(e["data"] for e in rig.events if e["kind"] == "汇报")
    assert not payload["report"] and not payload["rejected"][0]["confirmed"]
    entry = rig.m.memory.snapshot()[0]
    assert entry["status"] == "candidate"
    assert not rig.m.memory.snapshot(entry["observed_at"]+301)
    assert not rig.m.memory.instances_for(entry["target"], "A")
    assert not rig.m.memory.instances_for("loc:小车", "原地")
    assert not rig.m.memory.instances_for(entry["target"], "原地", (100., 100., 0.))


def test_open_query_replans_within_authorized_route(rig):
    enable_query(rig)
    rig.frame("")
    rig.frame("", "机器人小车")
    rig.frame("", "机器人小车")
    assert rig.run(LOCATE.replace("原地", "自主在A点、B点"))
    assert rig.actions() == ["replan", "verify", "localized"]
    assert len(set(rig.visits)) == 2 and rig.m.vlm_calls == 5


def test_open_budget_block(rig):
    enable_query(rig)
    rig.cfg["brain"]["vlm_max_calls"] = 3
    assert not rig.run(LOCATE.replace("原地", "去A点"))
    assert not rig.visits and not rig.stamps


EXPLORE = "主动探索：在C点、A点、B点找「瓶子」，拍照复核"


def calibrated_rig(rig):
    enable_query(rig)
    rig.cfg["real"].update(vision_calibrated=True,
                           camera_intrinsics=dict(fx=500., fy=500., cx=320., cy=240.,
                                                  width=640, height=480, distortion=[0.]*5))


@pytest.mark.parametrize("failure", ["disabled", "intrinsics", "budget", "missing_id", "unknown", "invalid"])
def test_exploration_preflight_blocks_before_departure(rig, failure):
    calibrated_rig(rig)
    command = EXPLORE
    if failure == "disabled":
        rig.cfg["real"]["vision_calibrated"] = False
    if failure == "intrinsics":
        rig.cfg["real"]["camera_intrinsics"]["fx"] = None
    if failure == "budget":
        rig.cfg["brain"]["vlm_max_calls"] = 11
    if failure == "missing_id":
        command = command.replace("」，", "」#I1-1，")
    if failure == "unknown":
        command = command.replace("瓶子", "保温箱")
    if failure == "invalid":
        command += "然后绕场一周"
    assert not rig.run(command)
    assert not rig.visits and not rig.stamps


def test_no_laser_never_creates_point_or_authorizes_next_move(rig):
    calibrated_rig(rig)
    rig.robot.snapshot_detections = lambda snap: [
        dict(cls="bottle", conf=.98, image_width=1000, image_height=1000,
             source_stamp=rig.robot.inspection_stamp(snap), bbox=dict(cx=150, cy=150, w=100, h=100))]
    rig.frame("bottle", "瓶子")
    rig.frame("bottle", "瓶子")
    assert not rig.run(EXPLORE)
    assert rig.robot.estopped() and len(rig.visits) == 1 and len(rig.stamps) == 2
    assert not rig.m.memory.semantic_map()


def test_explore_runs_out_of_authorized_stations(rig):
    calibrated_rig(rig)
    for _ in range(3):
        rig.frame("")
    assert not rig.run(EXPLORE)
    assert rig.actions() == ["replan", "replan", "not_found"]
    assert len(set(rig.visits)) == 3 and not rig.m.memory.semantic_map()
