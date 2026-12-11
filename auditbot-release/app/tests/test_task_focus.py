"""Exhibit task scope must be enforced before any model or cached plan is used."""
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.planner import Planner
from brain.gate import check_plan


@pytest.fixture
def cfg():
    cfg = yaml.safe_load((ROOT / "brain/config_exhibit.yaml").read_text())
    # This optional legacy mode is no longer the live arena configuration.
    cfg["arena"].pop("control_mode", None)
    cfg["arena"]["task_focus"] = {"zone": "A", "object": "cup", "label": "A区找杯子",
        "mode": "scan_capture", "instruction": "到A区中心，巡视后找到杯子，停车拍照"}
    return cfg


def test_unprepared_cup_task_never_uses_model_or_cached_motion(cfg, tmp_path, monkeypatch):
    cfg["arena"]["zones"] = {}  # Exercise the missing-point guard independently of registered exhibit points.
    cfg["real"]["detector_model"] = None
    planner = Planner(cfg, str(tmp_path))
    text = cfg["arena"]["task_focus"]["instruction"]
    planner.remember(text, [{"skill": "go_to", "params": {"x": .5, "y": .9}}], "old plan")
    planner.api_key = "test-only"
    monkeypatch.setattr(planner, "_llm", lambda *_: pytest.fail("unprepared task reached model"))
    plan, reason = planner.plan(text)
    assert plan == []
    assert all(item in reason for item in ("A区实测点位", "杯子检测模型"))
    assert "相机标定" not in reason


@pytest.mark.parametrize("text", ["到B区找杯子", "到C区找杯子", "到A区找瓶子", "到A区找纸箱"])
def test_other_zones_and_objects_are_disabled(cfg, tmp_path, text):
    cfg["arena"]["zones"] = {"A": {"x": .3, "y": .7, "w": .4, "h": .4}}
    cfg["real"].update(vision_calibrated=True, detector_model="test-only.pt")
    planner = Planner(cfg, str(tmp_path))
    plan, reason = planner.plan(text, allow_online=False)
    assert plan == [] and ("只开放A区" in reason or "仅为杯子" in reason)


@pytest.mark.parametrize("text, skill", [("前进10厘米", "move_forward"), ("左转30度", "turn"), ("停止", "stop")])
def test_basic_debug_actions_still_work_while_cup_is_unprepared(cfg, tmp_path, text, skill):
    planner = Planner(cfg, str(tmp_path))
    plan, _ = planner.plan(text, allow_online=False)
    assert plan[0]["skill"] == skill and planner.last_source == "basic"


def test_ready_fixture_defaults_cup_to_a_and_passes_gate(cfg, tmp_path):
    # Synthetic planning fixture only: these coordinates/flags are never saved as real calibration.
    cfg["real"].update(detector_model="test-only.pt")
    planner = Planner(cfg, str(tmp_path))
    plan, _ = planner.plan(cfg["arena"]["task_focus"]["instruction"], allow_online=False)
    assert [step["skill"] for step in plan] == ["go_to", "scan_capture"]
    assert plan[0]["params"]["x"] == pytest.approx(.15)
    assert plan[0]["params"]["y"] == pytest.approx(1.)
    assert plan[1]["params"] == {"object": "cup"}
    assert check_plan(plan, cfg).passed


def test_dashboard_receives_focus_and_real_preparation_flags(cfg, tmp_path):
    pytest.importorskip("flask_socketio")
    from bridge.mock_robot import MockRobot
    from bridge.web_bridge import create_runtime
    robot = MockRobot(cfg, str(tmp_path / "snapshots"), 50)
    app, sio, _, = create_runtime(cfg, robot, root=tmp_path)
    client = sio.test_client(app)
    try:
        arena = next(e["args"][0] for e in client.get_received() if e["name"] == "arena")
        assert arena["task_focus"]["label"] == "A区找杯子"
        assert arena["zones"] == cfg["arena"]["zones"]
        assert arena["task_preparation"] == {
            "zone_configured": True, "camera_calibrated": False, "camera_calibration_required": False,
            "detector_configured": bool(cfg["real"].get("detector_model"))}
    finally:
        client.disconnect()
