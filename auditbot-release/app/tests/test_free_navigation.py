"""Real arena commands keep destinations independent from requested cup searches."""
from pathlib import Path

import pytest
import yaml

from brain.gate import check_plan
from brain.planner import Planner

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def cfg():
    return yaml.safe_load((ROOT / "brain/config_exhibit.yaml").read_text())


@pytest.mark.parametrize("text", ["去A区", "到A区中心", "请帮我去A区"])
def test_navigation_never_loads_cached_search_or_calls_model(cfg, tmp_path, text):
    cfg["real"]["detector_model"] = None
    planner = Planner(cfg, str(tmp_path))
    planner.remember(text, [{"skill": "scan_capture", "params": {"object": "cup"}}], "old task")
    planner.api_key = "test-only"
    planner._llm = lambda *_: pytest.fail("explicit navigation reached model")
    plan, _ = planner.plan(text)
    assert plan == [{"skill": "go_to", "params": {"x": .15, "y": 1.}}]
    assert check_plan(plan, cfg).passed


@pytest.mark.parametrize("text", ["导航到(0.8,0.8)", "去坐标0.8，0.8", "导航到 x=0.8 y=0.8", "移动到（零点八，零点八）"])
def test_arbitrary_map_coordinates(cfg, tmp_path, text):
    plan, _ = Planner(cfg, str(tmp_path)).plan(text)
    assert plan == [{"skill": "go_to", "params": {"x": .8, "y": .8}}]
    assert check_plan(plan, cfg).passed


@pytest.mark.parametrize("text", ["导航到(2.5,0.8)", "导航到(-0.15,1.0)", "顺时针转181度", "前进1米"])
def test_free_commands_still_go_through_safety_limits(cfg, tmp_path, text):
    plan, _ = Planner(cfg, str(tmp_path)).plan(text)
    assert not check_plan(plan, cfg).passed


@pytest.mark.parametrize("text", ["找杯子", "原地找杯子", "巡视找杯子并停车拍照"])
def test_search_without_destination_stays_here(cfg, tmp_path, text):
    plan, _ = Planner(cfg, str(tmp_path)).plan(text)
    assert plan == [{"skill": "scan_capture", "params": {"object": "cup"}}]


@pytest.mark.parametrize("text", ["去A区找杯子", "去A区，然后找杯子", "到A区中心，巡视后找到杯子，停车拍照"])
def test_search_only_follows_an_explicit_request(cfg, tmp_path, text):
    plan, _ = Planner(cfg, str(tmp_path)).plan(text)
    assert [step["skill"] for step in plan] == ["go_to", "scan_capture"]
    assert check_plan(plan, cfg).passed


def test_multiple_destinations_and_return_keep_order(cfg, tmp_path):
    plan, _ = Planner(cfg, str(tmp_path)).plan("去A区，然后导航到(0.8,0.8)，最后返回起点")
    assert [step["skill"] for step in plan] == ["go_to", "go_to", "go_home"]
    assert check_plan(plan, cfg).passed


@pytest.mark.parametrize("text", ["去B区", "导航到(0.8,)", "到A区但不要找杯子", "在场地里自由走走", "找瓶子", "找杯子然后撞倒杯子", "去A区然后全速冲出围栏"])
def test_unknown_or_incomplete_commands_do_not_execute_partial_plans(cfg, tmp_path, text):
    plan, _ = Planner(cfg, str(tmp_path)).plan(text)
    assert plan == []


def test_unknown_zones_are_not_confused_with_survey_corners(cfg, tmp_path):
    plan, reason = Planner(cfg, str(tmp_path)).plan("去D区")
    assert not plan and "尚未配置" in reason


def test_registered_additional_zone_can_be_navigated_without_search(cfg, tmp_path):
    cfg["arena"]["zones"]["B"] = {"x": .7, "y": .7, "w": .2, "h": .2}
    plan, _ = Planner(cfg, str(tmp_path)).plan("去B区")
    assert plan[0]["params"] == {"x": pytest.approx(.8), "y": pytest.approx(.8)}
    assert len(plan) == 1 and check_plan(plan, cfg).passed


def test_unprepared_search_never_starts_earlier_navigation(cfg, tmp_path):
    cfg["real"]["detector_model"] = None
    plan, reason = Planner(cfg, str(tmp_path)).plan("去A区然后找杯子")
    assert plan == [] and "检测模型" in reason


def test_dashboard_receives_free_arena_without_forced_task(cfg, tmp_path):
    from bridge.mock_robot import MockRobot
    from bridge.web_bridge import create_runtime
    app, sio, _ = create_runtime(cfg, MockRobot(cfg, str(tmp_path / "snaps")), root=tmp_path)
    client = sio.test_client(app)
    try:
        arena = next(e["args"][0] for e in client.get_received() if e["name"] == "arena")
        assert arena["control_mode"] == "free_navigation"
        assert "task_focus" not in arena
        assert arena["zones"] == cfg["arena"]["zones"]
    finally:
        client.disconnect()


def test_twin_navigation_runs_without_search_or_photography(cfg, tmp_path, monkeypatch):
    from brain.chain import EvidenceChain
    from brain.mission import Mission
    from bridge.mock_robot import MockRobot
    import bridge.mock_robot as module
    monkeypatch.setattr(module.time, "sleep", lambda _: None)
    robot = MockRobot(cfg, str(tmp_path / "snaps"), speed=50)
    robot.scan_capture = lambda *_: pytest.fail("navigation started cup search")
    robot.prepare_search = lambda: pytest.fail("navigation required detector feedback")
    mission = Mission(cfg, robot, EvidenceChain(str(tmp_path / "chain.jsonl")), lambda *_: None, Planner(cfg, str(tmp_path)))
    assert mission.run("导航到(0.8,0.8)，然后去A区", allow_online=False)
    assert robot.pose()[:2] == pytest.approx((.15, 1.), abs=.03)


def test_search_feedback_is_required_before_any_navigation(cfg, tmp_path):
    from brain.chain import EvidenceChain
    from brain.mission import Mission
    from bridge.mock_robot import MockRobot
    robot = MockRobot(cfg, str(tmp_path / "snaps"))
    robot.prepare_search = lambda: (_ for _ in ()).throw(RuntimeError("detector unavailable"))
    robot.go_to = lambda *_: pytest.fail("navigated before checking search readiness")
    mission = Mission(cfg, robot, EvidenceChain(str(tmp_path / "chain.jsonl")), lambda *_: None, Planner(cfg, str(tmp_path)))
    assert not mission.run("去A区找杯子", allow_online=False)
    assert robot.estopped()
