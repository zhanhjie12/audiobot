import copy
from pathlib import Path
import sys
import threading
import time
import pytest
import yaml
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
pytest.importorskip("flask_socketio")
from bridge.web_bridge import create_runtime
from bridge.mock_robot import MockRobot


def runtime(tmp_path):
    cfg = yaml.safe_load((ROOT / "brain/config.yaml").read_text())
    robot = MockRobot(cfg, str(tmp_path / "snapshots"), 50)
    app, sio, state = create_runtime(cfg, robot, root=tmp_path)
    return app, sio, state, robot


def test_owner_and_spectator_release_permissions(tmp_path):
    app, sio, run, robot = runtime(tmp_path)
    owner, spectator = sio.test_client(app), sio.test_client(app)
    assert owner.emit("claim", {}, callback=True)["ok"]
    assert not spectator.emit("claim", {}, callback=True)["ok"]
    assert spectator.emit("estop", {"on": True}, callback=True)["ok"]
    assert robot.estopped()
    assert not spectator.emit("estop", {"on": False}, callback=True)["ok"]
    owner.disconnect()
    assert robot.estopped() and run["lease"].owner is None
    spectator.disconnect()


def test_offline_toggle_not_overwritten_by_instruction_and_netdrop_stops(tmp_path):
    app, sio, run, robot = runtime(tmp_path)
    client = sio.test_client(app)
    client.emit("claim", {}, callback=True)
    client.emit("attack", {"kind": "offline"}, callback=True)
    calls = []
    run["mission"].run = lambda text, online: calls.append((text, online))
    client.emit("instruction", {"text": "到A区", "online": True}, callback=True)
    import time
    deadline = time.monotonic() + .5
    while not calls and time.monotonic() < deadline:time.sleep(.01)
    assert calls == [("到A区", False)]
    client.emit("attack", {"kind": "netdrop"}, callback=True)
    assert robot.estopped()
    seen=run['lease'].last_seen
    assert not client.emit('operator_heartbeat',{},callback=True)['ok']
    assert run['lease'].last_seen==seen
    assert client.emit('claim',{},callback=True)['reason']=='network_simulation'
    client.disconnect()


def test_page_health_and_independent_chain_download(tmp_path):
    app, _, _, _ = runtime(tmp_path)
    http = app.test_client()
    assert http.get("/").status_code == 200
    assert http.get("/socket.io.min.js").status_code == 200
    assert http.get("/screen_awake.js").status_code == 200
    assert http.get("/health").json["mode"] == "mock"
    assert b'"hash"' in http.get("/chain.jsonl").data


def test_public_model_provenance_omits_credentials_and_tracks_actual_sources(tmp_path, monkeypatch):
    import json
    cfg = yaml.safe_load((ROOT / "brain/config.yaml").read_text())
    for name in ("LLM_BASE_URL", "LLM_MODEL", "LLM_PROVIDER"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("LLM_API_KEY", "private-test-key")
    cfg["brain"].update(llm_provider="deepseek", llm_model="test-model",
                        llm_base_url="https://viewer:private-url-password@proxy.example/v1?token=private-query#private-fragment")
    robot = MockRobot(cfg, str(tmp_path / "snapshots"), 50)
    app, sio, run = create_runtime(cfg, robot, root=tmp_path)
    client = sio.test_client(app)
    try:
        public = next(event["args"][0] for event in client.get_received() if event["name"] == "model_status")
        assert public["provider"] == "deepseek" and public["model"] == "test-model"
        assert public["base_url"] == "https://proxy.example/v1"
        assert public["configured"] and public["last_source"] == "none"
        assert "private" not in json.dumps(public) and "key_file" not in json.dumps(public)
        planner = run["mission"].planner
        planner._llm = lambda _: ([{"skill": "go_home", "params": {}}], "test")
        plan, reason = planner.plan("返回起点")
        assert app.test_client().get("/health").json["llm"]["last_source"] == "llm"
        planner.remember("返回起点", plan, reason)
        planner.plan("返回起点", allow_online=False)
        assert app.test_client().get("/health").json["llm"]["last_source"] == "cache"
        planner.plan("回家", allow_online=False)
        assert app.test_client().get("/health").json["llm"]["last_source"] == "offline"
        planner.plan("前进10厘米")
        assert app.test_client().get("/health").json["llm"]["last_source"] == "basic"
    finally:
        client.disconnect()


def test_stop_instruction_accepted_while_busy_without_model(tmp_path):
    app,sio,run,robot=runtime(tmp_path)
    client=sio.test_client(app)
    assert client.emit('claim',{},callback=True)['ok']
    run['mission'].busy=True
    run['mission'].planner.plan=lambda *a,**k:pytest.fail('stop must bypass planner')
    assert not client.emit('instruction',{'text':'前进10厘米'},callback=True)['ok']
    reply=client.emit('instruction',{'text':'停止'},callback=True)
    assert reply['ok'] and reply['confirmed'] and robot.estopped()
    client.disconnect()


def test_expired_operator_must_explicitly_reclaim_and_remains_stopped(tmp_path):
    app,sio,run,robot=runtime(tmp_path)
    client=sio.test_client(app)
    assert client.emit('claim',{},callback=True)['ok']
    run['lease'].last_seen=time.monotonic()-2
    reply=client.emit('operator_heartbeat',{},callback=True)
    assert not reply['ok'] and not reply['control']['operator']
    reply=client.emit('estop',{'on':False},callback=True)
    assert not reply['ok'] and reply['reason']=='no_control' and '控制权' in reply['message']
    reply=client.emit('claim',{},callback=True)
    assert reply['ok'] and reply['control']['operator']
    assert robot.estopped()  # Taking control never releases the stop latch.
    assert client.emit('operator_heartbeat',{},callback=True)['ok']
    reply=client.emit('estop',{'on':False},callback=True)
    assert reply['ok'] and reply['confirmed'] and not robot.estopped()
    client.disconnect()


def test_release_refusal_returns_actual_readiness_reason_without_unlocking(tmp_path):
    app,sio,run,robot=runtime(tmp_path)
    robot.set_estop(True)
    robot.stop_status=lambda:{'estop':True,'release_ready':False,'release_pending':False,'reason':'pose_stale'}
    client=sio.test_client(app);client.emit('claim',{},callback=True)
    reply=client.emit('estop',{'on':False},callback=True)
    assert not reply['ok'] and reply['reason']=='pose_stale'
    assert '定位' in reply['message'] and robot.estopped()
    client.disconnect()


def test_release_waits_for_robot_confirmation(tmp_path):
    app,sio,run,robot=runtime(tmp_path)
    robot.set_estop(True);original=robot.set_estop
    timer=None
    def delayed(on):
        nonlocal timer
        if on:return original(True)
        timer=threading.Timer(.08,lambda:original(False));timer.start();return True
    robot.set_estop=delayed
    client=sio.test_client(app);client.emit('claim',{},callback=True)
    began=time.monotonic();reply=client.emit('estop',{'on':False},callback=True)
    assert time.monotonic()-began>=.07
    assert reply['ok'] and reply['confirmed'] and not robot.estopped()
    timer.join();client.disconnect()


def test_emergency_stop_cancels_pending_release(tmp_path):
    app,sio,run,robot=runtime(tmp_path)
    robot.set_estop(True);original=robot.set_estop
    robot.set_estop=lambda on:original(True) if on else True  # No unlock acknowledgement.
    client=sio.test_client(app);spectator=sio.test_client(app)
    client.emit('claim',{},callback=True)
    timer=threading.Timer(.08,lambda:spectator.emit('estop',{'on':True},callback=True))
    timer.start();reply=client.emit('estop',{'on':False},callback=True);timer.join()
    assert not reply['ok'] and reply['reason']=='release_cancelled'
    assert robot.estopped()
    client.disconnect();spectator.disconnect()
