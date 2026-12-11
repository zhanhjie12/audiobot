"""USB preview must not replace simulated perception or mask lost camera frames."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

import pytest
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
pytest.importorskip("flask_socketio")
from bridge.web_bridge import create_runtime
from bridge.mock_robot import MockRobot
from sensors.camera_preview import CameraPreview


class FakeCamera:
    frame=(b"test-jpeg",123.0)
    def sample(self):
        return self.frame
    def health(self):
        return {"source":"usb_preview","connected":self.frame is not None}


def test_camera_pull_preserves_simulation_and_no_fake_freshness(tmp_path):
    cfg=yaml.safe_load((ROOT/"brain/config.yaml").read_text())
    robot=MockRobot(cfg,str(tmp_path/"snaps"))
    truth=copy.deepcopy(robot.truth)
    camera=FakeCamera()
    app,sio,run=create_runtime(cfg,robot,root=tmp_path,camera_preview=camera)
    client=sio.test_client(app)
    thread=threading.Thread(target=run["pump"],daemon=True)
    thread.start()
    try:
        http=app.test_client()
        frame=http.get('/camera/latest.jpg')
        assert frame.data==b'test-jpeg' and frame.headers['X-Source-Stamp']=='123.0'
        assert frame.headers['Cache-Control']=='no-store'
        assert http.get('/camera/latest.jpg?after=123.0').status_code==204
        time.sleep(.3)
        assert not any(e['name']=='camera' for e in client.get_received())
        camera.frame=None
        assert http.get('/camera/latest.jpg').status_code==503
        time.sleep(.3)
        assert not any(e["name"]=="camera" for e in client.get_received())
        health=app.test_client().get("/health").json
        assert health["mode"]=="mock" and not health["camera"]["connected"]
        assert robot.truth==truth and robot.scene=={"mode":"idle"}
        records=[json.loads(line) for line in Path(run["chain"].path).read_text().splitlines()]
        assert any("真实USB视频仅用于预览" in e["msg"] for e in records)
    finally:
        run["stop"].set()
        thread.join(1)
        client.disconnect()


def test_stale_camera_frame_is_not_replayed_as_live():
    camera=CameraPreview.__new__(CameraPreview)
    camera._lock=threading.Lock()
    camera._failed=False
    camera._frame=(b"last-jpeg",123.0)
    camera._received=time.monotonic()-2
    camera._frames=1
    assert camera.sample() is None
    assert not camera.health()["connected"]
    camera._received=time.monotonic()
    assert camera.sample()==(b"last-jpeg",123.0)


@pytest.mark.parametrize("options", [["--mock","--camera-preview","--host","0.0.0.0"],
                                     ["--ros","--camera-preview"]])
def test_preview_rejects_remote_listening_and_real_robot(options):
    result=subprocess.run([sys.executable,"-m","bridge.web_bridge",*options],cwd=ROOT,
                          capture_output=True,text=True,timeout=10)
    assert result.returncode==2
    assert "error:" in result.stderr
