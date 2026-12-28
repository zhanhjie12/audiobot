"""No external model or ROS required. Real frame inference is a separate CLI check."""
import io
import json
import urllib.error

import pytest
from PIL import Image

from brain.model_api import ModelSettings
from vlm import core, evaluate, extract, server

HEADERS = {"X-AuditBot": "image"}
CFG = ModelSettings("openai", "http://127.0.0.1:8091/v1", "test-model", "private-value")
VALID = {"answer": "画面左侧有一只杯子", "objects": [
    {"name": "cup", "color": "白色", "position": "left"}], "uncertain": ["无法测距"]}


def photo(color="red"):
    buf = io.BytesIO()
    Image.new("RGB", (240, 140), color).save(buf, "PNG")
    return buf.getvalue()


def response(value, finish="stop"):
    return io.BytesIO(json.dumps({"choices": [{"message": {"content": json.dumps(value)},
                                             "finish_reason": finish}]}).encode())


def mock_endpoint(monkeypatch, function):
    class Opener:
        def open(self, req, timeout):
            return function(req, timeout)
    monkeypatch.setattr(core.request, "build_opener", lambda *args: Opener())
    monkeypatch.setenv("VLM_FORMAT", "json_schema")


@pytest.mark.parametrize("visible", [True, False])
def test_grounding_endpoint(tmp_path, monkeypatch, visible):
    calls = []
    def call(req, timeout):
        schema = json.loads(req.data)["response_format"]["json_schema"]
        calls.append(schema["name"])
        if schema["name"] == "presence":
            return response({"visible": visible})
        return response([{"label": "水壶", "bbox_2d": [0, 10, 250, 800]}])
    mock_endpoint(monkeypatch, call)
    client = server.create_app(tmp_path, CFG).test_client()
    r = client.post("/api/analyze", headers=HEADERS, data={
        "image": (io.BytesIO(photo()), "test.png"), "question": "水壶", "mode": "grounding"})
    assert r.status_code == 200 and r.json["mode"] == "grounding"
    assert calls == (["presence", "ground"] if visible else ["presence"])
    objects = r.json["result"]["objects"]
    assert len(objects) == int(visible)
    if visible:
        assert objects[0]["position"] == "left" and len(objects[0]["appearance"]) == 27


def test_defaults_never_inherit_secrets(monkeypatch):
    for name in ("VLM_MODEL", "VLM_BASE_URL", "VLM_API_KEY", "VLM_API_KEY_FILE"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("LLM_API_KEY", "private-value")
    monkeypatch.setenv("OPENAI_API_KEY", "other-secret")
    cfg = core.settings()
    assert core.local(cfg.base_url) and not cfg.api_key
    monkeypatch.setenv("VLM_BASE_URL", "http://example.org/v1")
    with pytest.raises(ValueError):
        core.settings()
    monkeypatch.setenv("VLM_BASE_URL", "https://example.org/v1")
    with pytest.raises(ValueError):
        core.settings()


@pytest.mark.parametrize("invalid", [
    [], {}, {**VALID, "answer": " "}, {**VALID, "move": "forward"},
    {**VALID, "objects": [42]}, {**VALID, "objects": [{"name": "cup"}]},
    {**VALID, "objects": [{**VALID["objects"][0], "position": "north"}]},
    {**VALID, "objects": [{**VALID["objects"][0], "color": False}]},
    {**VALID, "uncertain": "unknown"}, {**VALID, "uncertain": [1]}])
def test_strict_structure(invalid):
    with pytest.raises(core.ModelError):
        core.check_result(invalid)


def test_upload_roundtrip_and_no_persistence(tmp_path, monkeypatch):
    def call(req, timeout):
        assert req.full_url == CFG.base_url + "/chat/completions"
        assert req.get_header("Authorization") == "Bearer private-value"
        body = json.loads(req.data)
        assert body["response_format"]["json_schema"]["strict"]
        parts = body["messages"][1]["content"]
        assert parts[0]["image_url"]["url"].startswith("data:image/jpeg;base64,")
        assert parts[1]["text"] == "杯子在哪里"
        assert "leak.png" not in str(body)
        return response(VALID)
    mock_endpoint(monkeypatch, call)
    client = server.create_app(tmp_path, CFG).test_client()
    r = client.post("/api/analyze", headers=HEADERS,
                    data={"image": (io.BytesIO(photo()), "../leak.png"), "question": "杯子在哪里"})
    assert r.status_code == 200
    assert r.json["result"] == VALID and len(r.json["image_sha256"]) == 64
    assert b"private-value" not in r.data
    assert not list(tmp_path.iterdir())


def test_dashboard_and_samples(tmp_path, monkeypatch):
    (tmp_path / "a.jpg").write_bytes(photo())
    mock_endpoint(monkeypatch, lambda *_: response(VALID))
    client = server.create_app(tmp_path, CFG).test_client()
    assert client.get("/").status_code == client.get("/static/vlm.js").status_code == 200
    assert client.get("/api/images/a").status_code == 200
    assert client.get("/api/images/key").status_code == 404
    assert client.get("/api/session", headers={"Host": "example.org"}).status_code == 400
    assert client.post("/api/analyze", data={}).status_code == 403
    data = {"sample": "a", "question": "请描述"}
    r = client.post("/api/analyze", headers=HEADERS, data=data)
    assert r.status_code == 200
    cache = tmp_path / "a.json"
    cache.write_bytes(r.data)
    assert client.get("/api/session").json["samples"][0]["record"] == r.json
    for bad in ({"version": 2}, {"model": None}, {"latency_ms": -1}, {"created_at": "invalid"}):
        cache.write_text(json.dumps({**r.json, **bad}))
        assert client.get("/api/session").json["samples"][0]["record"] is None
    cache.write_bytes(r.data)
    (tmp_path / "a.jpg").write_bytes(photo("blue"))
    assert client.get("/api/session").json["samples"][0]["record"] is None
    cache.write_text("{")
    assert client.get("/api/session").json["samples"][0]["record"] is None
    assert b"private-value" not in client.get("/api/session").data


def test_external_consent(tmp_path, monkeypatch):
    cfg = ModelSettings("openai", "https://example.org/v1", "test", "private-value")
    (tmp_path / "a.jpg").write_bytes(photo())
    client = server.create_app(tmp_path, cfg).test_client()
    data = {"sample": "a", "question": "什么颜色"}
    assert client.post("/api/analyze", headers=HEADERS, data=data).status_code == 403
    mock_endpoint(monkeypatch, lambda *_: response(VALID))
    assert client.post("/api/analyze", headers=HEADERS, data={**data, "consent": "yes"}).status_code == 200


def test_invalid_input(tmp_path):
    client = server.create_app(tmp_path, CFG).test_client()
    for data in [{"sample": "../secret"}, {"image": (io.BytesIO(b"bad"), "a.png")},
                 {"image": (io.BytesIO(photo()), "a.png"), "question": "x"*401}]:
        assert client.post("/api/analyze", headers=HEADERS, data=data).status_code == 400
    assert client.post("/api/analyze", headers=HEADERS, data=b"x" * (core.MAX_BYTES+100000),
                       content_type="application/x-www-form-urlencoded").status_code == 413


@pytest.mark.parametrize("reason", ["timeout", "http", "truncated", "bad_json", "bad_schema"])
def test_errors_never_leak_or_fake_observations(tmp_path, monkeypatch, reason):
    def call(*_):
        if reason == "timeout":
            raise TimeoutError("private-value")
        if reason == "http":
            raise urllib.error.HTTPError("private-value", 401, "private-value", None, None)
        if reason == "truncated":
            return response(VALID, "length")
        if reason == "bad_json":
            return io.BytesIO(b"private-value")
        return response({"answer": "private-value"})
    mock_endpoint(monkeypatch, call)
    (tmp_path / "a.jpg").write_bytes(photo())
    client = server.create_app(tmp_path, CFG).test_client()
    r = client.post("/api/analyze", headers=HEADERS, data={"sample": "a", "question": "描述"})
    assert r.status_code == 502 and set(r.json) == {"error"}
    assert b"private-value" not in r.data


def test_batch_and_score(tmp_path, monkeypatch):
    for key, *_ in extract.SAMPLES:
        (tmp_path / (key + ".jpg")).write_bytes(photo())
    mock_endpoint(monkeypatch, lambda *_: response(VALID))
    rows = evaluate.evaluate(tmp_path, CFG)
    assert len(rows) == 5 and not any(row["match"] for row in rows)
    assert len(list(tmp_path.glob("*.json"))) == 5
    actual = {"result": {"objects": [{"name": "mug"}, {"name": "water bottle"}]}}
    assert evaluate.score({**actual, "latency_ms": 1}, "detail")["match"]


def test_wrong_video_geometry_fails_before_extraction(tmp_path, monkeypatch):
    video = tmp_path / "test.mp4"
    video.touch()
    monkeypatch.setattr(extract.subprocess, "check_output",
                        lambda *_: b'{"streams":[{"width":1920,"height":1080,"avg_frame_rate":"30/1"}]}')
    with pytest.raises(ValueError, match="规格"):
        extract.extract(video, video, tmp_path / "samples")
    assert not (tmp_path / "samples").exists()
