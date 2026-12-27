"""Provider/auth isolation and strict JSON regression checks; no real API calls."""
import copy
import io
import os
import json
from pathlib import Path
import sys
import urllib.error
import urllib.request

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.model_api import model_settings, read_key_file
from brain.planner import Planner


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    for prefix in ("LLM", "VLM", "OPENAI", "DEEPSEEK"):
        for suffix in ("API_KEY", "API_KEY_FILE", "BASE_URL", "MODEL", "PROVIDER"):
            monkeypatch.delenv(prefix + "_" + suffix, raising=False)
    data = yaml.safe_load((ROOT / "brain/config.yaml").read_text())
    key_file = tmp_path / "test.key"
    key_file.write_text("test-secret\n")
    key_file.chmod(0o600)
    data["brain"]["llm_key_file"] = str(key_file)
    return copy.deepcopy(data)


POSIX_KEY_FILES = hasattr(os, "O_NOFOLLOW") and hasattr(os, "getuid")


@pytest.fixture
def authenticated(cfg, monkeypatch):
    # On Windows only environment keys are supported. Exercise the same provider
    # selection, request payload and error handling on both platforms.
    if not POSIX_KEY_FILES:
        monkeypatch.setenv("LLM_API_KEY", "test-secret")
    return cfg


def test_private_key_and_matching_vision_provider(authenticated):
    cfg = authenticated
    llm, vlm = model_settings(cfg), model_settings(cfg, "vlm")
    assert llm.api_key == vlm.api_key == "test-secret"
    assert llm.base_url == vlm.base_url == "https://api.deepseek.com"
    assert llm.model == vlm.model == "deepseek-flash"
    assert "test-secret" not in repr(llm)


def test_insecure_key_file_rejected(cfg):
    path = Path(cfg["brain"]["llm_key_file"])
    path.chmod(0o644)
    with pytest.raises(ValueError, match="chmod 600" if POSIX_KEY_FILES else "不支持安全读取"):
        model_settings(cfg)


def test_symlink_key_rejected(cfg, tmp_path):
    link = tmp_path / "link.key"
    try:
        link.symlink_to(cfg["brain"]["llm_key_file"])
    except OSError as exc:
        if getattr(exc, "winerror", None) != 1314:
            raise
        pytest.skip("Windows account lacks symlink creation permission")
    with pytest.raises(OSError if POSIX_KEY_FILES else ValueError):
        read_key_file(str(link))


def test_openai_key_never_used_for_deepseek(cfg, monkeypatch):
    Path(cfg["brain"]["llm_key_file"]).unlink()
    monkeypatch.setenv("OPENAI_API_KEY", "other-provider-key")
    assert not model_settings(cfg).api_key
    monkeypatch.setenv("DEEPSEEK_API_KEY", "deepseek-key")
    assert model_settings(cfg).api_key == "deepseek-key"


def test_vision_other_endpoint_does_not_inherit_key(authenticated, monkeypatch):
    cfg = authenticated
    monkeypatch.setenv("VLM_BASE_URL", "https://different.example/v1")
    assert not model_settings(cfg, "vlm").api_key


def test_correct_request_and_truncated_json_rejected(authenticated, tmp_path, monkeypatch):
    cfg = authenticated
    planner = Planner(cfg, str(tmp_path))
    plan = [{"skill": "go_home", "params": {}}]
    finish = ["stop"]
    def respond(request, timeout):
        body = json.loads(request.data)
        assert request.full_url == "https://api.deepseek.com/chat/completions"
        assert request.get_header("Authorization") == "Bearer test-secret"
        assert body["model"] == "deepseek-flash"
        assert body["thinking"] == {"type": "disabled"}
        assert body["response_format"] == {"type": "json_object"}
        assert body["max_tokens"] == 1024 and timeout == 20
        return io.BytesIO(json.dumps({"choices": [{"finish_reason": finish[0],
            "message": {"content": json.dumps({"plan": plan, "reason": "return"})}}]}).encode())
    monkeypatch.setattr(urllib.request, "urlopen", respond)
    assert planner.plan("回起点")[0] == plan
    assert planner.last_source == "llm"
    finish[0] = "length"
    with pytest.raises(ValueError, match="完整"):
        planner._llm("回起点")


def test_unauthorized_falls_back_without_leaking(authenticated, tmp_path, monkeypatch):
    cfg = authenticated
    planner = Planner(cfg, str(tmp_path))
    def reject(request, timeout):
        raise urllib.error.HTTPError(request.full_url, 401, "test-secret", {}, None)
    monkeypatch.setattr(urllib.request, "urlopen", reject)
    plan, reason = planner.plan("回起点")
    assert planner.last_source == "offline"
    assert plan == [{"skill": "go_home", "params": {}}]
    assert "test-secret" not in reason
    with pytest.raises(urllib.error.HTTPError):
        planner._llm("回起点")  # strict check cannot be disguised as fallback success


def test_missing_key_still_supports_offline(cfg, tmp_path):
    Path(cfg["brain"]["llm_key_file"]).unlink()
    planner = Planner(cfg, str(tmp_path))
    plan, _ = planner.plan("回起点")
    assert planner.last_source == "offline" and plan
    with pytest.raises(ValueError, match="密钥"):
        planner._llm("回起点")
