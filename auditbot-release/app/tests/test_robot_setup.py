"""Offline tests. Never call the host package manager, network or a ROS node."""
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import zipfile

import pytest
import yaml


SCRIPT = Path(__file__).resolve().parents[2] / "field-test/setup_robot.py"
spec = importlib.util.spec_from_file_location("setup_robot", SCRIPT)
setup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(setup)


def voice_zip(extra=None):
    data = io.BytesIO()
    with zipfile.ZipFile(data, "w") as archive:
        for name in ("am/final.mdl", "conf/model.conf", "graph/HCLr.fst", "graph/Gr.fst"):
            archive.writestr(zipfile.ZipInfo(setup.VOSK + "/" + name), b"example")
        if extra:
            archive.writestr(extra, b"unexpected")
    return data.getvalue()


@pytest.fixture
def car(tmp_path, monkeypatch):
    repos = yaml.safe_load((setup.ROOT / "dependencies/agent.repos").read_text())["repositories"]
    monkeypatch.setattr(setup, "ROOT", tmp_path)
    monkeypatch.setattr(setup, "ROS", tmp_path / "setup.bash")
    monkeypatch.setattr(setup, "SOURCES", tmp_path / "sources")
    monkeypatch.setattr(setup, "CACHE", tmp_path / "index")
    monkeypatch.setattr(setup, "host", lambda install: None)
    monkeypatch.setattr(setup, "RT_SHA", hashlib.sha256(b"weights").hexdigest())
    monkeypatch.setattr(setup, "VOSK_SHA", hashlib.sha256(voice_zip()).hexdigest())
    real = {"detector_backend": "rtdetrv2", "detector_model": "../models/rtdetr-v2-s"}
    state = {"changes": [], "installed": set(setup.APT) - {"curl"}, "repos": repos, "real": real,
             "pip": False, "rosdep": False}
    changes = state["changes"]
    src = tmp_path / "ros2_ws/src"
    src.mkdir(parents=True)
    venv = tmp_path / ".venv"
    python = venv / "bin/python"

    def download(url, timeout):
        changes.append(url)
        if url.endswith(".zip"):
            return io.BytesIO(voice_zip())
        return io.BytesIO(b"{}" if url.endswith(".json") else b"weights")

    def fake_run(*args, cwd=None, ros=False, check=True, capture=False):
        cmd = args[0]
        result = ""
        code = 0
        if cmd == "dpkg-query":
            result = "\n".join(x + " install ok installed" for x in state["installed"])
        elif cmd == "apt-cache":
            result = "Package: " + args[-1]
        elif args[:3] == ("sudo", "apt-get", "update"):
            changes.append("apt update")
        elif args[:3] == ("sudo", "apt-get", "install"):
            assert args[3:] == ("-y", "--no-remove", "curl", "ros-jazzy-ros-base")
            changes.append("apt install")
            state["installed"].add("curl")
            setup.ROS.touch()
        elif args[:3] == ("/usr/bin/python3", "-m", "venv"):
            assert "--system-site-packages" in args
            changes.append("venv")
            python.parent.mkdir(parents=True)
            python.touch()
            (venv / "pyvenv.cfg").write_text("include-system-site-packages = true\n")
        elif args[:2] == ("/usr/bin/python3", "-c"):
            result = json.dumps({"repositories": repos} if args[-1].name == "agent.repos" else {"real": real})
        elif args[:3] == (python, "-c", setup.PROBE):
            result = "" if state["pip"] else "vosk==0.3.45"
        elif args[:4] == (python, "-m", "pip", "install"):
            changes.append("pip")
            state["pip"] = True
        elif args[:2] == (python, "-c"):
            assert (ros and "rclpy" in args[2]) or "sys.prefix" in args[2]
        elif cmd == "vcs":
            assert "--skip-existing" in args
            changes.append("vcs")
            for name in repos:
                (src / name / ".git").mkdir(parents=True, exist_ok=True)
        elif cmd == "git":
            result = state.get("revision", repos[cwd.name]["version"])
        elif args == ("sudo", "rosdep", "init"):
            changes.append("rosdep init")
            setup.SOURCES.mkdir()
            (setup.SOURCES / "20-default.list").touch()
        elif cmd == "rosdep":
            assert ros
            if args[1] == "check":
                code = 0 if state["rosdep"] else 1
            else:
                changes.append("rosdep " + args[1])
                if args[1] == "update":
                    setup.CACHE.touch()
                elif args[1] == "install":
                    state["rosdep"] = True
        elif cmd == "colcon":
            assert ros and cwd == src.parent
            changes.append("colcon")
            for package in setup.PACKAGES:
                marker = cwd / "install" / package / "share/ament_index/resource_index/packages" / package
                marker.parent.mkdir(parents=True, exist_ok=True)
                marker.touch()
            (cwd / "install/setup.bash").touch()
        else:
            pytest.fail(str(args))
        assert not (code and check)
        return subprocess.CompletedProcess(args, code, result)

    monkeypatch.setattr(setup, "run", fake_run)
    monkeypatch.setattr(setup.urllib.request, "urlopen", download)
    return state


def test_check_install_repeat_and_rebuild(car):
    changes = car["changes"]
    assert setup.main([]) == 1
    assert not changes
    assert setup.main(["--install"]) == 0
    assert changes[:9] == ["apt update", "apt install", "venv", "pip", "vcs",
                           "rosdep init", "rosdep update", "rosdep install", "colcon"]
    assert len(changes) == 13
    changes.clear()
    assert setup.main([]) == setup.main(["--install"]) == 0
    assert not changes
    assert setup.main(["--install", "--rebuild"]) == 0
    assert changes == ["colcon"]


def test_partial_install_and_corrupt_weights(car):
    assert setup.main(["--install"]) == 0
    car["changes"].clear()
    path = setup.ROOT / "models/rtdetr-v2-s"
    (path / "config.json").unlink()
    car["pip"] = False
    assert setup.main(["--install"]) == 0
    assert car["changes"] == ["pip", setup.HF + "/config.json"]
    car["changes"].clear()
    weight = path / "model.safetensors"
    weight.write_bytes(b"user file")
    assert setup.main(["--install"]) == 2
    assert weight.read_bytes() == b"user file"
    assert not car["changes"]


def test_wrong_agent_revision_and_incompatible_venv_are_preserved(car):
    assert setup.main(["--install"]) == 0
    car["changes"].clear()
    car["revision"] = "different"
    assert setup.main(["--install"]) == 2
    cfg = setup.ROOT / ".venv/pyvenv.cfg"
    cfg.write_text("include-system-site-packages = false\n")
    assert setup.main(["--install"]) == 2
    assert "false" in cfg.read_text()
    assert not car["changes"]


def test_custom_detector_is_never_downloaded(car):
    car["real"].update(detector_backend="yolo", detector_model="../models/custom.pt")
    assert setup.main(["--install"]) == 1
    assert not any("huggingface" in entry or entry.endswith(".pt") for entry in car["changes"])
    (setup.ROOT / "models/custom.pt").write_bytes(b"custom")
    assert setup.main(["--install"]) == 0


def test_bad_download_retry(car, monkeypatch):
    digest = setup.RT_SHA
    monkeypatch.setattr(setup, "RT_SHA", "bad")
    assert setup.main(["--install"]) == 2
    assert not (setup.ROOT / "models/rtdetr-v2-s/model.safetensors").exists()
    monkeypatch.setattr(setup, "RT_SHA", digest)
    car["changes"].clear()
    assert setup.main(["--install"]) == 0
    assert len(car["changes"]) == 2


def test_bad_archive_does_not_publish(car, monkeypatch):
    data = voice_zip(setup.VOSK + "/../unexpected")
    monkeypatch.setattr(setup, "VOSK_SHA", hashlib.sha256(data).hexdigest())
    path = setup.ROOT / "models"
    path.mkdir()
    (path / (setup.VOSK + ".zip")).write_bytes(data)
    with pytest.raises(ValueError):
        setup.voice(path, True)
    assert not (path / setup.VOSK).exists()
    assert not (path / "unexpected").exists()


def test_unsupported_host(monkeypatch):
    monkeypatch.setattr(setup.sys, "platform", "win32")
    assert setup.main(["--install"]) == 2


def test_version_probe_understands_includes(tmp_path):
    (tmp_path / "r.txt").write_text("-r base.txt\nuninstalled-auditbot-package==0.1\n")
    (tmp_path / "base.txt").write_text("PyYAML>=1\nPyYAML<1\n")
    result = subprocess.check_output([setup.sys.executable, "-c", setup.PROBE, "r.txt"], cwd=tmp_path, text=True)
    assert result.splitlines() == ["PyYAML<1", "uninstalled-auditbot-package==0.1"]
