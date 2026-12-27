#!/usr/bin/env python3
"""检查或补齐实车软件。仅 --install 可安装，不启动 ROS 节点或车辆。"""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import platform
import shutil
import subprocess
import sys
import tempfile
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ROS = Path("/opt/ros/jazzy/setup.bash")
SOURCES = Path("/etc/ros/rosdep/sources.list.d")
CACHE = Path.home() / ".ros/rosdep/sources.cache/index"
APT = """git build-essential cmake python3-venv python3-pytest python3-yaml python3-opencv
python3-colcon-common-extensions python3-vcstool python3-rosdep ros-jazzy-navigation2
ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-vision-msgs alsa-utils curl""".split()
REQUIREMENTS = ["requirements-robot.txt", "requirements-dev.txt"]
PACKAGES = ("robot_bringup", "ldlidar_stl_ros2", "micro_ros_agent", "micro_ros_msgs")
HF = "https://huggingface.co/PekingU/rtdetr_v2_r18vd/resolve/5650961749fa93567c0d46fc7f43ea4f9e914107"
RT_SHA = "d18309d0d7ea57048138885c4c6ecfcb1e24506fc6153b94ad484f8ab62c7115"
YOLO_SHA = "0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1"
VOSK = "vosk-model-small-cn-0.22"
VOSK_SHA = "3af8b0e7e0f835ae9d414ce5df580237a3cfb08d586c9fbbb0f7ff29ad5b14ba"


def run(*args, cwd=None, ros=False, capture=False, check=True):
    if ros:
        args = ("bash", "-c", 'source "$1" && shift && exec "$@"', "setup", ROS, *args)
    return subprocess.run(args, cwd=cwd or ROOT, check=check, text=True,
                          stdout=subprocess.PIPE if capture else None,
                          env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1",
                                   PIP_DISABLE_PIP_VERSION_CHECK="1"))


def output(*args, **kwargs):
    return run(*args, capture=True, **kwargs).stdout.strip()


def host(install):
    if sys.platform != "linux" or sys.version_info[:2] != (3, 12):
        raise RuntimeError("请在车端 Ubuntu 24.04 上使用 /usr/bin/python3（3.12）运行")
    info = platform.freedesktop_os_release()
    if (info.get("ID"), info.get("VERSION_ID")) != ("ubuntu", "24.04") or \
            platform.machine() not in ("aarch64", "x86_64"):
        raise RuntimeError("仅支持 Ubuntu 24.04 arm64 / amd64")
    if install and os.geteuid() == 0:
        raise RuntimeError("请用普通用户运行，脚本只在需要系统权限时使用 sudo")
    if install and (os.getenv("VIRTUAL_ENV") or os.getenv("CONDA_PREFIX") or
                    os.getenv("ROS_DISTRO", "jazzy") != "jazzy"):
        raise RuntimeError("请在未激活虚拟环境、Conda 或其他 ROS 发行版的新终端中安装")
    if not (ROOT / "dependencies/agent.repos").is_file():
        raise RuntimeError("请将 field-test 放入完整的 auditbot-release 工程")


def missing_apt():
    rows = output("dpkg-query", "-W", "-f=${Package} ${Status}\\n").splitlines()
    present = {row.split()[0] for row in rows if row.endswith(" ok installed")}
    return [p for p in APT if p not in present] + ([] if ROS.is_file() else ["ros-jazzy-ros-base"])


def system(install):
    missing = missing_apt()
    if missing:
        print("[缺少] 系统包", *missing)
        if not install:
            return False
        run("sudo", "apt-get", "update")
        for name in missing:
            if name.startswith("ros-jazzy-") and not output("apt-cache", "show", name, check=False):
                raise RuntimeError("未找到 " + name + "，请先配置 Jazzy 软件源，见 docs/INSTALL.md")
        run("sudo", "apt-get", "install", "-y", "--no-remove", *missing)
        if missing_apt():
            raise RuntimeError("系统包或 /opt/ros/jazzy/setup.bash 仍然缺失，请检查 APT 安装")
    print("[通过] 系统包与 Jazzy")
    return True


# 在目标解释器内按项目清单检查版本，无需查询 PyPI。
PROBE = """
from importlib import metadata
from pathlib import Path
from pip._vendor.packaging.requirements import Requirement
import sys
seen = set()
def scan(path):
    if path in seen:
        return
    seen.add(path)
    for line in path.read_text().splitlines():
        line = line.split('#')[0].strip()
        if line.startswith('-r '):
            scan(path.parent / line[3:].strip())
        elif line:
            req = Requirement(line)
            try:
                if metadata.version(req.name) in req.specifier:
                    continue
            except metadata.PackageNotFoundError:
                pass
            print(line)
for path in sys.argv[1:]:
    scan(Path(path))
"""


def python_env(install):
    venv = ROOT / ".venv"
    python = venv / "bin/python"
    if not venv.exists():
        print("[缺少] .venv")
        if not install:
            return False
        run("/usr/bin/python3", "-m", "venv", "--system-site-packages", venv)
    cfg = venv / "pyvenv.cfg"
    if not (python.is_file() and cfg.is_file() and
            "include-system-site-packages=true" in cfg.read_text().lower().replace(" ", "").splitlines()):
        raise RuntimeError("已有 .venv 不完整或未启用系统包，请备份移走后重试")
    run(python, "-c", "import sys; sys.exit(0 if sys.version_info[:2] == (3, 12) and "
        "sys.prefix != sys.base_prefix else '请使用当前工程的 Python 3.12 虚拟环境')")
    missing = output(python, "-c", PROBE, *REQUIREMENTS)
    if missing:
        print("[缺少或版本不符]", missing)
        if not install:
            return False
        run(python, "-m", "pip", "install", "--no-input", "-r", REQUIREMENTS[0], "-r", REQUIREMENTS[1])
        if output(python, "-c", PROBE, *REQUIREMENTS):
            raise RuntimeError("安装后仍不满足 Python 依赖清单")
    if ROS.is_file():
        run(python, "-c", "import yaml, flask_socketio, cv2, torch, torchvision, vosk, rclpy, vision_msgs; "
            "from transformers import RTDetrV2ForObjectDetection", ros=True)
    print("[通过] Python 依赖清单")
    return True


def read_yaml(path):
    return json.loads(output("/usr/bin/python3", "-c",
                             "import yaml,json,sys;print(json.dumps(yaml.safe_load(open(sys.argv[1]))))", path))


def agent_sources(install):
    spec = ROOT / "dependencies/agent.repos"
    src = ROOT / "ros2_ws/src"
    repos = read_yaml(spec)["repositories"]
    missing = []
    for name, repo in repos.items():
        directory = src / name
        if not directory.exists():
            missing.append(name)
        elif not (directory / ".git").exists() or output("git", "rev-parse", "HEAD", cwd=directory) != repo["version"]:
            raise RuntimeError(f"{directory} 不是清单指定提交，已保留原目录，请先核对")
    if missing:
        print("[缺少] ROS 源码", *missing)
        if not install:
            return False
        run("vcs", "import", "--skip-existing", "--input", spec, src)
        if not agent_sources(False):
            raise RuntimeError("Agent 源码导入不完整")
    return True


def ros_deps(install):
    if not any(SOURCES.glob("*.list")):
        print("[缺少] rosdep 初始化")
        if not install:
            return False
        run("sudo", "rosdep", "init")
    cached = CACHE.is_file()
    if not cached:
        print("[缺少] rosdep 缓存")
        if not install:
            return False
        run("rosdep", "update", "--rosdistro", "jazzy", ros=True)
    args = ("--from-paths", "ros2_ws/src", "--ignore-src", "--rosdistro", "jazzy")
    if run("rosdep", "check", *args, ros=True, check=False).returncode:
        if not install:
            return False
        if cached:
            run("rosdep", "update", "--rosdistro", "jazzy", ros=True)
        run("rosdep", "install", *args, "-y", ros=True)
        run("rosdep", "check", *args, ros=True)
    return True


def built(ws):
    base = ws / "install"
    markers = "share/ament_index/resource_index/packages"
    return (base / "setup.bash").is_file() and all(
        any((prefix / markers / name).is_file() for prefix in (base, base / name))
        for name in PACKAGES)


def workspace(install, rebuild):
    ws = ROOT / "ros2_ws"
    if not agent_sources(install) or not ros_deps(install):
        return False
    if rebuild or not built(ws):
        print("[待构建] ros2_ws")
        if not install:
            return False
        args = ["colcon", "build", "--symlink-install", "--executor", "sequential"]
        if (ws / "install/.colcon_install_layout").is_file() and \
                (ws / "install/.colcon_install_layout").read_text().strip() == "merged":
            args.append("--merge-install")
        run(*args, cwd=ws, ros=True)
        if not built(ws):
            raise RuntimeError("构建完成但缺少 ROS 工作空间包，请检查 colcon 日志")
    print("[通过] ROS 依赖、Agent 与工作空间")
    return True


def verify(path, digest):
    if digest:
        with path.open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
                raise RuntimeError(f"{path.name} SHA-256 不符，请核对来源或备份移走后重试")
    elif not isinstance(json.loads(path.read_text(encoding="utf-8")), dict):
        raise ValueError(f"{path.name} 模型配置无效")


def fetch(path, url, digest, install):
    if path.exists():
        verify(path, digest)
        return True
    print("[缺少]", path.name)
    if not install:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        part = Path(tmp) / path.name
        print("[下载]", path.name, flush=True)
        with urllib.request.urlopen(url, timeout=90) as response, part.open("wb") as stream:
            shutil.copyfileobj(response, stream)
        verify(part, digest)
        # 同一文件系统原子发布，不覆盖并发创建的文件。
        if os.name == "nt":
            part.rename(path)
        else:
            os.link(part, path)
    return True


def voice_ready(folder):
    return all((folder / f).is_file() and (folder / f).stat().st_size
               for f in ("am/final.mdl", "conf/model.conf", "graph/HCLr.fst", "graph/Gr.fst"))


def voice(models, install):
    folder = models / VOSK
    if folder.exists():
        if not voice_ready(folder):
            raise RuntimeError(f"{folder} 不完整，请先备份移走该目录再重试")
        return True
    print("[缺少] Vosk 中文模型目录")
    if not install:
        return False
    archive = models / (VOSK + ".zip")
    fetch(archive, "https://alphacephei.com/vosk/models/" + archive.name, VOSK_SHA, True)
    with tempfile.TemporaryDirectory(dir=models) as tmp, zipfile.ZipFile(archive) as z:
        for item in z.infolist():
            parts = PurePosixPath(item.filename).parts
            if not parts or parts[0] != VOSK or ".." in parts or "\\" in item.filename:
                raise ValueError("Vosk 压缩包目录异常")
        z.extractall(tmp)
        staged = Path(tmp) / VOSK
        if not voice_ready(staged):
            raise ValueError("Vosk 中文模型解压后不完整")
        staged.rename(folder)
    return True


def models(install):
    base = ROOT / "models"
    real = read_yaml(ROOT / "app/brain/config_exhibit.yaml")["real"]
    backend = real.get("detector_backend", "yolo")
    path = (ROOT / "app" / Path(real["detector_model"]).expanduser()).resolve()
    if backend == "rtdetrv2":
        files = {"config.json": None, "preprocessor_config.json": None, "model.safetensors": RT_SHA}
        if path == base / "rtdetr-v2-s":
            ready = all([fetch(path / name, HF + "/" + name, sha, install) for name, sha in files.items()])
        else:
            ready = all((path / name).is_file() for name in files)
    elif backend == "yolo":
        if path == base / "yolo11n.pt":
            ready = fetch(path, "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt",
                          YOLO_SHA, install)
        else:
            ready = path.is_file()
    else:
        raise ValueError(f"未知检测器 {backend}")
    if not ready:
        print("[待查] 检测模型", path, "，自定义路径需手动准备")
    elif path not in (base / "rtdetr-v2-s", base / "yolo11n.pt"):
        print("[注意] 自定义检测模型只检查文件存在，请自行确认来源和版本")
    if voice(base, install) and ready:
        print("[通过] 检测与语音模型文件")
        return True
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--install", action="store_true", help="补装缺项，默认只检查")
    parser.add_argument("--rebuild", action="store_true", help="与 --install 一起使用，重新构建 ROS 工作空间")
    args = parser.parse_args(argv)
    if args.rebuild and not args.install:
        parser.error("--rebuild 需要 --install")
    try:
        host(args.install)
        print("模式", "补装缺项" if args.install else "仅检查", flush=True)
        apt_ok = system(args.install)
        py_ok = python_env(args.install)
        if not apt_ok:
            print("[待查] 请用 --install 补齐系统包后再检查 ROS 工作空间及模型")
            return 1
        ros_ok = workspace(args.install, args.rebuild)
        model_ok = models(args.install)
        if not (py_ok and ros_ok and model_ok):
            print("有缺项，请运行 /usr/bin/python3 field-test/setup_robot.py --install 或核对上方提示")
            return 1
    except subprocess.CalledProcessError as exc:
        print(f"[失败] {exc.cmd[0]} 退出码 {exc.returncode}，请查看上方错误，修复后重试", file=sys.stderr)
        return 2
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, zipfile.BadZipFile) as exc:
        print("[失败]", exc, file=sys.stderr)
        return 2
    print("软件检查通过。下一步运行 .venv/bin/python field-test/preflight.py --voice，核对实车与场地。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
