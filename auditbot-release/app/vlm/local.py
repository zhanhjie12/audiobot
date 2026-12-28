"""Start a private local llama.cpp worker with the dashboard or batch evaluation."""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import re
import secrets
import socket
import subprocess
import time
from urllib import request
import webbrowser

from brain.model_api import ModelSettings
from .core import ModelError
from .observer import LocalObserver
from .server import create_app, data_dir

MODEL = "Qwen3-VL-2B-Instruct-Q8_0.gguf"
BACKENDS = ("auto", "cpu", "vulkan")


def select_engine(bundle, backend):
    filename = "llama-server.exe" if os.name == "nt" else "llama-server"
    gpu = bundle / "engine-vulkan" / filename
    if backend != "cpu" and gpu.is_file():
        try:
            probe = subprocess.run([str(gpu), "--list-devices"], stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, timeout=12, check=True)
            devices = re.findall(r"^\s*(Vulkan\d+):\s*(.+?)\s+\((\d+) MiB, (\d+) MiB free\)",
                                 probe.stdout.decode(errors="replace"), re.M)
            # Prefer a discrete device with room for both the weights and vision projector.
            choices = [(int(free), device, name) for device, name, _, free in devices
                       if int(free) >= 3500 and re.search(r"NVIDIA|Radeon RX|Intel.*Arc", name, re.I)]
            if choices:
                _, device, name = max(choices)
                return gpu, device, name
        except (OSError, subprocess.SubprocessError):
            pass
    if backend == "vulkan":
        raise ValueError("未找到可用 Vulkan 引擎或显存不足 3500 MiB，请检查 --list-devices")
    return bundle / "engine" / filename, None, "CPU"


@contextmanager
def worker(bundle, backend="auto", *, info=None, serve_port=None):
    engine, device, name = select_engine(bundle, backend)
    print("本地推理设备", device or "CPU", name, flush=True)
    if info is not None:
        info.update(backend="vulkan" if device else "cpu", device=name)
    model = bundle / MODEL
    projector = bundle / ("mmproj-" + MODEL)
    for path in (engine, model, projector):
        if not path.is_file():
            raise ValueError(f"找不到 {path}，请参阅 docs/VLM.md")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", serve_port or 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    token = secrets.token_urlsafe(32) if serve_port is None else os.getenv("VLM_API_KEY", "")
    alias = model.stem if serve_port is None else "auditbot-vlm"
    args = [str(engine), "--model", str(model), "--mmproj", str(projector),
            "--alias", alias, "--host", "127.0.0.1", "--port", str(port),
            "--ctx-size", "4096", "--parallel", "1", "--threads", "8",
            "--no-webui", "--jinja", "--no-warmup"]
    if device:
        args.extend(["--device", device, "--gpu-layers", "all", "--mmproj-offload"])
    else:
        args.extend(["--device", "none", "--gpu-layers", "0", "--no-mmproj-offload"])
    env = os.environ.copy()
    # Keep credentials out of process argument lists.
    env["LLAMA_API_KEY"] = token
    proc = subprocess.Popen(args, env=env)
    try:
        opener = request.build_opener(request.ProxyHandler({}))
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError("推理进程提前退出，请检查版本、内存和模型路径")
            try:
                with opener.open(url + "/health", timeout=2) as reply:
                    if reply.status == 200:
                        break
            except OSError:
                time.sleep(0.3)
        else:
            raise RuntimeError("本地模型加载超时")
        yield ModelSettings("openai", url + "/v1", alias, token, timeout_s=120, max_tokens=768)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True, help="含 engine 和两个 GGUF 的目录")
    parser.add_argument("--data", type=Path, default=data_dir())
    parser.add_argument("--backend", choices=BACKENDS, default="auto")
    parser.add_argument("--port", type=int)
    parser.add_argument("--serve", action="store_true", help="仅在回环接口常驻推理，供实车经 SSH 转发访问")
    parser.add_argument("--open", action="store_true", help="自动打开本机浏览器")
    parser.add_argument("--evaluate", action="store_true", help="运行五帧评测后退出")
    args = parser.parse_args()
    if args.serve and (args.open or args.evaluate):
        parser.error("--serve 不能同时启动单图看板或评测")
    if args.port is None:
        args.port = 8091 if args.serve else 5088
    if not 1 <= args.port <= 65535:
        parser.error("端口超出范围")
    try:
        with worker(args.bundle.resolve(), args.backend, serve_port=args.port if args.serve else None) as cfg:
            if args.serve:
                observer = LocalObserver(cfg)
                print(f"预热完成 {observer.warmup()} ms · {cfg.base_url} · {cfg.model} · Ctrl+C 退出", flush=True)
                while True:
                    time.sleep(10)
                    observer.preflight()
            if args.evaluate:
                from .evaluate import run_check
                run_check(args.data, cfg)
                return
            app = create_app(args.data.resolve(), cfg)
            if args.open:
                from threading import Timer
                Timer(1, webbrowser.open, args=[f"http://127.0.0.1:{args.port}/"]).start()
            app.run(host="127.0.0.1", port=args.port, debug=False, use_reloader=False)
    except KeyboardInterrupt:
        return
    except (ValueError, OSError, RuntimeError, ModelError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
