"""Start a private local llama.cpp worker with the dashboard or batch evaluation."""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import secrets
import socket
import subprocess
import time
from urllib import request
import webbrowser

from .core import ModelError, settings
from .server import create_app, data_dir

MODEL = "Qwen3-VL-2B-Instruct-Q8_0.gguf"


@contextmanager
def worker(bundle):
    engine = bundle / "engine" / ("llama-server.exe" if os.name == "nt" else "llama-server")
    model = bundle / MODEL
    projector = bundle / ("mmproj-" + MODEL)
    for path in (engine, model, projector):
        if not path.is_file():
            raise ValueError(f"找不到 {path}，请参阅 docs/VLM.md")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    token = secrets.token_urlsafe(32)
    args = [str(engine), "--model", str(model), "--mmproj", str(projector),
            "--alias", model.stem, "--host", "127.0.0.1", "--port", str(port),
            "--ctx-size", "4096", "--parallel", "1", "--threads", "8",
            "--no-webui", "--jinja", "--no-warmup", "--api-key", token]
    proc = subprocess.Popen(args)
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
        os.environ.update(VLM_BASE_URL=url + "/v1", VLM_API_KEY=token,
                          VLM_MODEL=model.stem, VLM_FORMAT="json_schema")
        yield settings()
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
    parser.add_argument("--port", type=int, default=5088)
    parser.add_argument("--open", action="store_true", help="自动打开本机浏览器")
    parser.add_argument("--evaluate", action="store_true", help="运行五帧评测后退出")
    args = parser.parse_args()
    try:
        with worker(args.bundle.resolve()) as cfg:
            if args.evaluate:
                from .evaluate import run_check
                run_check(args.data, cfg)
                return
            app = create_app(args.data.resolve(), cfg)
            if args.open:
                from threading import Timer
                Timer(1, webbrowser.open, args=[f"http://127.0.0.1:{args.port}/"]).start()
            app.run(host="127.0.0.1", port=args.port, debug=False, use_reloader=False)
    except (ValueError, OSError, RuntimeError, ModelError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
