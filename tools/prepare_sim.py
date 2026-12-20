"""Prepare loopback-only copies of the pinned course simulator and ROS bridge."""
import argparse
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "embodied-sim-lite"
PATCHES = {
    "ProductV1.0.py": (r'uvicorn\.run\(app, host="0\.0\.0\.0", port=8000\)',
                       'uvicorn.run(app, host="127.0.0.1", port=8000)'),
    "sim_ros2_bridgeV1.0.py": (r'websocket\.WebSocketApp\("ws://[^/"]+:8000/ws/simulation"',
                               'websocket.WebSocketApp("ws://127.0.0.1:8000/ws/simulation"'),
}


def prepare():
    scripts = {}
    for name, (pattern, replacement) in PATCHES.items():
        path = SOURCE / name
        if not path.is_file():
            raise SystemExit(f"Missing {path}. Run: git submodule update --init --recursive -- embodied-sim-lite")
        code, count = re.subn(pattern, replacement, path.read_text(encoding="utf-8"))
        if count != 1:
            raise SystemExit(f"Unexpected network settings in {name}. Restore the pinned submodule revision.")
        compile(code, name, "exec")
        scripts[name] = code
    return scripts


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Write runtime files instead of only checking")
    output = parser.parse_args().output
    scripts = prepare()
    if output:
        if output.resolve() == SOURCE.resolve():
            parser.error("Refusing to overwrite the submodule")
        output.mkdir(parents=True, exist_ok=True)
        for name, code in scripts.items():
            (output / name).write_bytes(code.encode("utf-8"))
    print("Simulation scripts OK (syntax and loopback settings). ROS dependencies not checked.")
