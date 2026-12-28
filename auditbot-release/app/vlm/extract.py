"""Reproduce the test set from the two original 30 fps recordings via FFmpeg."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

# Crop inside the camera viewport. Do not send the dashboard, task or evidence text.
VIEW = (1536, 380, 232, 130)
SAMPLES = [
    ("a", "A 点停车", "看板侧", 34.5, VIEW),
    ("b", "B 点停车", "看板侧", 65.5, VIEW),
    ("wall", "转向途中", "看板侧", 112.5, VIEW),
    ("detail", "停车原图", "看板侧", 129.4, (412, 272, 1134, 634)),
    ("wide", "场地全景", "实车侧", 36.0, (0, 0, 1280, 720)),
]


def check_sources(board, vehicle):
    sources = {"看板侧": (board, 1920, 1080), "实车侧": (vehicle, 1280, 720)}
    for path, w, h in sources.values():
        if not path.is_file():
            raise ValueError(f"找不到原始录像 {path}")
        data = subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
            "stream=width,height,avg_frame_rate", "-of", "json", str(path.resolve())])
        stream = json.loads(data)["streams"][0]
        if (stream["width"], stream["height"], stream["avg_frame_rate"]) != (w, h, "30/1"):
            raise ValueError(f"{path.name} 与原片规格不符，请核对裁剪区域和帧率")
    return sources


def extract(board, vehicle, output):
    sources = check_sources(board, vehicle)
    output.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        for key, _, source, seconds, (x, y, w, h) in SAMPLES:
            subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-ss", str(seconds),
                            "-i", str(sources[source][0].resolve()), "-frames:v", "1",
                            "-vf", f"crop={w}:{h}:{x}:{y}", "-q:v", "1",
                            str(Path(tmp) / f"{key}.jpg")], check=True)
        files = [Path(tmp) / f"{s[0]}.jpg" for s in SAMPLES]
        if not all(f.is_file() and f.stat().st_size for f in files):
            raise ValueError("录像片段不足，无法提取全部样本")
        for f in files:
            f.replace(output / f.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", type=Path, required=True)
    parser.add_argument("--vehicle", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=Path("runtime/vlm"))
    args = parser.parse_args()
    try:
        extract(args.board, args.vehicle, args.out)
    except (OSError, ValueError, IndexError, KeyError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
    print(f"已截取 {len(SAMPLES)} 帧到 {args.out}，请检查裁剪和隐私后再分析。")


if __name__ == "__main__":
    main()
