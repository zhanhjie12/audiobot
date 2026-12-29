"""End-to-end VLM, cross-view mission replay and matched-pair visual encoder comparison."""
import argparse
from datetime import datetime
import io
from itertools import combinations
import json
import os
from pathlib import Path
import subprocess

from jinja2 import Environment, FileSystemLoader
from PIL import Image

from brain.deep_match import VERSION, combined_cost, evidence
from brain.semantic import visual_cost
from .core import prepare
from .deep import load_encoder
from .explore_eval import evaluate
from .extract import VIEW
from .grounding import describe
from .local import BACKENDS

# These annotations score the outcome only. Neither identity nor pose is visible to the matcher.
IDENTITIES = {22:"白瓶", 30:"白瓶", 116:"白瓶", 50:"黄瓶", 58:"黄瓶", 106:"黄瓶"}
ADDITIONAL = {24:"白瓶", 32:"白瓶", 118:"白瓶", 46:"黄瓶", 60:"黄瓶", 74:"黄瓶"}


def pair_table(clips, identities=IDENTITIES):
    pairs = []
    for (a, first), (b, second) in combinations(clips.items(), 2):
        base = visual_cost(first, second)
        metrics = evidence(first, second)
        cost = combined_cost(base, metrics)
        pairs.append(dict(a=a, b=b, same=identities[a]==identities[b], old=base<=1,
                          new=cost<=1, dino=metrics["dino"], clip=metrics["clip"]))
    return pairs


def stats(pairs, key):
    tp = sum(r[key] and r["same"] for r in pairs)
    fp = sum(r[key] and not r["same"] for r in pairs)
    fn = sum(not r[key] and r["same"] for r in pairs)
    return dict(correct=len(pairs)-fp-fn, false_merge=fp, missed=fn, matched=tp,
                precision=round(tp/max(1, tp+fp), 3), recall=round(tp/max(1, tp+fn), 3))


def benchmark_set(observer, board, root, identities):
    worker = observer.for_query("瓶子")
    groups = {"rgb": {}, "gray": {}}
    samples, timings = [], []
    x, y, w, h = VIEW
    (root/"samples").mkdir(parents=True, exist_ok=True)
    for second, name in identities.items():
        first = {}
        for t in (second, second+1):
            path = root/"samples"/f"pair_{t}.jpg"
            subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-ss", str(t), "-i", str(board.resolve()),
                            "-frames:v", "1", "-vf", f"crop={w}:{h}:{x}:{y}", "-q:v", "1", str(path)],
                           timeout=25, check=True)
            frame = worker.observe(path)
            if len(frame["objects"]) != 1:
                raise ValueError(f"{t} 秒图像必须恰好检测到一只瓶子")
            rgb = frame["objects"][0]
            timings.append(frame["reid_ms"])
            # Reuse the precise same VLM box and rerun both encoders on monochrome pixels.
            with Image.open(io.BytesIO(prepare(path.read_bytes()))) as image:
                mono = image.convert("L").convert("RGB")
                gray = describe(mono, rgb["box"], "瓶子")
                worker.encoder.annotate_image(mono, [gray])
            for mode, obj in (("rgb",rgb), ("gray",gray)):
                if t == second:
                    first[mode] = obj
                else:
                    groups[mode][second] = dict(obj, first_deep=first[mode]["deep"],
                                                 first_stripes=first[mode]["stripes"])
        samples.append(dict(second=second, name=name, path=path.relative_to(root).as_posix(), box=rgb["box"]))
    tests = {}
    for mode, clips in groups.items():
        rows = pair_table(clips, identities)
        tests[mode] = dict(old=stats(rows,"old"), new=stats(rows,"new"), pairs=rows)
        print(mode, tests[mode]["old"], "->", tests[mode]["new"], flush=True)
    data = dict(encoder=VERSION, tests=tests, samples=samples, feature_ms=timings)
    (root/"reid.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf8")
    (root/"features.json").write_text(json.dumps(groups, ensure_ascii=False), encoding="utf8")
    return tests


def benchmark(observer, board, root):
    tests = benchmark_set(observer, board, root, IDENTITIES)
    more = benchmark_set(observer, board, root/"additional", ADDITIONAL)
    # Protect the original colour task. Require fewer gray false merges without losing most positives.
    rgb, gray = tests["rgb"], tests["gray"]
    return (rgb["new"]["correct"] >= rgb["old"]["correct"] and rgb["new"]["false_merge"] == 0
            and gray["new"]["false_merge"] < gray["old"]["false_merge"]
            and gray["new"]["matched"] >= 5 and gray["new"]["correct"] > gray["old"]["correct"]
            and more["gray"]["new"]["false_merge"] < more["gray"]["old"]["false_merge"]
            and more["gray"]["new"]["correct"] > more["gray"]["old"]["correct"]
            and more["rgb"]["new"]["false_merge"] == 0 and more["rgb"]["new"]["matched"] >= 5)


def report(root):
    data = json.loads((root/"reid.json").read_text(encoding="utf8"))
    replay = json.loads((root/"results.json").read_text(encoding="utf8"))
    links = [r["obj"] for case in replay["cases"] for r in case["rows"] if r["obj"].get("cross_view")]
    ok = replay["passed"] and len(links)==2 and all(o.get("deep_match",{}).get("version")==VERSION for o in links)
    env = Environment(loader=FileSystemLoader(Path(__file__).parent/"templates"), autoescape=True)
    extra = json.loads((root/"additional/reid.json").read_text(encoding="utf8"))
    tpl = env.get_template("reid.html")
    (root/"additional/reid.html").write_text(tpl.render(**extra, extra=True, links=links, passed=ok), encoding="utf8")
    html = tpl.render(**data, links=links, passed=ok)
    (root/"reid.html").write_text(html, encoding="utf8")
    return ok


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for flag in ("bundle", "board", "vehicle", "reid-dir"):
        p.add_argument("--"+flag, type=Path, required=True)
    p.add_argument("--backend", choices=BACKENDS, default="auto")
    p.add_argument("--out", type=Path, default=Path("runtime/reid"))
    args = p.parse_args()
    root = args.out.resolve()/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    root.mkdir(parents=True)
    print("回放目录", root, flush=True)
    encoder = load_encoder(str(args.reid_dir.resolve()))
    os.environ["AUDITBOT_REID_DIR"] = str(args.reid_dir.resolve())
    evaluate(args, root, extra_check=benchmark, encoder=encoder)
    passed = report(root)
    print("双模型复查", passed, root/"reid.html", flush=True)
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
