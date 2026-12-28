"""Real VLM on two recordings, simulated stationary robot and annotated detector."""
import argparse
from datetime import datetime
import json
from pathlib import Path

from jinja2 import Environment, FileSystemLoader

from brain.chain import EvidenceChain, verify_file
from brain.configuration import APP_ROOT, load_config
from brain.instances import iou
from brain.mission import Mission
from brain.planner import Planner
from .extract import extract
from .local import BACKENDS, worker
from .observer import LocalObserver
from .replay import Frame, ReplayRobot

# Pixel annotations on the fixed overhead camera at 36–39 s, and the cropped close-up.
BOTTLES = [(428, 101, 463, 171), (984, 248, 1024, 332)]
ROBOT = [(412, 178, 491, 282)]
CUP = [(507, 318, 713, 551)]


def score(objects, references, size=(1280, 720)):
    # Pair left to right. Missing and extra predictions both fail.
    if len(objects) != len(references):
        return False, []
    boxes = sorted(obj["box"] for obj in objects)
    scores = [iou(box, [1000*v/size[i % 2] for i, v in enumerate(ref)])
              for box, ref in zip(boxes, sorted(references))]
    return all(s >= .5 for s in scores), [round(s, 3) for s in scores]


class AnnotatedRobot(ReplayRobot):
    def snapshot_detections(self, snap):
        return [{"cls": "bottle", "conf": 1., "source_stamp": self.inspection_stamp(snap),
                 "source": "manual_simulation", "image_width": 1280, "image_height": 720,
                 "bbox": {"cx": (l+r)/2, "cy": (t+b)/2, "w": r-l, "h": b-t}}
                for l, t, r, b in BOTTLES]


def mission_case(cfg, observer, video, root, name, seconds, prior=None):
    candidate = name == "open"
    phrase = "机器人小车" if candidate else "瓶子"
    suffix = "#" + prior[-1] if prior else ""
    instruction = f"视觉定位：原地找「{phrase}」{suffix}，拍照复核"
    folder = root / name
    robot = AnnotatedRobot(cfg, folder, video, [Frame("原地", s, ()) for s in seconds])
    chain = EvidenceChain(str(root / "chain.jsonl"))
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, root=str(root)))
    mission.visual_observer = observer
    ok = mission.run(instruction, allow_online=False)
    decisions = mission.visual.decisions
    actions = [d["action"] for d in decisions]
    expected = ["verify", "localized" if candidate else "confirmed"]
    instances = mission.memory.instances_for(mission.visual.target, "原地")
    ids = [o["id"] for o in instances]
    references = ROBOT if candidate else BOTTLES
    first = [{"box": o["first_box"]} for o in instances]
    good1, scores1 = score(first, references)
    good2, scores2 = score(instances, references)
    passed = (ok and actions == expected and good1 and good2 and not robot.visits
              and len(set(ids)) == len(ids) and verify_file(chain.path)["ok"]
              and mission.visual.confirmed == (not candidate)
              and (prior is None or (ids == prior and decisions[-1]["requested_id"] == prior[-1]
                                     and all(o["previous_seq"] for o in instances))))
    print(name, actions, ids, scores1, scores2, passed, flush=True)
    frames = [dict(frame, snap=name + "/" + frame["snap"]) for frame in robot.used]
    return dict(title=instruction, image=frames[-1]["snap"] if frames else "samples/wide.jpg",
                objects=instances, scores=scores2, first_scores=scores1, passed=passed, actions=actions,
                frames=frames, decisions=decisions, calls=mission.vlm_calls)


def evaluate(args, root):
    samples = root / "samples"
    extract(args.board, args.vehicle, samples)
    cfg = load_config(APP_ROOT / "brain/config.yaml")
    info = {}
    with worker(args.bundle.resolve(), args.backend, info=info) as model:
        if info["backend"] == "cpu":
            cfg["brain"]["visual_frame_timeout_s"] = 30
        observer = LocalObserver(model)
        observer.warmup()
        def run(name, seconds, prior=None):
            return mission_case(cfg, observer, args.vehicle, root, name, seconds, prior)
        learn = run("learn", [36, 37])
        ids = [o["id"] for o in learn["objects"]]
        results = [learn, run("recall", [38, 39], ids or ["I0-0"]), run("open", [36, 37])]
        for key, phrase, references in [("wide", "黄色瓶子", BOTTLES[1:]), ("detail", "带把手的杯子", CUP),
                                        ("wide", "红色椅子", []), ("wall", "瓶子", [])]:
            path = samples / (key + ".jpg")
            out = observer.for_query(phrase).observe(path)
            good, scores = score(out["objects"], references, (1134, 634) if key == "detail" else (1280, 720))
            print(key, phrase, scores, good, flush=True)
            results.append(dict(title=phrase, image=path.relative_to(root).as_posix(), passed=good,
                                scores=scores, **out))
    data = dict(model=model.model, results=results, passed=sum(r["passed"] for r in results))
    (root / "results.json").write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf8")
    env = Environment(loader=FileSystemLoader(Path(__file__).parent / "templates"), autoescape=True)
    (root / "index.html").write_text(env.get_template("ground.html").render(**data), encoding="utf8")
    return data["passed"] == len(results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("bundle", "board", "vehicle"):
        parser.add_argument("--" + key, type=Path, required=True)
    parser.add_argument("--out", type=Path, default=Path("runtime/grounding"))
    parser.add_argument("--backend", choices=BACKENDS, default="auto")
    args = parser.parse_args()
    root = args.out.resolve() / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    root.mkdir(parents=True)
    print("回放目录", root, flush=True)
    if not evaluate(args, root):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
