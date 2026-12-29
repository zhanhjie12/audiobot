"""Recorded pixels and local VLM, virtual navigation, camera rays and laser ranges."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path

from jinja2 import Environment, FileSystemLoader

from brain.chain import EvidenceChain, verify_file
from brain.configuration import APP_ROOT, load_config
from brain.mission import Mission
from brain.planner import Planner
from brain.semantic import appearance_distance
from .extract import extract
from .ground_eval import BOTTLES, score
from .local import BACKENDS, worker
from .observer import LocalObserver
from .replay import Frame, ReplayRobot


# Survey fixtures in a synthetic empty arena. Never used as real-world measurements.
STATIONS = {"A": (1., 1.), "B": (2.1, .45), "C": (2.2, 1.46)}
# Camera viewport annotations (232 x 130). Model receives only the original crop.
BOXES = {26: (89, 54, 110, 117), 27: (84, 51, 107, 122),
         65.5: (55, 31, 79, 121), 66.5: (60, 28, 81, 111),
         120: (64, 60, 78, 103), 121: (64, 60, 80, 103)}
TIMES = {"A": (26, 27), "B": (65.5, 66.5), "C": (120, 121)}
# Horizontal range, bearing and centre-ray elevation in radians.
SCAN = {"A": (2.01, .10, .010), "B": (.85, .38, .059), "C": (.85, -.31, .024)}


class SurveyRobot(ReplayRobot):
    def snapshot_detections(self, snap):
        frame = self.frames[len(self.used)-1]
        l, t, r, b = BOXES[frame.second]
        dist, theta, elevation = SCAN[frame.station]
        dist += .006 if frame.second == TIMES[frame.station][1] else -.006
        x, y, _ = self.pose()
        c, s = math.cos(theta), math.sin(theta)
        return [{"cls": "bottle", "conf": 1., "source_stamp": self.inspection_stamp(snap),
                 "source": "simulated_scan", "image_width": 232, "image_height": 130,
                 "bbox": {"cx": (l+r)/2, "cy": (t+b)/2, "w": r-l, "h": b-t},
                 "camera_origin": [x, y, .10], "camera_ray": [c, s, math.tan(elevation)],
                 "range": dist, "bearing": theta, "map_x": x+dist*c, "map_y": y+dist*s}]


def run_case(cfg, observer, board, folder, instruction, stations, expected, wanted=None, robot_type=SurveyRobot):
    frames = [Frame(station, second, ()) for station in stations for second in TIMES[station]]
    robot = robot_type(cfg, folder, board, frames)
    chain = EvidenceChain(str(folder / "chain.jsonl"))
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, root=str(folder)))
    mission.visual_observer = observer
    ok = mission.run(instruction, allow_online=False)
    task = mission.visual
    actions = [d["action"] for d in task.decisions]
    points = mission.memory.semantic_map(task.target)
    rows = []
    for d in task.decisions:
        if not d.get("instances"):
            continue
        obj = d["instances"][0]
        times = TIMES[d["station"]]
        scores = [score([{"box": obj[k]}], [BOXES[t]], (232, 130))[1][0]
                  for k, t in zip(("first_box", "box"), times)]
        rows.append(dict(station=d["station"], times=times, snap=folder.name+"/"+d["snap"],
                         action=d["action"], obj=obj, scores=scores))
    passed = (ok and actions == expected and verify_file(chain.path)["ok"]
              and len(robot.visits) == len(stations) and len(rows) == len(stations)
              and all(min(r["scores"]) >= .5 for r in rows))
    if task.explore:
        white = next((p for p in points if {v["station"] for v in p["views"]} == {"A", "C"}), None)
        yellow = next((p for p in points if {v["station"] for v in p["views"]} == {"B"}), None)
        passed = bool(passed and white and yellow and len(points) == 2 and white["multi_view"]
                      and white["id"] == task.decisions[-1].get("matched_id") != yellow["id"]
                      and (not wanted or white["id"] == wanted)
                      and math.dist(white["xyz"], [3., 1.2, .12]) < .03
                      and math.dist(yellow["xyz"], [2.89, .765, .15]) < .03
                      and mission.recovery.attempts == len(stations)-1
                      and [r["order"][0] for r in task.rankings] == list(stations))
    print(instruction, actions, [(p["id"], p["xyz"]) for p in points], passed, flush=True)
    return dict(instruction=instruction, passed=passed, actions=actions, rows=rows,
                rankings=task.rankings, points=points, decisions=task.decisions,
                chain=folder.name+"/chain.jsonl", visits=robot.visits)


def evaluate(args, root, robot_type=SurveyRobot, extra_check=None, encoder=None):
    extract(args.board, args.vehicle, root / "samples")
    cfg = load_config(APP_ROOT / "brain/config.yaml")
    cfg["arena"].update(obstacles=[], zones={k: dict(x=x-.1, y=y-.1, w=.2, h=.2)
                                            for k, (x, y) in STATIONS.items()})
    info = {}
    with worker(args.bundle.resolve(), args.backend, info=info) as model:
        if info["backend"] == "cpu":
            cfg["brain"]["visual_frame_timeout_s"] = 30
        observer = LocalObserver(model, encoder=encoder)
        observer.warmup()
        wide = observer.for_query("瓶子").observe(root/"samples/wide.jpg")
        wide_ok, scores = score(wide["objects"], BOTTLES)
        def run(name, *case):
            return run_case(cfg, observer, args.board, root/name, *case, robot_type=robot_type)
        start = run("restart", "视觉定位：去A点找「瓶子」，拍照复核", "A", ["verify", "confirmed"])
        wanted = start["points"][0]["id"] if start["points"] else "I0-0"
        suffix = ["verify", "next_view", "verify", "confirmed"]
        recall = run("restart", f"主动探索：在C点、B点找「瓶子」#{wanted}，拍照复核", "BC", suffix, wanted)
        auto = run("auto", "主动探索：在C点、B点、A点找「瓶子」，拍照复核", "ABC",
                   ["verify", "next_view"] + suffix)
        extra_ok = extra_check(observer, args.board, root) if extra_check else True
    # Counterfactual check isolates appearance from spatial separation.
    appearance = {}
    if len(auto["rows"]) == 3:
        a, b, c = [r["obj"]["appearance"] for r in auto["rows"]]
        appearance = dict(ac=round(appearance_distance(a, c), 2), ab=round(appearance_distance(a, b), 2))
    cases = [start, recall, auto]
    passed = bool(extra_ok and wide_ok and all(r["passed"] for r in cases) and appearance
                  and appearance["ac"] < 22 < appearance["ab"])
    data = dict(model=model.model, cases=cases, passed=passed, overview=wide, scores=scores,
                appearance=appearance, stations=STATIONS)
    (root/"results.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf8")
    env = Environment(loader=FileSystemLoader(Path(__file__).parent/"templates"), autoescape=True)
    (root/"semantic_map.js").write_bytes((APP_ROOT/"dashboard/semantic_map.js").read_bytes())
    (root/"index.html").write_text(env.get_template("explore.html").render(**data), encoding="utf8")
    print("全景 IoU", scores, "外观距离", appearance, "通过", passed, flush=True)
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("bundle", "board", "vehicle"):
        parser.add_argument("--"+key, type=Path, required=True)
    parser.add_argument("--backend", choices=BACKENDS, default="auto")
    parser.add_argument("--out", type=Path, default=Path("runtime/explore"))
    args = parser.parse_args()
    root = args.out.resolve() / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    root.mkdir(parents=True)
    print("回放目录", root, flush=True)
    if not evaluate(args, root):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
