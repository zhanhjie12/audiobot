"""Run the production planner and mission on recorded images with simulated motion."""
import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import time

from jinja2 import Environment, FileSystemLoader

from brain.chain import EvidenceChain, verify_file
from brain.configuration import APP_ROOT, load_config
from brain.mission import Mission
from brain.planner import Planner
from bridge.mock_robot import MockRobot
from .core import ModelError
from .extract import VIEW, check_sources
from .local import BACKENDS, worker
from .observer import LocalObserver
from .metrics import summarize


@dataclass(frozen=True)
class Frame:
    station: str
    second: float
    labels: tuple
    fault: bool = False


# These annotations stand in for /detections only. The model sees only JPEG pixels.
A = Frame("A", 34.5, ("bottle",))
CASES = {
    "route": ("视觉寻物：依次去A点、B点、C点找杯子，拍照复核",
              [A, Frame("B", 65.5, ("bottle",)), Frame("C", 118, ("cup", "bottle")),
               Frame("C", 119, ("cup", "bottle"))], ["advance", "advance", "verify", "confirmed"]),
    "early": ("视觉寻物：去A点和B点找瓶子，拍照复核",
              [A, Frame("A", 35.5, ("bottle",))], ["verify", "confirmed"]),
    "dropout": ("视觉寻物：原地找瓶子，拍照复核",
                [Frame("原地", 36, ("cup", "bottle", "robot")),
                 Frame("原地", 37, ("cup", "robot"), fault=True)], ["verify", "unconfirmed"]),
}


AUTO = "视觉寻物：自主在C点、B点、A点找瓶子，拍照复核"
MEMORY_CASES = {
    "learn": ("视觉寻物：去A点找瓶子，拍照复核",
              [A, Frame("A", 35.5, ("bottle",))], ["verify", "confirmed"]),
    "recall": (AUTO, [Frame("A", 36, ("bottle",)), Frame("A", 37, ("bottle",))],
               ["verify", "confirmed"]),
    "relocate": (AUTO, [Frame("A", 112.5, ()), Frame("B", 118, ("cup", "bottle")),
                        Frame("B", 119, ("cup", "bottle"))], ["replan", "verify", "confirmed"]),
    "revisit": (AUTO, [Frame("B", 120, ("cup", "bottle")), Frame("B", 121, ("cup", "bottle"))],
                ["verify", "confirmed"]),
    "blocked": (AUTO, [Frame("C", 121.5, ("cup", "bottle")), Frame("C", 122, ("cup", "bottle"))],
                ["verify", "confirmed"]),
}


def memory_check(case, decisions, rankings, entries, events):
    if case not in MEMORY_CASES:
        return True
    states = {r["station"]: r["status"] for r in entries if r["target"] == "bottle"}
    if not decisions:
        return False
    if case == "learn":
        return states == {"A": "confirmed"}
    first = "B" if case in ("revisit", "blocked") else "A"
    if not rankings or rankings[0]["order"][0] != first:
        return False
    picked = rankings[0]["options"][0]
    if picked["evidence"] != "confirmed" or not 0 < picked["audit_seq"] < events[0]["seq"]:
        return False
    if case == "recall":
        return states == {"A": "confirmed"}
    if case == "blocked":
        return (states == {"A": "not_seen", "B": "confirmed", "C": "confirmed"}
                and len(rankings) == 2 and rankings[1]["order"] == ["C", "A"]
                and any(e["kind"] == "重规划" and e["data"]["passed"]
                        and e["data"]["failure"]["code"] == "PATH_BLOCKED" for e in events))
    if states != {"A": "not_seen", "B": "confirmed"}:
        return False
    if case == "relocate":
        return (len(rankings) == 2 and rankings[1]["before"] == ["C", "B"]
                and rankings[1]["order"] == ["B", "C"]
                and any(e["kind"] == "重规划" and e["data"]["passed"] for e in events))
    return True


class ReplayRobot(MockRobot):
    def __init__(self, cfg, folder, video, frames):
        super().__init__(cfg, str(folder), speed=5)
        self.video = video
        self.frames = frames
        self.used = []
        self.visits = []
        self.blocked = None

    def prepare_search(self):
        if not self.video.is_file() or len(self.used) >= len(self.frames):
            raise RuntimeError("录像无可用新帧")

    def go_to(self, x, y):
        self.visits.append([x, y])
        if self.blocked:
            z = self.cfg["arena"]["zones"][self.blocked]
            if (x, y) == (z["x"] + z["w"]/2, z["y"] + z["h"]/2):
                self.navigation_failure_code = "PATH_BLOCKED"
                self.last_failure_reason = "模拟导航终止，目标点被占用"
                return False
        return super().go_to(x, y)

    def inspection_stamp(self, snap):
        return self.used[-1]["second"] if self.used[-1]["snap"] == snap else None

    def capture_inspection(self):
        self.prepare_search()
        if not self.confirm_stopped() or self.estopped():
            raise RuntimeError("孪生未停车")
        frame = self.frames[len(self.used)]
        if self.used and frame.second <= self.used[-1]["second"]:
            raise RuntimeError("回放时间未递增")
        full = frame.station == "原地"
        if not full:
            zone = self.cfg["arena"]["zones"][frame.station]
            if math.hypot(self.x-zone["x"]-zone["w"]/2, self.y-zone["y"]-zone["h"]/2) >= .05:
                raise RuntimeError("回放帧和实际到达的孪生站点不匹配")
        name = f"frame_{len(self.used)+1}_{frame.second}.jpg"
        dest = Path(self.snapshot_dir) / name
        x, y, w, h = VIEW
        subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-ss", str(frame.second),
                        "-i", str(self.video.resolve()), "-frames:v", "1", "-vf",
                        "null" if full else f"crop={w}:{h}:{x}:{y}", "-q:v", "1", str(dest)],
                       check=True, timeout=25)
        if not dest.is_file() or not dest.stat().st_size:
            raise RuntimeError("录像时长不足")
        self._remember_frame(name, [{"cls": label, "conf": 1.0, "source_stamp": frame.second,
                                     "source": "manual_simulation", "fault": frame.fault}
                                    for label in frame.labels])
        self.used.append({"snap": name, "second": frame.second, "fault": frame.fault,
                          "source": "实车侧全景" if full else "看板侧相机"})
        return name


def run_case(case, cfg, observer, video, root):
    persistent = case in MEMORY_CASES
    instruction, frames, expected = (MEMORY_CASES if persistent else CASES)[case]
    folder = root / case
    folder.mkdir(parents=True, exist_ok=False)
    # Reopen the same verified chain in a fresh Mission for each memory task.
    evidence = root / "memory" if persistent else folder
    robot = ReplayRobot(cfg, evidence, video, frames)
    if case == "blocked":
        robot.blocked = "B"
    chain = EvidenceChain(str(evidence / "chain.jsonl"))
    start_seq = chain.seq
    previous_reports = set(evidence.glob("*_mission_report.json"))
    mission = Mission(cfg, robot, chain, lambda *_: None, Planner(cfg, root=str(folder)))
    mission.visual_observer = observer
    ok = mission.run(instruction, allow_online=False)
    decisions = mission.visual.decisions
    actions = [item["action"] for item in decisions]
    positive = case != "dropout"
    reports = set(evidence.glob("*_mission_report.json")) - previous_reports
    valid_chain = verify_file(chain.path)["ok"]
    events = [json.loads(line) for line in Path(chain.path).read_text(encoding="utf8").splitlines()[start_seq:]]
    memory = mission.memory.snapshot()
    rankings = mission.visual.rankings
    audits = [e["data"] for e in events if e["kind"] == "视觉审计"]
    fault_checked = (positive or bool(audits and "bottle" in audits[-1]["claims"]
                                     and "bottle" not in audits[-1]["labels"]
                                     and audits[-1]["verdict"] == "conflict"))
    passed = (actions == expected and ok == positive and robot.estopped() != positive
              and fault_checked and len(audits) == len(frames)
              and all(a["source"] == "vlm" and a["simulated"] for a in audits)
              and len(robot.visits) == len({f.station for f in frames if f.station != "原地"}) + (case == "blocked")
              and memory_check(case, decisions, rankings, memory, events)
              and len(reports) == int(positive) and valid_chain
              and len({d["image_sha256"] for d in decisions}) == len(frames))
    result = {"case": case, "instruction": instruction, "passed": passed, "mission_success": ok,
              "evidence": evidence.name, "start_seq": start_seq, "end_seq": chain.seq,
              "memory": memory, "rankings": rankings,
              "chain_valid": valid_chain, "simulated_navigation": robot.visits,
              "frames": robot.used, "decisions": decisions, "estop": robot.estopped()}
    (folder / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8")
    print(case, actions, "PASS" if passed else "FAIL", flush=True)
    if not passed:
        print(Path(chain.path).read_text(encoding="utf8").splitlines()[-1][:320], flush=True)
    return result


def render_report(root, results, model, metrics):
    env = Environment(loader=FileSystemLoader(Path(__file__).parent / "templates"), autoescape=True)
    cases = []
    for result in results:
        path = root / result["evidence"] / "chain.jsonl"
        lines = path.read_text(encoding="utf8").splitlines()[result["start_seq"]:result["end_seq"]]
        events = [json.loads(s) for s in lines]
        decisions = {e["snap"]: e for e in events if e["kind"] == "视觉决策"}
        audits = {e["snap"]: e["data"] for e in events if e["kind"] == "视觉审计"}
        frames = [{**f, "event": decisions.get(f["snap"]), "audit": audits.get(f["snap"])}
                  for f in result["frames"]]
        cases.append({**result, "frames": frames, "summary": events[-1]["msg"]})
    html = env.get_template("replay.html").render(cases=cases, model=model, metrics=metrics,
                                                passed=sum(c["passed"] for c in cases))
    (root / "index.html").write_text(html, encoding="utf8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--backend", choices=BACKENDS, default="auto")
    parser.add_argument("--memory", action="store_true", help="追加五轮跨任务记忆与自主换站回放")
    parser.add_argument("--deadline-ms", type=int, help="回放帧时限。默认 GPU 5000，CPU 30000")
    parser.add_argument("--board", type=Path, required=True)
    parser.add_argument("--vehicle", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=Path("runtime/vlm-replay"))
    args = parser.parse_args()
    try:
        check_sources(args.board, args.vehicle)
        root = args.out.resolve() / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        print("仿真导航及人工标注检测，实际模型推理。记录目录", root, flush=True)
        cfg = load_config(APP_ROOT / "brain/config.yaml")
        info = {}
        start = time.monotonic()
        with worker(args.bundle.resolve(), args.backend, info=info) as model:
            info.update(model=model.model, startup_ms=round((time.monotonic() - start) * 1000))
            budget = args.deadline_ms if args.deadline_ms is not None else (
                5000 if info["backend"] == "vulkan" else 30000)
            if not 1 <= budget <= 120000:
                parser.error("无效的帧时限")
            cfg["brain"]["visual_frame_timeout_s"] = budget / 1000
            observer = LocalObserver(model)
            info.update(deadline_ms=budget, warmup_ms=observer.warmup())
            print("模型预热完成", info, flush=True)
            results = [run_case(k, cfg, observer, args.vehicle if k == "dropout" else args.board, root)
                       for k in CASES]
            if args.memory:
                results.extend(run_case(k, cfg, observer, args.board, root) for k in MEMORY_CASES)
        metrics = summarize(root, results, info)
        render_report(root, results, model.model, metrics)
        print("推理耗时", metrics.get("inference"), flush=True)
        print(root / "index.html", flush=True)
        if not all(item["passed"] for item in results):
            raise SystemExit(1)
    except (RuntimeError, ValueError, OSError, ModelError, subprocess.SubprocessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
