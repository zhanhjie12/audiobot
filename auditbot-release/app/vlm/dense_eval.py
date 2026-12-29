"""Run the stage-six missions on the original clips with an explicit virtual RGB-D rig."""
import argparse
from itertools import combinations
import subprocess
from datetime import datetime
import json
import math
from pathlib import Path

import numpy as np
from jinja2 import Environment, FileSystemLoader

from brain.rgbd import save_depth
from brain.semantic import appearance_distance, visual_cost
from .dense import reconstruct
from .explore_eval import BOXES, STATIONS, SurveyRobot, evaluate
from .local import BACKENDS
from .extract import VIEW


# Virtual cylinders (x, y, radius, height). Independent of predicted identities and boxes.
SHAPES = [(3., 1.20, .039, .24), (2.89, .765, .038, .30)]


def render_depth(station, second):
    """Ray cast a floor, room boundaries and the subject of the annotated virtual camera."""
    tx, ty, radius, height = SHAPES[station == "B"]
    sx, sy = STATIONS[station]
    dist = math.hypot(tx-sx, ty-sy)
    c, s = (tx-sx)/dist, (ty-sy)/dist
    l, t, r, b = BOXES[second]
    # Fit a virtual pinhole to the manually measured image extent. No predicted box is used.
    fx, fy = dist*(r-l)/(2*radius), dist*(b-t)/height
    cx, cy = (l+r)/2, (t+b)/2
    matrix = np.array([[s, 0, c, sx], [-c, 0, s, sy], [0, -1, 0, height/2], [0, 0, 0, 1.]])
    y, x = np.indices((130, 232))
    u, v = (x-cx)/fx, (y-cy)/fy
    dx, dy = c+s*u, s-c*u
    with np.errstate(divide="ignore", invalid="ignore"):
        z = np.minimum.reduce([np.where(dx>0, (3.55-sx)/dx, -sx/dx),
                               np.where(dy>0, (2.-sy)/dy, -sy/dy),
                               np.where(v>0, height/(2*v), np.inf)])
    disc = dist**2 - (1+u*u)*(dist**2-radius**2)
    front = (dist-np.sqrt(np.maximum(0., disc)))/(1+u*u)
    mask = (disc >= 0) & (abs(v*front) <= height/2) & (front < z)
    z[mask] = front[mask]
    z[(x+3*y+int(second*10)) % 71 == 0] = np.nan
    return z.astype(np.float32), [fx, fy, cx, cy], matrix


class VirtualRGBD(SurveyRobot):
    def depth_record(self, snap):
        f = self.frames[len(self.used)-1]
        z, k, t = render_depth(f.station, f.second)
        return save_depth(self.snapshot_dir, snap, z, f.second, k, t, True)


def compare(clips):
    """Pairwise appearance-only ablation. No position or ID is passed to the matcher."""
    pairs = []
    for (i, a), (j, b) in combinations(clips.items(), 2):
        same = (i in (22, 30, 116)) == (j in (22, 30, 116))
        for shift in (0, -48):
            other = {k: [max(0, v+shift) for v in b[k]] for k in ("appearance", "stripes", "first_stripes")}
            legacy = appearance_distance(a["appearance"], other["appearance"]) <= 22
            current = visual_cost(a, other) <= 1
            pairs.append(dict(seconds=[i,j], same=same, rgb_shift=shift, old=legacy, new=current))
    return pairs


def comparison_replay(observer, board, root):
    clips = {}
    worker = observer.for_query("瓶子")
    x, y, w, h = VIEW
    for second in (22, 30, 116, 50, 58, 106):
        pair = []
        for t in (second, second+1):
            path = root/"samples"/f"pair_{t}.jpg"
            subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-ss", str(t), "-i", str(board.resolve()),
                            "-frames:v", "1", "-vf", f"crop={w}:{h}:{x}:{y}", "-q:v", "1", str(path)],
                           timeout=25, check=True)
            objects = worker.observe(path)["objects"]
            if len(objects) != 1:
                raise ValueError(f"{t} 秒帧的候选数量异常")
            pair.append(objects[0])
        clips[second] = dict(pair[1], first_stripes=pair[0]["stripes"])
    (root/"descriptors.json").write_text(json.dumps(clips, ensure_ascii=False, indent=2), encoding="utf8")
    pairs = compare(clips)
    (root/"pairs.json").write_text(json.dumps(pairs, indent=2), encoding="utf8")
    for shift in (0, -48):
        print("外观对比 RGB 偏移", shift, {version: sum(p[version]==p["same"] for p in pairs
              if p["rgb_shift"] == shift) for version in ("old","new")}, flush=True)
    return all(p["new"]==p["same"] for p in pairs)


def check(root):
    data = json.loads((root/"results.json").read_text(encoding="utf8"))
    case = data["cases"][-1]
    a, b, c = [row["obj"] for row in case["rows"]]
    folder = root/"auto"
    meta, cloud = reconstruct(folder/"chain.jsonl", folder, root/"dense")
    xyz, _, labels, _ = cloud
    rows = []
    for obj, (x, y, radius, height) in zip((a,b), SHAPES):
        item = next(o for o in meta["instances"] if o["id"] == obj["id"])
        pts = xyz[labels == item["code"]]
        offset = abs(np.linalg.norm(pts[:, :2]-[x,y], axis=1)-radius)
        rows.append(dict(id=obj["id"], count=len(pts), p95_mm=round(float(np.quantile(offset, .95)*1000), 3),
                         height_coverage=round(float(np.ptp(pts[:,2])/height), 3)))
    # Separate appearance from position. A control preserves the legacy colour sample while
    # changing the order of printed bands, testing information lost in pooled RGB.
    control = {**a, "stripes": [v for i in range(12) for v in ([95]*3 if i%2 else [235]*3)]}
    control["first_stripes"] = control["stripes"]
    checks = dict(positive_white=visual_cost(a,c) <= 1, different_bottle=visual_cost(a,b)>1,
                  synthetic_pattern=appearance_distance(a["appearance"],control["appearance"])==0
                  and visual_cost(a,control)>1,
                  paired_views=a["id"]==c["id"]!=b["id"] and c["cross_view"],
                  geometry=len(rows)==2 and all(r["count"]>=35 and r["p95_mm"]<10 and
                                                r["height_coverage"]>.75 for r in rows),
                  fusion=len(meta["frames"])==6 and meta["voxels"]>3000 and meta["repeated"]>1000)
    result = dict(checks=checks, surfaces=rows, source=meta["source"], voxels=meta["voxels"],
                  labelled=meta["labelled"], repeated=meta["repeated"])
    (root/"checks.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8")
    pairs = json.loads((root/"pairs.json").read_text(encoding="utf8"))
    comparison = []
    for shift, title in [(0, "原片外观"), (-48, "模拟降亮度")]:
        scores = {key: sum(p[key] == p["same"] for p in pairs if p["rgb_shift"] == shift)
                  for key in ("old", "new")}
        comparison.append(dict(title=title, **scores))
    data["passed"] = data["passed"] and all(checks.values())
    env = Environment(loader=FileSystemLoader(Path(__file__).parent/"templates"), autoescape=True)
    html = env.get_template("explore.html").render(**data, dense=result, comparison=comparison)
    (root/"index.html").write_text(html, encoding="utf8")
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return all(checks.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("bundle", "board", "vehicle"):
        parser.add_argument("--"+key, type=Path, required=True)
    parser.add_argument("--backend", choices=BACKENDS, default="auto")
    parser.add_argument("--out", type=Path, default=Path("runtime/dense-replay"))
    args = parser.parse_args()
    root = args.out.resolve()/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    root.mkdir(parents=True)
    print("回放目录", root, flush=True)
    replay_ok = evaluate(args, root, robot_type=VirtualRGBD, extra_check=comparison_replay)
    if not check(root) or not replay_ok:
        raise SystemExit(1)
    print(root/"dense/index.html")


if __name__ == "__main__":
    main()
