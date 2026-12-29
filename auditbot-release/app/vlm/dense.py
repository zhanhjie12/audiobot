"""Offline RGB-D semantic fusion of verified, synchronized inspection frames."""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path

from jinja2 import Environment, FileSystemLoader
import numpy as np
from PIL import Image

from brain.chain import verify_file
from brain.rgbd import depth_dir


def verified_pairs(chain):
    check = verify_file(str(chain))
    if not check["ok"]:
        raise ValueError("审计链校验失败")
    pending, pairs = {}, []
    with chain.open(encoding="utf8") as stream:
        for line in stream:
            if not line.strip():
                continue
            event = json.loads(line)
            if event["kind"] != "视觉决策":
                continue
            d = event["data"]
            if d["action"] == "verify":
                pending[d["audit_seq"]] = d
            elif d["action"] in ("confirmed", "next_view", "insufficient_views") and d.get("instances"):
                first = pending.pop(d.get("candidate_seq"), None)
                if not first or not all(a.get("depth", {}).get("file") for a in (first, d)):
                    continue
                if (any(first[k] != d[k] for k in ("target", "station", "simulated"))
                        or first["source_stamp"] >= d["source_stamp"]
                        or first["image_sha256"] != d["candidate_sha256"]):
                    raise ValueError("复核帧与首帧不对应")
                pairs.append((first, d))
    if not pairs:
        raise ValueError("没有可用的双帧同步深度证据")
    # Do not fuse across maps, calibration changes, simulations or different sessions.
    scope = pairs[-1][1]["memory"]["scene"]
    newest = pairs[-1][1]["source_stamp"]
    return [(a, b) for a, b in pairs if b["memory"]["scene"] == scope
            and 0 <= newest-b["source_stamp"] < 1800][-12:]


def read_frame(folder, d):
    name, record = d["snap"], d["depth"]
    source = "simulation" if d["simulated"] else "registered_depth"
    if (Path(name).name != name or not name.endswith(".jpg") or record["file"] != name+".npy"
            or record["source"] != source or not np.isfinite(record["stamp"])
            or abs(d["source_stamp"] - record["stamp"]) > 1e-6):
        raise ValueError("RGB-D 帧绑定无效")
    image, depth = folder/name, depth_dir(folder)/record["file"]
    for path, evidence in ((image, d["attachment"]), (depth, record)):
        if hashlib.sha256(path.read_bytes()).hexdigest() != evidence["sha256"]:
            raise ValueError("照片或深度数据与审计记录不符")
    with Image.open(image) as im:
        rgb = np.array(im.convert("RGB"))
    z = np.load(depth, allow_pickle=False)
    return rgb, z, record["intrinsics"], record["map_from_camera"]


def backproject(rgb, z, intrinsics, transform):
    t = np.asarray(transform, dtype=float)
    if (z.ndim != 2 or z.shape != rgb.shape[:2] or z.size > 4_194_304
            or z.dtype != np.float32 or t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1]) or not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-5)
            or abs(np.linalg.det(t[:3,:3])-1) > 1e-5):
        raise ValueError("图像、深度或刚体变换无效")
    fx, fy, cx, cy = intrinsics
    h, w = z.shape
    if not (np.isfinite(intrinsics).all() and min(fx, fy) > 0 and 0 <= cx < w and 0 <= cy < h):
        raise ValueError("相机内参无效")
    step = max(1, int(np.ceil(np.sqrt(z.size/90000))))
    depth = z[::step, ::step]
    y, x = np.nonzero(np.isfinite(depth) & (depth >= .12) & (depth <= 6.))
    y, x = y*step, x*step
    depth = z[y, x]
    camera = np.column_stack(((x-cx)*depth/fx, (y-cy)*depth/fy, depth))
    points = camera @ t[:3,:3].T + t[:3,3]
    return points, rgb[y, x], depth, x, y


def segment(sample, shape, objects, codes, first):
    points, _, depth, x, y = sample
    h, w = shape
    labels = np.zeros(len(x), dtype=np.int32)
    for o in objects:
        left, top, right, bottom = np.asarray(o["first_box" if first else "box"]) * [w,h,w,h] / 1000
        inside = (x >= left) & (x < right) & (y >= top) & (y < bottom)
        center = inside & (abs(x-(left+right)/2) <= .14*(right-left)) & (abs(y-(top+bottom)/2) <= .19*(bottom-top))
        if center.sum() < 4 or "xyz" not in o:
            continue
        seed = np.median(depth[center])
        keep = inside & (abs(depth-seed) <= min(.18, .045+.04*seed))
        selected = np.flatnonzero(keep)
        idx = selected[np.linalg.norm(points[selected]-o["xyz"], axis=1) <= .32]
        labels[idx] = np.where(labels[idx] == 0, codes[o["id"]], -1)
    return labels


def fuse(samples, size):
    """One vote per frame per voxel. A persistent conflict leaves the voxel unlabelled."""
    if not .005 <= size <= .1:
        raise ValueError("体素边长应在 0.005 至 0.1 米之间")
    rows = []
    for xyz, rgb, labels in samples:
        keys = np.floor(xyz/size).astype(np.int64)
        _, index, inverse, n = np.unique(keys, axis=0, return_index=True, return_inverse=True, return_counts=True)
        inverse = inverse.reshape(-1)
        mean = np.column_stack([np.bincount(inverse, weights=v)/n for v in np.column_stack((xyz,rgb)).T])
        hi = labels[index].copy()
        lo = np.full_like(hi, np.iinfo(hi.dtype).max)
        np.minimum.at(lo, inverse, np.where(labels == 0, np.iinfo(hi.dtype).max, labels))
        np.maximum.at(hi, inverse, labels)
        code = np.where((lo < 0) | ((lo != hi) & (hi > 0)), -1, hi)
        rows.append((keys[index], mean, code))
    keys, data, labels = (np.concatenate(v) for v in zip(*rows))
    if not len(keys):
        raise ValueError("没有有效深度点")
    _, inv, count = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    values = np.column_stack([np.bincount(inv, weights=v)/count for v in data.T])
    hi = np.zeros(len(count), dtype=int)
    np.maximum.at(hi, inv, labels)
    votes = np.bincount(inv, weights=(labels > 0))
    conflict = np.bincount(inv, weights=(labels < 0) | ((labels > 0) & (labels != hi[inv])))
    code = np.where((votes >= 2) & (2*votes >= count) & (conflict == 0), hi, 0)
    return values[:, :3], np.rint(values[:, 3:]).astype(np.uint8), code, count


def export(root, cloud, summary):
    xyz, rgb, labels, count = cloud
    fields = [("x","<f4"), ("y","<f4"), ("z","<f4"), ("red","u1"), ("green","u1"),
              ("blue","u1"), ("instance","<u4"), ("frames","u1")]
    array = np.empty(len(labels), dtype=fields)
    header = ["ply", "format binary_little_endian 1.0", "comment "+summary["source"], f"element vertex {len(array)}"]
    for (key, typ), data in zip(fields, (*xyz.T, *rgb.T, labels, count)):
        header.append("property " + {"<f4":"float", "u1":"uchar", "<u4":"uint"}[typ] + " " + key)
        array[key] = data
    root.mkdir(parents=True, exist_ok=True)
    with (root/"cloud.ply").open("wb") as stream:
        stream.write(("\n".join(header)+"\nend_header\n").encode("ascii"))
        array.tofile(stream)
    (root/"map.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf8")
    # Keep all labelled points and limit the visual preview of background geometry.
    stride = max(1, math.ceil(len(labels)/60000))
    take = (np.arange(len(labels))%stride == 0) | (labels > 0)
    preview = np.column_stack((xyz*1000, rgb, labels))[take].round().astype(int).tolist()
    env = Environment(loader=FileSystemLoader(Path(__file__).parent/"templates"), autoescape=True)
    html = env.get_template("dense.html").render(meta=summary, points=preview)
    (root/"index.html").write_text(html, encoding="utf8")


def reconstruct(chain, folder, root, size=.015):
    pairs = verified_pairs(chain)
    simulated = pairs[-1][1]["simulated"]
    source = "simulation" if simulated else "registered_depth"
    samples, codes, names, frames = [], {}, {}, []
    for first, second in pairs:
        if second["simulated"] != simulated:
            raise ValueError("禁止混合仿真和实测数据")
        objects = second["instances"]
        for o in objects:
            if o.get("geometry_source") != ("simulation" if simulated else "camera_scan"):
                raise ValueError("缺少同源的双帧测距结果")
            codes.setdefault(o["id"], len(codes)+1)
            names[o["id"]] = o["name"]
        for d in (first, second):
            rgb, z, intrinsics, transform = read_frame(folder, d)
            sample = backproject(rgb, z, intrinsics, transform)
            labels = segment(sample, z.shape, objects, codes, d is first)
            samples.append((*sample[:2], labels))
            frames.append(dict(snap=d["snap"], seq=d["audit_seq"], station=d["station"],
                               points=len(labels), labelled=int((labels > 0).sum())))
    cloud = fuse(samples, size)
    xyz, rgb, labels, count = cloud
    instances = []
    for identifier, code in codes.items():
        pts = xyz[labels == code]
        if len(pts):
            instances.append(dict(id=identifier, code=code, name=names[identifier], voxels=len(pts),
                                  center=pts.mean(axis=0).round(4).tolist(), extent=np.ptp(pts,axis=0).round(4).tolist()))
    summary = dict(source=source, scene=pairs[-1][1]["memory"]["scene"], voxel_m=size, frames=frames,
                   voxels=len(labels), repeated=int((count > 1).sum()), labelled=int((labels > 0).sum()),
                   instances=instances)
    export(root, cloud, summary)
    return summary, cloud


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for k in ("chain", "snapshots", "out"):
        p.add_argument("--"+k, type=Path, required=True)
    p.add_argument("--voxel", type=float, default=.015)
    a = p.parse_args()
    root = a.out.resolve()/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    summary, _ = reconstruct(a.chain, a.snapshots, root, a.voxel)
    print(root/"index.html", summary["voxels"], "体素", summary["labelled"], "有实例标签")


if __name__ == "__main__":
    main()
