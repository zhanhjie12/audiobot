"""Optional read-only aligned depth capture. Never feeds the motion controller."""
import hashlib
from pathlib import Path

import numpy as np

from .geometry import rotate_vector
from .semantic import calibrated


def depth_dir(snapshots):
    snapshots = Path(snapshots)
    return snapshots.with_name(snapshots.name + "_depth")


def decode_depth(msg):
    fmt = {"16UC1": "u2", "32FC1": "f4"}.get(msg.encoding)
    if not fmt or msg.header.frame_id != "camera_optical_frame":
        raise ValueError("深度编码或相机坐标系不匹配")
    dtype = np.dtype((">" if msg.is_bigendian else "<") + fmt)
    if (not 0 < msg.width * msg.height <= 4_194_304 or msg.step < msg.width*dtype.itemsize
            or len(msg.data) != msg.step*msg.height):
        raise ValueError("深度图尺寸或步长无效")
    z = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                   strides=(msg.step, dtype.itemsize)).astype(np.float32)
    if fmt == "u2":
        z /= 1000
    return z


def save_depth(folder, snap, depth, stamp, intrinsics, transform, simulated):
    if Path(snap).name != snap or not snap.endswith(".jpg"):
        raise ValueError("无效图像名")
    folder = depth_dir(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / (snap+".npy")
    with path.open("xb") as stream:
        np.save(stream, np.asarray(depth, dtype=np.float32), allow_pickle=False)
    return {"file": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "stamp": stamp, "intrinsics": list(intrinsics), "map_from_camera": transform.tolist(),
            "source": "simulation" if simulated else "registered_depth"}


def record_ros(folder, snap, msg, stamp, tf, real):
    k = real["camera_intrinsics"]
    if (not calibrated(real) or any(k["distortion"])
            or (msg.width, msg.height) != (k["width"], k["height"])):
        raise ValueError("需要已标定且配准到矫正彩色图的深度图")
    depth_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if not np.isfinite(depth_stamp) or abs(stamp-depth_stamp) > 1e-6:
        raise ValueError("深度与彩色图时间戳不同步")
    r, t = tf.rotation, tf.translation
    transform = np.eye(4)
    transform[:3, :3] = np.array([rotate_vector((r.x, r.y, r.z, r.w), v) for v in np.eye(3)]).T
    transform[:3, 3] = [t.x, t.y, t.z]
    if not np.isfinite(transform).all():
        raise ValueError("相机变换无效")
    return save_depth(folder, snap, decode_depth(msg), depth_stamp,
                      [k[f] for f in ("fx", "fy", "cx", "cy")], transform, False)
