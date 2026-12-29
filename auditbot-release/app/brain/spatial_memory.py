"""A bounded, rebuildable view of visual evidence. Never a source of navigation coordinates."""
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time

from .inspection import target_location
from .instances import same_view
from .semantic import landmarks


def scene_id(cfg, simulated):
    real = cfg.get("real", {})
    world = {"arena": cfg["arena"], "simulation": simulated,
             "map": str(real.get("map_yaml") or ""), "survey": str(real.get("survey_file") or ""),
             "site": cfg["brain"].get("memory_site", "")}
    if not simulated and real.get("vision_calibrated") is True:
        world["calibration"] = [real.get("camera_mount"), real.get("camera_intrinsics")]
    if os.getenv("AUDITBOT_REID_DIR"):
        from .deep_match import VERSION
        world["reid"] = VERSION
    digest = hashlib.sha256(json.dumps(world, sort_keys=True, ensure_ascii=False).encode())
    for key in ("map", "survey"):
        path = Path(world[key])
        if path.is_file():
            digest.update(path.read_bytes())
    return digest.hexdigest()


class SpatialMemory:
    """One most recent sighting or miss per (category, observing station)."""

    def __init__(self, cfg, simulated, chain):
        self.cfg = cfg
        self.simulated = simulated
        self.scope = scene_id(cfg, simulated)
        self.lock = threading.Lock()
        self.latest = {}
        # EvidenceChain verifies existing history before the Mission is constructed.
        path = getattr(chain, "path", None)
        if path and Path(path).is_file():
            with open(path, encoding="utf8") as stream:
                for line in stream:
                    if line.strip():
                        self.accept(json.loads(line))

    def accept(self, event):
        if event.get("kind") != "视觉决策":
            return
        d = event["data"]
        record = d.get("memory")
        if not record or record.get("scene") != self.scope:
            return
        if d["action"] in ("confirmed", "next_view", "insufficient_views") and d.get("candidate_seq"):
            status = "confirmed"
        elif d["action"] == "localized" and d.get("candidate_seq"):
            status = "candidate"
        elif d["action"] in ("advance", "not_found", "replan"):
            status = "not_seen"
        else:
            return
        entry = {**record, "status": status, "station": d["station"], "target": d["target"],
                 "observed_at": event["ts"], "audit_seq": d["audit_seq"], "snap": d["snap"],
                 "image_sha256": d["image_sha256"], "candidate_seq": d.get("candidate_seq")}
        with self.lock:
            self.latest[d["target"], d["station"]] = entry

    def snapshot(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            records = list(self.latest.values())
        active = []
        for r in records:
            age = now - r["observed_at"]
            ttl = 1800 if r["status"] == "confirmed" else 300
            if 0 <= age < ttl:
                active.append({**r, "expires_at": r["observed_at"] + ttl})
        return sorted(active, key=lambda r: -r["observed_at"])

    def semantic_map(self, target=None):
        return landmarks([r for r in self.snapshot() if target is None or r["target"] == target])

    def display(self):
        entries = self.snapshot()
        return {"entries": entries, "landmarks": landmarks(entries), "now": time.time()}

    def instances_for(self, target, station, pose=None):
        for entry in self.snapshot():
            if entry["station"] != station or entry["target"] != target:
                continue
            if pose is not None and not same_view(entry["observer_xy"], entry.get("observer_yaw"), pose):
                return []
            return [dict(obj, audit_seq=entry["audit_seq"]) for obj in entry.get("instances", [])]
        return []

    def evidence(self, decision, audit):
        target = decision["target"]
        record = {"scene": self.scope, "observer_xy": list(decision["pose"])}
        if decision["action"] not in ("confirmed", "localized", "next_view", "insufficient_views"):
            return record
        record["candidate_sha256"] = decision["candidate_sha256"]
        if decision.get("instances"):
            record["observer_yaw"] = decision["yaw"]
            record["instances"] = decision["instances"]
            return record
        objects = [o for o in audit["vlm"]["objects"] if o["name"].strip().lower() == target]
        if len(objects) == 1:
            record.update(color=objects[0].get("color"), image_side=objects[0].get("position"))
        hits = [d for d in audit["detections"] if d.get("cls") == target and
                type(d.get("conf")) in (float, int) and self.cfg["brain"]["detector_min_conf"] <= d["conf"] <= 1]
        # Only a unique, calibrated and fused real detection can locate an object.
        if (not decision["simulated"] and len(hits) == len(objects) == 1
                and self.cfg.get("real", {}).get("vision_calibrated") is True):
            location = target_location(hits[0], decision["pose"], decision["station"])
            if location["method"] == "camera_scan":
                record["estimated_target_xy"] = [location["map_x"], location["map_y"]]
        return record

    def rank(self, target, stations, pose):
        """Rank only authorized unvisited stations. Distance is a heuristic, not a Nav2 path."""
        if len(pose) < 2 or not all(math.isfinite(v) for v in pose[:2]):
            raise RuntimeError("自主寻物缺少有效定位")
        memory = {r["station"]: r for r in self.snapshot() if r["target"] == target}
        options = []
        for name in stations:
            z = self.cfg["arena"]["zones"][name]
            distance = math.hypot(pose[0]-z["x"]-z["w"]/2, pose[1]-z["y"]-z["h"]/2)
            r = memory.get(name, {})
            options.append({"station": name, "evidence": r.get("status", "unknown"),
                            "distance_m": round(distance, 3), "audit_seq": r.get("audit_seq"),
                            "observed_at": r.get("observed_at", 0)})
        priority = {"confirmed": 0, "candidate": 1, "unknown": 2, "not_seen": 3}
        options.sort(key=lambda o: (priority[o["evidence"]],
                                    -o["observed_at"] if o["evidence"] == "confirmed" else 0,
                                    o["distance_m"]))
        return options
