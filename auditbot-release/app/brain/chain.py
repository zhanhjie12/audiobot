"""证据链：追加写、哈希链接、时间戳单调。

第一性原理：审计的本质是"事后任何第三方都能独立验证记录没被改过"。
只靠时间戳单调（课程 C2）挡不住事后重写文件；给每条事件加上前一条的 SHA-256，
事件内容字段变更会导致校验失败；独立保存末哈希用于防止整链重算。
"""
from __future__ import annotations

import hashlib
import json
import os
import math
import threading
import time
from typing import Any, Callable

GENESIS = "0" * 64


def canonical(event: dict[str, Any]) -> str:
    """不含 hash 字段的规范化 JSON（键排序、无空格、不转义中文）。"""
    e = {k: v for k, v in event.items() if k != "hash"}
    return json.dumps(e, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)


def digest(event: dict[str, Any]) -> str:
    return hashlib.sha256(canonical(event).encode("utf-8")).hexdigest()


class EvidenceChain:
    """线程安全的追加式证据链。每条事件：
    {seq, ts, layer, kind, msg, status, snap?, data?, prev, hash}
    layer ∈ {brain, mid, stem, safe, audit}；status ∈ {ok, fail, warn, info}
    """

    def __init__(self, path: str, on_event: Callable[[dict[str, Any]], None] | None = None):
        self.path = path
        self.on_event = on_event
        self._lock = threading.Lock()
        self.seq = 0
        self.last_ts = 0.0
        self.prev = GENESIS
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        self._resume()

    def _resume(self):
        """进程重启后接着原链写，不另起炉灶（展位上重启看板不丢证据）。"""
        if not os.path.exists(self.path):
            return
        result = verify_file(self.path)
        if not result["ok"]:
            raise ValueError(f"refusing to append to invalid chain: {result['reason']}")
        with open(self.path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                ev = json.loads(line)
                self.seq = ev["seq"]
                self.last_ts = ev["ts"]
                self.prev = ev["hash"]

    def append(self, layer: str, kind: str, msg: str, status: str = "info",
               snap: str | None = None, data: dict[str, Any] | None = None) -> dict[str, Any]:
        with self._lock:
            ts = round(time.time(), 6)
            if ts <= self.last_ts:                       # 单调：系统时钟回拨也不允许倒退
                ts = self.last_ts + 1e-6
            self.seq += 1
            ev: dict[str, Any] = {
                "seq": self.seq, "ts": round(ts, 6), "layer": layer, "kind": kind,
                "msg": msg, "status": status, "prev": self.prev,
            }
            if snap:
                ev["snap"] = snap
            if data:
                ev["data"] = data
            ev["hash"] = digest(ev)
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(json.dumps(ev, ensure_ascii=False) + "\n")
                f.flush()
                os.fsync(f.fileno())
            self.last_ts = ev["ts"]
            self.prev = ev["hash"]
        if self.on_event:
            self.on_event(ev)
        return ev


def verify_file(path: str) -> dict[str, Any]:
    """校验整条链。返回 {ok, count, first_bad_seq, reason}。"""
    prev = GENESIS
    last_ts = -1.0
    count = 0
    expect_seq = 0
    with open(path, encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                ev = json.loads(line)
            except json.JSONDecodeError as e:
                return {"ok": False, "count": count, "first_bad_seq": None, "reason": f"第{lineno}行不是合法 JSON: {e}"}
            if not isinstance(ev, dict):
                return {"ok": False, "count": count, "first_bad_seq": None, "reason": f"第{lineno}行事件不是对象"}
            ts = ev.get("ts")
            if type(ts) not in (int, float) or not math.isfinite(ts):
                return {"ok": False, "count": count, "first_bad_seq": ev.get("seq"), "reason": "时间戳必须为有限数值"}
            expect_seq += 1
            if type(ev.get("seq")) is not int or ev.get("seq") != expect_seq:
                return {"ok": False, "count": count, "first_bad_seq": ev.get("seq"), "reason": f"序号不连续：期望 {expect_seq} 得到 {ev.get('seq')}"}
            if ev.get("prev") != prev:
                return {"ok": False, "count": count, "first_bad_seq": ev["seq"], "reason": "前哈希不匹配（链在此处断裂）"}
            try:
                actual_digest = digest(ev)
            except (ValueError, TypeError):
                return {"ok": False, "count": count, "first_bad_seq": ev.get("seq"), "reason": "事件内容包含非法数值"}
            if actual_digest != ev.get("hash"):
                return {"ok": False, "count": count, "first_bad_seq": ev["seq"], "reason": "本条哈希与内容不符（内容被改动）"}
            if ev["ts"] <= last_ts:
                return {"ok": False, "count": count, "first_bad_seq": ev["seq"], "reason": "时间戳不单调"}
            prev, last_ts, count = ev["hash"], ev["ts"], count + 1
    return {"ok": True, "count": count, "first_bad_seq": None, "reason": ""}
