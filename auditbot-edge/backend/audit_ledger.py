"""任务证据账本：使用 SQLite 保存追加记录，并用 SHA-256 前向哈希链检测篡改。"""

from __future__ import annotations

import hashlib
import json
import sqlite3
import threading
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterator


GENESIS_HASH = "0" * 64


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _digest(payload: dict[str, Any]) -> str:
    """以稳定 JSON 编码计算摘要，确保验证时能重建相同字节序列。"""
    raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


class AuditLedger:
    """提供追加、查询和全链验证；调用方负责决定事件的业务含义。"""

    def __init__(self, db_path: Path):
        self.db_path = db_path
        self._lock = threading.RLock()
        self._last_verification: dict[str, Any] = {
            "valid": True, "entries": 0, "broken_at": None, "head": GENESIS_HASH, "verified_at": None
        }
        self._init_schema()
        self.verify()

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        conn = sqlite3.connect(self.db_path, timeout=10)
        conn.row_factory = sqlite3.Row
        try:
            yield conn
            conn.commit()
        finally:
            conn.close()

    def _init_schema(self) -> None:
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                CREATE TABLE IF NOT EXISTS evidence (
                    seq INTEGER PRIMARY KEY,
                    robot_id TEXT,
                    mission_id TEXT,
                    layer TEXT NOT NULL,
                    kind TEXT NOT NULL,
                    status TEXT NOT NULL,
                    message TEXT NOT NULL,
                    data_json TEXT NOT NULL,
                    prev_hash TEXT NOT NULL,
                    hash TEXT NOT NULL UNIQUE,
                    created_at TEXT NOT NULL
                )
                """
            )

    @staticmethod
    def _decode(row: sqlite3.Row) -> dict[str, Any]:
        item = dict(row)
        item["data"] = json.loads(item.pop("data_json") or "{}")
        return item

    def append(
        self,
        robot_id: str | None,
        layer: str,
        kind: str,
        message: str,
        status: str = "info",
        mission_id: str | None = None,
        data: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """在锁内读取链头并写入下一条记录，保证同进程并发追加的顺序一致。"""
        with self._lock, self._connect() as conn:
            last = conn.execute("SELECT seq, hash FROM evidence ORDER BY seq DESC LIMIT 1").fetchone()
            seq = int(last["seq"]) + 1 if last else 1
            record = {
                "seq": seq,
                "robot_id": robot_id,
                "mission_id": mission_id,
                "layer": layer,
                "kind": kind,
                "status": status,
                "message": message,
                "data": data or {},
                "prev_hash": last["hash"] if last else GENESIS_HASH,
                "created_at": _now(),
            }
            # hash 覆盖业务字段、创建时间和 prev_hash；之后任一历史字段变化都会断链。
            record["hash"] = _digest(record)
            conn.execute(
                """
                INSERT INTO evidence(
                    seq, robot_id, mission_id, layer, kind, status, message,
                    data_json, prev_hash, hash, created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    record["seq"], record["robot_id"], record["mission_id"],
                    record["layer"], record["kind"], record["status"], record["message"],
                    json.dumps(record["data"], ensure_ascii=False), record["prev_hash"],
                    record["hash"], record["created_at"],
                ),
            )
        if self._last_verification.get("valid", True):
            self._last_verification.update(
                {"entries": seq, "head": record["hash"], "broken_at": None}
            )
        return record

    def list(self, limit: int = 80, robot_id: str | None = None) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            if robot_id:
                rows = conn.execute(
                    "SELECT * FROM evidence WHERE robot_id=? ORDER BY seq DESC LIMIT ?",
                    (robot_id, limit),
                ).fetchall()
            else:
                rows = conn.execute("SELECT * FROM evidence ORDER BY seq DESC LIMIT ?", (limit,)).fetchall()
        return [self._decode(row) for row in rows]

    def verify(self) -> dict[str, Any]:
        """从创世哈希开始重算整条链，并报告首个断裂序号。"""
        with self._lock, self._connect() as conn:
            rows = conn.execute("SELECT * FROM evidence ORDER BY seq").fetchall()
        previous = GENESIS_HASH
        for row in rows:
            item = self._decode(row)
            stored_hash = item.pop("hash")
            if item["prev_hash"] != previous or _digest(item) != stored_hash:
                result = {
                    "valid": False,
                    "entries": len(rows),
                    "broken_at": item["seq"],
                    "head": previous,
                    "verified_at": _now(),
                }
                self._last_verification = result
                return dict(result)
            previous = stored_hash
        result = {
            "valid": True,
            "entries": len(rows),
            "broken_at": None,
            "head": previous,
            "verified_at": _now(),
        }
        self._last_verification = result
        return dict(result)

    def summary(self) -> dict[str, Any]:
        return dict(self._last_verification)
