"""平台 SQLite 数据访问层。

机器人快照、Agent 配置、任务和事件由本类持久化。复杂状态使用 JSON 保存，使协议可
逐步扩展；本层不判断任务安全，也不直接持有 WebSocket 连接。
"""

from __future__ import annotations

import json
import sqlite3
import threading
import uuid
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterator


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class Store:
    """封装本地数据库初始化、轻量迁移以及各领域对象的序列化。"""

    def __init__(self, db_path: Path):
        self.db_path = db_path
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._init_schema()
        self._seed()

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        """为一次操作创建短连接：正常退出时提交，任何情况下都会关闭连接。"""
        conn = sqlite3.connect(self.db_path, timeout=10)
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA foreign_keys=ON")
        conn.execute("PRAGMA journal_mode=WAL")
        try:
            yield conn
            conn.commit()
        finally:
            conn.close()

    def _init_schema(self) -> None:
        """幂等创建表和索引，并把重启前未结束的任务标记为中断。"""
        with self._lock, self._connect() as conn:
            conn.executescript(
                """
                CREATE TABLE IF NOT EXISTS robots (
                    id TEXT PRIMARY KEY,
                    name TEXT NOT NULL,
                    robot_type TEXT NOT NULL,
                    state_json TEXT NOT NULL,
                    capabilities_json TEXT NOT NULL,
                    simulated INTEGER NOT NULL DEFAULT 0,
                    updated_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS agents (
                    id TEXT PRIMARY KEY,
                    name TEXT NOT NULL,
                    description TEXT NOT NULL,
                    provider TEXT NOT NULL,
                    model TEXT NOT NULL,
                    enabled INTEGER NOT NULL,
                    safety_mode TEXT NOT NULL,
                    tools_json TEXT NOT NULL,
                    prompt TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS tasks (
                    id TEXT PRIMARY KEY,
                    robot_id TEXT NOT NULL,
                    agent_id TEXT,
                    title TEXT NOT NULL,
                    status TEXT NOT NULL,
                    progress REAL NOT NULL,
                    detail TEXT NOT NULL,
                    request_text TEXT NOT NULL DEFAULT '',
                    source TEXT NOT NULL DEFAULT 'operator',
                    plan_json TEXT NOT NULL DEFAULT '[]',
                    gate_json TEXT NOT NULL DEFAULT '{}',
                    result_json TEXT NOT NULL DEFAULT '{}',
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    robot_id TEXT,
                    severity TEXT NOT NULL,
                    event_type TEXT NOT NULL,
                    message TEXT NOT NULL,
                    created_at TEXT NOT NULL
                );
                """
            )
            # SQLite 没有独立迁移框架；按列探测让已有本地数据库也能原位升级。
            self._ensure_column(conn, "tasks", "request_text", "TEXT NOT NULL DEFAULT ''")
            self._ensure_column(conn, "tasks", "source", "TEXT NOT NULL DEFAULT 'operator'")
            self._ensure_column(conn, "tasks", "plan_json", "TEXT NOT NULL DEFAULT '[]'")
            self._ensure_column(conn, "tasks", "gate_json", "TEXT NOT NULL DEFAULT '{}'")
            self._ensure_column(conn, "tasks", "result_json", "TEXT NOT NULL DEFAULT '{}'")
            conn.execute("CREATE INDEX IF NOT EXISTS idx_tasks_robot_created ON tasks(robot_id, created_at DESC)")
            conn.execute("CREATE INDEX IF NOT EXISTS idx_events_robot_id ON events(robot_id, id DESC)")
            conn.execute(
                """
                UPDATE tasks SET status='INTERRUPTED', detail='平台重启，等待任务状态核对', updated_at=?
                WHERE status IN ('RUNNING', 'PENDING_ACK')
                """,
                (utc_now(),),
            )

    @staticmethod
    def _ensure_column(conn: sqlite3.Connection, table: str, column: str, definition: str) -> None:
        columns = {row[1] for row in conn.execute(f"PRAGMA table_info({table})").fetchall()}
        if column not in columns:
            conn.execute(f"ALTER TABLE {table} ADD COLUMN {column} {definition}")

    def _seed(self) -> None:
        """首次启动写入可操作的数字孪生和默认 Agent，并补齐旧库新增能力。"""
        if not self.list_robots():
            state = {
                "connected": True,
                "connection": "ONLINE",
                "system_state": "IDLE",
                "mode": "AUTONOMOUS",
                "battery": 86.0,
                "pose": {"x": -1.4, "y": 0.8, "yaw": 0.28},
                "velocity": {"linear": 0.0, "angular": 0.0},
                "nearest_obstacle": 1.42,
                "map_coverage": 47.8,
                "frontiers": 12,
                "latency_ms": 24,
                "mission": "等待任务",
                "goal": None,
                "health": {
                    "localization": "GOOD",
                    "navigation": "READY",
                    "sensors": "GOOD",
                },
                "safety": {
                    "estop_latched": False,
                    "gate_state": "ARMED",
                    "heartbeat_age_ms": 24,
                    "speed_limit": 0.25,
                    "fence_enabled": True,
                    "control_owner": "local-platform",
                },
                "layers": {
                    "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE", "detail": "看门狗 500 ms"},
                    "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "ROS 2 / Nav2 就绪"},
                    "cloud": {"name": "云端大脑", "status": "FALLBACK", "detail": "本地规则规划器"},
                },
                "hardware": {"controller": "ESP32-S3", "edge": "Raspberry Pi 5 8GB", "firmware": "sim-1.0.0"},
                "network": {"transport": "WiFi", "protocol": "WebSocket", "rssi": -48},
                "last_seen": utc_now(),
            }
            self.upsert_robot(
                "term2-sim-001",
                "Term2 探索车",
                "differential_drive",
                state,
                [
                    "telemetry",
                    "navigation",
                    "exploration",
                    "mapping",
                    "return_home",
                    "inspection",
                    "emergency_stop",
                ],
                simulated=True,
            )

        if not self.list_agents():
            self.create_agent(
                {
                    "id": "ops-agent",
                    "name": "运动状态 Agent",
                    "description": "监控运动状态、解释异常并调度安全任务",
                    "provider": "local-fallback",
                    "model": "规则引擎（可接云端 LLM）",
                    "enabled": True,
                    "safety_mode": "strict",
                    "tools": [
                        "get_robot_state",
                        "start_exploration",
                        "navigate_to",
                        "navigate_to_landmark",
                        "run_inspection_mission",
                        "return_home",
                        "stop_robot",
                    ],
                    "prompt": "你是机器人任务调度 Agent。只通过白名单工具控制机器人，并优先保证安全。",
                }
            )
            self.add_event(
                "term2-sim-001",
                "info",
                "PLATFORM_READY",
                "本地 Agent 平台已启动，仿真机器人在线。",
            )

        # 兼容早期创建的数据库：种子对象已经存在时，只补齐后来新增的巡检能力。
        default_robot = self.get_robot("term2-sim-001")
        if default_robot and "inspection" not in default_robot["capabilities"]:
            default_robot["capabilities"].append("inspection")
            self.upsert_robot(
                default_robot["id"], default_robot["name"], default_robot["robot_type"],
                default_robot["state"], default_robot["capabilities"], default_robot["simulated"],
            )
        default_agent = self.get_agent("ops-agent")
        if default_agent and "run_inspection_mission" not in default_agent["tools"]:
            self.update_agent(
                "ops-agent",
                {"tools": [*default_agent["tools"], "run_inspection_mission"]},
            )

    @staticmethod
    def _robot_from_row(row: sqlite3.Row) -> dict[str, Any]:
        return {
            "id": row["id"],
            "name": row["name"],
            "robot_type": row["robot_type"],
            "state": json.loads(row["state_json"]),
            "capabilities": json.loads(row["capabilities_json"]),
            "simulated": bool(row["simulated"]),
            "updated_at": row["updated_at"],
        }

    def list_robots(self) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute("SELECT * FROM robots ORDER BY updated_at DESC").fetchall()
        return [self._robot_from_row(row) for row in rows]

    def get_robot(self, robot_id: str) -> dict[str, Any] | None:
        with self._lock, self._connect() as conn:
            row = conn.execute("SELECT * FROM robots WHERE id = ?", (robot_id,)).fetchone()
        return self._robot_from_row(row) if row else None

    def upsert_robot(
        self,
        robot_id: str,
        name: str,
        robot_type: str,
        state: dict[str, Any],
        capabilities: list[str],
        simulated: bool = False,
    ) -> None:
        """原子写入完整机器人快照；内存中的 RobotManager 仍是运行时状态源。"""
        now = utc_now()
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT INTO robots(id, name, robot_type, state_json, capabilities_json, simulated, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    name=excluded.name,
                    robot_type=excluded.robot_type,
                    state_json=excluded.state_json,
                    capabilities_json=excluded.capabilities_json,
                    simulated=excluded.simulated,
                    updated_at=excluded.updated_at
                """,
                (
                    robot_id,
                    name,
                    robot_type,
                    json.dumps(state, ensure_ascii=False),
                    json.dumps(capabilities, ensure_ascii=False),
                    1 if simulated else 0,
                    now,
                ),
            )

    @staticmethod
    def _agent_from_row(row: sqlite3.Row) -> dict[str, Any]:
        return {
            "id": row["id"],
            "name": row["name"],
            "description": row["description"],
            "provider": row["provider"],
            "model": row["model"],
            "enabled": bool(row["enabled"]),
            "safety_mode": row["safety_mode"],
            "tools": json.loads(row["tools_json"]),
            "prompt": row["prompt"],
            "created_at": row["created_at"],
            "updated_at": row["updated_at"],
        }

    def list_agents(self) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute("SELECT * FROM agents ORDER BY created_at").fetchall()
        return [self._agent_from_row(row) for row in rows]

    def get_agent(self, agent_id: str) -> dict[str, Any] | None:
        with self._lock, self._connect() as conn:
            row = conn.execute("SELECT * FROM agents WHERE id = ?", (agent_id,)).fetchone()
        return self._agent_from_row(row) if row else None

    def create_agent(self, payload: dict[str, Any]) -> dict[str, Any]:
        now = utc_now()
        agent_id = payload.get("id") or f"agent-{uuid.uuid4().hex[:8]}"
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT INTO agents(
                    id, name, description, provider, model, enabled,
                    safety_mode, tools_json, prompt, created_at, updated_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    agent_id,
                    payload["name"],
                    payload.get("description", ""),
                    payload.get("provider", "local-fallback"),
                    payload.get("model", "规则引擎"),
                    1 if payload.get("enabled", True) else 0,
                    payload.get("safety_mode", "strict"),
                    json.dumps(payload.get("tools", []), ensure_ascii=False),
                    payload.get("prompt", ""),
                    now,
                    now,
                ),
            )
        return self.get_agent(agent_id)  # type: ignore[return-value]

    def update_agent(self, agent_id: str, payload: dict[str, Any]) -> dict[str, Any] | None:
        existing = self.get_agent(agent_id)
        if not existing:
            return None
        merged = {**existing, **payload, "updated_at": utc_now()}
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                UPDATE agents SET name=?, description=?, provider=?, model=?, enabled=?,
                    safety_mode=?, tools_json=?, prompt=?, updated_at=? WHERE id=?
                """,
                (
                    merged["name"],
                    merged["description"],
                    merged["provider"],
                    merged["model"],
                    1 if merged["enabled"] else 0,
                    merged["safety_mode"],
                    json.dumps(merged["tools"], ensure_ascii=False),
                    merged["prompt"],
                    merged["updated_at"],
                    agent_id,
                ),
            )
        return self.get_agent(agent_id)

    def create_task(
        self,
        robot_id: str,
        agent_id: str | None,
        title: str,
        detail: str = "",
        *,
        request_text: str = "",
        source: str = "operator",
        plan: list[dict[str, Any]] | None = None,
        gate: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """创建 RUNNING 任务，并保存原始请求、执行计划与安全门判定。"""
        task_id = f"task-{uuid.uuid4().hex[:8]}"
        now = utc_now()
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT INTO tasks(
                    id, robot_id, agent_id, title, status, progress, detail,
                    request_text, source, plan_json, gate_json, result_json,
                    created_at, updated_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    task_id, robot_id, agent_id, title, "RUNNING", 0.0, detail,
                    request_text, source,
                    json.dumps(plan or [], ensure_ascii=False),
                    json.dumps(gate or {}, ensure_ascii=False),
                    "{}", now, now,
                ),
            )
        return self.get_task(task_id)  # type: ignore[return-value]

    @staticmethod
    def _task_from_row(row: sqlite3.Row) -> dict[str, Any]:
        item = dict(row)
        item["plan"] = json.loads(item.pop("plan_json") or "[]")
        item["gate"] = json.loads(item.pop("gate_json") or "{}")
        item["result"] = json.loads(item.pop("result_json") or "{}")
        return item

    def get_task(self, task_id: str) -> dict[str, Any] | None:
        with self._lock, self._connect() as conn:
            row = conn.execute("SELECT * FROM tasks WHERE id=?", (task_id,)).fetchone()
        return self._task_from_row(row) if row else None

    def update_task(
        self,
        task_id: str,
        status: str,
        progress: float,
        detail: str = "",
        *,
        plan: list[dict[str, Any]] | None = None,
        result: dict[str, Any] | None = None,
    ) -> None:
        """更新任务生命周期；进度会限制在 0～100，计划和结果按需覆盖。"""
        with self._lock, self._connect() as conn:
            assignments = ["status=?", "progress=?", "detail=?", "updated_at=?"]
            values: list[Any] = [status, max(0.0, min(100.0, progress)), detail, utc_now()]
            if plan is not None:
                assignments.append("plan_json=?")
                values.append(json.dumps(plan, ensure_ascii=False))
            if result is not None:
                assignments.append("result_json=?")
                values.append(json.dumps(result, ensure_ascii=False))
            values.append(task_id)
            conn.execute(f"UPDATE tasks SET {', '.join(assignments)} WHERE id=?", values)

    def list_tasks(self, limit: int = 30) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT * FROM tasks ORDER BY created_at DESC LIMIT ?", (limit,)
            ).fetchall()
        return [self._task_from_row(row) for row in rows]

    def add_event(
        self,
        robot_id: str | None,
        severity: str,
        event_type: str,
        message: str,
    ) -> dict[str, Any]:
        now = utc_now()
        with self._lock, self._connect() as conn:
            cursor = conn.execute(
                "INSERT INTO events(robot_id, severity, event_type, message, created_at) VALUES (?, ?, ?, ?, ?)",
                (robot_id, severity, event_type, message, now),
            )
            event_id = cursor.lastrowid
        return {
            "id": event_id,
            "robot_id": robot_id,
            "severity": severity,
            "event_type": event_type,
            "message": message,
            "created_at": now,
        }

    def list_events(self, limit: int = 60) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT * FROM events ORDER BY id DESC LIMIT ?", (limit,)
            ).fetchall()
        return [dict(row) for row in rows]
