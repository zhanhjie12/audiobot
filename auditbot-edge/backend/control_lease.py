"""浏览器控制租约：避免多个页面同时向同一台小车发送互相冲突的任务。"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from typing import Any


@dataclass(slots=True)
class LeaseConflict(ValueError):
    """控制权冲突；可附带当前持有者的公开租约信息。"""

    message: str
    lease: dict[str, Any] | None = None

    def __str__(self) -> str:
        return self.message


class ControlLeaseManager:
    """维护短期内存租约；服务重启后租约自动清空，客户端需重新申请。"""

    def __init__(self, default_ttl_s: int = 30):
        self.default_ttl_s = default_ttl_s
        self._leases: dict[str, dict[str, Any]] = {}
        self._lock = threading.RLock()

    def _public(self, lease: dict[str, Any]) -> dict[str, Any]:
        """移除内部单调时钟字段，仅返回前端需要的租约信息。"""
        remaining = max(0.0, lease["expires_monotonic"] - time.monotonic())
        return {
            "robot_id": lease["robot_id"],
            "holder_id": lease["holder_id"],
            "holder_name": lease["holder_name"],
            "expires_at": lease["expires_at"],
            "expires_in_s": round(remaining, 1),
        }

    def get(self, robot_id: str) -> dict[str, Any] | None:
        """读取仍有效的租约，并在访问时惰性清理过期项。"""
        with self._lock:
            lease = self._leases.get(robot_id)
            if not lease:
                return None
            if lease["expires_monotonic"] <= time.monotonic():
                self._leases.pop(robot_id, None)
                return None
            return self._public(lease)

    def list(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            robot_ids = list(self._leases)
        return {robot_id: lease for robot_id in robot_ids if (lease := self.get(robot_id))}

    def acquire(
        self,
        robot_id: str,
        holder_id: str,
        holder_name: str = "Web Operator",
        ttl_s: int | None = None,
    ) -> dict[str, Any]:
        """创建或续租控制权；同一持有者续租，不同持有者收到冲突。"""
        ttl = max(10, min(int(ttl_s or self.default_ttl_s), 120))
        with self._lock:
            current = self.get(robot_id)
            if current and current["holder_id"] != holder_id:
                raise LeaseConflict(f"控制权当前由 {current['holder_name']} 持有", current)
            # 单调时钟负责判断过期，避免系统时间校准导致租约意外延长或提前失效；
            # UTC 时间只供人类和前端展示。
            now = datetime.now(timezone.utc)
            lease = {
                "robot_id": robot_id,
                "holder_id": holder_id,
                "holder_name": holder_name[:80] or "Web Operator",
                "expires_monotonic": time.monotonic() + ttl,
                "expires_at": (now + timedelta(seconds=ttl)).isoformat(timespec="seconds"),
            }
            self._leases[robot_id] = lease
            return self._public(lease)

    def require(self, robot_id: str, holder_id: str) -> dict[str, Any]:
        """在有副作用的控制操作前验证调用者仍持有该机器人租约。"""
        current = self.get(robot_id)
        if not current:
            raise LeaseConflict("当前页面尚未取得机器人控制权")
        if current["holder_id"] != holder_id:
            raise LeaseConflict(f"当前页面为只读，控制权由 {current['holder_name']} 持有", current)
        return current

    def release(self, robot_id: str, holder_id: str) -> bool:
        with self._lock:
            current = self.get(robot_id)
            if not current or current["holder_id"] != holder_id:
                return False
            self._leases.pop(robot_id, None)
            return True
