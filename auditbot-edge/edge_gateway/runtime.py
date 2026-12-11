from __future__ import annotations

import asyncio
import time
from collections import OrderedDict
from copy import deepcopy
from typing import Any, Awaitable, Callable

from .adapters import ExecutionOutcome, RobotAdapter
from .config import EdgeConfig
from .safety import EdgeSafetyGate, command_expired


SendCallback = Callable[[dict[str, Any]], Awaitable[None]]
TERMINAL = {"SUCCEEDED", "FAILED", "REJECTED", "CANCELLED", "INTERRUPTED", "STOPPED"}

# 平台会对每条带 ``seq`` 的上行消息返回 ``message_ack``。待确认表只用于链路
# 质量测量，不参与命令幂等，因此即使 ACK 丢失也不会阻塞控制流程。限制数量和
# 保存时间可以避免平台长时间不可达时内存持续增长。
MAX_PENDING_ACKS = 256
ACK_TIMEOUT_S = 30.0
RTT_EWMA_ALPHA = 0.25


class EdgeRuntime:
    """单台小车的命令生命周期、本地安全门和链路质量状态。

    Runtime 不直接持有 WebSocket。网络发送由 :class:`GatewayClient` 完成，
    Client 在实际发送前调用 :meth:`note_message_sent`，收到平台 ACK 后调用
    :meth:`handle_message_ack`。这样命令执行与传输层解耦，也便于离线测试。
    """

    def __init__(self, config: EdgeConfig, adapter: RobotAdapter):
        self.config = config
        self.adapter = adapter
        self.safety = EdgeSafetyGate(config)
        self._seq = 0
        self._active_task: asyncio.Task[None] | None = None
        self._active_cancel: asyncio.Event | None = None
        self._active_command: dict[str, Any] | None = None
        self._results: OrderedDict[str, dict[str, Any]] = OrderedDict()
        self._pending_acks: OrderedDict[int, float] = OrderedDict()
        self._link_latency_ms: float | None = None

    def next_seq(self) -> int:
        """生成本次进程内单调递增的上行消息序号。"""
        self._seq += 1
        return self._seq

    @property
    def link_latency_ms(self) -> float | None:
        """返回平滑后的树莓派到平台 WebSocket 往返时延（RTT）。"""
        return None if self._link_latency_ms is None else round(self._link_latency_ms, 1)

    @property
    def pending_ack_count(self) -> int:
        """暴露待确认数量，主要用于诊断与单元测试。"""
        return len(self._pending_acks)

    @staticmethod
    def _message_seq(message: dict[str, Any]) -> int | None:
        """严格提取合法序号，避免布尔值或异常对象污染 ACK 表。"""
        value = message.get("seq")
        if isinstance(value, bool):
            return None
        try:
            seq = int(value)
        except (TypeError, ValueError, OverflowError):
            return None
        return seq if seq > 0 and str(value).strip() == str(seq) else None

    def _prune_pending_acks(self, now: float) -> None:
        """移除超时和超出容量的记录；OrderedDict 的头部始终最旧。"""
        deadline = now - ACK_TIMEOUT_S
        while self._pending_acks:
            _, sent_at = next(iter(self._pending_acks.items()))
            if sent_at >= deadline:
                break
            self._pending_acks.popitem(last=False)
        while len(self._pending_acks) > MAX_PENDING_ACKS:
            self._pending_acks.popitem(last=False)

    def note_message_sent(self, message: dict[str, Any], *, now: float | None = None) -> None:
        """在 WebSocket 发送前记录消息时间，用平台 ACK 计算应用层 RTT。

        这里使用 ``time.monotonic``，避免系统时间校准或时区变化造成负时延。
        不带 ``seq`` 的握手消息不会进入待确认表。
        """
        seq = self._message_seq(message)
        if seq is None:
            return
        recorded_at = time.monotonic() if now is None else float(now)
        self._pending_acks[seq] = recorded_at
        self._pending_acks.move_to_end(seq)
        self._prune_pending_acks(recorded_at)

    def forget_message(self, message: dict[str, Any]) -> None:
        """发送失败时撤销对应记录，避免把重连时间误算成网络 RTT。"""
        seq = self._message_seq(message)
        if seq is not None:
            self._pending_acks.pop(seq, None)

    def handle_message_ack(self, message: dict[str, Any], *, now: float | None = None) -> bool:
        """消费平台 ACK 并用指数移动平均更新 RTT。

        返回值表示 ACK 是否匹配当前连接中仍有效的上行消息。重复、过期或未知
        ACK 会被安全忽略，不会影响后续命令接收。
        """
        if message.get("type") != "message_ack":
            return False
        received_at = time.monotonic() if now is None else float(now)
        self._prune_pending_acks(received_at)
        seq = self._message_seq(message)
        sent_at = self._pending_acks.pop(seq, None) if seq is not None else None
        if sent_at is None:
            return False
        sample_ms = max(0.0, (received_at - sent_at) * 1000.0)
        if self._link_latency_ms is None:
            self._link_latency_ms = sample_ms
        else:
            self._link_latency_ms = (
                RTT_EWMA_ALPHA * sample_ms
                + (1.0 - RTT_EWMA_ALPHA) * self._link_latency_ms
            )
        return True

    def connection_established(self) -> None:
        """开始新会话；旧连接的 ACK 和时延不能带入新链路。"""
        self._pending_acks.clear()
        self._link_latency_ms = None

    def hello(self) -> dict[str, Any]:
        """构造能力握手；急停锁存状态必须跨平台重连如实上报。"""
        snapshot = self.adapter.snapshot()
        return self.config.hello(estop_latched=bool((snapshot.get("safety") or {}).get("estop_latched")))

    def telemetry(self) -> dict[str, Any]:
        """生成遥测快照，并覆盖 Adapter 中可能存在的占位时延。"""
        snapshot = deepcopy(self.adapter.snapshot())
        snapshot.update({
            "type": "telemetry",
            "seq": self.next_seq(),
            "monotonic_ms": int(time.monotonic() * 1000),
            # 尚未收到首个 ACK 时使用 None，让 Web 端显示“待测”，而不是误报 0 ms。
            "latency_ms": self.link_latency_ms,
        })
        return snapshot

    def heartbeat(self) -> dict[str, Any]:
        """生成轻量心跳；独立序号同样参与应用层 RTT 测量。"""
        return {"type": "heartbeat", "seq": self.next_seq(), "monotonic_ms": int(time.monotonic() * 1000)}

    def diagnostic(self) -> dict[str, Any]:
        """以当前位姿运行一次只读安全自检，供平台定位阻断原因。"""
        snapshot = self.adapter.snapshot()
        gate = self.safety.evaluate(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": snapshot.get("pose", {"x": 0, "y": 0})},
            snapshot,
        )
        return {
            "type": "diagnostic",
            "seq": self.next_seq(),
            "status": "ok" if gate["passed"] else "warning",
            "summary": "边缘运行状态正常" if gate["passed"] else "边缘安全检查存在阻断项",
            "checks": gate["checks"],
            "health": snapshot.get("health", {}),
        }

    async def handle_command(self, command: dict[str, Any], send: SendCallback) -> None:
        """校验平台命令，先执行本地安全门，再异步交给硬件 Adapter。"""
        command_id = str(command.get("command_id") or "")
        mission_id = command.get("mission_id")
        tool = str(command.get("tool") or "")
        arguments = command.get("arguments") if isinstance(command.get("arguments"), dict) else {}

        if not command_id or not tool:
            await send(self._result(command_id or "unknown", mission_id, "REJECTED", 0, "命令缺少 command_id 或 tool"))
            return
        if command_id in self._results:
            # 平台重试同一 command_id 时重放最后结果，绝不二次驱动车轮。
            await send(deepcopy(self._results[command_id]))
            return
        if str(command.get("protocol_version")) not in {"2.0", "2.1"}:
            await self._terminal(send, command_id, mission_id, "REJECTED", "不支持的 Gateway 协议版本")
            return
        if command_expired(command):
            await self._terminal(send, command_id, mission_id, "REJECTED", "命令 TTL 已过期")
            return

        if tool == "stop_robot":
            # 急停具有最高优先级，可以抢占当前导航任务，不受忙碌检查限制。
            if self._active_cancel:
                self._active_cancel.set()
            outcome = await self.adapter.emergency_stop()
            await self._terminal(send, command_id, mission_id, "SUCCEEDED" if outcome.ok else "FAILED", outcome.detail)
            return

        if tool == "reset_estop":
            allowed, detail = self.safety.reset_allowed(self.adapter.snapshot())
            if not allowed:
                await self._terminal(send, command_id, mission_id, "REJECTED", detail)
                return
            outcome = await self.adapter.reset_estop()
            await self._terminal(send, command_id, mission_id, "SUCCEEDED" if outcome.ok else "FAILED", outcome.detail)
            return

        if self._active_task and not self._active_task.done():
            await self._terminal(send, command_id, mission_id, "REJECTED", "边缘执行器已有运行中的任务")
            return
        capability = {
            "navigate_to": "navigation",
            "navigate_to_landmark": "navigation",
            "return_home": "return_home",
            "start_exploration": "exploration",
            "run_inspection_mission": "inspection",
        }.get(tool)
        if not capability or capability not in self.adapter.capabilities:
            await self._terminal(send, command_id, mission_id, "REJECTED", f"边缘能力白名单不包含 {tool}")
            return

        gate = self.safety.evaluate(tool, arguments, self.adapter.snapshot())
        if not gate["passed"]:
            failed = next(item for item in gate["checks"] if not item["passed"])
            await send({
                "type": "evidence_event", "seq": self.next_seq(), "mission_id": mission_id,
                "layer": "safety", "kind": "EDGE_GATE_REJECTED", "status": "blocked",
                "message": f"{failed['label']}：{failed['detail']}", "data": gate,
            })
            await self._terminal(send, command_id, mission_id, "REJECTED", f"本地安全门拒绝：{failed['label']} · {failed['detail']}", gate=gate)
            return

        accepted = self._result(command_id, mission_id, "ACCEPTED", 0, "命令已通过树莓派本地安全门", gate=gate)
        self._remember(command_id, accepted)
        await send(accepted)
        cancel = asyncio.Event()
        self._active_cancel = cancel
        self._active_command = deepcopy(command)
        self._active_task = asyncio.create_task(self._execute(command, gate, cancel, send))

    async def _execute(
        self,
        command: dict[str, Any],
        gate: dict[str, Any],
        cancel: asyncio.Event,
        send: SendCallback,
    ) -> None:
        command_id = str(command["command_id"])
        mission_id = command.get("mission_id")
        tool = str(command["tool"])
        arguments = command.get("arguments") or {}

        async def progress(value: float, detail: str) -> None:
            message = self._result(command_id, mission_id, "STARTED", value, detail, gate=gate)
            self._remember(command_id, message)
            await send(message)

        try:
            await progress(1, "边缘执行器开始任务")
            outcome = await self.adapter.execute(tool, arguments, progress, cancel)
            if cancel.is_set() and not outcome.ok:
                # 终态前先上报停车后的最新快照，避免平台短暂显示旧速度和旧位姿。
                await send(self.telemetry())
                await self._terminal(send, command_id, mission_id, "CANCELLED", outcome.detail, report=outcome.report, gate=gate)
                return
            for landmark in outcome.landmarks:
                await send({"type": "landmark", "seq": self.next_seq(), "mission_id": mission_id, "landmark": landmark})
            for item in outcome.evidence:
                await send({
                    "type": "evidence_event", "seq": self.next_seq(), "mission_id": mission_id,
                    "layer": item.get("layer", "perception"), "kind": item.get("kind", "EDGE_EVENT"),
                    "status": item.get("status", "info"), "message": item.get("message", outcome.detail),
                    "data": item.get("data", {}),
                })
            # 任务终态也是状态一致性边界；先补一帧快照，尤其要反映巡检返航后的位姿。
            await send(self.telemetry())
            await self._terminal(
                send, command_id, mission_id, "SUCCEEDED" if outcome.ok else "FAILED",
                outcome.detail, report=outcome.report, gate=gate,
            )
        except asyncio.CancelledError:
            await send(self.telemetry())
            await self._terminal(send, command_id, mission_id, "CANCELLED", "边缘任务已取消", gate=gate)
            raise
        except Exception as exc:
            await self.adapter.emergency_stop()
            await send(self.telemetry())
            await self._terminal(send, command_id, mission_id, "FAILED", f"边缘执行异常并已停车：{type(exc).__name__}: {exc}", gate=gate)
        finally:
            if self._active_command and self._active_command.get("command_id") == command_id:
                self._active_command = None
                self._active_cancel = None
                self._active_task = None

    def _result(
        self,
        command_id: str,
        mission_id: Any,
        status: str,
        progress: float,
        detail: str,
        *,
        report: dict[str, Any] | None = None,
        gate: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        message: dict[str, Any] = {
            "type": "command_result",
            "seq": self.next_seq(),
            "command_id": command_id,
            "mission_id": mission_id,
            "status": status,
            "progress": max(0.0, min(100.0, float(progress))),
            "detail": detail,
        }
        if report:
            message["report"] = report
        if gate:
            message["edge_gate"] = gate
        return message

    async def _terminal(
        self,
        send: SendCallback,
        command_id: str,
        mission_id: Any,
        status: str,
        detail: str,
        *,
        report: dict[str, Any] | None = None,
        gate: dict[str, Any] | None = None,
    ) -> None:
        message = self._result(command_id, mission_id, status, 100 if status == "SUCCEEDED" else 0, detail, report=report, gate=gate)
        self._remember(command_id, message)
        await send(message)

    def _remember(self, command_id: str, message: dict[str, Any]) -> None:
        """保存最近命令结果供幂等重放，同时限制缓存上限。"""
        self._results[command_id] = deepcopy(message)
        self._results.move_to_end(command_id)
        while len(self._results) > 256:
            self._results.popitem(last=False)

    async def close(self) -> None:
        """取消活动任务，清空链路测量状态并释放 Adapter 资源。"""
        self._pending_acks.clear()
        self._link_latency_ms = None
        if self._active_cancel:
            self._active_cancel.set()
        if self._active_task:
            try:
                await asyncio.wait_for(self._active_task, timeout=2.0)
            except (TimeoutError, asyncio.CancelledError):
                self._active_task.cancel()
        await self.adapter.close()

    async def connection_lost(self) -> None:
        """控制链路丢失时清除 RTT 状态，并在运动中锁存本地急停。"""
        self._pending_acks.clear()
        self._link_latency_ms = None
        if self._active_cancel:
            self._active_cancel.set()
        snapshot = self.adapter.snapshot()
        velocity = snapshot.get("velocity") or {}
        moving = self._active_task is not None or abs(float(velocity.get("linear", 0) or 0)) > 0.001 or abs(float(velocity.get("angular", 0) or 0)) > 0.001
        if moving:
            await self.adapter.emergency_stop()
