from __future__ import annotations

import asyncio
import json
import logging
from typing import Any

import websockets

from .config import EdgeConfig
from .runtime import EdgeRuntime


LOGGER = logging.getLogger("auditbot.edge")


class GatewayClient:
    """维护树莓派到平台的单条 WebSocket 控制链路。

    一个会话内由四个协程分别处理下行命令、遥测、心跳和诊断。所有上行写入
    共用 ``send_lock``，避免多个协程同时写 WebSocket 帧。连接退出后由
    :meth:`run_forever` 统一执行失联停车和指数退避重连。
    """

    def __init__(self, config: EdgeConfig, runtime: EdgeRuntime):
        self.config = config
        self.runtime = runtime
        self._stopping = False

    async def run_forever(self) -> None:
        """持续重连平台；退避上限来自配置，成功会话后恢复为 1 秒。"""
        delay = 1.0
        while not self._stopping:
            try:
                await self._run_session()
                delay = 1.0
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                LOGGER.warning("Gateway disconnected: %s", exc)
            # WebSocket 正常关闭时不会抛异常，仍必须走失联处理，防止底盘沿用旧目标。
            if not self._stopping:
                await self.runtime.connection_lost()
                await asyncio.sleep(delay)
                delay = min(self.config.reconnect_max_s, delay * 2)

    async def _run_session(self) -> None:
        """完成握手并运行一个 Gateway 会话，任一工作协程结束即收拢全会话。"""
        url = self.config.websocket_url()
        LOGGER.info("Connecting robot %s to %s", self.config.robot_id, url.split("?", 1)[0])
        async with websockets.connect(
            url,
            open_timeout=8,
            ping_interval=15,
            ping_timeout=10,
            max_size=1_048_576,
            compression=None,
        ) as websocket:
            send_lock = asyncio.Lock()

            async def send(payload: dict[str, Any]) -> None:
                async with send_lock:
                    # 必须在 await websocket.send 前登记时间：send 让出事件循环后，
                    # 接收协程可能立即拿到 ACK。若发送失败则撤销记录。
                    self.runtime.note_message_sent(payload)
                    try:
                        await websocket.send(json.dumps(payload, ensure_ascii=False, separators=(",", ":")))
                    except BaseException:
                        self.runtime.forget_message(payload)
                        raise

            await send(self.runtime.hello())
            raw_ack = await asyncio.wait_for(websocket.recv(), timeout=5)
            ack = json.loads(raw_ack)
            if ack.get("type") != "hello_ack":
                raise RuntimeError(f"Gateway hello rejected: {ack}")
            # hello_ack 本身不计入 RTT；从确认握手这一刻开始一个全新的测量窗口。
            self.runtime.connection_established()
            LOGGER.info("Gateway session established with protocol %s", ack.get("protocol_version"))

            tasks = [
                asyncio.create_task(self._receive_loop(websocket, send)),
                asyncio.create_task(self._telemetry_loop(send)),
                asyncio.create_task(self._heartbeat_loop(send)),
                asyncio.create_task(self._diagnostic_loop(send)),
            ]
            # 对端正常关闭时接收迭代器会直接结束，FIRST_COMPLETED 才能及时取消
            # 三个无限周期协程；FIRST_EXCEPTION 会让它们永久运行。
            done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
            await asyncio.gather(*pending, return_exceptions=True)
            for task in done:
                error = task.exception()
                if error:
                    raise error

    async def _receive_loop(self, websocket: Any, send: Any) -> None:
        """在同一接收循环中分流 ACK 与平台命令，确保二者互不阻塞。"""
        async for raw in websocket:
            try:
                message = json.loads(raw)
            except (json.JSONDecodeError, TypeError):
                LOGGER.warning("Ignoring invalid JSON from platform")
                continue
            message_type = message.get("type")
            if message_type == "message_ack":
                self.runtime.handle_message_ack(message)
            elif message_type == "command":
                await self.runtime.handle_command(message, send)

    async def _telemetry_loop(self, send: Any) -> None:
        """按配置频率上传位置、速度、电量、安全状态和实测链路 RTT。"""
        interval = 1.0 / self.config.telemetry_hz
        while True:
            await send(self.runtime.telemetry())
            await asyncio.sleep(interval)

    async def _heartbeat_loop(self, send: Any) -> None:
        """发送独立心跳；平台可在遥测较慢时仍快速判定 Gateway 在线。"""
        interval = 1.0 / self.config.heartbeat_hz
        while True:
            await send(self.runtime.heartbeat())
            await asyncio.sleep(interval)

    async def _diagnostic_loop(self, send: Any) -> None:
        """低频上传安全门自检，避免诊断流量挤占控制链路。"""
        while True:
            await send(self.runtime.diagnostic())
            await asyncio.sleep(5.0)

    async def close(self) -> None:
        """停止重连，并让 Runtime 停车后释放硬件资源。"""
        self._stopping = True
        await self.runtime.close()
