import asyncio
import json
import unittest
from datetime import datetime, timedelta, timezone
from unittest.mock import patch

from edge_gateway.adapters import MockRobotAdapter
from edge_gateway.client import GatewayClient
from edge_gateway.config import EdgeConfig
from edge_gateway.runtime import EdgeRuntime
from edge_gateway.safety import EdgeSafetyGate, command_expired


def command(tool, arguments, *, command_id="cmd-test-001", mission_id="task-test-001", issued_at=None):
    return {
        "type": "command",
        "protocol_version": "2.1",
        "command_id": command_id,
        "mission_id": mission_id,
        "tool": tool,
        "arguments": arguments,
        "issued_at": issued_at or datetime.now(timezone.utc).isoformat(),
        "ttl_ms": 5000,
    }


class EdgeGatewayTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.config = EdgeConfig(robot_id="edge-test-001", token="secret token")
        self.adapter = MockRobotAdapter(self.config, step_s=0)
        self.runtime = EdgeRuntime(self.config, self.adapter)
        self.messages = []

        async def send(message):
            self.messages.append(message)

        self.send = send

    async def asyncTearDown(self):
        await self.runtime.close()

    async def wait_for_task(self):
        for _ in range(100):
            task = self.runtime._active_task
            if task is None:
                return
            await asyncio.sleep(0.01)
        self.fail("edge task did not finish")

    async def test_gateway_url_contains_robot_and_encoded_token(self):
        self.assertEqual(
            self.config.websocket_url(),
            "ws://127.0.0.1:8000/ws/robot/edge-test-001?token=secret+token",
        )

    async def test_expired_command_is_rejected_without_motion(self):
        old = datetime.now(timezone.utc) - timedelta(seconds=30)
        expired = command(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": {"x": 1, "y": 1}},
            issued_at=old.isoformat(),
        )
        self.assertTrue(command_expired(expired))
        await self.runtime.handle_command(expired, self.send)
        self.assertEqual(self.messages[-1]["status"], "REJECTED")
        self.assertEqual(self.adapter.snapshot()["pose"]["x"], 0.0)

    async def test_malformed_or_future_command_time_is_rejected(self):
        malformed = command("navigate_to", {}, issued_at="not-a-date")
        malformed["ttl_ms"] = "not-an-integer"
        self.assertTrue(command_expired(malformed))
        future = datetime.now(timezone.utc) + timedelta(minutes=1)
        self.assertTrue(command_expired(command("navigate_to", {}, issued_at=future.isoformat())))

    async def test_edge_gate_fails_closed_on_stale_localization(self):
        snapshot = self.adapter.snapshot()
        snapshot["health"]["pose_age_ms"] = 9999
        gate = EdgeSafetyGate(self.config).evaluate(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": {"x": 1, "y": 1}},
            snapshot,
        )
        self.assertFalse(gate["passed"])
        self.assertFalse(next(item for item in gate["checks"] if item["id"] == "localization")["passed"])

    async def test_edge_gate_fails_closed_on_stale_scan(self):
        snapshot = self.adapter.snapshot()
        snapshot["health"]["scan_age_ms"] = 9999
        gate = EdgeSafetyGate(self.config).evaluate(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": {"x": 1, "y": 1}},
            snapshot,
        )
        self.assertFalse(gate["passed"])
        self.assertFalse(next(item for item in gate["checks"] if item["id"] == "sensors")["passed"])

    async def test_navigation_lifecycle_and_idempotency(self):
        payload = command(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": {"x": 0.5, "y": 0.3, "yaw": 0}},
        )
        await self.runtime.handle_command(payload, self.send)
        await self.wait_for_task()
        statuses = [item.get("status") for item in self.messages if item.get("type") == "command_result"]
        self.assertEqual(statuses[0], "ACCEPTED", self.messages)
        self.assertIn("STARTED", statuses)
        self.assertEqual(statuses[-1], "SUCCEEDED")
        before = len(self.messages)
        await self.runtime.handle_command(payload, self.send)
        self.assertEqual(len(self.messages), before + 1)
        self.assertEqual(self.messages[-1]["status"], "SUCCEEDED")

    async def test_atomic_inspection_returns_report_landmark_and_evidence(self):
        payload = command(
            "run_inspection_mission",
            {
                "map_id": self.config.map_id,
                "zone": "A标志物",
                "landmark_id": "A标志物",
                "object": "cup",
                "capture": True,
                "return_home": True,
                "resolved_goal": {"x": 0.4, "y": 0.2, "yaw": 0},
            },
            command_id="cmd-inspection",
            mission_id="task-inspection",
        )
        await self.runtime.handle_command(payload, self.send)
        await self.wait_for_task()
        terminal = [item for item in self.messages if item.get("type") == "command_result"][-1]
        self.assertEqual(terminal["status"], "SUCCEEDED")
        self.assertTrue(terminal["report"]["objects"][0]["confirmed"])
        self.assertTrue(any(item.get("type") == "landmark" for item in self.messages))
        self.assertTrue(any(item.get("type") == "evidence_event" for item in self.messages))
        self.assertAlmostEqual(self.adapter.snapshot()["pose"]["x"], self.config.home["x"])
        terminal_index = self.messages.index(terminal)
        final_telemetry = next(
            item for item in reversed(self.messages[:terminal_index]) if item.get("type") == "telemetry"
        )
        self.assertAlmostEqual(final_telemetry["pose"]["x"], self.config.home["x"])
        self.assertAlmostEqual(final_telemetry["pose"]["y"], self.config.home["y"])

    async def test_emergency_stop_preempts_active_task(self):
        self.adapter.step_s = 0.02
        navigate = command(
            "navigate_to",
            {"map_id": self.config.map_id, "resolved_goal": {"x": 3.0, "y": 3.0, "yaw": 0}},
            command_id="cmd-long",
            mission_id="task-long",
        )
        await self.runtime.handle_command(navigate, self.send)
        stop = command("stop_robot", {}, command_id="cmd-stop", mission_id=None)
        await self.runtime.handle_command(stop, self.send)
        await self.wait_for_task()
        snapshot = self.adapter.snapshot()
        self.assertTrue(snapshot["safety"]["estop_latched"])
        self.assertEqual(snapshot["velocity"]["linear"], 0.0)
        stop_result = next(item for item in self.messages if item.get("command_id") == "cmd-stop")
        self.assertEqual(stop_result["status"], "SUCCEEDED")

    async def test_application_rtt_is_smoothed_and_exposed_in_telemetry(self):
        """应用层 ACK 的 RTT 应覆盖 Adapter 占位值并做指数平滑。"""
        self.runtime.connection_established()
        self.assertIsNone(self.runtime.telemetry()["latency_ms"])

        self.runtime.note_message_sent({"type": "heartbeat", "seq": 101}, now=10.0)
        self.assertTrue(
            self.runtime.handle_message_ack(
                {"type": "message_ack", "seq": 101},
                now=10.1,
            )
        )
        self.assertAlmostEqual(self.runtime.link_latency_ms, 100.0, places=1)

        # alpha=0.25：100 ms 与后续 300 ms 样本的 EWMA 为 150 ms。
        self.runtime.note_message_sent({"type": "telemetry", "seq": 102}, now=11.0)
        self.assertTrue(
            self.runtime.handle_message_ack(
                {"type": "message_ack", "seq": 102},
                now=11.3,
            )
        )
        self.assertAlmostEqual(self.runtime.telemetry()["latency_ms"], 150.0, places=1)
        self.assertEqual(self.runtime.pending_ack_count, 0)

    async def test_pending_ack_table_is_bounded_expires_and_resets(self):
        """ACK 丢失或断线时，测量状态不得无限增长或污染下一连接。"""
        for seq in range(1, 301):
            self.runtime.note_message_sent({"type": "heartbeat", "seq": seq}, now=100.0 + seq / 1000)
        self.assertEqual(self.runtime.pending_ack_count, 256)
        self.assertFalse(
            self.runtime.handle_message_ack(
                {"type": "message_ack", "seq": 1},
                now=100.5,
            )
        )

        # 新记录到来时会顺便清理 30 秒之前未确认的消息。
        self.runtime.note_message_sent({"type": "heartbeat", "seq": 999}, now=131.0)
        self.assertEqual(self.runtime.pending_ack_count, 1)
        self.runtime.handle_message_ack({"type": "message_ack", "seq": 999}, now=131.02)
        self.assertIsNotNone(self.runtime.link_latency_ms)

        await self.runtime.connection_lost()
        self.assertEqual(self.runtime.pending_ack_count, 0)
        self.assertIsNone(self.runtime.link_latency_ms)

    async def test_receive_loop_routes_ack_without_breaking_commands(self):
        """ACK 和下行命令共用 WebSocket 时，ACK 不应吞掉后续控制指令。"""
        seq = 88
        self.runtime.note_message_sent(
            {"type": "heartbeat", "seq": seq},
            now=asyncio.get_running_loop().time() - 0.01,
        )

        class IncomingWebSocket:
            def __init__(self, messages):
                self.messages = iter(messages)

            def __aiter__(self):
                return self

            async def __anext__(self):
                try:
                    return json.dumps(next(self.messages), ensure_ascii=False)
                except StopIteration as exc:
                    raise StopAsyncIteration from exc

        websocket = IncomingWebSocket([
            {"type": "message_ack", "seq": seq},
            command("stop_robot", {}, command_id="cmd-after-ack", mission_id=None),
        ])
        client = GatewayClient(self.config, self.runtime)
        await client._receive_loop(websocket, self.send)

        self.assertIsNotNone(self.runtime.link_latency_ms)
        result = next(item for item in self.messages if item.get("command_id") == "cmd-after-ack")
        self.assertEqual(result["status"], "SUCCEEDED")

    async def test_clean_websocket_close_ends_session(self):
        class ClosingWebSocket:
            def __init__(self):
                self.sent = []

            async def __aenter__(self):
                return self

            async def __aexit__(self, *_):
                return False

            async def send(self, payload):
                self.sent.append(json.loads(payload))

            async def recv(self):
                return json.dumps({"type": "hello_ack", "protocol_version": "2.1"})

            def __aiter__(self):
                return self

            async def __anext__(self):
                raise StopAsyncIteration

        websocket = ClosingWebSocket()
        client = GatewayClient(self.config, self.runtime)
        with patch("edge_gateway.client.websockets.connect", return_value=websocket):
            await asyncio.wait_for(client._run_session(), timeout=0.2)


if __name__ == "__main__":
    unittest.main()
