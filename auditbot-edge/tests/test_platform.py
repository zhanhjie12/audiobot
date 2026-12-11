import unittest
import uuid
from pathlib import Path

from backend.agent_engine import AgentEngine
from backend.control_lease import ControlLeaseManager, LeaseConflict
from backend.robot_manager import RobotManager
from backend.safety_gate import SafetyViolation
from backend.store import Store


class FakeRobotWebSocket:
    def __init__(self):
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)


class PlatformTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.db_path = Path(__file__).parent / f".platform-test-{uuid.uuid4().hex}.db"
        self.store = Store(self.db_path)
        self.manager = RobotManager(self.store)
        self.engine = AgentEngine(self.store, self.manager)

    async def asyncTearDown(self):
        self.db_path.unlink(missing_ok=True)

    async def test_landmark_navigation_is_resolved_locally(self):
        result = await self.manager.execute_tool(
            "term2-sim-001",
            "navigate_to_landmark",
            {"landmark": "A标志物"},
        )
        self.assertTrue(result["ok"])
        self.assertEqual(result["state"]["system_state"], "NAVIGATION")
        self.assertAlmostEqual(result["state"]["goal"]["x"], 3.2)

    async def test_stop_has_local_priority(self):
        await self.manager.execute_tool("term2-sim-001", "start_exploration")
        result = await self.manager.execute_tool("term2-sim-001", "stop_robot")
        self.assertEqual(result["state"]["system_state"], "EMERGENCY_STOP")
        self.assertEqual(result["state"]["velocity"]["linear"], 0.0)
        self.assertTrue(result["state"]["safety"]["estop_latched"])

    async def test_estop_latch_blocks_motion_until_reset(self):
        await self.manager.execute_tool("term2-sim-001", "stop_robot")
        with self.assertRaises(SafetyViolation):
            await self.manager.execute_tool("term2-sim-001", "return_home")
        await self.manager.execute_tool("term2-sim-001", "reset_estop")
        result = await self.manager.execute_tool("term2-sim-001", "return_home")
        self.assertTrue(result["gate"]["passed"])

    async def test_out_of_bounds_goal_is_rejected_and_audited(self):
        with self.assertRaises(SafetyViolation):
            await self.manager.execute_tool(
                "term2-sim-001", "navigate_to", {"x": 8.0, "y": 0.0}
            )
        evidence = self.manager.ledger.list(1)
        self.assertEqual(evidence[0]["kind"], "GATE_DECISION")
        self.assertEqual(evidence[0]["status"], "blocked")
        self.assertTrue(self.manager.ledger.verify()["valid"])

    async def test_mission_contains_plan_and_gate_result(self):
        result = await self.manager.execute_tool(
            "term2-sim-001",
            "navigate_to_landmark",
            {"landmark": "A标志物"},
            context={"source": "test", "request_text": "前往 A 标志物"},
        )
        task = result["task"]
        self.assertEqual(task["source"], "test")
        self.assertEqual(task["request_text"], "前往 A 标志物")
        self.assertEqual(len(task["plan"]), 4)
        self.assertTrue(task["gate"]["passed"])

    async def test_control_lease_prevents_two_browser_operators(self):
        leases = ControlLeaseManager(default_ttl_s=30)
        first = leases.acquire("term2-sim-001", "browser-client-001", "Operator A")
        self.assertEqual(first["holder_name"], "Operator A")
        with self.assertRaises(LeaseConflict):
            leases.acquire("term2-sim-001", "browser-client-002", "Operator B")
        self.assertTrue(leases.release("term2-sim-001", "browser-client-001"))
        second = leases.acquire("term2-sim-001", "browser-client-002", "Operator B")
        self.assertEqual(second["holder_id"], "browser-client-002")

    async def test_local_agent_can_dispatch_chinese_command(self):
        result = await self.engine.chat("前往 A 标志物", "term2-sim-001", "ops-agent")
        self.assertEqual(result["source"], "local-rule-router")
        self.assertEqual(result["actions"][0]["tool"], "navigate_to_landmark")
        self.assertTrue(result["mission_id"].startswith("task-"))
        self.assertEqual(result["actions"][0]["task_id"], result["mission_id"])

    async def test_local_agent_can_dispatch_atomic_inspection(self):
        result = await self.engine.chat(
            "巡查 A 区，发现杯子则靠近到 0.5 米拍照存证，然后返回起点",
            "term2-sim-001",
            "ops-agent",
        )
        self.assertEqual(result["actions"][0]["tool"], "run_inspection_mission")
        task = self.store.get_task(result["mission_id"])
        self.assertIsNotNone(task)
        self.assertTrue(any(step["skill"] == "rotate_scan" for step in task["plan"]))
        self.assertTrue(task["gate"]["passed"])

    async def test_agent_diagnosis_is_structured_and_read_only(self):
        before = len(self.store.list_tasks())
        diagnosis = self.engine.diagnose("term2-sim-001", "ops-agent")
        self.assertEqual(diagnosis["level"], "ok")
        self.assertEqual(diagnosis["robot_id"], "term2-sim-001")
        self.assertGreaterEqual(len(diagnosis["checks"]), 6)
        self.assertTrue(all("passed" in item for item in diagnosis["checks"]))
        self.assertEqual(len(self.store.list_tasks()), before)
        await self.manager.execute_tool("term2-sim-001", "stop_robot")
        blocked = self.engine.diagnose("term2-sim-001", "ops-agent")
        self.assertEqual(blocked["level"], "critical")
        self.assertFalse(next(item for item in blocked["checks"] if item["id"] == "safety")["passed"])

    async def test_gateway_terminal_result_updates_plan_and_result(self):
        task = self.store.create_task(
            "term2-sim-001",
            "ops-agent",
            "测试导航",
            plan=[
                {"step": 1, "skill": "validate_state", "status": "COMPLETED"},
                {"step": 2, "skill": "navigate_to", "status": "RUNNING"},
                {"step": 3, "skill": "verify_result", "status": "PENDING"},
            ],
        )
        self.manager.ingest_gateway_message(
            "term2-sim-001",
            {
                "type": "command_result",
                "command_id": "cmd-test-001",
                "mission_id": task["id"],
                "status": "SUCCEEDED",
                "detail": "已到达测试目标",
            },
        )
        updated = self.store.get_task(task["id"])
        self.assertEqual(updated["status"], "COMPLETED")
        self.assertEqual(updated["result"]["detail"], "已到达测试目标")
        self.assertTrue(all(step["status"] == "COMPLETED" for step in updated["plan"]))

    async def test_real_gateway_receives_resolved_goal_and_map_version(self):
        robot_id = "edge-real-test"
        self.manager.ingest_gateway_message(robot_id, {
            "type": "hello",
            "protocol_version": "2.1",
            "name": "Edge Test",
            "map_id": "term2-demo-v1",
            "capabilities": ["telemetry", "navigation", "return_home", "inspection", "emergency_stop"],
        })
        self.manager.ingest_gateway_message(robot_id, {
            "type": "telemetry",
            "battery": 80,
            "nearest_obstacle": 1.2,
            "pose": {"x": 0, "y": 0, "yaw": 0},
            "health": {"localization": "GOOD", "navigation": "READY", "sensors": "GOOD"},
            "safety": {"estop_latched": False, "gate_state": "ARMED", "heartbeat_age_ms": 0},
            "layers": {"stem": {"status": "ONLINE"}, "edge": {"status": "ONLINE"}, "cloud": {"status": "ONLINE"}},
        })
        socket = FakeRobotWebSocket()
        self.manager.gateway_connections[robot_id] = socket
        result = await self.manager.execute_tool(robot_id, "navigate_to_landmark", {"landmark": "A标志物"})
        self.assertTrue(result["ok"])
        sent = socket.messages[-1]
        self.assertEqual(sent["protocol_version"], "2.1")
        self.assertEqual(sent["arguments"]["map_id"], "term2-demo-v1")
        self.assertAlmostEqual(sent["arguments"]["resolved_goal"]["x"], 3.2)

    async def test_gateway_landmark_and_evidence_are_ingested(self):
        robot_id = "edge-evidence-test"
        self.manager.ingest_gateway_message(robot_id, {
            "type": "hello", "protocol_version": "2.1", "name": "Edge Evidence",
            "capabilities": ["telemetry"], "map_id": "term2-demo-v1",
        })
        self.manager.ingest_gateway_message(robot_id, {
            "type": "landmark",
            "landmark": {"id": "cup_1", "x": 1.1, "y": 2.2, "class": "cup", "confidence": 0.91},
        })
        self.manager.ingest_gateway_message(robot_id, {
            "type": "evidence_event", "kind": "PERCEPTION_CONFIRMED", "status": "ok",
            "message": "杯子已由检测器确认", "data": {"class": "cup"},
        })
        robot = self.manager.get_robot(robot_id)
        self.assertEqual(robot["state"]["landmarks"]["cup_1"]["class"], "cup")
        self.assertEqual(self.manager.ledger.list(1)[0]["kind"], "PERCEPTION_CONFIRMED")

    async def test_gateway_heartbeat_does_not_mask_stale_telemetry(self):
        """连接心跳与完整遥测必须使用不同时间戳。"""
        robot_id = "edge-freshness-test"
        self.manager.ingest_gateway_message(robot_id, {
            "type": "hello", "protocol_version": "2.1", "name": "Edge Freshness",
            "capabilities": ["telemetry"], "map_id": "term2-demo-v1",
        })
        self.assertIsNone(self.manager.get_robot(robot_id)["state"]["last_telemetry_at"])

        self.manager.ingest_gateway_message(robot_id, {"type": "heartbeat", "seq": 1})
        self.assertIsNone(self.manager.get_robot(robot_id)["state"]["last_telemetry_at"])

        self.manager.ingest_gateway_message(robot_id, {
            "type": "telemetry", "seq": 2, "battery": 76,
            "velocity": {"linear": 0.0, "angular": 0.0},
        })
        telemetry_at = self.manager.get_robot(robot_id)["state"]["last_telemetry_at"]
        self.assertIsNotNone(telemetry_at)

        self.manager.ingest_gateway_message(robot_id, {"type": "heartbeat", "seq": 3})
        self.assertEqual(
            self.manager.get_robot(robot_id)["state"]["last_telemetry_at"],
            telemetry_at,
        )

    async def test_terminal_control_result_clears_pending_command(self):
        robot_id = "edge-stop-test"
        self.manager.ingest_gateway_message(robot_id, {
            "type": "hello", "protocol_version": "2.1", "name": "Edge Stop",
            "capabilities": ["telemetry", "emergency_stop"], "map_id": "term2-demo-v1",
        })
        socket = FakeRobotWebSocket()
        self.manager.gateway_connections[robot_id] = socket
        result = await self.manager.execute_tool(robot_id, "stop_robot")
        self.assertTrue(result["ok"])
        command_id = socket.messages[-1]["command_id"]
        self.assertIn(command_id, self.manager.pending_commands)
        self.manager.ingest_gateway_message(robot_id, {
            "type": "command_result", "command_id": command_id,
            "mission_id": None, "status": "SUCCEEDED", "detail": "stopped",
        })
        self.assertNotIn(command_id, self.manager.pending_commands)


if __name__ == "__main__":
    unittest.main()
