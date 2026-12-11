"""验证地图实体、距离口径以及设备遥测的可信数据边界。"""

import asyncio
import math
import uuid
import unittest
from pathlib import Path

from backend.robot_manager import LANDMARKS, RobotManager
from backend.store import Store
from edge_gateway.adapters import MockRobotAdapter
from edge_gateway.config import EdgeConfig
from robot_obstacles import MAX_OBSTACLES, demo_obstacles, nearest_obstacle_distance, normalize_obstacles


class ObstacleGeometryTest(unittest.TestCase):
    def test_distance_uses_box_surface_and_circle_radius(self):
        box = normalize_obstacles([{"shape": "box", "x": 3, "y": 4, "width": 2, "height": 2}])
        self.assertAlmostEqual(nearest_obstacle_distance({"x": 0, "y": 0}, box), round(math.sqrt(13), 3))
        self.assertEqual(nearest_obstacle_distance({"x": 3, "y": 4}, box), 0)
        circle = normalize_obstacles([{"shape": "circle", "x": 3, "y": 4, "radius": 2}])
        self.assertEqual(nearest_obstacle_distance({"x": 0, "y": 0}, circle), 3)
        self.assertEqual(nearest_obstacle_distance({"x": 3, "y": 4}, circle), 0)
        self.assertIsNone(nearest_obstacle_distance({"x": 0, "y": 0}, []))
        self.assertIsNone(nearest_obstacle_distance({"x": float("nan"), "y": 0}, circle))

    def test_normalization_drops_invalid_geometry_and_unrecognized_fields(self):
        valid = {"id": "crate", "label": "纸箱", "shape": "box", "x": "1.5", "y": 0, "width": 0.6, "height": 0.5}
        records = [
            {**valid, "inject": "not forwarded"},
            {**valid, "x": float("nan")},
            {**valid, "x": float("inf")},
            {**valid, "width": 0},
            {**valid, "height": -1},
            {**valid, "x": True},
            {**valid, "x": 1e9},
            {**valid, "shape": "polygon"},
            None,
            valid,  # 同一 ID 不应渲染两个物体。
        ]
        normalized = normalize_obstacles(records)
        self.assertEqual(len(normalized), 1)
        self.assertEqual(normalized[0]["x"], 1.5)
        self.assertEqual(set(normalized[0]), {"id", "label", "shape", "x", "y", "width", "height"})
        self.assertEqual(normalize_obstacles({"id": "not-an-array"}), [])

    def test_entity_limit_and_demo_instances_are_independent(self):
        records = [{"id": str(i), "shape": "circle", "x": 0, "y": 0, "radius": 0.1} for i in range(500)]
        self.assertEqual(len(normalize_obstacles(records)), MAX_OBSTACLES)
        first = demo_obstacles()
        first[0]["x"] = 1000
        self.assertNotEqual(first, demo_obstacles())

    def test_demo_entities_keep_default_navigation_routes_clear(self):
        # 默认任务仍采用直线运动学，这项检查防止以后调整演示布局时挡住地标路线。
        for start in LANDMARKS.values():
            for goal in LANDMARKS.values():
                for step in range(101):
                    pose = {axis: start[axis] + (goal[axis] - start[axis]) * step / 100 for axis in ("x", "y")}
                    self.assertGreater(nearest_obstacle_distance(pose, demo_obstacles()), 0.35)


class ObstacleIngestionTest(unittest.TestCase):
    def setUp(self):
        self.db_path = Path(__file__).parent / f".obstacles-test-{uuid.uuid4().hex}.db"
        self.store = Store(self.db_path)
        self.manager = RobotManager(self.store)
        self.manager.ingest_gateway_message("real-test", {"type": "hello", "map_id": "map-one"})

    def tearDown(self):
        self.db_path.unlink(missing_ok=True)

    def test_real_car_has_no_invented_entities(self):
        robot = self.manager.get_robot("real-test")
        self.assertEqual(robot["state"]["obstacles"], [])
        self.assertEqual(robot["state"]["obstacle_source"], "unavailable")
        robot = self.manager.ingest_gateway_message("real-test", {"type": "telemetry", "nearest_obstacle": 0.6})
        self.assertEqual(robot["state"]["nearest_obstacle"], 0.6)
        self.assertEqual(robot["state"]["obstacles"], [])

    def test_telemetry_is_normalized_without_replacing_sensor_distance(self):
        robot = self.manager.ingest_gateway_message("real-test", {
            "type": "telemetry", "obstacles": demo_obstacles(), "nearest_obstacle": 0.42,
            "simulated": True, "obstacle_source": "telemetry",
        })
        self.assertFalse(robot["simulated"])
        self.assertEqual(len(robot["state"]["obstacles"]), 4)
        self.assertEqual(robot["state"]["obstacle_source"], "telemetry")
        self.assertEqual(robot["state"]["nearest_obstacle"], 0.42)

    def test_empty_omitted_and_invalid_arrays_do_not_leave_stale_entities(self):
        for update, source in [
            ({"obstacles": []}, "telemetry"),
            ({}, "unavailable"),
            ({"obstacles": None, "obstacle_source": "simulation"}, "unavailable"),
        ]:
            with self.subTest(update=update):
                self.manager.ingest_gateway_message("real-test", {"type": "telemetry", "obstacles": demo_obstacles()})
                robot = self.manager.ingest_gateway_message("real-test", {"type": "telemetry", **update})
                self.assertEqual(robot["state"]["obstacles"], [])
                self.assertEqual(robot["state"]["obstacle_source"], source)

    def test_map_change_and_new_session_clear_previous_entities(self):
        for message in [{"type": "telemetry", "map_id": "map-two"}, {"type": "hello", "map_id": "map-three"}]:
            self.manager.ingest_gateway_message("real-test", {"type": "telemetry", "obstacles": demo_obstacles()})
            robot = self.manager.ingest_gateway_message("real-test", message)
            self.assertEqual(robot["state"]["obstacles"], [])
            self.assertEqual(robot["state"]["obstacle_source"], "unavailable")

    def test_mock_source_is_visible_but_does_not_change_robot_identity(self):
        adapter = MockRobotAdapter(EdgeConfig())
        robot = self.manager.ingest_gateway_message("real-test", {"type": "telemetry", **adapter.snapshot()})
        self.assertEqual(robot["state"]["obstacle_source"], "simulation")
        self.assertFalse(robot["simulated"])

    def test_old_simulation_database_gets_entities_and_current_distance(self):
        # Store 的种子快照仍没有 obstacles；RobotManager 负责旧快照的兼容初始化。
        robot = self.manager.get_robot("term2-sim-001")
        self.assertEqual(len(robot["state"]["obstacles"]), 4)
        self.assertEqual(robot["state"]["obstacle_source"], "simulation")
        self.assertEqual(robot["state"]["nearest_obstacle"], nearest_obstacle_distance(robot["state"]["pose"], robot["state"]["obstacles"]))
        self.assertEqual(len(RobotManager(self.store).get_robot("term2-sim-001")["state"]["obstacles"]), 4)

    def test_simulation_distance_uses_pose_after_current_movement(self):
        state = self.manager.robots["term2-sim-001"]["state"]
        initial_x = state["pose"]["x"]
        state.update({"system_state": "NAVIGATION", "goal": {"x": 1, "y": 0, "initial_distance": 1}})
        initial = state["nearest_obstacle"]
        self.manager._update_simulated_robot("term2-sim-001")
        self.assertGreater(state["pose"]["x"], initial_x)
        self.assertEqual(state["nearest_obstacle"], nearest_obstacle_distance(state["pose"], state["obstacles"]))
        self.assertNotEqual(state["nearest_obstacle"], initial)


class MockObstacleTest(unittest.IsolatedAsyncioTestCase):
    async def test_mock_navigation_updates_distance_and_keeps_entities_fixed(self):
        adapter = MockRobotAdapter(EdgeConfig(), step_s=0)
        initial = adapter.snapshot()
        samples = []

        async def progress(_percent, _detail):
            samples.append(adapter.snapshot())

        await adapter.execute("navigate_to", {"x": 1, "y": 0}, progress, asyncio.Event())
        self.assertTrue(samples)
        for state in samples:
            self.assertEqual(state["obstacles"], initial["obstacles"])
            self.assertEqual(state["nearest_obstacle"], nearest_obstacle_distance(state["pose"], state["obstacles"]))
            self.assertEqual(state["obstacle_source"], "simulation")
        self.assertNotEqual(samples[-1]["nearest_obstacle"], initial["nearest_obstacle"])
        await adapter.close()


if __name__ == "__main__":
    unittest.main()
