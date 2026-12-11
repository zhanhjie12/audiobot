"""Hardware-independent acceptance checks for the course pipeline."""
import math
import unittest

from backend.plan_auditor import audit_plan
from edge_gateway.semantic_mapping import project_pixel, register_observation
from edge_gateway.vision_core import filter_detections


class VisionTests(unittest.TestCase):
    def test_threshold_nms_and_original_pixels(self):
        rows = [(0, .9, 100, 100, 200, 200), (0, .8, 105, 105, 195, 195),
                (1, .7, 100, 100, 200, 200), (0, .2, 10, 10, 20, 20)]
        result = filter_detections(rows, 640, 480)
        self.assertEqual(len(result), 2)
        self.assertEqual(result[0]['bbox'], [200, 150, 400, 300])
        self.assertEqual([item['class_id'] for item in result], [0, 1])


class MapperTests(unittest.TestCase):
    def test_front_left_right_and_timestamped_merge(self):
        front = project_pixel(320, 640, 640, 500, 320, 0, 0, 0)
        left = project_pixel(220, 640, 640, 500, 320, 0, 0, 0)
        right = project_pixel(420, 640, 640, 500, 320, 0, 0, 0)
        self.assertAlmostEqual(front[0], 1)
        self.assertAlmostEqual(front[1], 0)
        self.assertGreater(left[1], 0)
        self.assertLess(right[1], 0)
        with self.assertRaises(ValueError):
            project_pixel(320, 320, 640, 500, 320, 0, 0, 0)
        objects = []
        first = register_observation(objects, 'cup', 1, 0, .8)
        register_observation(objects, 'cup', 1.1, 0, .9)
        self.assertEqual(len(objects), 1)
        self.assertEqual(first['n_obs'], 2)
        self.assertAlmostEqual(first['x'], 1.05)
        register_observation(objects, 'cup', 2.2, 0, .7)
        self.assertEqual(len(objects), 2)


class AuditTests(unittest.TestCase):
    def setUp(self):
        self.objects = [{'target_id': 'cup-001', 'label': 'cup', 'x': .5,
                         'y': .2, 'state': 'fresh'}]
        self.robot = {'telemetry': {'x': 0, 'y': 0, 'battery_pct': 80}}
        self.step = {'tool': 'navigate_to_target', 'target_id': 'cup-001'}

    def audit(self, **kwargs):
        return audit_plan([self.step], self.objects, self.robot,
                          bounds=(-2, -2, 2, 2), **kwargs)

    def test_four_rule_positive_and_negative_cases(self):
        self.assertTrue(self.audit()['ok'])
        self.assertFalse(audit_plan([self.step], self.objects, self.robot, bounds=None)['ok'])
        self.assertFalse(self.audit(obstacles=[(.5, .2, .2)])['ok'])
        self.objects[0]['state'] = 'stale'
        self.assertFalse(self.audit()['ok'])
        self.objects[0]['state'] = 'fresh'
        self.objects[0]['x'] = math.nan
        self.assertFalse(self.audit()['ok'])
        self.objects[0]['x'] = .5
        self.robot['telemetry']['battery_pct'] = 14
        self.assertFalse(self.audit()['ok'])
        self.robot['telemetry']['battery_pct'] = 80
        self.assertFalse(self.audit(time_budget_s=.01)['ok'])
        self.assertFalse(audit_plan([self.step, {'tool': 'navigate_to_target',
                         'target_id': 'missing'}], self.objects, self.robot,
                         bounds=(-2, -2, 2, 2))['ok'])

    def test_tool_schema_rejects_speed_override(self):
        result = audit_plan([{**self.step, 'speed': 5}], self.objects, self.robot,
                            bounds=(-2, -2, 2, 2))
        self.assertFalse(result['ok'])
        self.assertEqual(result['checks'][0]['rule'], 'schema')


if __name__ == '__main__':
    unittest.main()
