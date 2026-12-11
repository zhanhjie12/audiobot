import re
import unittest
from html.parser import HTMLParser
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FRONTEND = ROOT / "frontend"


class IdCollector(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids: set[str] = set()

    def handle_starttag(self, _tag, attrs):
        for name, value in attrs:
            if name == "id" and value:
                self.ids.add(value)


class FrontendContractTest(unittest.TestCase):
    def test_javascript_id_selectors_exist_in_html(self):
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        parser = IdCollector()
        parser.feed(html)
        selectors: set[str] = set()
        for script in (FRONTEND / "js").rglob("*.js"):
            source = script.read_text(encoding="utf-8")
            selectors.update(re.findall(r'\$\("#([A-Za-z0-9_-]+)"\)', source))
        missing = sorted(selectors - parser.ids)
        self.assertEqual(missing, [], f"JavaScript references missing element IDs: {missing}")

    def test_es_module_imports_resolve(self):
        for script in (FRONTEND / "js").rglob("*.js"):
            source = script.read_text(encoding="utf-8")
            for relative in re.findall(r'from\s+["\'](\.[^"\']+)["\']', source):
                target = (script.parent / relative).resolve()
                self.assertTrue(target.exists(), f"Missing module {relative} imported by {script.name}")

    def test_entrypoint_uses_module_script(self):
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        self.assertIn('type="module" src="/static/js/app.js"', html)

    def test_single_page_workbench_contains_all_core_modules(self):
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        modules = set(re.findall(r'data-module="([A-Za-z0-9_-]+)"', html))
        self.assertTrue(
            {"map", "robot-status", "agent-diagnostics", "command-console", "mission-result", "safety"}.issubset(modules)
        )
        self.assertNotIn('class="page"', html)
        self.assertIn('id="emergency-stop"', html)
        self.assertRegex(html, r'id="agent-result"[^>]*aria-live="polite"')

    def test_single_page_has_no_hash_router(self):
        source = (FRONTEND / "js" / "app.js").read_text(encoding="utf-8")
        self.assertNotIn("switchPage", source)
        self.assertNotIn("history.pushState", source)
        self.assertNotIn("location.hash", source)
        self.assertIn("estopPending", source)

    def test_html_ids_are_unique(self):
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        ids = re.findall(r'\bid="([A-Za-z0-9_-]+)"', html)
        duplicates = sorted({item for item in ids if ids.count(item) > 1})
        self.assertEqual(duplicates, [], f"Duplicate element IDs: {duplicates}")

    def test_mission_result_reads_executor_result(self):
        source = (FRONTEND / "js" / "modules" / "missions.js").read_text(encoding="utf-8")
        self.assertIn("task.result", source)
        self.assertIn("task.detail", source)

    def test_monitoring_panel_covers_vehicle_and_link_health(self):
        """防止后续改版误删真实车联调必须保留的遥测指标。"""
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        source = (FRONTEND / "js" / "modules" / "cockpit.js").read_text(encoding="utf-8")
        self.assertIn('id="telemetry-summary"', html)
        for label in ["线速度", "角速度", "运行状态", "电池电量", "通信延迟", "遥测新鲜度", "最近障碍物"]:
            self.assertIn(label, source)
        self.assertIn("WebSocket 往返时间（RTT）", source)
        self.assertIn("finiteNumber(s.latency_ms)", source)
        state_source = (FRONTEND / "js" / "state.js").read_text(encoding="utf-8")
        self.assertIn("last_telemetry_at", state_source)

    def test_real_robot_connection_ports_are_documented(self):
        """TCP 端口、WebSocket 路径与串口波特率必须在连接区明确区分。"""
        html = (FRONTEND / "index.html").read_text(encoding="utf-8")
        for text in ["TCP 8000", "/ws/platform", "/ws/robot/{robot_id}", "115200 baud", "不是 TCP 端口"]:
            self.assertIn(text, html)


if __name__ == "__main__":
    unittest.main()
