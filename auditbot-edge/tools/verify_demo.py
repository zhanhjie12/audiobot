"""验证模拟串口、视觉处理及 Agent 任务，无需连接实车或模型服务。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEMO_TESTS = (
    "test_direct_control.py",
    "test_c05_c06_c08.py",
    "test_agent_runtime.py",
)


def main() -> int:
    sys.path.insert(0, str(PROJECT_ROOT))
    tests_dir = PROJECT_ROOT / "tests"
    cases = unittest.TestSuite(
        unittest.TestLoader().discover(str(tests_dir), pattern=pattern)
        for pattern in DEMO_TESTS
    )
    if not cases.countTestCases():
        print("No demo regression tests were discovered.", file=sys.stderr)
        return 1
    return 0 if unittest.TextTestRunner(verbosity=2).run(cases).wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
