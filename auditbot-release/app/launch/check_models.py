"""Strict online planning check: no ROS, motion, cache, or offline fallback."""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import tempfile
import time
import urllib.error

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.gate import check_plan
from brain.planner import Planner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(ROOT / "brain/config.yaml"))
    parser.add_argument("--instruction", default="到A区然后返回起点；只导航，不扫描或拍照")
    parser.add_argument("--output", help="不含密钥的JSON检查记录")
    args = parser.parse_args()
    report = {"time": datetime.now(timezone.utc).isoformat(), "ok": False,
              "instruction": args.instruction, "executed_motion": False}
    start = time.monotonic()
    try:
        from brain.configuration import load_config
        cfg = load_config(args.config)
        with tempfile.TemporaryDirectory(prefix="auditbot-model-check-") as directory:
            planner = Planner(cfg, root=directory)
            report.update(provider=planner.settings.provider, model=planner.model,
                          endpoint=planner.base_url, key_present=bool(planner.api_key))
            # Deliberately bypass plan(), which can fall back to cache/offline.
            plan, reason = planner._llm(args.instruction)
            gate = check_plan(plan, cfg)
            report.update(source="llm", plan=plan, reason=reason, gate_passed=gate.passed,
                          gate_checks=gate.checks, usage=planner.last_usage, ok=gate.passed)
    except urllib.error.HTTPError as error:
        report.update(error="HTTPError", http_status=error.code)
        error.close()
    except Exception as error:
        # Do not print remote response bodies, request headers, or exception URLs.
        report.update(error=type(error).__name__)
    report["latency_s"] = round(time.monotonic() - start, 3)
    content = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        path = Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content + "\n", encoding="utf-8")
    print(content)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
