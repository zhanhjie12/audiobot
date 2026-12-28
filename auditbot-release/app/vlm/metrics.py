"""Summarize measured client latencies, never mixing startup or failed runs."""
import json
import math
from pathlib import Path
import statistics


def stats(values):
    ordered = sorted(values)
    if not ordered:
        return None
    return {"count": len(ordered), "mean_ms": round(statistics.mean(ordered), 1),
            "median_ms": statistics.median(ordered), "p95_ms": ordered[math.ceil(.95 * len(ordered))-1],
            "max_ms": ordered[-1]}


def summarize(root, results, info):
    rows = []
    for case in results:
        for d in case["decisions"]:
            rows.append({"case": case["case"], **{k: d[k] for k in (
                "action", "image_sha256", "capture_ms", "inference_ms", "frame_ms")}})
    summary = {**info, "passed": all(case["passed"] for case in results), "samples": rows}
    if summary["passed"]:
        for key in ("inference", "capture", "frame"):
            summary[key] = stats([r[key + "_ms"] for r in rows])
    Path(root, "performance.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf8")
    return summary
