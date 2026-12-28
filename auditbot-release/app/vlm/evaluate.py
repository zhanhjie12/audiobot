"""Run the same question on all original frames and score cup/bottle presence."""
import argparse
import json
from pathlib import Path
import tempfile

from .core import DEFAULT_QUESTION, ModelError, infer, local, prepare, settings
from .extract import SAMPLES
from .server import data_dir

# Manual annotations. Never injected into the prompt.
TRUTH = {"a": {"bottle"}, "b": {"bottle"}, "wall": set(), "detail": {"cup", "bottle"},
         "wide": {"cup", "bottle"}}
ALIASES = {"cup": "cup", "mug": "cup", "water cup": "cup", "bottle": "bottle",
           "water bottle": "bottle", "plastic bottle": "bottle"}


def score(record, key):
    labels = [obj["name"].strip().lower() for obj in record["result"]["objects"]]
    seen = {ALIASES[label] for label in labels if label in ALIASES}
    return {"sample": key, "expected": sorted(TRUTH[key]), "seen": sorted(seen),
            "match": seen == TRUTH[key], "latency_ms": record["latency_ms"]}


def evaluate(folder, cfg):
    rows = []
    for key, *_ in SAMPLES:
        image = prepare((folder / f"{key}.jpg").read_bytes())
        report = infer(cfg, image, DEFAULT_QUESTION)
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=folder, delete=False) as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        Path(f.name).replace(folder / f"{key}.json")
        rows.append(score(report, key))
        print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
    return rows


def run_check(folder, cfg):
    rows = evaluate(folder, cfg)
    print(f"有效结果 {len(rows)}，杯瓶类别集合完全相符 {sum(r['match'] for r in rows)}/{len(rows)}")
    if not all(r["match"] for r in rows):
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=data_dir())
    parser.add_argument("--allow-remote", action="store_true", help="允许向已配置的远程接口发送五张样本")
    args = parser.parse_args()
    try:
        cfg = settings()
        if not local(cfg.base_url) and not args.allow_remote:
            parser.error("外部服务需要显式指定 --allow-remote")
        run_check(args.data, cfg)
    except (ValueError, ModelError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
