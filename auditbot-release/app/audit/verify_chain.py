#!/usr/bin/env python3
"""裁判工具：独立校验证据链。不依赖看板、不依赖 ROS，一个文件跑完。

用法：
  python audit/verify_chain.py runtime/chain.jsonl                 # 链完整性（哈希链接 + 序号 + 时间戳单调）
  python audit/verify_chain.py runtime/chain.jsonl --truth brain/config.yaml   # 另做接地核对
  python audit/verify_chain.py runtime/chain.jsonl --tamper 7      # 演示：改第 7 条一个字符后再验（展位用）

退出码：0 = 全部通过；1 = 断链；2 = 文件问题。
"""
from __future__ import annotations

import argparse
import json
import math
import hashlib
from pathlib import Path
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from brain.chain import verify_file  # noqa: E402


def verify_attachments(path, directory):
    errors = []
    root = Path(directory).resolve()
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        event = json.loads(line)
        attachment = event.get("data", {}).get("attachment")
        if not attachment:
            continue
        name = attachment.get("name", "")
        file = root / name
        if not name or Path(name).name != name or file.is_symlink() or not file.is_file():
            errors.append(f"seq {event['seq']}: 附件缺失/路径无效 {name}")
        elif hashlib.sha256(file.read_bytes()).hexdigest() != attachment.get("sha256"):
            errors.append(f"seq {event['seq']}: 附件摘要不匹配 {name}")
    return errors


def ground_check(path: str, truth_cfg: str) -> int:
    import yaml
    with open(truth_cfg, encoding="utf-8") as f:
        truth = yaml.safe_load(f)["truth"]
    bad = 0
    with open(path, encoding="utf-8") as f:
        for line in f:
            ev = json.loads(line)
            if ev.get("kind") != "汇报" or "report" not in ev.get("data", {}):
                continue
            print(f"\n[seq {ev['seq']}] 汇报条目接地核对：")
            for r in ev["data"]["report"]:
                px, py = r["pose"]
                red_cup = r["name"] == "red_cup"
                label = "cup" if red_cup else r["name"]
                near = [t for t in truth if t["cls"] == label
                        and (not red_cup or r.get("color") == t.get("color") == "red")
                        and math.hypot(t["x"] - px, t["y"] - py) < 1.2]
                if r["confirmed"] and near:
                    print(f"  ✓ {r['name']:<18} 真值 {near[0]['id']}@({near[0]['x']},{near[0]['y']}) 一致")
                elif r["confirmed"]:
                    print(f"  ✗ {r['name']:<18} 场地真值无此物 → 误报"); bad += 1
                else:
                    print(f"  ⛔ {r['name']:<18} 系统自己已标为未确认（幻觉被拦截，未计入汇报）")
    return bad


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("chain")
    ap.add_argument("--truth", help="config.yaml，含场地真值表")
    ap.add_argument("--snapshots", help="校验照片/汇报附件的内容摘要")
    ap.add_argument("--tamper", type=int, help="演示用：复制一份并篡改第 N 条，验证能否被发现")
    a = ap.parse_args()
    if not os.path.exists(a.chain):
        print("找不到文件", a.chain); return 2

    path = a.chain
    if a.tamper:
        path = a.chain + ".tampered"
        shutil.copy(a.chain, path)
        lines = open(path, encoding="utf-8").read().splitlines()
        ev = json.loads(lines[a.tamper - 1])
        ev["msg"] = ev["msg"] + " "                         # 只多一个空格
        lines[a.tamper - 1] = json.dumps(ev, ensure_ascii=False)
        open(path, "w", encoding="utf-8").write("\n".join(lines) + "\n")
        print(f"已复制并篡改第 {a.tamper} 条（msg 末尾加一个空格）→ {path}")

    r = verify_file(path)
    print(f"证据链 {path}")
    print(f"  条数 {r['count']}  哈希链接 {'✓' if r['ok'] else '✗'}  时间戳单调 {'✓' if r['ok'] else '?'}")
    if not r["ok"]:
        print(f"  ✗ 断链于 seq {r['first_bad_seq']}：{r['reason']}")
        return 1
    print("  ✓ 全链自洽：事件内容字段变更可被定位；请另行比对独立保存的末哈希")
    if a.snapshots:
        errors = verify_attachments(path, a.snapshots)
        if errors:
            print("\n".join(errors))
            return 1
        print("  ✓ 已记录附件的内容摘要一致")
    if a.truth:
        bad = ground_check(path, a.truth)
        print(f"\n接地核对：{'全部一致 ✓' if bad == 0 else f'{bad} 条误报 ✗'}")
        return 0 if bad == 0 else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
