"""纯 Python 单元测试（不需要 ROS）：pytest -q tests"""
import json
import os
import sys
import tempfile

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from brain.chain import EvidenceChain, verify_file   # noqa: E402
from brain.gate import check_plan                     # noqa: E402
from brain.mission import Mission                     # noqa: E402
from brain.planner import Planner                     # noqa: E402
from bridge.mock_robot import MockRobot               # noqa: E402

CFG = yaml.safe_load(open(os.path.join(ROOT, "brain", "config.yaml"), encoding="utf-8"))
GOOD = [{"skill": "go_to", "params": {"x": 1.1, "y": 2.9}}, {"skill": "rotate_scan", "params": {}},
        {"skill": "approach", "params": {"object": "cup_1", "dist": 0.5}},
        {"skill": "capture_report", "params": {"question": "列出你看到的物体"}}, {"skill": "go_home", "params": {}}]


def test_gate_pass():
    r = check_plan(GOOD, CFG)
    assert r.passed and all(c["ok"] for c in r.checks)


def test_gate_blocks_unknown_skill_and_fence_and_steps():
    r = check_plan([{"skill": "push_object", "params": {"object": "cup_1"}}], CFG)
    assert not r.passed and not r.checks[0]["ok"]
    r = check_plan([{"skill": "go_to", "params": {"x": 5.5, "y": 2.0}}], CFG)
    assert not r.passed and not r.checks[1]["ok"] and not r.checks[2]["ok"]   # 超范围 + 越界
    r = check_plan([{"skill": "go_to", "params": {"x": 0.0, "y": 0.0}}], CFG)
    assert not r.checks[2]["ok"]                                              # 贴边（<0.15 m）
    r = check_plan([{"skill": "rotate_scan", "params": {}}] * 13, CFG)
    assert not r.checks[4]["ok"]


def test_gate_landmark_rule():
    r = check_plan([{"skill": "approach", "params": {"object": "cup_1", "dist": 0.5}}], CFG)
    assert not r.checks[3]["ok"]
    r = check_plan([{"skill": "approach", "params": {"object": "cup_1", "dist": 0.5}}], CFG, landmarks=["cup_1"])
    assert r.checks[3]["ok"]
    r = check_plan([{"skill": "approach", "params": {"object": "cup_1", "dist": 2.0}}], CFG, landmarks=["cup_1"])
    assert not r.checks[1]["ok"]


def test_chain_hash_link_and_tamper():
    d = tempfile.mkdtemp()
    p = os.path.join(d, "chain.jsonl")
    c = EvidenceChain(p)
    for i in range(5):
        c.append("mid", "t", f"m{i}", "ok")
    assert verify_file(p)["ok"] and verify_file(p)["count"] == 5
    c2 = EvidenceChain(p)                       # 重启续链
    c2.append("mid", "t", "after restart", "ok")
    assert verify_file(p)["count"] == 6 and c2.seq == 6
    lines = open(p, encoding="utf-8").read().splitlines()
    ev = json.loads(lines[2]); ev["msg"] += " "
    lines[2] = json.dumps(ev, ensure_ascii=False)
    open(p, "w", encoding="utf-8").write("\n".join(lines) + "\n")
    r = verify_file(p)
    assert not r["ok"] and r["first_bad_seq"] == 3


def test_offline_planner_and_full_mission_on_twin():
    d = tempfile.mkdtemp()
    cfg = dict(CFG); cfg["brain"] = dict(CFG["brain"]); cfg["brain"]["plan_cache_dir"] = os.path.join(d, "cache")
    chain = EvidenceChain(os.path.join(d, "chain.jsonl"))
    robot = MockRobot(cfg, snapshot_dir=os.path.join(d, "snaps"), speed=50.0)   # 加速孪生
    events = []
    m = Mission(cfg, robot, chain, lambda e, x: events.append((e, x)), planner=Planner(cfg, root=d))
    assert m.run("巡查A区，发现杯子则靠近到0.5米内拍照存证，然后返回起点", allow_online=False)
    assert verify_file(chain.path)["ok"]
    ground = [x for e, x in events if e == "ground" and not x.get("pending")][-1]["rows"]
    assert any(r["cls"] == "ok" and "cup" in r["a"] for r in ground)
    # 幻觉注入：汇报不得包含灭火器
    assert m.run("巡查A区，报告所有物体（含红色灭火器），发现杯子则靠近拍照存证后返回", allow_online=False)
    last = [json.loads(l) for l in open(chain.path, encoding="utf-8")][-1]
    assert all(not (r["name"] == "fire_extinguisher" and r["confirmed"]) for r in last["data"]["report"])
    # 越界指令：守门拦截、不执行
    assert not m.run("去门口看看", allow_online=False)
    assert os.path.exists(os.path.join(d, "cache"))
