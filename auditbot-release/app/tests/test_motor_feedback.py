"""Corrupt packets do not refresh feedback; valid faults still stop immediately."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
import yaml

module=pytest.importorskip('safety.safety_gate_node')
from safety.policy import SafetyPolicy, Velocity


def gate(monkeypatch):
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'brain/config_exhibit.yaml').read_text())
    p=SafetyPolicy(cfg);p.output_owned=True;p.pose=(.5,.5,0)
    motor={'ready':True,'fault':'none','estop':False,'key1':False}
    p.motor=motor.copy()
    for name in ('brain','operator','odom','scan','pose','motor'):p.sample(name,100)
    assert p.reset(100)
    node=SimpleNamespace(policy=p,release_deadline=0,invalid_motor_packets=0)
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:100.2))
    return node,motor


@pytest.mark.parametrize('payload',['{bad','[]','{"ready":true}', '{"fault":"a\x00b"}'])
def test_invalid_packet_does_not_clear_or_refresh_valid_feedback(monkeypatch,payload):
    n,m=gate(monkeypatch)
    module.SafetyGate.on_motor(n,SimpleNamespace(data=payload))
    assert n.policy.motor==m and n.policy.samples['motor']==100
    assert n.invalid_motor_packets==1
    n.policy.receive(Velocity(.05),100.2)
    assert n.policy.evaluate(100.2)[0].x==.05
    for key in ('brain','operator','odom','scan','pose'):n.policy.sample(key,101.51)
    assert n.policy.evaluate(101.51)[0]==Velocity()
    assert n.policy.estop and n.policy.stop_reason=='motor_stale'


def test_valid_hardware_stop_is_not_filtered(monkeypatch):
    n,m=gate(monkeypatch);m['key1']=True
    module.SafetyGate.on_motor(n,SimpleNamespace(data=json.dumps(m)))
    assert n.policy.estop and n.policy.stop_reason=='physical_estop'


def test_valid_hardware_fault_blocks_output_immediately(monkeypatch):
    n,m=gate(monkeypatch);m['fault']='driver'
    module.SafetyGate.on_motor(n,SimpleNamespace(data=json.dumps(m)))
    assert n.policy.evaluate(100.2)[0]==Velocity()
    assert n.policy.stop_reason=='motor_not_ready'
