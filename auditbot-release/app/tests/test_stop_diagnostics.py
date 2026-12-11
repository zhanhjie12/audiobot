"""Specific stop evidence stays truthful after the initiating fault has changed."""
import copy
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from safety.diagnostics import describe, issue, localization_issue, reason_issue, stream_issue, tf_issue
from safety.policy import SafetyPolicy, Velocity

CFG=yaml.safe_load((Path(__file__).resolve().parents[1]/'brain/config_exhibit.yaml').read_text())


def amcl(x=.01,y=.01,yaw=.02,stamp=100,frame='map'):
    cov=[0.]*36
    cov[0],cov[7],cov[35]=x,y,yaw
    return NS(header=NS(frame_id=frame,stamp=NS(sec=stamp,nanosec=0)),
        pose=NS(covariance=cov,pose=NS(position=NS(x=.8,y=1.2),orientation=NS(x=0.,y=0.,z=0.,w=1.))))


def test_amcl_covariance_reports_axis_value_threshold_and_units():
    d=localization_issue(amcl(.04155),100,CFG['safety'])
    assert d['code']=='amcl_covariance'
    assert all(text in describe(d) for text in ('X','0.04155','0.04000','m²','20.4厘米','不是实测'))
    assert d['values']['axes']['X']['variance']==.04155
    assert '初始位姿' in d['recovery']


def test_multiple_bad_axes_and_yaw_are_reported_together():
    d=localization_issue(amcl(y=.05,yaw=.13),100,CFG['safety'])
    assert all(text in d['detail'] for text in ('Y','航向','0.05000','0.13000','0.12000','rad²'))


@pytest.mark.parametrize('msg,now,code',[(amcl(stamp=97),100,'amcl_stamp'),(amcl(stamp=101),100,'amcl_stamp'),
    (amcl(frame='odom'),100,'amcl_frame'),(amcl(x=math.nan),100,'amcl_invalid')])
def test_time_frame_and_nonfinite_failures_are_distinct(msg,now,code):
    assert localization_issue(msg,now,CFG['safety'])['code']==code


def test_existing_covariance_limits_are_not_relaxed():
    assert localization_issue(amcl(.04,.04,.12),100,CFG['safety']) is None
    assert localization_issue(amcl(.04001),100,CFG['safety'])
    assert localization_issue(amcl(yaw=.12001),100,CFG['safety'])


@pytest.mark.parametrize('map_age,pose_age,code',[(2.1,.01,'map_tf_stale'),(-1.6,.01,'map_tf_stale'),
    (0,.501,'base_tf_stale'),(0,-.11,'base_tf_stale')])
def test_tf_failures_identify_the_actual_transform(map_age,pose_age,code):
    d=tf_issue(map_age,pose_age)
    assert d['code']==code and '秒' in d['detail']


def test_receive_age_and_source_age_are_both_visible():
    d=stream_issue('odom',99.99,98.,100.,100.,.3)
    assert d['code']=='odom_stale'
    assert '0.010' in d['detail'] and '2.000' in d['detail'] and '0.300' in d['detail']
    assert stream_issue('scan',None,None,100,100,.5)['code']=='scan_missing'


def test_fault_snapshot_does_not_change_when_localization_recovers_or_motor_stops():
    p=SafetyPolicy(CFG)
    p.estop=False
    p.pose=(.8,.8,0)
    d=localization_issue(amcl(.04155),100,CFG['safety'])
    p.sample('pose',100,False,d)
    p.latch('pose_stale')
    original=copy.deepcopy(p.stop_snapshot)
    p.sample('pose',101,True)
    p.latch('motor_estop')
    p.latch('operator_estop')
    assert p.stop_snapshot==original and p.stop_reason=='pose_stale'
    assert p.stop_snapshot['diagnostic']['code']=='amcl_covariance'
    assert p.evaluate(101)[0]==Velocity()
    json.dumps(p.stop_snapshot,allow_nan=False)


def robot_fixture():
    module=pytest.importorskip('brain.ros_robot')
    robot=object.__new__(module.RosRobot)
    robot.cfg=copy.deepcopy(CFG)
    robot.real=robot.cfg['real']
    robot._received={key:time.monotonic() for key in ('pose','odom','scan','motor','safety')}
    robot._stamps={key:100. for key in ('pose','odom','scan')}
    robot.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000))
    robot._motor={'ready':True,'fault':'none','estop':True,'key1':False}
    robot._safety={'ready':True,'estop':True,'stop_reason':'operator_estop'}
    robot._localization_valid=True
    robot._localization_diagnostic=robot._pose_diagnostic=robot._first_stop_diagnostic=None
    robot.last_failure_reason=''
    robot._stop_requested=robot._estop=True
    robot._release_requested_at=None
    robot.navigation_clear=lambda:True
    return robot


def test_brain_original_amcl_cause_wins_over_later_browser_and_motor_state():
    robot=robot_fixture()
    robot._on_localization(amcl(.04155))
    robot.note_stop_reason('导航执行中止')
    first=copy.deepcopy(robot._first_stop_diagnostic)
    robot._on_localization(amcl())
    robot._safety.update(ready=False,ready_reason='operator_stale',
        current_diagnostic=stream_issue('operator',97,None,100,100,2))
    robot.note_stop_reason('控制页面已断开',code='operator_stale')
    status=robot.stop_status()
    assert status['first_stop_diagnostic']==first
    assert status['first_stop_reason']=='amcl_covariance'
    assert status['current_diagnostic']['code']=='operator_stale'
    assert '0.04155' in status['detail'] and not status['release_ready']


def test_reason_is_cleared_only_after_both_real_release_acknowledgements():
    robot=robot_fixture()
    robot.note_stop_reason('点击急停',code='operator_estop')
    robot._release_requested_at=time.monotonic()
    robot._received['motor']=robot._release_requested_at-1
    robot._on_state('safety',NS(data=json.dumps({'estop':False,'ready':True})))
    assert robot._first_stop_diagnostic and robot._stop_requested
    robot._on_state('motor',NS(data=json.dumps({'estop':False,'key1':False,'ready':True,'fault':'none'})))
    assert robot._first_stop_diagnostic is None and not robot._stop_requested
    assert robot.last_failure_reason==''


def test_safety_gate_snapshot_survives_gate_reset_until_motor_acknowledges():
    robot=robot_fixture()
    d=localization_issue(amcl(.04155),100,CFG['safety'])
    robot._on_state('safety',NS(data=json.dumps({'estop':True,'ready':False,
        'stop_diagnostic':d,'stop_snapshot':{'monotonic_s':time.monotonic()}})))
    assert robot._first_stop_diagnostic['code']=='amcl_covariance'
    robot._release_requested_at=time.monotonic()
    robot._received['motor']=robot._release_requested_at-1
    robot._on_state('safety',NS(data=json.dumps({'estop':False,'ready':True,'stop_diagnostic':None,'stop_snapshot':{}})))
    assert robot.stop_status()['first_stop_reason']=='amcl_covariance'
    robot._on_state('motor',NS(data=json.dumps({'estop':False,'key1':False,'ready':True,'fault':'none'})))
    assert robot._first_stop_diagnostic is None


def test_detailed_release_refusal_is_available_to_page_and_health(tmp_path):
    from bridge.mock_robot import MockRobot
    from bridge.web_bridge import create_runtime
    robot=MockRobot(CFG,str(tmp_path/'snaps'))
    d=localization_issue(amcl(.04155),100,CFG['safety'])
    robot.stop_status=lambda:{'estop':True,'release_ready':False,'release_pending':False,
        'reason':d['code'],'current_diagnostic':d,'first_stop_diagnostic':d,'detail':describe(d)}
    app,sio,runtime=create_runtime(CFG,robot,root=tmp_path)
    client=sio.test_client(app)
    try:
        client.emit('claim',{},callback=True)
        reply=client.emit('estop',{'on':False},callback=True)
        assert not reply['ok'] and '0.04155' in reply['message']
        data=app.test_client().get('/health').json
        assert data['stop_status']['current_diagnostic']['code']=='amcl_covariance'
    finally:
        client.disconnect()


def test_diagnostic_formatting_failure_never_prevents_latching():
    policy=SafetyPolicy(CFG)
    policy.estop=False
    policy.explain=lambda *_: (_ for _ in ()).throw(ValueError('bad diagnostic'))
    policy.latch('fence')
    assert policy.estop and policy.evaluate(time.monotonic())[0]==Velocity()


def test_diagnostic_collection_failure_never_prevents_robot_stop():
    robot=robot_fixture()
    requests=[]
    robot.note_stop_reason=lambda *_: (_ for _ in ()).throw(ValueError('bad diagnostic'))
    robot.get_logger=lambda:NS(error=lambda *_:None)
    robot.set_estop=lambda on:requests.append(on)
    assert robot._fail('original failure') is False
    assert requests==[True] and robot.last_failure_reason=='original failure'


@pytest.mark.parametrize('variance,valid',[(.04155,False),(.01,True)])
def test_safety_gate_adapter_keeps_covariance_evidence_and_stationary_tf_behavior(variance,valid):
    module=pytest.importorskip('safety.safety_gate_node')
    gate=object.__new__(module.SafetyGate)
    gate.policy=SafetyPolicy(CFG)
    gate.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000))
    gate.on_localization(amcl(variance))
    # AMCL may not publish another pose while stationary; new TF is still checked.
    gate.get_clock=lambda:NS(now=lambda:NS(nanoseconds=103_000_000_000))
    transform=NS(header=NS(stamp=NS(sec=102,nanosec=900_000_000)),
        transform=NS(translation=NS(x=.8,y=.8),rotation=NS(x=0.,y=0.,z=0.,w=1.)))
    gate.buffer=NS(lookup_transform=lambda *_:transform)
    gate.update_pose()
    assert (gate.policy.samples['pose'] is not None)==valid
    if not valid:
        assert gate.policy.explain('pose_stale',time.monotonic())['code']=='amcl_covariance'
