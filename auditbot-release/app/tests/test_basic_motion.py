"""Feedback-based basic actions; never instantiate real ROS nodes or drive hardware."""
import copy
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import pytest
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from brain.basic_commands import parse_basic_instruction
from brain.chain import EvidenceChain,verify_file
from brain.gate import check_plan
from brain.mission import Mission
from brain.planner import Planner
from brain.relative_motion import path_inside,forward_progress
from bridge.mock_robot import MockRobot

CFG=yaml.safe_load((ROOT/"brain/config.yaml").read_text())


@pytest.mark.parametrize("text,distance",[("向前运动0.1m",.1),("前进10厘米",.1),("往前走50mm",.05),("请前进0.5米",.5)])
def test_explicit_distance_bypasses_model_and_cache(tmp_path,text,distance):
    planner=Planner(CFG,str(tmp_path))
    planner._llm=lambda _:pytest.fail("explicit action must not call LLM")
    planner.remember(text,[{"skill":"rotate_scan","params":{}}],"old wrong plan")
    plan,_=planner.plan(text)
    assert plan==[{"skill":"move_forward","params":{"distance":distance}}]
    assert planner.last_source=='basic'
    assert check_plan(plan,CFG).passed


@pytest.mark.parametrize("text,angle",[("左转30度",30),("向右转30°",-30),("旋转-90deg",-90),("左转180度",180),
    ("顺时针转100度",-100),("顺时针旋转一百度",-100),("逆时针转100°",100),("逆时针30度",30)])
def test_turn_sign_and_units(text,angle):
    assert parse_basic_instruction(text)[0]==[{"skill":"turn","params":{"angle_deg":angle}}]


@pytest.mark.parametrize("text",["前进","向前一直走","后退10厘米","左转","右转-30度","向前运动0.1m去A区"])
def test_ambiguous_or_unsupported_actions_refused(text):
    assert parse_basic_instruction(text)[0]==[]


@pytest.mark.parametrize("skill,key,value",[("move_forward","distance",.01),("move_forward","distance",.6),
    ("move_forward","distance",True),("move_forward","distance",float('nan')),("turn","angle_deg",0),
    ("turn","angle_deg",4),("turn","angle_deg",181),("turn","angle_deg",float('inf'))])
def test_basic_limits(skill,key,value):
    assert not check_plan([{"skill":skill,"params":{key:value}}],CFG).passed


def test_stop_cannot_be_followed_by_motion():
    plan,_=parse_basic_instruction("前进10厘米，然后停止，再左转30度")
    assert not check_plan(plan,CFG).passed


def test_final_stop_sequence_and_spaced_stop_request():
    plan,_=parse_basic_instruction("前进10厘米，然后左转30度，最后停止")
    assert [s['skill'] for s in plan]==['move_forward','turn','stop']
    assert check_plan(plan,CFG).passed
    assert parse_basic_instruction('请 立即 停止！')[0]==[{'skill':'stop','params':{}}]


def test_stop_feedback_failure_keeps_stop_requested(tmp_path):
    m,robot=mission(tmp_path)
    robot.confirm_stopped=lambda:(_ for _ in ()).throw(RuntimeError('feedback failed'))
    assert not m.request_stop()
    assert robot.estopped() and m._stop_event.is_set()


def test_turn_checks_intermediate_footprint_not_only_endpoints():
    from safety.policy import SafetyPolicy
    cfg=copy.deepcopy(CFG)
    cfg['arena']['fence']=[[0,0],[2,0],[2,2],[0,2]]
    policy=SafetyPolicy(cfg)
    assert policy.inside((.16,1,0)) and policy.inside((.16,1,math.pi/2))
    assert not path_inside(cfg,(.16,1,0),angle=math.pi/2)


def mission(tmp_path):
    robot=MockRobot(CFG,str(tmp_path/'snaps'))
    chain=EvidenceChain(str(tmp_path/'chain.jsonl'))
    return Mission(CFG,robot,chain,lambda *a:None,Planner(CFG,str(tmp_path))),robot


def test_twin_basic_sequence_and_stop(tmp_path):
    m,robot=mission(tmp_path)
    start=robot.pose()
    assert m.run("前进5厘米，左转5度，右转5度，停止")
    moved,lateral,heading=forward_progress(start,robot.pose())
    assert moved==pytest.approx(.05) and lateral==pytest.approx(0) and heading==pytest.approx(0)
    assert robot.estopped() and not m.busy and verify_file(m.chain.path)['ok']
    assert not m.run("前进5厘米")
    robot.set_estop(False)
    assert m.run("前进5厘米")


def test_stop_interrupts_motion_and_old_task_does_not_resume(tmp_path):
    m,robot=mission(tmp_path)
    start=robot.pose()
    outcomes=[]
    worker=threading.Thread(target=lambda:outcomes.append(m.run('前进50厘米')))
    worker.start()
    try:
        deadline=time.monotonic()+1
        while robot.pose()==start and time.monotonic()<deadline:
            time.sleep(.01)
        assert robot.pose()!=start and m.busy
        assert m.run('立即停止')
        worker.join(1)
        assert not worker.is_alive() and outcomes==[False]
        stopped=robot.pose()
        robot.set_estop(False)
        time.sleep(.1)
        assert robot.pose()==stopped
        assert verify_file(m.chain.path)['ok']
    finally:
        robot.set_estop(True)
        worker.join(1)


def test_stop_during_model_planning_rejects_late_result(tmp_path):
    m,robot=mission(tmp_path)
    entered,released=threading.Event(),threading.Event()
    def plan(*args,**kwargs):
        entered.set();released.wait(2)
        return [{"skill":"move_forward","params":{"distance":.1}}],"late"
    m.planner.plan=plan
    outcomes=[];start=robot.pose()
    worker=threading.Thread(target=lambda:outcomes.append(m.run('custom instruction')))
    worker.start()
    assert entered.wait(1)
    assert m.request_stop()
    released.set();worker.join(1)
    assert outcomes==[False] and robot.pose()==start and robot.estopped()


def test_relative_target_fence_refused_before_robot_call(tmp_path):
    m,robot=mission(tmp_path)
    robot.x,robot.y,robot.th=3.95,1,0
    robot.move_forward=lambda _:pytest.fail('out-of-fence motion must not execute')
    assert not m.run('前进20厘米',False)
    assert robot.estopped()


def simulated_ros(monkeypatch,mode='normal',heading=0):
    from test_real_safety import fake_robot
    module,robot=fake_robot(monkeypatch)
    clock=[0.0];command=[0.,0.];sent=[]
    robot._odom.pose.pose.orientation.z=math.sin(heading/2)
    robot._odom.pose.pose.orientation.w=math.cos(heading/2)
    robot.pose=lambda:(1+robot._odom.pose.pose.position.x,1+robot._odom.pose.pose.position.y,module.yaw_from_quat(robot._odom.pose.pose.orientation))
    def publish(tw):
        command[:]=[tw.linear.x,tw.angular.z]
        sent.append(tuple(command))
    robot.cmd_pub=SimpleNamespace(publish=publish)
    def sleep(dt):
        clock[0]+=dt
        v,w=command
        if mode=='frozen':
            return
        yaw=module.yaw_from_quat(robot._odom.pose.pose.orientation)
        if mode=='wrong_direction':v=-v
        if mode=='cancel' and clock[0]>.1:robot._cancelled.set()
        p=robot._odom.pose.pose.position
        p.x+=v*dt*math.cos(yaw+w*dt/2);p.y+=v*dt*math.sin(yaw+w*dt/2)
        yaw+=w*dt
        if mode=='jump' and clock[0]<.06:p.x+=.2
        if mode=='drift' and clock[0]<.06:yaw+=math.radians(20)
        robot._odom.pose.pose.orientation.z=math.sin(yaw/2)
        robot._odom.pose.pose.orientation.w=math.cos(yaw/2)
        robot._odom.twist.twist.linear.x=v;robot._odom.twist.twist.angular.z=w
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:clock[0],sleep=sleep))
    robot._fresh=lambda *a:mode!='stale' or clock[0]<=.1
    return robot,sent


def test_real_forward_uses_odom_and_stopped_feedback(monkeypatch):
    r,sent=simulated_ros(monkeypatch,heading=math.pi/4)
    start=r.pose()
    assert r.move_forward(.1)
    moved,lateral,heading=forward_progress(start,r.pose())
    assert abs(moved-.1)<=.01 and abs(lateral)<1e-9 and abs(heading)<1e-9
    assert all(0<=v<=.05 and w==0 for v,w in sent) and sent[-1]==(0,0)


@pytest.mark.parametrize('mode',['frozen','stale','jump','wrong_direction','drift','cancel'])
def test_real_forward_fault_latches_and_zeroes(monkeypatch,mode):
    r,sent=simulated_ros(monkeypatch,mode)
    assert not r.move_forward(.1)
    assert r.stops==[True] and sent[-1]==(0,0)


def test_reaching_distance_without_stop_confirmation_is_failure(monkeypatch):
    r,sent=simulated_ros(monkeypatch)
    r.confirm_stopped=lambda:False
    assert not r.move_forward(.1)
    assert r.stops==[True] and sent[-1]==(0,0)


@pytest.mark.parametrize('angle',[5,30,-30,180])
def test_real_turn_signed_and_wraparound(monkeypatch,angle):
    r,sent=simulated_ros(monkeypatch,heading=math.radians(179))
    before=r.pose()[2]
    assert r.turn(angle)
    error=math.atan2(math.sin(r.pose()[2]-before-math.radians(angle)),math.cos(r.pose()[2]-before-math.radians(angle)))
    assert abs(error)<=math.radians(2)
    assert all(v==0 and abs(w)<=.3 for v,w in sent) and sent[-1]==(0,0)


def test_active_navigation_blocks_direct_actions(monkeypatch):
    r,sent=simulated_ros(monkeypatch)
    r._pending_accepts.add(object())
    assert not r.move_forward(.1)
    assert not any(v or w for v,w in sent)
