"""Regression tests for failures that could move or misreport the physical car."""
import copy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import threading
import hashlib

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.chain import EvidenceChain, verify_file
from brain.gate import check_plan
from brain.geometry import scan_range, scan_match
from brain.mission import Mission
from brain.planner import Planner
from bridge.lease import OperatorLease
from safety.policy import SafetyPolicy, Velocity

CFG = yaml.safe_load((ROOT / "brain/config.yaml").read_text())


def ready_policy():
    cfg = copy.deepcopy(CFG)
    cfg["real"].update(mounting_confirmed=True, arena_confirmed=True)
    policy = SafetyPolicy(cfg)
    policy.output_owned = True
    policy.pose = (1, 1, 0)
    policy.motor = {"ready": True, "fault": "none", "estop": False, "key1": False}
    for name in ("brain", "operator", "odom", "scan", "pose", "motor"):
        policy.sample(name, 100)
    assert policy.reset(100)
    return policy


@pytest.mark.parametrize("plan", [[7], [None], [{"skill": []}], [{"skill": "go_to", "params": None}],
    [{"skill": "rotate_scan", "params": False}], [{"skill": "rotate_scan", "params": {1: "x"}}]])
def test_wrong_plan_structure_is_rejected(plan):
    assert not check_plan(plan, CFG).passed


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, True, 10**1000])
def test_non_finite_approach_distance_is_rejected(value):
    assert not check_plan([{"skill": "rotate_scan", "params": {}},
        {"skill": "approach", "params": {"object": "cup_1", "dist": value}}], CFG).passed


def test_no_feedback_no_mounting_or_no_localization_cannot_release():
    policy = SafetyPolicy(CFG)
    assert not policy.reset(100)
    assert policy.evaluate(100)[0] == Velocity()
    policy = ready_policy()
    policy.latch("test")
    policy.pose = None
    assert not policy.reset(100)
    assert policy.estop


@pytest.mark.parametrize("stream", ["brain", "operator", "odom", "scan", "pose", "motor"])
def test_each_lost_feedback_stream_latches_and_does_not_resume(stream):
    p = ready_policy()
    p.receive(Velocity(.1), 100)
    assert p.evaluate(100.05)[0].x > 0
    p.sample(stream, 90)
    assert p.evaluate(100.1)[0] == Velocity()
    assert p.estop
    p.sample(stream, 100.1)
    p.receive(Velocity(.1), 100.1)
    assert p.evaluate(100.1)[0] == Velocity()
    assert p.reset(100.1)
    assert p.evaluate(100.1)[0] == Velocity()  # release never replays old speed


def test_limits_invalid_y_and_command_timeout():
    p = ready_policy()
    p.receive(Velocity(10, 0, 10), 100)
    assert p.evaluate(100.01)[0] == Velocity(.1, 0, .3)
    assert p.evaluate(100.26)[0] == Velocity()
    assert p.estop
    for invalid in (Velocity(math.nan), Velocity(0, .1), Velocity(0, 0, math.inf)):
        p = ready_policy()
        p.receive(invalid, 100)
        assert p.estop and p.evaluate(100)[0] == Velocity()


def test_rotating_footprint_and_new_pose_are_checked_periodically():
    p = ready_policy()
    p.pose = (4.08, 2, 0)
    assert not p.reset(100)  # center inside but wheel/body corner outside
    p = ready_policy()
    p.receive(Velocity(.1), 100)
    assert p.evaluate(100)[0].moving
    p.pose = (3.95, 2, 0)
    assert p.evaluate(100.05)[0] == Velocity()
    assert p.estop


def test_physical_key_cannot_be_reset():
    p = ready_policy()
    p.motor["key1"] = True
    assert not p.reset(100)
    p.receive(Velocity(.1), 100)
    assert p.evaluate(100)[0] == Velocity()


def test_first_stop_cause_and_geometry_survive_followup_motor_and_browser_loss():
    p=ready_policy()
    p.receive(Velocity(.05,0,.2),100)
    p.latch('fence')
    snapshot=copy.deepcopy(p.stop_snapshot)
    p.latch('operator_estop');p.latch('motor_estop');p.latch('operator_stale')
    assert p.stop_reason=='fence' and p.stop_snapshot==snapshot
    assert snapshot['pose']==(1,1,0) and snapshot['command']['x']==.05
    assert p.reset(100)
    assert p.stop_reason=='' and not p.stop_snapshot


def test_exhibit_removes_only_extra_inset_and_still_blocks_real_body_crossing():
    cfg=yaml.safe_load((ROOT/'brain/config_exhibit.yaml').read_text())
    p=SafetyPolicy(cfg)
    assert cfg['safety']['fence_clearance']==0
    for i in range(361):
        assert p.inside((.006,.009,math.radians(i)))
    assert not p.inside((-.15,.5,0))
    p.pose=(-.02,.5,0)
    assert p.inside(p.pose)
    assert not p.predict_inside(Velocity(-.1))


def test_remote_jitter_tolerated_but_two_second_loss_still_latches():
    p=ready_policy()
    p.s['operator_timeout_s']=2.0
    for stream in ('brain','odom','scan','pose','motor'):
        p.sample(stream,101.2)
    p.receive(Velocity(.05),101.2)
    assert p.evaluate(101.2)[0].x==.05
    for stream in ('brain','odom','scan','pose','motor'):
        p.sample(stream,102.01)
    p.receive(Velocity(.05),102.01)
    assert p.estop and p.stop_reason=='operator_stale'
    assert not p.evaluate(102.01)[0].moving
    p.sample('operator',102.02)
    assert not p.evaluate(102.02)[0].moving


def test_remote_lease_diagnostics_measure_jitter_and_expiry():
    lease=OperatorLease(2)
    assert lease.claim('owner',100)
    assert lease.touch('owner',101.2)
    assert lease.diagnostics(101.3)=={'timeout_s':2,'max_gap_s':1.2,'age_s':.1,'claimed':True}
    assert not lease.touch('spectator',102)
    assert not lease.expire(103.19)
    assert lease.expire(103.21)
    assert not lease.touch('owner',103.22)


def test_spectator_cannot_keep_owner_alive():
    lease = OperatorLease(.5)
    assert lease.claim("operator", 100)
    assert not lease.claim("spectator", 100.1)
    assert not lease.touch("spectator", 100.4)
    assert not lease.touch("operator", 100.6)
    assert lease.expire(100.6)
    assert not lease.owns("operator", 100.6)


def test_laser_transform_and_unknown_range():
    scan = SimpleNamespace(angle_min=math.pi/2, angle_increment=.01, ranges=[1.0], range_min=.02, range_max=25)
    q = (0, 0, math.sin(-math.pi/4), math.cos(-math.pi/4))
    assert scan_range(scan, 0, (.1, 0, .1), q) == pytest.approx(1.1)
    assert scan_range(scan, math.pi, (.1, 0, .1), q) is None
    scan.ranges = [math.inf]
    assert scan_range(scan, 0, (0, 0, 0), q) is None
    assert scan_range(None, 0, (0, 0, 0), q) is None


def test_camera_translation_changes_echo_association():
    scan = SimpleNamespace(angle_min=math.pi/4, angle_increment=.01, ranges=[math.sqrt(2)], range_min=.02, range_max=25)
    assert scan_match(scan, 0, (0, 0, 0), (0, 0, 0, 1), (0, 1, 0))[0] == pytest.approx(math.sqrt(2))
    assert scan_match(scan, 0, (0, 0, 0), (0, 0, 0, 1)) is None


def test_unknown_instruction_no_motion_and_fixed_point_branch(tmp_path):
    planner = Planner(CFG, str(tmp_path))
    assert planner.offline("你好")[0] == []
    plan, _ = planner.offline("到A区然后返回起点")
    assert [s["skill"] for s in plan] == ["go_to", "go_home"]


def test_mission_exception_stops_and_releases_busy(tmp_path):
    class Robot:
        stopped, estop = False, False
        def stop(self): self.stopped = True
        def set_estop(self, on): self.estop = on
        def estopped(self): return self.estop
        def go_to(self, *a): raise RuntimeError("sensor died")
    robot = Robot()
    chain = EvidenceChain(str(tmp_path / "chain.jsonl"))
    mission = Mission(CFG, robot, chain, lambda *a: None, Planner(CFG, str(tmp_path)))
    assert not mission.run("到A区", False)
    assert robot.stopped and robot.estop and not mission.busy
    assert verify_file(chain.path)["ok"]


@pytest.mark.parametrize('error,expected',[(.029,True),(.049,True),(.05,False),(.051,False),(.149,False)])
def test_navigation_postcondition_uses_stopped_pose_and_keeps_clear_failure(tmp_path,error,expected):
    robot=SimpleNamespace(go_to=lambda *a:True,pose=lambda:(error,1.,0.))
    events=[]
    mission=Mission(CFG,robot,EvidenceChain(str(tmp_path/'arrival.jsonl')),
                    lambda e,d:events.append((e,d)),Planner(CFG,str(tmp_path)))
    assert mission._skill_go_to({'x':0.,'y':1.},[]) is expected
    event=json.loads((tmp_path/'arrival.jsonl').read_text().splitlines()[-1])
    assert event['data']['tolerance_m'] == .05
    assert event['data']['error_m'] == pytest.approx(error)
    if not expected:
        assert f'{error*100:.1f}厘米' in mission._skill_failure_reason
        assert '允许小于5厘米' in mission._skill_failure_reason


def test_landmarks_class_ids_deduplicate(tmp_path):
    class Robot:
        def pose(self): return (1, 1, 0)
        def rotate_step(self, rad): return True
        def capture(self, name): return name
        def detections(self): return [{"cls": cls, "conf": .9, "range": .5, "bearing": i*.2} for i, cls in enumerate(("bottle", "cup"))]
    m = Mission(CFG, Robot(), EvidenceChain(str(tmp_path / "chain.jsonl")), lambda *a: None, Planner(CFG, str(tmp_path)))
    assert m._skill_rotate_scan({}, [])
    assert set(m.landmarks) == {"bottle_1", "cup_1"}


def test_invalid_existing_chain_refuses_resume(tmp_path):
    path = tmp_path / "chain.jsonl"
    c = EvidenceChain(str(path)); c.append("audit", "t", "before")
    item = json.loads(path.read_text()); item["msg"] = "changed"
    path.write_text(json.dumps(item) + "\n")
    with pytest.raises(ValueError): EvidenceChain(str(path))


@pytest.mark.parametrize("raw", ['[]', '{"seq":1,"ts":NaN}', '{"seq":1,"ts":true}'])
def test_corrupted_event_structure_is_invalid(tmp_path, raw):
    path=tmp_path/"chain.jsonl";path.write_text(raw+'\n')
    assert not verify_file(str(path))["ok"]


def test_feedback_fault_while_idle_also_latches():
    p=ready_policy()
    p.sample("pose", 90)
    assert p.evaluate(100)[0] == Velocity()
    assert p.estop


def test_late_goal_after_new_task_generation_does_not_take_over(monkeypatch):
    _, r = fake_robot(monkeypatch)
    callbacks, cancelled = [], []
    result_future=SimpleNamespace(done=lambda:False)
    handle=SimpleNamespace(accepted=True,cancel_goal_async=lambda:cancelled.append(True),get_result_async=lambda:result_future)
    class Pending:
        def done(self): return False
        def result(self): return handle
        def add_done_callback(self,cb): callbacks.append(cb)
    pending=Pending()
    r.nav=SimpleNamespace(wait_for_server=lambda **k:True,send_goal_async=lambda g:pending)
    assert not r.go_to(1,1)
    r._cancelled.clear();r._nav_generation += 1
    callbacks[0](pending)
    assert cancelled == [True] and r._goal is None


def fake_robot(monkeypatch):
    module = pytest.importorskip("brain.ros_robot")
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    r = object.__new__(module.RosRobot)
    r.cfg = copy.deepcopy(CFG); r.real = r.cfg["real"]
    r._goal_lock = threading.Lock(); r._goal = None
    r._nav_generation = 0
    r._pending_accepts = set(); r._unfinished_goals = {}
    r._cancelled = threading.Event()
    r._alive = lambda: not r._cancelled.is_set()
    r._fresh = lambda *a: True
    r.pose = lambda: (1.0, 1.0, 0.0)
    r._odom = Odometry(); r._odom.pose.pose.orientation.w = 1.0
    r.cmd_pub = SimpleNamespace(publish=lambda _: None)
    r.stops = []
    r.set_estop = lambda on: (r.stops.append(on), r._cancelled.set())
    r.get_logger = lambda: SimpleNamespace(error=lambda *a: None, info=lambda *a: None)
    r.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: module.PoseStamped().header.stamp))
    clock = [0.0]
    def sleep(dt): clock[0] += dt
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep))
    return module, r


def test_frozen_rotation_is_failure(monkeypatch):
    module, r = fake_robot(monkeypatch)
    r.confirm_stopped = lambda: True
    assert not r.rotate_step(math.pi/4)
    assert r.stops == [True]
    assert '转向停滞' in r.last_failure_reason
    assert module.time.monotonic() < 5.2


@pytest.mark.parametrize('direction,start_yaw',[(1,0),(1,3.0),(-1,-3.0)])
def test_recorded_slow_turn_finishes_after_old_deadline(monkeypatch,direction,start_yaw):
    module,r=fake_robot(monkeypatch)
    from brain.relative_motion import rotation_budget
    # Measured motion reaches only 25 degrees at 3.7s; allow final settling.
    trajectory=[(0,0),(.4,0),(.8,.004),(1.2,.048),(1.6,.168),(2,.303),
                (2.4,.333),(2.8,.396),(3.2,.432),(3.7,.434),(4.2,.46),(4.7,.49)]
    def yaw(value):
        r._odom.pose.pose.orientation.z=math.sin(value/2)
        r._odom.pose.pose.orientation.w=math.cos(value/2)
    yaw(start_yaw)
    old_sleep=module.time.sleep
    def advance(dt):
        old_sleep(dt);t=module.time.monotonic();angle=trajectory[-1][1]
        for (a,x),(b,y) in zip(trajectory,trajectory[1:]):
            if a<=t<=b:
                angle=x+(y-x)*(t-a)/(b-a);break
        yaw(start_yaw+direction*angle)
    module.time.sleep=advance
    r.confirm_stopped=lambda:True
    assert r.rotate_step(direction*math.radians(30),tolerance=math.radians(2))
    assert math.radians(30)/.3+2 < module.time.monotonic() < rotation_budget(math.radians(30),.3,math.radians(2))
    assert not r.stops


def test_rotation_time_budget_accounts_for_slowdown_and_remains_bounded():
    from brain.relative_motion import rotation_budget
    assert rotation_budget(math.radians(30),.3,math.radians(2))==9
    assert rotation_budget(2*math.pi,.3,math.radians(4))<60
    with pytest.raises(ValueError):rotation_budget(1,0,.01)


def test_nav_success_needs_stop_feedback(monkeypatch):
    module, r = fake_robot(monkeypatch)
    class Done:
        def done(self): return True
        def result(self): return SimpleNamespace(status=module.GoalStatus.STATUS_SUCCEEDED)
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: Done(), cancel_goal_async=lambda: Done())
    class Accept(Done):
        def result(self): return handle
        def add_done_callback(self, cb): cb(self)
    r.nav = SimpleNamespace(wait_for_server=lambda **k: True, send_goal_async=lambda g: Accept())
    r.confirm_stopped = lambda: False
    assert not r.go_to(1, 1)
    assert r.stops == [True]


def test_exhibit_aligns_before_sending_nav_goal(monkeypatch):
    module,r=fake_robot(monkeypatch)
    r.real['align_before_navigation']=True
    events=[]
    r.rotate_step=lambda angle,**kwargs:events.append(('align',angle)) or True
    r.confirm_stopped=lambda:True
    class Done:
        def done(self):return True
        def result(self):return SimpleNamespace(status=module.GoalStatus.STATUS_SUCCEEDED)
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:Done(),cancel_goal_async=lambda:Done())
    class Accept(Done):
        def result(self):return handle
        def add_done_callback(self,callback):callback(self)
    def send(goal):events.append(('nav',goal));return Accept()
    r.nav=SimpleNamespace(wait_for_server=lambda **k:True,send_goal_async=send)
    assert r.go_to(2,2)
    assert [e[0] for e in events]==['align','nav']
    assert events[0][1]==pytest.approx(math.pi/4)


def test_failed_alignment_does_not_send_nav_goal(monkeypatch):
    _,r=fake_robot(monkeypatch)
    r.real['align_before_navigation']=True
    r.rotate_step=lambda *a,**k:False
    r.nav=SimpleNamespace(wait_for_server=lambda **k:True,
        send_goal_async=lambda *a:pytest.fail('goal must not be sent after failed alignment'))
    assert not r.go_to(2,2)
    assert '车头对齐失败' in r.last_failure_reason and r.stops==[True]


def test_direct_navigation_does_not_run_extra_precision_turn(monkeypatch):
    module,r=fake_robot(monkeypatch)
    r.real['align_before_navigation']=False
    r.rotate_step=lambda *a,**k:pytest.fail('Nav2 owns the heading; do not run extra precision turn')
    r.confirm_stopped=lambda:True
    sent=[]
    class Done:
        def done(self):return True
        def result(self):return SimpleNamespace(status=module.GoalStatus.STATUS_SUCCEEDED)
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:Done(),cancel_goal_async=lambda:Done())
    class Accept(Done):
        def result(self):return handle
        def add_done_callback(self,callback):callback(self)
    def send(goal):sent.append(goal);return Accept()
    r.nav=SimpleNamespace(wait_for_server=lambda **k:True,send_goal_async=send)
    assert r.go_to(2,2) and len(sent)==1
    assert sent[0].pose.pose.position.x==2 and sent[0].pose.pose.position.y==2


def test_delayed_goal_acceptance_is_cancelled_after_timeout(monkeypatch):
    _, r = fake_robot(monkeypatch)
    callbacks, cancellations = [], []
    result_future = SimpleNamespace(done=lambda:False)
    handle = SimpleNamespace(accepted=True, cancel_goal_async=lambda: cancellations.append(True), get_result_async=lambda:result_future)
    class Pending:
        def done(self): return False
        def result(self): return handle
        def add_done_callback(self, cb): callbacks.append(cb)
    future = Pending()
    r.nav = SimpleNamespace(wait_for_server=lambda **k: True, send_goal_async=lambda g: future)
    assert not r.go_to(1, 1)
    callbacks[0](future)
    assert cancellations == [True]


def test_release_waits_for_pending_acceptance_and_terminal_result(monkeypatch):
    module, r = fake_robot(monkeypatch)
    request=object();r._pending_accepts.add(request)
    assert not r.navigation_clear()
    r._pending_accepts.clear()
    state={"done":False,"status":module.GoalStatus.STATUS_EXECUTING}
    future=SimpleNamespace(done=lambda:state["done"],result=lambda:SimpleNamespace(status=state["status"]))
    r._unfinished_goals[1]=(object(),future)
    assert not r.navigation_clear()
    state.update(done=True,status=module.GoalStatus.STATUS_CANCELED)
    assert r.navigation_clear()


def test_old_clear_state_does_not_clear_a_new_stop_request(monkeypatch):
    module, r=fake_robot(monkeypatch)
    r._received={};r._motor={};r._safety={};r._estop=True
    r._stop_requested=True;r._release_requested_at=None
    old_clear=SimpleNamespace(data=json.dumps({'estop':False,'key1':False}))
    r._on_state('motor',old_clear);r._on_state('safety',old_clear)
    assert r.estopped()
    r._release_requested_at=-.1
    r._on_state('motor',old_clear);r._on_state('safety',old_clear)
    assert not r.estopped()


def test_photo_tamper_detected_without_changing_chain(tmp_path):
    from audit.verify_chain import verify_attachments
    attachment=tmp_path/'frame.jpg';attachment.write_bytes(b'original frame')
    chain=EvidenceChain(str(tmp_path/'chain.jsonl'))
    chain.append('audit','capture','saved',data={'attachment':{'name':attachment.name,'sha256':hashlib.sha256(attachment.read_bytes()).hexdigest()}})
    assert not verify_attachments(chain.path,str(tmp_path))
    attachment.write_bytes(b'changed frame')
    assert verify_file(chain.path)['ok']
    assert verify_attachments(chain.path,str(tmp_path))
