"""Offline dialog and lease tests; no microphone, ROS transport or car motion."""
import time
import threading
import pytest
from test_web_control import ROOT
import yaml
from brain.basic_commands import parse_basic_instruction
from brain.gate import check_plan
from bridge.web_bridge import create_runtime
from bridge.mock_robot import MockRobot
from voice.dialog import VoiceDialog

CFG=yaml.safe_load((ROOT/'brain/config.yaml').read_text())


class FakeListener:
    def __init__(self):
        self.dialog=VoiceDialog()
        self.session=0
        self.callback=lambda e:None
        self.now=100
    def bind(self,callback):self.callback=callback
    def emit(self,events):
        for event in events:self.callback({**event,'session':self.session})
    def arm(self):
        self.session+=1
        self.emit(self.dialog.arm(self.now))
    def disarm(self):
        self.session+=1
        self.emit(self.dialog.disarm())
    def health(self):
        return {'available':True,'enabled':self.dialog.enabled,'phase':self.dialog.phase,'session':self.session}
    def reply_done(self,reply_id):self.emit(self.dialog.reply_done(reply_id,self.now))
    def say(self,text):
        self.now+=1
        self.emit(self.dialog.feed(text,self.now))


def setup_runtime(tmp_path,mode='mock'):
    listener=FakeListener()
    robot=MockRobot(CFG,str(tmp_path/'shots'),50)
    app,sio,run=create_runtime(CFG,robot,mode=mode,root=tmp_path,voice_listener=listener)
    owner=sio.test_client(app)
    assert owner.emit('claim',{},callback=True)['ok']
    # Explicitly complete the response in each test; no wall-clock beeper worker.
    run['voice']._respond=lambda *args:None
    return app,sio,run,robot,listener,owner


def test_separate_wake_reply_and_task_timeout():
    d=VoiceDialog()
    assert not d.feed('小车小车',1)
    d.arm(2)
    assert not d.feed('前进十厘米',3)
    reply=d.feed('小车 小车 前进 十 厘米',4)[0]
    assert reply['kind']=='reply'
    assert not d.feed('前进十厘米',5)
    assert not d.reply_done('stale',6)
    assert d.reply_done(reply['reply_id'],6)[0]['phase']=='command'
    assert not d.feed('前进十厘米',6.05)
    assert d.feed('前进 十 厘米',7)==[{'kind':'command','text':'前进十厘米','phase':'wake'}]
    assert not d.feed('左转三十度',9)
    reply=d.feed('小车小车',10)[0]
    d.reply_done(reply['reply_id'],11)
    assert d.tick(22)[0]['phase']=='wake'
    assert not d.feed('前进十厘米',23)


def test_low_confidence_retries_and_stop_without_wake():
    d=VoiceDialog();d.arm(0)
    assert not d.feed('小车小车',1,.3)
    reply=d.feed('小车小车',2)[0];d.reply_done(reply['reply_id'],3)
    assert d.feed('前进一米',4,.4)[0]['kind']=='reply'
    d.disarm();d.arm(5)
    assert d.feed('停止',6)[0]['text']=='停止'


@pytest.mark.parametrize('text,skill,key,value',[
    ('前进十厘米','move_forward','distance',.1),
    ('前进五十厘米','move_forward','distance',.5),
    ('前进零点一米','move_forward','distance',.1),
    ('左转三十度','turn','angle_deg',30),
    ('右转一百八十度','turn','angle_deg',-180),
])
def test_spoken_numbers_are_deterministic(text,skill,key,value):
    plan,_=parse_basic_instruction(text)
    assert plan==[{'skill':skill,'params':{key:pytest.approx(value)}}]
    assert check_plan(plan,CFG).passed


@pytest.mark.parametrize('text',['前进一米','前进一百厘米','右转两百度','前进十','前进一百八厘米'])
def test_unsafe_or_ambiguous_spoken_numbers_rejected(text):
    plan,_=parse_basic_instruction(text)
    assert not plan or not check_plan(plan,CFG).passed


def test_voice_off_default_spectator_denied_and_disconnect_disarms(tmp_path):
    app,sio,run,robot,listener,owner=setup_runtime(tmp_path)
    assert not app.test_client().get('/health').json['voice']['enabled']
    spectator=sio.test_client(app)
    assert not spectator.emit('voice_control',{'enabled':True},callback=True)['ok']
    assert owner.emit('voice_control',{'enabled':True},callback=True)['ok']
    assert listener.dialog.enabled
    owner.disconnect()
    assert not listener.dialog.enabled and robot.estopped()
    spectator.disconnect()


def test_voice_cannot_release_estop(tmp_path):
    app,_,run,robot,listener,owner=setup_runtime(tmp_path)
    robot.set_estop(True)
    before=robot.pose()
    owner.emit('voice_control',{'enabled':True},callback=True)
    listener.say('小车小车');listener.reply_done(listener.dialog.reply_id)
    listener.say('前进十厘米')
    deadline=time.monotonic()+1
    while app.test_client().get('/health').json['busy'] and time.monotonic()<deadline:
        time.sleep(.01)
    assert robot.estopped() and robot.pose()==before
    owner.disconnect()


def test_real_buzzer_requires_firmware_freshness_and_completed_ack(monkeypatch):
    from test_real_safety import fake_robot
    from types import SimpleNamespace
    module,r=fake_robot(monkeypatch)
    r._motor={'buzzer_api':1,'battery_alarm_ready':True,'battery_error':0,
        'battery_low':False,'beep_busy':False,'beep_requests':0}
    r._received={'motor':0}
    sent=[]
    r.buzzer_pub=SimpleNamespace(publish=lambda msg:sent.append(msg.data))
    # Missing firmware capability never even publishes.
    r._motor['buzzer_api']=0
    assert not r.beep(2) and not sent
    r._motor['buzzer_api']=1
    r._motor['battery_low']=True
    assert not r.beep(2) and not sent
    r._motor['battery_low']=False
    r._received['motor']=-1
    assert not r.beep(2) and not sent
    r._received['motor']=0
    clock=[0]
    def advance(dt):
        clock[0]+=dt
        r._motor['beep_requests']=1
        r._motor['beep_busy']=clock[0]<.4
        r._received['motor']=clock[0]
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:clock[0],sleep=advance))
    assert r.beep(2) and sent==[2] and clock[0]>=.4
    assert not r.stops  # Buzzer request cannot release or modify motor stop state.


def test_voice_submission_busy_stop_and_stale_session(tmp_path):
    _,_,run,robot,listener,owner=setup_runtime(tmp_path)
    assert owner.emit('voice_control',{'enabled':True},callback=True)['ok']
    calls=[]
    called=threading.Event()
    def task(text,online):calls.append((text,online));called.set()
    run['mission'].run=task
    listener.say('前进十厘米');assert not calls
    listener.say('小车小车')
    listener.say('前进十厘米');assert not calls
    listener.reply_done(listener.dialog.reply_id)
    listener.say('前进十厘米')
    assert called.wait(1) and calls==[('前进十厘米',True)]
    run['mission'].busy=True
    listener.say('小车小车');listener.reply_done(listener.dialog.reply_id)
    listener.say('左转三十度');assert len(calls)==1
    listener.say('停止');assert robot.estopped()
    old=listener.session
    owner.emit('voice_control',{'enabled':False},callback=True)
    run['mission'].busy=False
    owner.emit('voice_control',{'enabled':True},callback=True)
    run['voice'].on_event({'kind':'command','text':'左转三十度','session':old})
    assert len(calls)==1
    owner.disconnect()


def test_expired_owner_cannot_submit_or_keep_listening(tmp_path):
    _,_,run,robot,listener,owner=setup_runtime(tmp_path)
    owner.emit('voice_control',{'enabled':True},callback=True)
    calls=[];run['mission'].run=lambda *a:calls.append(a)
    run['lease'].last_seen=time.monotonic()-1
    listener.say('停止')
    assert not calls and not listener.dialog.enabled
    assert not owner.emit('instruction',{'text':'前进十厘米'},callback=True)['ok']
    owner.disconnect()


def test_failed_buzzer_closes_voice_and_stale_reply_cannot_rearm(tmp_path,monkeypatch):
    _,_,run,robot,listener,owner=setup_runtime(tmp_path,'ros')
    control=run['voice']
    owner.emit('voice_control',{'enabled':True},callback=True)
    listener.say('小车小车')
    reply_id=listener.dialog.reply_id
    monkeypatch.setattr('voice.control.time.sleep',lambda _:None)
    robot.beep=lambda count:False
    from voice.control import VoiceControl
    VoiceControl._respond(control,reply_id,control.generation)
    assert not listener.dialog.enabled
    generation=control.generation
    owner.emit('voice_control',{'enabled':True},callback=True)
    robot.beep=lambda count:True
    VoiceControl._respond(control,reply_id,generation)
    assert listener.dialog.phase=='wake'
    owner.disconnect()
