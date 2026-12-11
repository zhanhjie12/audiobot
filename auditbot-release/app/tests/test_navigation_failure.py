"""Keep navigation failures distinct from safety feedback after the stop."""
from types import SimpleNamespace
import pytest

module = pytest.importorskip('brain.ros_robot')


def test_controller_progress_failure_is_preserved():
    result = SimpleNamespace(status=6, result=SimpleNamespace(error_code=105,
                             error_msg='Failed to make progress'))
    reason = module.navigation_failure_reason(result)
    assert 'ABORTED' in reason and '105' in reason and '导航进度不足' in reason
    assert 'Failed to make progress' in reason
    assert 'operator_stale' not in reason


def test_unknown_error_keeps_its_raw_cause():
    result = SimpleNamespace(status=6, result=SimpleNamespace(error_code=999,
                             error_msg='new server detail'))
    reason = module.navigation_failure_reason(result)
    assert '999' in reason and 'new server detail' in reason
    assert '导航进度不足' not in reason


def test_empty_cancel_result_does_not_invent_progress_or_collision_cause():
    reason = module.navigation_failure_reason(SimpleNamespace(status=5))
    assert reason == 'Nav2结果=CANCELED'


def test_navigation_timeout_names_the_stage_and_deadline(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: clock[0],
        sleep=lambda dt: clock.__setitem__(0, clock[0]+dt)))
    robot = SimpleNamespace(_alive=lambda: True)
    future = SimpleNamespace(done=lambda: False)
    with pytest.raises(module.FeedbackUnavailable, match='导航执行超时（60秒）'):
        module.RosRobot._await(robot, future, 60, '导航执行')


def test_lost_feedback_is_not_misreported_as_timeout():
    robot = SimpleNamespace(_alive=lambda: False, feedback_reason=lambda: 'operator_stale')
    future = SimpleNamespace(done=lambda: False)
    with pytest.raises(module.FeedbackUnavailable, match='导航执行中止：operator_stale'):
        module.RosRobot._await(robot, future, 60, '导航执行')


def test_original_fence_reason_wins_over_later_operator_stale():
    robot=SimpleNamespace(_alive=lambda:False,feedback_reason=lambda:'operator_stale',
                          _safety={'estop':True,'stop_reason':'fence','block':'motor_estop'})
    future=SimpleNamespace(done=lambda:False)
    with pytest.raises(module.FeedbackUnavailable,match='预测轨迹触及围栏'):
        module.RosRobot._await(robot,future,60,'导航执行')


def test_bridge_timeout_cause_survives_ros_acknowledgement_race():
    robot=SimpleNamespace(last_failure_reason='控制页面心跳中断（间隔2.01秒，允许2秒）',
        _alive=lambda:False,feedback_reason=lambda:'',_safety={'estop':False})
    future=SimpleNamespace(done=lambda:False)
    with pytest.raises(module.FeedbackUnavailable,match='控制页面心跳中断'):
        module.RosRobot._await(robot,future,100,'导航执行')
