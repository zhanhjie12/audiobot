import math
import pytest
from brain.arena_survey import average_clicks, check_survey


def test_average_does_not_force_axes_or_size():
    mean, spread = average_clicks([(1, 2), (1.01, 2.01), (.99, 1.99)])
    assert mean == [1, 2] and spread < .02
    with pytest.raises(ValueError): average_clicks([(1, 2), (1, 2), (2, 3)])


def test_rotated_corners_keep_order_and_home_near_b():
    def rotate(p):
        return [p[0]*math.cos(.4)-p[1]*math.sin(.4), p[0]*math.sin(.4)+p[1]*math.cos(.4)]
    corners = list(map(rotate, [(0, 2), (0, 0), (2, 0), (2, 2)]))
    home = [*rotate((.3, .3)), 1.2]
    result = check_survey(corners, home)
    assert result['nearest_home_corner'] == 'B'
    assert result['side_lengths_m'] == pytest.approx([2]*4)


@pytest.mark.parametrize('corners,home', [
    ([(0, 0), (2, 2), (2, 0), (0, 2)], (1, 1, 0)),
    ([(0, 0), (1, 0), (1, 1), (0, 1)], (.5, .5, 0)),
    ([(0, 0), (2, 0), (2, 2), (0, 2)], (3, 3, 0)),
])
def test_bad_geometry_and_home_rejected(corners, home):
    with pytest.raises(ValueError): check_survey(corners, home)


def test_unconfigured_zone_does_not_invent_navigation_target(tmp_path):
    from pathlib import Path
    import yaml
    from brain.planner import Planner
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'brain/config.yaml').read_text())
    cfg['arena']['zones'] = {}
    planner = Planner(cfg, str(tmp_path))
    for text in ('到A区', '去B区拍照后返回', '巡查C区'):
        plan, reason = planner.offline(text)
        assert plan == [] and '尚未配置' in reason
