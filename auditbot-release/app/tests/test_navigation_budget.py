import math
from pathlib import Path
import pytest
import yaml
from brain.navigation_budget import navigation_budget


def test_exhibit_slow_route_gets_travel_and_rotation_time():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / 'brain/config_exhibit.yaml').read_text())
    budget = navigation_budget(cfg['real'], cfg['safety'], math.hypot(.2, 1), math.atan2(1, .2))
    assert 100 <= budget <= 110
    assert navigation_budget(cfg['real'], cfg['safety'], 20, 0) == 180
    assert navigation_budget(cfg['real'], cfg['safety'], 0, 0) == 60
    assert cfg['safety']['operator_timeout_s'] == .5
    assert cfg['exhibit']['freeze_after_s'] == .7
    assert cfg['safety']['heartbeat_timeout_s'] == .5
    assert cfg['stem']['watchdog_ms'] == 300


def test_generic_mission_retains_configured_deadline():
    assert navigation_budget({'navigation_timeout_s': 12}, {}, 1, 0) == 12


@pytest.mark.parametrize('distance,speed', [(math.nan, .05), (1, 0), (-1, .05)])
def test_invalid_budget_never_becomes_unbounded(distance, speed):
    with pytest.raises(ValueError):
        navigation_budget({'navigation_timeout_s': 60, 'navigation_time_scale': 3,
                           'navigation_max_timeout_s': 180},
                          {'max_linear': speed, 'max_angular': .3}, distance, 0)
