import copy
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

from sensors.scan_self_filter import SelfEchoFilter, self_filter_geometry

ROOT = Path(__file__).resolve().parents[1]


def exhibit():
    return yaml.safe_load((ROOT/'brain/config_exhibit.yaml').read_text())


def scan():
    if importlib.util.find_spec("sensor_msgs") is not None:
        from sensor_msgs.msg import LaserScan
        msg = LaserScan()
    else:
        # The filter takes a data object. Exercise the same geometry and deepcopy
        # assertions on hosts without ROS, without registering fake ROS modules.
        from types import SimpleNamespace
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
    msg.header.frame_id = 'laser'
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    msg.angle_min = 0.
    msg.angle_increment = .1
    msg.range_min, msg.range_max = .02, 12.
    msg.ranges = [.04, .055, .061, .10, .25, math.inf, math.nan, .005]
    msg.intensities = [1.] * len(msg.ranges)
    return msg


def test_only_valid_near_self_echoes_change_and_raw_stamp_is_preserved():
    source = scan()
    engine = SelfEchoFilter(exhibit())
    out = engine.filter(source)
    assert math.isnan(out.ranges[0]) and math.isnan(out.ranges[1])
    for i in (2, 3, 4, 5, 7):
        assert out.ranges[i] == source.ranges[i]
    assert math.isnan(out.ranges[6])
    assert source.ranges[0] == pytest.approx(.04)
    assert out.header == source.header
    assert out.intensities == source.intensities
    assert engine.removed_last == engine.removed_total == 2


@pytest.mark.parametrize('radius', [.061, .2, -.01, math.nan, math.inf, True])
def test_filter_cannot_expand_into_obstacles_outside_the_body(radius):
    cfg = exhibit()
    cfg['real']['scan_self_filter_radius_m'] = radius
    with pytest.raises(ValueError):
        SelfEchoFilter(cfg)


@pytest.mark.parametrize('change', ['mount_x', 'width', 'tilt'])
def test_filter_disk_must_fit_inside_measured_horizontal_body(change):
    cfg = exhibit()
    if change == 'mount_x':
        cfg['real']['laser_mount']['x'] = .09
    elif change == 'width':
        cfg['safety']['footprint_width'] = .10
    else:
        cfg['real']['laser_mount']['pitch'] = .1
    with pytest.raises(ValueError):
        SelfEchoFilter(cfg)


def test_wrong_scan_frame_is_not_published_as_valid_navigation_data():
    source = scan()
    source.header.frame_id = 'camera_optical_frame'
    with pytest.raises(ValueError):
        SelfEchoFilter(exhibit()).filter(source)


def test_navigation_consumers_use_filtered_scan_and_generic_config_keeps_raw_scan():
    spec = importlib.util.spec_from_file_location('prepare_filter_test', ROOT/'launch/prepare_real.py')
    prepare = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(prepare)
    base = yaml.safe_load((ROOT/'launch/nav2_base.yaml').read_text())
    cfg = exhibit()
    params = prepare.nav_params(copy.deepcopy(base), cfg)
    assert params['amcl']['ros__parameters']['scan_topic'] == '/scan_nav'
    assert params['collision_monitor']['ros__parameters']['scan']['topic'] == '/scan_nav'
    assert params['collision_monitor']['ros__parameters']['FootprintApproach']['enabled']
    for name in ('local_costmap', 'global_costmap'):
        assert params[name][name]['ros__parameters']['obstacle_layer']['scan']['topic'] == '/scan_nav'
    cfg['real'].pop('scan_self_filter_radius_m')
    assert self_filter_geometry(cfg) is None
    params = prepare.nav_params(copy.deepcopy(base), cfg)
    assert params['collision_monitor']['ros__parameters']['scan']['topic'] == '/scan'
