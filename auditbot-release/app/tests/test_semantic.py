"""Stationary-object map fusion and exploration guards, without ROS or a model."""
import math
import time
from types import SimpleNamespace

import pytest

from brain.configuration import APP_ROOT, load_config
from brain.instances import review
from brain.semantic import landmarks, project, rank_views, reidentify, view_angle
from brain.spatial_memory import SpatialMemory
from brain.visual_task import visual_task


@pytest.fixture
def cfg():
    return load_config(APP_ROOT/"brain/config.yaml")


def obj(identifier="I1-1", x=2, color=150):
    return {"id": identifier, "appearance": [color]*27, "xyz": [x, 1., .3],
            "previous_seq": None, "geometry_source": "camera_scan"}


def entry(o, station="A", observer=(1., 1.)):
    return {"instances": [o], "status": "confirmed", "target": "loc:瓶子", "station": station,
            "observer_xy": observer, "audit_seq": 1, "snap": "a.jpg", "expires_at": time.time()+300}


def test_projection():
    assert project([1., 2., .1], [2, 0, .2], [3., 2.]) == [3., 2., .3]
    assert project([1., 2., .1], [0, 2, .2], [1., 4.]) == [1., 4., .3]
    assert project(None, None, None) is None
    assert project([0, 0, .1], [0, 0, 1], [1, 0]) is None
    for point in [[1, 1], [-1, 0], [0, 0], [math.inf, 0], [math.nan, 0], [20, 0]]:
        assert project([0., 0., .1], [1., 0., .2], point) is None


def test_second_view_association_and_map():
    a = entry(obj())
    b = obj("I2-1", 2.03, 158)
    assert reidentify([b], landmarks([a]), "B", [2, 0])
    assert b["id"] == "I1-1" and b["cross_view"] and b["matched_station"] == "A"
    p, = landmarks([a, entry(b, "B", [2, 0])])
    assert p["xyz"][0] == 2.015 and p["multi_view"] and len(p["views"]) == 2
    assert view_angle([2, 1], [0, 1], [1, 1]) == 0
    assert view_angle([2, 1], [2, 0], [2, 2]) == 180


def test_conflicting_views_and_equal_candidates():
    points = landmarks([entry(obj())])
    for candidate in [obj("I2-1", 3), obj("I2-1", color=35), dict(obj("I2-1"), geometry_source="simulation")]:
        assert reidentify([candidate], points, "B", [2, 0])
        assert candidate["id"] == "I2-1"
    assert not reidentify([obj("I2-1"), obj("I2-2")], points, "B", [2, 0])
    assert not reidentify([obj("I1-1", 3)], points, "B", [2, 0])
    ambiguous = landmarks([entry(obj()), entry(obj("I2-1", 2.02))])
    assert not reidentify([obj("I3-1")], ambiguous, "C", [2, 0])
    narrow = obj("I2-1")
    assert reidentify([narrow], points, "B", [0, 1.01]) and not narrow["cross_view"]


def test_projection_must_agree_in_both_frames():
    base = dict(obj(), box=[0, 0, 100, 100], frame_xyz=[2., 1., .3])
    del base["xyz"]
    assert review([base], [dict(base, frame_xyz=[3., 1., .3])], [], 1) == []
    with_depth = review([base], [dict(base, frame_xyz=[2.1, 1., .3])], [], 1)
    assert with_depth[0]["xyz"] == [2.05, 1., .3]
    one = base.copy()
    del one["frame_xyz"]
    assert "xyz" not in review([one], [base], [], 1)[0]


@pytest.mark.parametrize("action", ["next_view", "insufficient_views", "confirmed"])
def test_intermediate_evidence_keeps_geometry(cfg, action):
    mem = SpatialMemory(cfg, False, SimpleNamespace())
    d = dict(action=action, target="loc:瓶子", station="A", pose=[1, 1], yaw=0.,
             candidate_seq=1, audit_seq=2, image_sha256="b", candidate_sha256="a",
             instances=[obj()], snap="a.jpg")
    d["memory"] = mem.evidence(d, {})
    now = time.time()
    mem.accept({"kind": "视觉决策", "ts": now, "data": d})
    assert mem.semantic_map("loc:瓶子")[0]["id"] == "I1-1"
    assert not mem.semantic_map("loc:杯子")
    assert not landmarks(mem.snapshot(now+1800))
    assert not landmarks([dict(entry(obj()), status="candidate")])


def test_novel_view_outranks_shorter_route():
    options = [dict(station=n, distance_m=d, evidence="unknown") for n, d in (("B", .1), ("C", .8))]
    zones = {n: dict(x=.5, y=y, w=1, h=1) for n, y in (("B", .5), ("C", -.5))}
    result = rank_views(options, zones, landmarks([entry(obj())]), "I1-1")
    assert [r["station"] for r in result] == ["C", "B"]
    assert result[0]["view_gain"] > 0 and result[1]["view_gain"] == 0


def test_scope_and_budget(cfg):
    command = "主动探索：在A点、B点找「瓶子」#I12-1，拍照复核"
    task = visual_task(command, cfg)
    assert task.explore and task.autonomous and task.wanted == "I12-1"
    assert task.budget(2) == 8 and task.authorized == ("A", "B")
    for bad in [command+"再向前", command.replace("、B点", ""), command.replace("B点", "A点"),
                command.replace("在", "去"), command.replace("B点", "Z点")]:
        assert not visual_task(bad, cfg).plan
