import math

import pytest

from brain.configuration import APP_ROOT, load_config
from brain.instances import audit_boxes, review, same_view, validate_query
from vlm.core import ModelError
from vlm.grounding import checked_boxes, presence


def item(x, color=100):
    return {"box": [x, 100, x+100, 200], "appearance": [color]*27}


@pytest.mark.parametrize("value", [None, "", "  ", "a"*49, "杯子，前进", "杯子\"]", "「瓶子」"])
def test_invalid_query(value):
    with pytest.raises(ValueError):
        validate_query(value)


@pytest.mark.parametrize("value", [1, None, {"visible": 1}, {"visible": "false"},
                                   {"visible": True, "extra": "text"}])
def test_presence_requires_exact_boolean(value):
    with pytest.raises(ModelError):
        presence(value)


@pytest.mark.parametrize("box", [[0, 1, 2], [False, 1, 2, 3], [0, 1, 2, 3.0],
                                [1, 1, 0, 3], [-1, 0, 1, 1], [1, 1, 2, 1001]])
def test_invalid_box(box):
    with pytest.raises(ModelError):
        checked_boxes([{"label": "cup", "bbox_2d": box}], "cup")


def test_duplicate_and_mislabelled_boxes():
    obj = {"label": "cup", "bbox_2d": [123, 45, 765, 324]}
    for result in ([], [obj, obj], [dict(obj, label="bottle")], [dict(obj, extra="bad")]):
        with pytest.raises(ModelError):
            checked_boxes(result, "cup")


def test_two_instances_reversed_and_identity_loss():
    a, b = item(100), item(600, 200)
    initial = review([a, b], [b, a], [], 12)
    prior = [dict(o, audit_seq=12) for o in initial]
    assert [o["id"] for o in review([a, b], [a, b], prior, 22, "I12-1")] == ["I12-2", "I12-1"]
    assert not review([a, b], [a], prior, 22)
    assert not review([a], [a], prior, 22, "I12-1")
    assert not review([a], [item(100, 180)], prior, 22)
    assert not review([a], [a], prior+[prior[-1]], 22)
    assert not review([a], [a], [], 22, "I12-2")


def test_same_view_handles_heading_wraparound():
    assert same_view((0, 0), math.pi, (.1, 0, -math.pi))
    assert not same_view((0, 0), 0, (0, 0, .3))
    assert not same_view((0, 0), 0, (.21, 0, 0))
    assert not same_view((0, 0), 0, (0, 0, math.nan))


def test_detector_one_to_one_and_calibrated_coordinates():
    cfg = load_config(APP_ROOT / "brain/config.yaml")
    cfg["real"]["vision_calibrated"] = True
    hit = dict(cls="bottle", conf=.96, map_x=1, map_y=2, bearing=.2, range=1,
               image_width=2000, image_height=1000, bbox=dict(cx=300, cy=150, w=200, h=100))

    def audit(hits, query="黄色瓶子", simulated=False):
        out = {"objects": [item(100)], "source": "vlm"}
        return audit_boxes(out, hits, cfg, query, simulated=simulated)

    result = audit([hit])
    assert result["verdict"] == "consistent"
    assert result["vlm"]["objects"][0]["estimated_target_xy"] == [1, 2]
    assert "estimated_target_xy" not in audit([hit], simulated=True)["vlm"]["objects"][0]
    for hits in ([], [hit, hit], [dict(hit, image_height=None)], [dict(hit, conf=.01)],
                 [dict(hit, bbox=dict(hit["bbox"], cx=1300))]):
        assert audit(hits)["verdict"] == "conflict"
    assert audit([hit], "机器人小车")["verdict"] == "candidate"
    cfg["brain"]["grounding_aliases"] = {"饮料罐": "bottle"}
    assert audit([hit], "饮料罐")["verdict"] == "consistent"
