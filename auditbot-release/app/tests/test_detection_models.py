from types import SimpleNamespace

import pytest

from sensors.detection_models import RTDETR_FILES, decode_rtdetr_predictions, validate_model_path


def test_rtdetr_requires_a_complete_local_model(tmp_path):
    for name in RTDETR_FILES[:-1]:
        (tmp_path / name).touch()
    with pytest.raises(ValueError, match="model.safetensors"):
        validate_model_path("rtdetrv2", tmp_path)
    (tmp_path / RTDETR_FILES[-1]).touch()
    assert validate_model_path("rtdetrv2", tmp_path) == tmp_path


def test_rtdetr_maps_named_labels_and_clips_boxes_to_the_camera_frame():
    data = {
        "boxes": [[-2, 20, 110, 900], [5, 5, 6, 6], [-10, 0, -1, 10]],
        "labels": [47, 0, 47],
        "scores": [.9, .8, .7],
    }
    outputs = {key: SimpleNamespace(tolist=lambda value=value: value) for key, value in data.items()}
    result = decode_rtdetr_predictions(outputs, {47: "cup", 0: "N/A"}, 640, 480)
    assert list(result) == [((0., 20, 110, 480.), "cup", .9)]
