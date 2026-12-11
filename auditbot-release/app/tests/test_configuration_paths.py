"""Resource paths survive checkout relocation and unrelated working directories."""
from pathlib import Path
import sys

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from brain.configuration import load_config


def test_real_resources_resolve_outside_working_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    cfg = load_config(APP / "brain/config_exhibit.yaml")
    root = APP.parent
    assert Path(cfg["real"]["map_yaml"]) == root / "maps/survey_20261015_110009/map.yaml"
    assert Path(cfg["real"]["survey_file"]).is_file()
    assert Path(cfg["real"]["detector_model"]) == root / "models/yolo11n.pt"
    assert cfg["safety"]["max_linear"] == 0.05
    assert cfg["safety"]["max_angular"] == 0.30


def test_absolute_override_and_disabled_model_are_preserved(tmp_path):
    config = tmp_path / "custom.yaml"
    config.write_text("real:\n  map_yaml: /custom/map.yaml\n  detector_model: null\n")
    cfg = load_config(config)
    assert cfg["real"]["map_yaml"] == "/custom/map.yaml"
    assert cfg["real"]["detector_model"] is None
