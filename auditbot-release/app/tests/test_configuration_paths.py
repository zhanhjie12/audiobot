"""Resource paths survive checkout relocation and unrelated working directories."""
from pathlib import Path
import sys

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from brain.configuration import load_config


def test_optional_key_without_posix_checks(tmp_path, monkeypatch):
    import os
    import pytest
    from brain.model_api import read_key_file

    monkeypatch.delattr(os, "O_NOFOLLOW", raising=False)
    path = tmp_path / "optional.key"
    assert read_key_file(str(path)) == ""
    path.write_text("dummy")
    with pytest.raises(ValueError):
        read_key_file(str(path))


def test_real_resources_resolve_outside_working_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    cfg = load_config(APP / "brain/config_exhibit.yaml")
    root = APP.parent
    assert Path(cfg["real"]["map_yaml"]) == root / "maps/survey_20261015_110009/map.yaml"
    assert Path(cfg["real"]["survey_file"]).is_file()
    assert cfg["real"]["detector_backend"] == "rtdetrv2"
    assert Path(cfg["real"]["detector_model"]) == root / "models/rtdetr-v2-s"
    assert cfg["safety"]["max_linear"] == 0.05
    assert cfg["safety"]["max_angular"] == 0.30


def test_absolute_override_and_disabled_model_are_preserved(tmp_path):
    config = tmp_path / "custom.yaml"
    override = (tmp_path / "map.yaml").as_posix()
    config.write_text(f"real:\n  map_yaml: {override}\n  detector_model: null\n")
    cfg = load_config(config)
    assert Path(cfg["real"]["map_yaml"]) == Path(override)
    assert cfg["real"]["detector_model"] is None
