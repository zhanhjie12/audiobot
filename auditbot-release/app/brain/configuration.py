"""Load configuration with resource paths anchored to app/, independent of cwd."""
from pathlib import Path
import yaml

APP_ROOT = Path(__file__).resolve().parents[1]


def load_config(filename):
    cfg = yaml.safe_load(Path(filename).read_text(encoding="utf-8"))
    real = cfg.get("real", {})
    for key in ("map_yaml", "survey_file", "detector_model"):
        value = real.get(key)
        if value:
            path = Path(value).expanduser()
            real[key] = str((APP_ROOT / path).resolve() if not path.is_absolute() else path)
    return cfg
