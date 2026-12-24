"""config.yaml 읽기."""
from pathlib import Path

import yaml

DEFAULT_PATH = Path(__file__).resolve().parent / "config.yaml"


def load_config(path=None):
    with open(path or DEFAULT_PATH, encoding="utf-8") as f:
        return yaml.safe_load(f)


def blank_rows(c, camera):
    """영상 위쪽의 검은 줄 수. 후방은 16:9로 찍어 4:3 영상의 아래쪽에 붙인다 (camera의 upright)."""
    if camera == "front":
        return 0
    return c["HEIGHT"] - round(c["WIDTH"] * c["REAR_SIZE"][1] / c["REAR_SIZE"][0])
