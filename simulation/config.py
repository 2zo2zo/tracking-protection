"""config.yaml 읽기."""
from pathlib import Path

import yaml

DEFAULT_PATH = Path(__file__).resolve().parent / "config.yaml"


def load_config(path=None):
    with open(path or DEFAULT_PATH, encoding="utf-8") as f:
        return yaml.safe_load(f)


def feature_config(cfg, name):
    """기능 하나만 켤 때의 설정: cfg에 FEATURES: RUN: 이름: CONFIG를 덮어쓴다. 통합 검증은 FEATURES: INTEGRATION: CONFIG."""
    def merge(old, new):
        for k, v in new.items():
            if isinstance(v, dict) and isinstance(old.get(k), dict):
                merge(old[k], v)
            else:
                old[k] = v
    f = cfg["FEATURES"]
    merge(cfg, (f["RUN"].get(name) or f[name]).get("CONFIG", {}))
    return cfg


def blank_rows(c, camera):
    """영상 위쪽의 검은 줄 수. 후방은 16:9로 찍어 4:3 영상의 아래쪽에 붙인다 (camera의 upright)."""
    if camera == "front":
        return 0
    return c["HEIGHT"] - round(c["WIDTH"] * c["REAR_SIZE"][1] / c["REAR_SIZE"][0])
