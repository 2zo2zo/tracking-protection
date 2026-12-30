"""config.yaml과 비밀번호를 읽는다."""
import os
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
PASSWORD_ENV = "ROBOT_WEB_PASSWORD"
PASSWORD_FILE = HERE / "password.txt"       # .gitignore에 있다


def load_config(path=HERE / "config.yaml"):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def load_password(file=PASSWORD_FILE):
    """환경변수가 먼저, 없으면 password.txt의 첫 줄. 둘 다 없으면 None (제어 꺼짐)."""
    value = os.environ.get(PASSWORD_ENV, "")
    if not value and Path(file).exists():
        value = (Path(file).read_text(encoding="utf-8-sig").splitlines() or [""])[0]
    return value.strip() or None
