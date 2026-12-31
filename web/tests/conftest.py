import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from web.tools import separate  # noqa: E402

separate.add_control_topics()       # 메모리에만. topics.py 파일은 바꾸지 않는다
