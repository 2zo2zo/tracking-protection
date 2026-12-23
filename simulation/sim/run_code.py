"""파이썬 파일을 가상 부품과 함께 실행한다. tools/launch.py --code가 쓴다.

같은 폴더에 제조사 Raspbot_Lib.py가 있어도 가상 부품이 먼저 쓰이게 순서를 정한다.
"""
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

if __name__ == "__main__":
    path = Path(sys.argv[1]).resolve()
    sys.argv = sys.argv[1:]
    here = str(ROOT / "sim")
    sys.path = [str(ROOT / "sim" / "parts"), str(path.parent), str(ROOT),
                *(p for p in sys.path if p not in (here, ""))]
    runpy.run_path(str(path), run_name="__main__")
