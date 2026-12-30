"""로봇 없이 화면을 시험한다: 가짜 main과 웹을 다른 포트로 함께 켠다. 켜져 있는 main이나 시뮬레이터에는 아무것도 보내지 않는다.

python -m web.tools.demo [--port 8090] [--before-patch]     창에 치는 말은 fake_main.py 참고
"""
import argparse
import sys
import threading
from pathlib import Path

from aiohttp import web

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from web.settings import load_config, load_password  # noqa: E402
from web.tools import fake_main, separate  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--before-patch", action="store_true", help="main 수정 전처럼 제어 토픽 없이")
    args = ap.parse_args()
    for stream in (sys.stdout, sys.stdin, sys.stderr):
        stream.reconfigure(encoding="utf-8", errors="replace")
    if not args.before_patch:
        separate.add_control_topics()
    pub, sub, video = separate.free_ports(3)
    separate.use_ports(pub, sub)
    from web.server import make_app
    cfg = load_config()
    cfg["VIDEO_ADDR"] = f"tcp://127.0.0.1:{video}"
    fake = fake_main.FakeMain(cfg["VIDEO_ADDR"])
    fake.start()

    def read():
        for line in sys.stdin:
            fake_main.command(fake, line)

    threading.Thread(target=read, daemon=True).start()
    print(f"[demo] http://localhost:{args.port}  가짜 main입니다. 로봇과 연결되지 않습니다", flush=True)
    web.run_app(make_app(cfg, load_password()), host=cfg["HOST"], port=args.port, print=None, access_log=None)
    fake.stop()


if __name__ == "__main__":
    main()
