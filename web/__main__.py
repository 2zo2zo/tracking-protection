"""웹을 켠다: 프로젝트 맨 위 폴더에서 python -m web    끄기: Ctrl+C"""
import argparse
import signal
import socket
import sys
from pathlib import Path

from aiohttp import web

from .settings import PASSWORD_ENV, load_config, load_password


def addresses():
    """이 기기의 주소들."""
    found = set()
    try:
        found = {a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)}
    except OSError:         # 기기 이름의 주소를 못 찾아도(socket.gaierror) 웹은 켠다
        pass
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))     # 보내지는 않고, 바깥으로 나갈 때 쓰는 주소만 알아낸다
            found.add(s.getsockname()[0])
        except OSError:
            pass
    return sorted(a for a in found if not a.startswith("127."))


def main():
    ap = argparse.ArgumentParser(description="로봇 모니터링·제어 웹")
    ap.add_argument("--port", type=int)
    ap.add_argument("--root", help="communication 폴더가 있는 다른 프로젝트 폴더 (임시 사본으로 시험할 때)")
    args = ap.parse_args()
    sys.path.insert(0, str(Path(args.root or Path(__file__).parent.parent).resolve()))
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8", errors="replace")
    from .server import HUB, make_app
    cfg, password = load_config(), load_password()
    port = args.port or cfg["PORT"]
    app = make_app(cfg, password)
    print("[web] 접속 주소: " + "  ".join(f"http://{a}:{port}" for a in ["localhost", *addresses()]))
    if not app[HUB].control.linked:
        print("[web] 제어 미연결 (main 수정 전): communication/topics.py에 REQUEST_MODE, STATUS_MAIN이 없어 보기만 됩니다")
    elif cfg["PASSWORD_REQUIRED"] is False:
        print("[web] 비밀번호 없이 조종합니다. 같은 와이파이의 누구나 모드를 시작할 수 있습니다 (config.yaml의 PASSWORD_REQUIRED)")
    elif password is None:
        print(f"[web] 비밀번호가 없어 모드 시작을 껐습니다 (STOP은 됨). 환경변수 {PASSWORD_ENV}나 web/password.txt로 정하세요")
    print("[web] 웹 STOP은 비상 정지가 아닙니다", flush=True)
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(0))
    try:
        web.run_app(app, host=cfg["HOST"], port=port, print=None, access_log=None, shutdown_timeout=2)
    except OSError as e:
        sys.exit(f"[web] {port} 포트를 열 수 없습니다. 웹이 이미 켜져 있는지 확인하세요. ({e})")


if __name__ == "__main__":
    main()
