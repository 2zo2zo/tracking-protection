"""다른 폴더에 받은 dev의 실제 main.py --web과 웹을 따로 켜서 영상, 모드 전환, 끊김을 확인한다.

python -m web.tools.check_main <dev 사본> <numpy, opencv, pyzmq가 있는 python> [video] [control] [helpers]
helpers = main이 team_input, vehicle_risk, worker_tracker를 켜는 것까지 확인한다. 실제 포트를 쓰므로 main이나 시뮬레이터가 켜져 있지 않을 때만, 직접 골랐을 때만 한다
"""
import asyncio
import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

from web.tests.test_live import PW, Browser, colour_box, until
from web.tools import separate

HERE = Path(__file__).resolve()
WEB = ("import sys; sys.path[:0] = [sys.argv[1], sys.argv[2]]; from web.tools import separate; separate.use_ports(sys.argv[3], sys.argv[4]);"
       "from web import settings; read = settings.load_config;"
       "video = sys.argv[6]; settings.load_config = lambda: {**read(), 'VIDEO_ADDR': 'tcp://127.0.0.1:' + video};"
       "sys.argv = ['web', '--port', sys.argv[5], '--root', sys.argv[1]]; from web.__main__ import main; main()")
results = []


def note(name, ok, detail=""):
    results.append(ok)
    print(f"{'통과' if ok else '실패'}  {name}  {detail}", flush=True)


def stopped(b):
    r = b.state["control"]["request"]
    return r is not None and r["mode"] == "STOP" and r["result"] == "ok"


class Main:
    def __init__(self, python, root, ports, *options):
        self.events, self.lines = [], []
        self.p = subprocess.Popen([python, "-u", str(HERE.with_name("real_main.py")), root, *ports, *(options or ["--web"])], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for raw in self.p.stdout:
            line = raw.decode("utf-8", "replace").strip()
            self.lines.append(line)
            if line.startswith("@"):
                self.events.append(json.loads(line[1:]))

    def last(self, key):
        return next((e for e in reversed(self.events) if key in e), {})

    @property
    def moving(self):
        return self.last("moving").get("moving", False)

    def stop(self):
        self.p.kill()
        self.p.wait()

    def quit(self):
        """main이 보조 프로그램까지 스스로 정리하고 끝나게 한다."""
        if self.p.poll() is None:
            self.screen("quit")
            self.p.wait(20)

    def screen(self, mode):
        self.p.stdin.write(f"{mode}\n".encode())
        self.p.stdin.flush()


class Pair:
    """main과 웹을 함께 켜고 끈다."""

    def __init__(self, root, python, default):
        self.root, self.python = root, python
        self.pub, self.sub, self.video, self.port = map(str, (5570, 5571, 5572, 8080) if default else separate.free_ports(4))
        self.browsers = []

    def main(self, *options):
        return Main(self.python, self.root, (self.pub, self.sub, self.video), *options)

    def web(self):
        return subprocess.Popen([sys.executable, "-c", WEB, self.root, str(HERE.parents[2]), self.pub, self.sub, self.port, self.video],
                                env=dict(os.environ, ROBOT_WEB_PASSWORD=PW), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)

    async def connect(self):
        for _ in range(100):
            b = Browser(int(self.port))
            self.browsers.append(b)
            try:
                return await b.control()
            except Exception:       # noqa: BLE001  웹이 켜지는 중
                await asyncio.sleep(0.2)
        raise SystemExit("웹이 켜지지 않았습니다")


async def check(work, *a):
    pair = Pair(*a)
    pair.now, pair.site = pair.main(), pair.web()
    try:
        await work(pair)
    except AssertionError as e:
        note("도중에 멈춤", False, f"{e!r} main 출력: {[x for x in pair.now.lines if not x.startswith(chr(64))][-8:]}")
    finally:
        for b in pair.browsers:
            await b.close()
        pair.site.kill()
        if work is check_helpers:
            pair.now.quit()
        pair.now.stop()


async def check_control(pair):
    main = pair.now
    b = await pair.connect()
    await until(lambda: b.state["control"]["main"], 20)
    if not b.state["status"]["ready"]:
        await b.ask("login", password=PW)
        r = await b.start("AUTO")
        note("각도 보정 중에는 모드 시작을 막음", not r["ok"], r.get("why", ""))
    await until(lambda: b.state["status"]["ready"], 15)
    await b.close()

    b = await pair.connect()
    r = await b.start("AUTO")
    note("비밀번호 없이 모드 시작은 거절", not r["ok"], r.get("why", ""))
    await b.ask("stop")
    await until(lambda: stopped(b))
    note("비밀번호 없이 STOP은 정지 확인까지 됨", main.last("mode")["mode"] == "STOP")
    await asyncio.sleep(2.1)        # 앞의 조종자 자리가 빌 때까지

    await b.drive("MANUAL")
    note("모드 1 시작", main.last("mode")["mode"] == "MANUAL" and main.last("mode")["web_on"])
    assert (await b.start("AUTO"))["ok"]
    await until(lambda: main.moving and main.last("mode")["mode"] == "AUTO")
    note("모드 2 시작, 바퀴가 돎", True)
    await until(lambda: b.state["wheels"] and b.state["wheels"]["fl"] == 20)
    t = time.monotonic()
    await b.ask("stop")
    await until(lambda: not main.moving)
    await until(lambda: stopped(b))
    note("STOP", True, f"누른 뒤 모터 0까지 {(main.last('moving')['t'] - t) * 1000:.0f} ms, 정지 확인까지 {(time.monotonic() - t) * 1000:.0f} ms")

    r = await b.start("AUTO")
    note("STOP 바로 뒤에 다시 시작", r["ok"], r.get("why", ""))
    await until(lambda: main.moving)
    t = time.monotonic()
    await b.close()
    await until(lambda: not main.moving)
    took = main.last("moving")["t"] - t
    note("조종자 브라우저가 끊기면 정지", 1.4 < took < 2.4, f"{took:.2f}초 뒤")

    b = await pair.connect()
    await b.drive("AUTO")
    await until(lambda: main.moving)
    t = time.monotonic()
    pair.site.kill()
    await until(lambda: not main.moving)
    took = main.last("moving")["t"] - t
    note("웹을 강제로 끄면 main이 정지", 0.7 < took < 1.4, f"{took:.2f}초 뒤")
    await b.close()

    since, pair.site = time.monotonic(), pair.web()
    b = await pair.connect()
    await asyncio.sleep(1.5)
    note("웹을 다시 켜도 모드가 시작되지 않음", not any(e.get("moving") or e.get("web_on") for e in main.events if e["t"] > since)
         and b.state["status"]["mode"] == "STOP")

    main.screen("AUTO")
    await until(lambda: main.moving and b.state["status"]["mode"] == "AUTO")
    pair.site.kill()
    await b.close()
    await asyncio.sleep(2)
    note("로봇 화면에서 켠 모드는 웹이 꺼져도 계속됨", main.moving)
    pair.site = pair.web()
    b = await pair.connect()
    await b.ask("stop")
    await until(lambda: not main.moving and stopped(b))
    note("로봇 화면에서 켠 모드도 웹 STOP으로 멈춤", True)

    await b.drive("AUTO")
    main.p.kill()
    await until(lambda: not b.state["control"]["main"] and b.state["mode"] is None and b.state["wheels"] is None)
    note("main이 꺼지면 옛 값이 남지 않음", b.state["risk"] is None)
    main.stop()
    main = pair.now = pair.main()
    await until(lambda: b.state["control"]["main"] and b.state["status"]["ready"], 25)
    await asyncio.sleep(1)
    note("main을 다시 켜도 모드가 시작되지 않음", not main.moving and b.state["status"]["mode"] == "STOP")
    await b.close()


def near(frame, found, names):
    """영상 속 물체의 자리와 박스의 차이 [px]. 색으로 찾으므로 전방과 후방이 바뀌면 찾지 못한다."""
    _, head, jpeg = frame
    low, high = names[head["camera"]]
    try:
        size, seen = colour_box(jpeg, low, high)
    except ValueError:
        return size_of(jpeg), None
    ref = REF[head["camera"]]
    return size, max(abs(s - v * size[i % 2] / ref[i % 2]) for i, (s, v) in enumerate(zip(seen, found["found"]["boxes"][0]["bbox"])))


def size_of(jpeg):
    return colour_box(jpeg, (0, 0, 0), (255, 255, 255))[0]


COLOUR = {"front": ((30, 170, 220), (90, 230, 255)), "rear": ((170, 50, 0), (230, 110, 60))}
REF = {"front": (640, 480), "rear": (1280, 720)}


async def check_video(pair):
    b = await pair.connect()
    await until(lambda: b.state["control"]["main"], 20)
    print(f"      AI 칩을 켜는 방식: {pair.now.last('loader')['loader']}")
    await asyncio.sleep(1)
    note("보는 사람이 없으면 main이 압축하지 않음", pair.now.last("encoded")["encoded"] == dict(front=0, rear=0))
    await b.video("front", "rear")
    await until(lambda: len(b.frames) > 4 and len(b.found) > 4)
    b.frames.clear()
    gaps, sizes, begin = {"front": [], "rear": []}, {}, time.monotonic()
    while time.monotonic() - begin < 6:
        await asyncio.sleep(0.2)
        for name in gaps:
            frame = next((f for f in reversed(b.frames) if f[1]["camera"] == name), None)
            found = next((f for f in reversed(b.found) if f["camera"] == name), None)
            if frame and found and found["found"]["boxes"]:
                sizes[name], gap = near(frame, found, COLOUR)
                gaps[name].append(999 if gap is None else gap)
    took = time.monotonic() - begin
    note("전방 640x480, 후방 640x360", sizes == dict(front=(640, 480), rear=(640, 360)), str(sizes))
    for name, g in gaps.items():
        good = sum(x <= 4 for x in g) / max(1, len(g))
        shots = [f for f in b.frames if f[1]["camera"] == name]
        delay = sorted(f[1]["delay"] for f in shots)
        note(f"{name}: 카메라가 바뀌지 않고 박스가 물체에 맞음", good >= 0.8, f"{len(g)}번 중 {good:.0%}가 4 px 안 (2초마다 물체가 뛰는 순간 제외 못 함)")
        note(f"{name}: 영상이 옴", len(shots) / took > 5, f"{len(shots) / took:.1f}장/초, 지연 가운데값 {delay[len(delay) // 2] * 1000:.0f} ms, 최대 {delay[-1] * 1000:.0f} ms")

    await b.vs.send_json(dict(view=["rear"]))
    await asyncio.sleep(1.2)
    before = pair.now.last("encoded")["encoded"]
    await asyncio.sleep(1.5)
    after = pair.now.last("encoded")["encoded"]
    note("한쪽만 보면 main이 그 카메라만 압축", after["front"] == before["front"] and after["rear"] > before["rear"])

    slow = await pair.connect()
    slow.ack = False
    await slow.video("front", "rear")
    await b.vs.send_json(dict(view=["front", "rear"]))
    await until(lambda: b.state["status"]["ready"], 15)
    await b.drive("AUTO")
    await until(lambda: pair.now.moving and b.state["wheels"] and b.state["wheels"]["fl"] == 20)
    n, k = len(b.frames), len(b.found)
    await asyncio.sleep(1)
    t = time.monotonic()
    await b.ask("stop")
    await until(lambda: not pair.now.moving and stopped(b))
    took = pair.now.last("moving")["t"] - t
    note("느린 브라우저가 있어도 STOP과 다른 영상이 늦지 않음", took < 0.3 and len(b.frames) - n > 8 and len(slow.frames) <= 4,
         f"모터 0까지 {took * 1000:.0f} ms, 정상 브라우저 {len(b.frames) - n}장, 느린 브라우저 {len(slow.frames)}장")

    labels = {x["label"] for f in b.found[k:] if f["found"] for x in f["found"]["boxes"]}
    note("모드 2에서도 검출에는 사람과 차량만 있음 (라바콘은 토픽으로 안 나옴)", labels == {"person", "car"}, str(sorted(labels)))

    pair.now.screen("front off")
    await until(lambda: b.state["video"]["front"]["age"] > 1.2 and b.state["status"]["front_error"])
    note("전방 카메라가 고장 나면 끊김과 이유가 나오고 후방은 계속", b.state["video"]["rear"]["age"] < 0.6, b.state["status"]["front_error"])
    pair.now.screen("front on")
    await until(lambda: b.state["video"]["front"]["age"] < 0.5)
    note("카메라가 돌아오면 영상도 돌아옴", True)
    pair.now.p.kill()
    await until(lambda: b.state["video"]["front"]["age"] > 1.1 and not b.state["control"]["main"])
    pair.now.stop()
    pair.now = pair.main()
    n = len(b.frames)
    await until(lambda: len(b.frames) > n + 5, 20)
    note("main을 다시 켜면 영상이 저절로 이어짐", True)
    await b.vs.close()
    await slow.vs.close()
    await asyncio.sleep(1.2)
    before = pair.now.last("encoded")["encoded"]
    await asyncio.sleep(1.2)
    note("브라우저를 모두 닫으면 압축을 멈춤", pair.now.last("encoded")["encoded"] == before)
    pair.now.stop()
    pair.now = pair.main("--no-option")
    await until(lambda: any("--web" in x for x in pair.now.lines), 20)
    await asyncio.sleep(1.5)
    note("모니터도 --web도 없으면 카메라를 켜지 않고 안내함", pair.now.last("hz")["hz"] == [0, 0], next(x for x in pair.now.lines if "--web" in x))


async def check_helpers(pair):
    """main이 켠 보조 프로그램의 값이 웹에 나오고, 추적만 꺼졌을 때 알리는지."""
    b = await pair.connect()
    await until(lambda: b.state["control"]["main"], 20)
    await until(lambda: b.state["tracker"] and b.state["risk"], 20)
    ids = [w["id"] for w in b.state["tracks"] or []]
    note("main이 켠 worker_tracker, vehicle_risk 값이 웹에 나옴", True, f"추적 {len(ids)}명, 차량 단계 {b.state['risk']['level']}")
    await until(lambda: b.state["status"]["ready"], 15)
    await b.drive("AUTO")
    pair.now.screen("tracker off")
    t = time.monotonic()
    await until(lambda: b.state["tracker"] is False)
    took = time.monotonic() - t
    await asyncio.sleep(1)
    note("worker_tracker만 끄면 추적 끊김으로 알리고 모드와 차량 경고는 계속", b.state["status"]["mode"] == "AUTO" and b.state["risk"] is not None
         and b.state["tracks"] is None, f"{took:.2f}초 뒤")
    await b.ask("stop")
    await until(lambda: stopped(b))
    note("추적이 끊겨도 STOP은 정지 확인까지 됨", True)
    await asyncio.to_thread(pair.now.quit)
    await until(lambda: not b.state["control"]["main"])
    note("main을 끄면 main 끊김만 알림", b.state["tracker"] is None)
    await asyncio.sleep(1)
    note("main을 끄면 보조 프로그램도 꺼짐", all(code is not None for code in pair.now.last("helpers")["helpers"]))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    folder, python = str(Path(sys.argv[1]).resolve()), sys.argv[2]
    for name, work in (("video", check_video), ("control", check_control)):
        if name in sys.argv[3:] or not sys.argv[3:]:
            asyncio.run(check(work, folder, python, False))
    if "helpers" in sys.argv[3:]:
        for port in (5570, 5571, 5572, 8080):
            with socket.socket() as s:
                if s.connect_ex(("127.0.0.1", port)) == 0:
                    sys.exit(f"{port} 포트를 쓰는 프로그램이 있어 helpers는 하지 않았습니다. main, 시뮬레이터, 웹을 끄고 다시 하세요")
        asyncio.run(check(check_helpers, folder, python, True))
    print(f"{sum(results)}/{len(results)} 통과")
    sys.exit(not all(results))
