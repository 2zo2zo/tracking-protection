"""aiohttp 서버. /ws = 상태와 제어, /video = 영상 전용. 영상이 밀려도 제어가 늦어지지 않게 나눈다."""
import asyncio
import hashlib
import ipaddress
import itertools
import json
import socket
import threading
import time
from collections import defaultdict
from urllib.parse import urlsplit

from aiohttp import WSCloseCode, WSMsgType, web

from .control import Control, Refused
from .link import Link
from .settings import HERE
from .store import Rate, Store

HEADERS = {
    "Content-Security-Policy": "default-src 'self'; img-src 'self' blob: data:; connect-src 'self' ws: wss:; frame-ancestors 'none'",
    "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer", "Cache-Control": "no-cache",
}


class Viewer:
    """영상을 보는 브라우저 하나. 카메라마다 가장 새 장면 하나만 들고 있고, 받았다는 답이 와야 다음 것을 보낸다."""

    def __init__(self, ws, window):
        self.ws, self.window = ws, window
        self.cameras, self.next, self.flying, self.boxes = frozenset(), {}, defaultdict(int), {}
        self.wake = asyncio.Event()

    def offer(self, name, t, jpeg):
        if name in self.cameras:
            self.next[name] = t, jpeg       # 못 보낸 옛 장면은 버려진다
            self.wake.set()

    def offer_boxes(self, name, found):
        """검출 박스. 상태(초당 10번)를 기다리면 움직이는 물체와 어긋나 보여서 오는 대로 보낸다."""
        if name in self.cameras and self.flying[name] < self.window:
            self.boxes[name] = found
            self.wake.set()

    def ack(self, name):
        self.flying[name] = max(0, self.flying[name] - 1)
        self.wake.set()

    async def run(self):
        while not self.ws.closed:
            await self.wake.wait()
            self.wake.clear()
            while self.boxes:
                name, found = self.boxes.popitem()
                await self.ws.send_str(json.dumps(dict(camera=name, found=found), ensure_ascii=False))
            for name in list(self.next):
                if self.flying[name] >= self.window or name not in self.next:
                    continue
                t, jpeg = self.next.pop(name)
                self.flying[name] += 1
                head = json.dumps(dict(camera=name, delay=round(max(0.0, time.monotonic() - t), 3))).encode()
                await self.ws.send_bytes(len(head).to_bytes(2, "big") + head + jpeg)
                if self.next:
                    self.wake.set()


class Hub:
    """브라우저들과 Link 사이."""

    def __init__(self, cfg, password, link_class=Link):
        from communication import topics
        self.cfg = cfg
        linked = hasattr(topics, "REQUEST_MODE") and hasattr(topics, "STATUS_MAIN")
        self.control = Control(cfg, password, linked)
        self.store = Store(cfg, [t for t in topics.FIELDS if not t.startswith("request.")])
        self.link = link_class(cfg, self.store, self.control, self.on_frame, self.on_boxes)
        self.viewers, self.sockets, self.ids = set(), set(), itertools.count(1)
        self.frames, self.frames_lock = {}, threading.Lock()        # 아직 asyncio 쪽으로 넘기지 않은 최신 장면
        self.video = {c: dict(rate=Rate(cfg["RATE_WINDOW"]), t=None, since=None) for c in cfg["CAMERAS"]}
        self.loop = None

    # ---- 영상 ----
    def on_frame(self, name, t, jpeg):
        """ZeroMQ 스레드에서 불린다. asyncio가 바쁘면 쌓지 않고 덮어쓴다."""
        with self.frames_lock:
            waiting, self.frames[name] = bool(self.frames), (t, jpeg)
        if not waiting:
            try:
                self.loop.call_soon_threadsafe(self.spread)
            except RuntimeError:            # 끄는 중
                pass

    def spread(self):
        with self.frames_lock:
            frames, self.frames = self.frames, {}
        for name, (t, jpeg) in frames.items():
            self.video[name]["t"] = t
            self.video[name]["rate"].add(time.monotonic())
            for v in self.viewers:
                v.offer(name, t, jpeg)

    def on_boxes(self, name):
        """ZeroMQ 스레드에서 불린다. 값은 store에서 꺼내므로 쌓이지 않는다."""
        try:
            self.loop.call_soon_threadsafe(self.spread_boxes, name)
        except RuntimeError:                # 끄는 중
            pass

    def spread_boxes(self, name):
        found = self.store.boxes(name, time.monotonic())
        for v in self.viewers:
            if found:
                v.offer_boxes(name, found)

    def rewatch(self):
        """보는 사람이 있는 카메라만 구독한다."""
        want = frozenset().union(*(v.cameras for v in self.viewers))
        for name, v in self.video.items():
            if (name in want) != (v["since"] is not None):
                v.update(since=time.monotonic() if name in want else None, t=None)
        self.link.watch(want)

    # ---- 상태 ----
    def state(self, now):
        s = self.store.snapshot(now)
        s["video"] = {}
        for name, v in self.video.items():
            start = v["t"] if v["t"] is not None else v["since"]
            s["video"][name] = dict(watched=v["since"] is not None, hz=v["rate"].get(now), seen=v["t"] is not None,
                                    age=None if start is None else round(max(0.0, now - start), 1))
        s["people"] = len(self.sockets)
        return s


HUB, VERSION = web.AppKey("hub", Hub), web.AppKey("version", str)


def same_origin(request, cfg):
    """다른 사이트가 연 페이지에서 온 연결을 막는다. 주소는 IP, localhost, 이 기기 이름만 받는다."""
    origin, host = urlsplit(request.headers.get("Origin", "")), request.host
    if origin.scheme not in ("http", "https") or origin.netloc.lower() != host.lower():
        return False
    name = (origin.hostname or "").lower()
    me = socket.gethostname().lower()
    if name in {"localhost", me, f"{me}.local", *(h.lower() for h in cfg["ALLOWED_HOSTS"])}:
        return True
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        return False


async def open_socket(request, beat):
    if not same_origin(request, request.app[HUB].cfg):
        raise web.HTTPForbidden(text="허용하지 않은 주소에서 연결했습니다")
    ws = web.WebSocketResponse(heartbeat=beat, max_msg_size=4096, compress=False)
    await ws.prepare(request)
    return ws


async def messages(ws):
    """브라우저가 보낸 JSON 물체만 하나씩."""
    async for m in ws:
        if m.type == WSMsgType.TEXT:
            try:
                data = json.loads(m.data)
            except ValueError:
                continue
            if isinstance(data, dict):
                yield data


async def finish(*tasks):
    for t in tasks:
        t.cancel()
    await asyncio.gather(*tasks, return_exceptions=True)


async def control_socket(request):
    hub = request.app[HUB]
    cfg, control = hub.cfg, hub.control
    ws = await open_socket(request, 5)
    me, sent_at, acked = next(hub.ids), {}, 0
    hub.sockets.add(ws)

    async def push():
        """상태를 초당 STATE_HZ번. 답이 밀린 브라우저에는 쌓지 않고 건너뛴다."""
        for n in itertools.count(1):
            while n - 1 - acked >= cfg["STATE_WINDOW"]:
                await asyncio.sleep(0.02)
            now = time.monotonic()
            sent_at[n] = now
            for old in [k for k in sent_at if k < n - 50]:
                del sent_at[old]
            await ws.send_str(json.dumps(dict(type="state", n=n, control=control.view(now, me), **hub.state(now)),
                                         ensure_ascii=False, allow_nan=False))
            await asyncio.sleep(max(0.0, 1 / cfg["STATE_HZ"] - (time.monotonic() - now)))

    await ws.send_str(json.dumps(dict(
        type="hello", version=request.app[VERSION], cameras=cfg["CAMERAS"], lane_width=cfg["LANE_WIDTH"], robot=[cfg["ROBOT_LENGTH"], cfg["ROBOT_WIDTH"]],
        hold=cfg["HOLD_TIME"], beat=cfg["BEAT_TIME"], video_timeout=cfg["VIDEO_TIMEOUT"], confirm=cfg["CONFIRM_TIME"])))
    task = asyncio.create_task(push())
    try:
        async for m in messages(ws):
            now, kind = time.monotonic(), m.get("type")
            try:
                reply = None
                if kind == "ack" and isinstance(m.get("n"), int):
                    acked = max(acked, min(m["n"], max(sent_at, default=0)))
                    continue
                if kind == "beat":
                    control.beat(me, now)
                    continue
                if kind == "stop":
                    reply = dict(seq=control.stop(now))
                elif kind in ("estop", "release"):
                    reply = dict(seq=control.estop(kind == "estop", now))
                elif kind == "start":
                    n = m.get("n")
                    reply = dict(seq=control.start(m.get("mode"), me, now, sent_at.get(n) if isinstance(n, int) else None))
                elif kind == "login":
                    reply = dict(token=control.login(me, m.get("password"), request.remote, now))
                elif kind == "resume":
                    control.resume(me, m.get("token"), now)
                    reply = {}
                elif kind == "logout":
                    control.logout(me, now)
                    reply = {}
                if reply is not None:
                    await ws.send_str(json.dumps(dict(type="reply", to=kind, ok=True, **reply)))
            except Refused as e:
                await ws.send_str(json.dumps(dict(type="reply", to=kind, ok=False, why=str(e)), ensure_ascii=False))
    except ConnectionError:
        pass
    finally:
        hub.sockets.discard(ws)
        await finish(task)
    return ws


async def video_socket(request):
    hub = request.app[HUB]
    ws = await open_socket(request, 5)
    viewer = Viewer(ws, hub.cfg["VIDEO_WINDOW"])
    hub.viewers.add(viewer)
    task = asyncio.create_task(viewer.run())
    try:
        async for m in messages(ws):
            if isinstance(m.get("view"), list):
                viewer.cameras = frozenset(c for c in hub.cfg["CAMERAS"] if c in m["view"])
                viewer.next = {c: f for c, f in viewer.next.items() if c in viewer.cameras}
                hub.rewatch()
            elif m.get("ack") in hub.cfg["CAMERAS"]:
                viewer.ack(m["ack"])
    except ConnectionError:
        pass
    finally:
        hub.viewers.discard(viewer)
        hub.rewatch()
        await finish(task)
    return ws


async def index(_):
    return web.FileResponse(HERE / "static" / "index.html")


def make_app(cfg, password, link_class=Link):
    app = web.Application()
    hub = app[HUB] = Hub(cfg, password, link_class)
    files = sorted((HERE / "static").iterdir())
    app[VERSION] = hashlib.sha256(b"".join(f.read_bytes() for f in files)).hexdigest()[:12]

    async def headers(_, response):
        response.headers.update(HEADERS)

    async def start(_):
        hub.loop = asyncio.get_running_loop()
        hub.link.start()

    async def close_sockets(_):
        for ws in [*hub.sockets, *(v.ws for v in hub.viewers)]:
            await ws.close(code=WSCloseCode.GOING_AWAY)

    async def stop(_):
        await asyncio.to_thread(hub.link.stop)

    app.on_response_prepare.append(headers)
    app.on_startup.append(start)
    app.on_shutdown.append(close_sockets)
    app.on_cleanup.append(stop)
    app.add_routes([web.get("/", index), web.get("/ws", control_socket), web.get("/video", video_socket),
                    web.static("/static", HERE / "static")])
    return app
