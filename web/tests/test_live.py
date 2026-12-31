"""가짜 main과 실제 웹 서버를 실제 소켓으로 연결한 시험. 포트는 비어 있는 것을 쓴다."""
import asyncio
import json
import time
from contextlib import asynccontextmanager

import aiohttp
import cv2
import numpy as np
import pytest
from aiohttp import web

from web.server import HUB, make_app
from web.settings import load_config
from web.tools import separate
from web.tools.fake_main import FakeMain

PW = "test-only"


class Browser:
    def __init__(self, port):
        self.port, self.session, self.state, self.replies, self.tasks = port, aiohttp.ClientSession(), None, [], []
        self.frames, self.found, self.ack, self.origin = [], [], True, f"http://127.0.0.1:{port}"

    async def control(self):
        self.ws = await self.session.ws_connect(f"ws://127.0.0.1:{self.port}/ws", headers={"Origin": self.origin})
        self.tasks.append(asyncio.create_task(self._read()))
        await until(lambda: self.state)
        return self

    async def _read(self):
        async for m in self.ws:
            d = json.loads(m.data)
            if d["type"] == "state":
                self.state = d
                await self.ws.send_json(dict(type="ack", n=d["n"]))
            elif d["type"] == "reply":
                self.replies.append(d)

    async def video(self, *cams):
        self.vs = await self.session.ws_connect(f"ws://127.0.0.1:{self.port}/video", headers={"Origin": self.origin})
        await self.vs.send_json(dict(view=cams))
        self.tasks.append(asyncio.create_task(self._watch()))
        return self

    async def _watch(self):
        async for m in self.vs:
            if m.type == aiohttp.WSMsgType.TEXT:
                self.found.append(json.loads(m.data))
                continue
            n = int.from_bytes(m.data[:2], "big")
            head = json.loads(m.data[2:2 + n])
            self.frames.append((time.monotonic(), head, m.data[2 + n:]))
            if self.ack:
                await self.vs.send_json(dict(ack=head["camera"]))

    async def ask(self, kind, **data):
        n = len(self.replies)
        await self.ws.send_json(dict(type=kind, **data))
        await until(lambda: len(self.replies) > n)
        return self.replies[-1]

    async def start(self, mode):
        return await self.ask("start", mode=mode, n=self.state["n"])

    def result(self):
        return (self.state["control"]["request"] or {}).get("result")

    async def beating(self):
        while True:
            await self.ws.send_json(dict(type="beat"))
            await asyncio.sleep(0.5)

    async def drive(self, mode="AUTO"):
        await until(lambda: self.state["control"]["main"])
        assert (await self.ask("login", password=PW))["ok"]
        self.tasks.append(asyncio.create_task(self.beating()))
        assert (await self.start(mode))["ok"]
        await until(lambda: self.state["status"]["mode"] == mode)

    async def close(self):
        for t in self.tasks:
            t.cancel()
        await self.session.close()


async def until(ok, limit=5.0):
    end = time.monotonic() + limit
    while not ok():
        assert time.monotonic() < end, "기다리던 상태가 되지 않음"
        await asyncio.sleep(0.01)


class World:
    async def browser(self):
        b = Browser(self.port)
        self.browsers.append(b)
        return await b.control()

    async def serve(self):
        self.runner = web.AppRunner(make_app(self.cfg, PW), access_log=None)
        await self.runner.setup()
        site = web.TCPSite(self.runner, "127.0.0.1", self.port)
        await site.start()
        self.hub = self.runner.app[HUB]

    def main(self):
        self.fake = FakeMain(self.cfg["VIDEO_ADDR"])
        self.fake.start()


@asynccontextmanager
async def world():
    w = World()
    pub, sub, video, w.port = separate.free_ports(4)
    separate.use_ports(pub, sub)
    w.cfg, w.browsers = {**load_config(), "PASSWORD_REQUIRED": True}, []
    w.cfg["VIDEO_ADDR"] = f"tcp://127.0.0.1:{video}"
    w.main()
    await w.serve()
    try:
        yield w
    finally:
        for b in w.browsers:
            await b.close()
        await w.runner.cleanup()
        await asyncio.to_thread(w.fake.stop)


def live(f):
    def run():
        async def go():
            async with world() as w:
                await f(w)
        asyncio.run(go())
    run.__name__ = f.__name__
    return run


def colour_box(jpeg, low, high):
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    ys, xs = np.nonzero(cv2.inRange(img, low, high))
    return img.shape[1::-1], [xs.min(), ys.min(), xs.max(), ys.max()]


@live
async def test_cameras_not_swapped_and_boxes_fit(w):
    b = await w.browser()
    sent = {}
    put = w.hub.store.put

    def keep(topic, t, data, now):
        if topic == "perception.detections":
            sent[data["camera"], data["t"]] = data["boxes"][0]
        return put(topic, t, data, now)

    w.hub.store.put = keep
    frames = []
    spread = w.hub.on_frame
    w.hub.link.on_frame = lambda name, t, jpeg: (frames.append((name, t, jpeg)), spread(name, t, jpeg))
    await b.video("front", "rear")
    await until(lambda: len(b.frames) >= 12)
    checked = set()
    for _, head, jpeg in b.frames:
        name, t = next((n, t) for n, t, j in frames if j == jpeg)
        assert head["camera"] == name and 0 <= head["delay"] < 1
        if (name, t) not in sent:
            continue
        low, high = ((30, 170, 220), (90, 230, 255)) if name == "front" else ((170, 50, 0), (230, 110, 60))      # 사람 노랑, 차 파랑
        size, seen = colour_box(jpeg, low, high)
        ref = w.cfg["CAMERAS"][name]["bbox"]
        want = [v * size[i % 2] / ref[i % 2] for i, v in enumerate(sent[name, t]["bbox"])]
        assert size == tuple(w.cfg["CAMERAS"][name]["size"]) and np.abs(np.subtract(seen, want)).max() <= 4
        checked.add(name)
    assert checked == {"front", "rear"} == {m["camera"] for m in b.found}


@live
async def test_only_watched_cameras_are_subscribed(w):
    await asyncio.sleep(0.5)
    assert not w.fake.watched and not any(w.fake.sent.values())
    a, b = await w.browser(), await w.browser()
    await a.video("front")
    await b.video("front", "rear")
    await until(lambda: w.fake.watched == {"front", "rear"} and a.frames and b.frames)
    await b.vs.close()
    await until(lambda: w.fake.watched == {"front"})
    await a.vs.send_json(dict(view=[]))
    await until(lambda: not w.fake.watched)
    n = dict(w.fake.sent)
    await asyncio.sleep(0.5)
    assert w.fake.sent == n
    assert all(h["camera"] == "front" for _, h, _ in a.frames)


@live
async def test_slow_browser_does_not_delay_others_or_stop(w):
    slow, fast = await w.browser(), await w.browser()
    slow.ack = False
    await slow.video("front", "rear")
    await fast.video("front", "rear")
    await until(lambda: len(fast.frames) > 10)
    assert len(slow.frames) == 2 * w.cfg["VIDEO_WINDOW"]
    n = len(fast.frames)
    await fast.drive()
    pressed = time.monotonic()
    await fast.ask("stop")
    await until(lambda: w.fake.mode == "STOP")
    assert w.fake.log[-1][0] - pressed < 0.15
    await asyncio.sleep(1.5)
    assert len(fast.frames) - n > 15 and len(slow.frames) == 2 * w.cfg["VIDEO_WINDOW"]
    assert max(h["delay"] for _, h, _ in fast.frames[n:]) < 0.3
    slow.ack = True                                     # 다시 받기 시작하면 밀린 것이 아니라 지금 장면이 온다
    for c in ("front", "front", "rear", "rear"):
        await slow.vs.send_json(dict(ack=c))
    await until(lambda: len(slow.frames) > 6)
    assert all(h["delay"] < 0.3 for _, h, _ in slow.frames[4:])


@live
async def test_dead_main_leaves_no_old_values(w):
    b = await w.browser()
    await b.video("front")
    await b.drive("MANUAL")
    await until(lambda: b.state["tracks"] and b.state["boxes"]["front"])
    w.fake.on["video"] = False                          # 영상만 끊김: 모드는 유지
    await asyncio.sleep(1.3)
    assert b.state["video"]["front"]["age"] > 1 and b.state["status"]["mode"] == "MANUAL" and w.fake.mode == "MANUAL"
    w.fake.on["topics"] = False
    await asyncio.sleep(1.2)
    s = b.state
    assert (s["status"], s["mode"], s["risk"], s["wheels"], s["side"], s["tracks"]) == (None,) * 6
    assert s["boxes"] == s["pose"] == dict(front=None, rear=None) and not s["control"]["main"]
    assert not any(t["ok"] for t in s["topics"])


@live
async def test_stop_confirmed_and_warned(w):
    b = await w.browser()
    await b.drive()
    w.fake.on["stuck"] = True
    await b.ask("stop")
    await until(lambda: b.result() == "timeout")
    w.fake.on["stuck"] = False
    await until(lambda: b.result() == "ok")
    w.fake.on["deaf"] = True
    await b.ask("stop")
    await until(lambda: b.result() == "timeout")


@live
async def test_lost_controller_stops_after_two_seconds(w):
    b, viewer = await w.browser(), await w.browser()
    await b.drive()
    await viewer.close()                                # 구경하던 사람이 나간 것은 무시
    await asyncio.sleep(2.5)
    assert w.fake.mode == "AUTO"
    left = time.monotonic()
    await b.close()
    await until(lambda: w.fake.mode == "STOP")
    assert 1.4 < w.fake.log[-1][0] - left < 2.3
    assert w.fake.requests[-1][1]["mode"] == "STOP" or w.fake.log[-1][1] == "STOP"


@live
async def test_robot_screen_mode_survives_web_loss(w):
    b = await w.browser()
    await b.drive()
    w.fake.screen = "MANUAL"
    await until(lambda: b.state["status"]["mode"] == "MANUAL")
    await b.close()
    await asyncio.sleep(3)
    assert w.fake.mode == "MANUAL"
    await w.runner.cleanup()
    await asyncio.sleep(1.5)
    assert w.fake.mode == "MANUAL"


@live
async def test_restarts_never_start_a_mode(w):
    b = await w.browser()
    await b.drive()
    await asyncio.to_thread(w.fake.stop)                # main만 다시 켬
    await asyncio.sleep(0.7)
    w.main()
    await until(lambda: b.state["control"]["main"] and w.fake.web_seq is not None, 8)
    await asyncio.sleep(1)
    assert w.fake.mode == "STOP" and not w.fake.log
    assert (await b.start("AUTO"))["ok"]
    await until(lambda: w.fake.mode == "AUTO")
    await b.close()
    await w.runner.cleanup()                            # 웹을 끔: main이 1초 뒤 멈춤
    await until(lambda: w.fake.mode == "STOP")
    n = len(w.fake.requests)
    await w.serve()                                     # 웹만 다시 켬
    b = await w.browser()
    await asyncio.sleep(1)
    assert w.fake.mode == "STOP" and len(w.fake.requests) == n and b.state["control"]["request"] is None


@live
async def test_password_and_origin(w):
    b = await w.browser()
    assert not (await b.start("AUTO"))["ok"]
    assert not (await b.ask("login", password="wrong"))["ok"]
    assert not (await b.start("MANUAL"))["ok"]
    assert (await b.ask("stop"))["ok"]
    await until(lambda: b.result() == "ok")
    for path in ("/ws", "/video"):
        for origin in ("http://evil.example", f"http://evil.example:{w.port}", None):
            with pytest.raises(aiohttp.WSServerHandshakeError):
                await b.session.ws_connect(f"ws://127.0.0.1:{w.port}{path}", headers={"Origin": origin} if origin else {})
        with pytest.raises(aiohttp.WSServerHandshakeError):         # 이름을 바꿔치기한 사이트 (DNS rebinding)
            await b.session.ws_connect(f"ws://127.0.0.1:{w.port}{path}", headers={"Origin": "http://evil.example", "Host": "evil.example"})


@live
async def test_bad_messages_do_not_break_anything(w):
    b = await w.browser()
    for text in ("x", "[]", "{}", '{"type":"start"}', '{"type":"login"}', '{"type":"resume","token":5}', '{"type":"ack","n":"a"}'):
        await b.ws.send_str(text)
    n = b.state["n"]
    await until(lambda: b.state["n"] > n + 5)
    assert (await b.ask("stop"))["ok"]


@live
async def test_tracker_lost_then_main_lost(w):
    b = await w.browser()
    await until(lambda: b.state["tracker"] is True)
    w.fake.on["tracker"] = False
    await until(lambda: b.state["tracker"] is False)
    assert b.state["status"] and b.state["tracks"] is None
    w.fake.on["tracker"] = True
    await until(lambda: b.state["tracker"] is True)
    w.fake.on["topics"], seen = False, set()            # main이 함께 끊기면 추적만 끊긴 것으로 나오지 않는다
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        seen.add(b.state["tracker"])
        await asyncio.sleep(0.02)
    assert seen == {True, None} and b.state["tracker"] is None
