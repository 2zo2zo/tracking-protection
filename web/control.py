"""모드 요청과 조종자 관리. 통신 없이 계산만 한다. 시각(now)은 밖에서 받는 time.monotonic().

asyncio 스레드(버튼, 로그인)와 ZeroMQ 스레드(tick, 받은 값)가 함께 쓰므로 모두 잠금 안에서 한다.
조종자 신호 감시를 tick에 둔 이유: 웹 서버 쪽이 멈춰도 ZeroMQ 스레드가 STOP을 보내게.
"""
import hmac
import secrets
import threading
from functools import wraps

STOP, MODES = "STOP", ("STOP", "MANUAL", "AUTO")


def locked(f):
    @wraps(f)
    def inner(self, *a, **k):
        with self.lock:
            return f(self, *a, **k)
    return inner


class Refused(Exception):
    """화면에 보여 줄 거절 이유."""


class Control:
    def __init__(self, cfg, password=None, linked=True):
        self.cfg, self.password, self.linked = cfg, password, linked
        self.open = cfg["PASSWORD_REQUIRED"] is False       # 비밀번호 없이 조종
        self.lock = threading.RLock()
        self.request = None         # 마지막 요청 {seq, mode, t, by, result}
        self.last_seq, self.sent, self.stop_t = 0, (None, 0.0), 0.0     # stop_t = 마지막으로 STOP을 누른 시각
        self.status, self.status_t = None, None
        self.holder, self.beat_t = None, 0.0            # 조종자 브라우저, 마지막 신호 시각
        self.token, self.token_t = None, 0.0
        self.fails = {}             # 주소: 틀린 시각들
        self.estop_request, self.estop_sent, self.estop_status = None, 0.0, None      # 긴급 정지: 마지막 요청 {seq, on, t}, 다음에 보낼 시각, main/stop.py의 (상태, 시각)

    # ---- 버튼 ----
    def _press(self, mode, now, by):
        self.last_seq = max(int(now * 1000), self.last_seq + 1)
        self.request = dict(seq=self.last_seq, mode=mode, t=now, by=by, result="pending", seen=False)
        if mode == STOP:
            self.stop_t = now
        return self.last_seq

    @locked
    def stop(self, now, by="web"):
        if not self.linked:
            raise Refused("제어 미연결이라 웹에서 멈출 수 없습니다. 로봇 화면의 STOP을 누르세요")
        return self._press(STOP, now, by)

    @locked
    def estop(self, on, now):
        """긴급 정지(on)와 해제. 누구나 누를 수 있다."""
        if not self.linked:
            raise Refused("제어 미연결이라 웹에서 멈출 수 없습니다. 로봇 화면의 EMERGENCY STOP을 누르세요")
        self.last_seq = max(int(now * 1000), self.last_seq + 1)
        self.estop_request, self.estop_sent = dict(seq=self.last_seq, on=on, t=now), 0.0
        return self.last_seq

    def _estop_on(self, now):
        """긴급 정지 중인지. 상태가 끊겼으면 None."""
        s = self.estop_status
        return s[0]["on"] if s and now - s[1] <= self.cfg["TIMEOUT_LONG"] else None

    def _estop_waiting(self):
        r, s = self.estop_request, self.estop_status
        return r is not None and (s is None or s[0]["seq"] != r["seq"])

    @locked
    def on_estop(self, data, t):
        self.estop_status = data, t

    @locked
    def tick_estop(self, now):
        """지금 보낼 request.estop. 처리됐다는 답이 올 때까지 반복한다. 해제는 main이 늦은 것을 받지 않으므로 잠깐만 보낸다."""
        r = self.estop_request
        if not self._estop_waiting() or now < self.estop_sent or not r["on"] and now - r["t"] > self.cfg["CONFIRM_TIME"]:
            return None
        self.estop_sent = now + 1 / self.cfg["REQUEST_HZ"]
        return dict(r)

    @locked
    def start(self, mode, client, now, seen_t):
        """seen_t = 버튼을 누를 때 브라우저가 보고 있던 상태를 서버가 보낸 시각."""
        if mode not in MODES[1:]:
            raise Refused("모르는 모드입니다")
        if not self.linked:
            raise Refused("제어 미연결 (main 수정 전)")
        if self.password is None and not self.open:
            raise Refused("비밀번호가 설정되지 않아 제어가 꺼져 있습니다")
        if client is None or client != self.holder or now - self.beat_t > self.cfg["BEAT_LOST"]:
            raise Refused("\"조종 시작\"을 먼저 누르세요" if self.open else "조종자로 로그인해야 모드를 시작할 수 있습니다")
        if not self._fresh(now):
            raise Refused("main 상태가 끊겨 시작할 수 없습니다")
        if self._estop_on(now):
            raise Refused("긴급 정지 중입니다. 먼저 해제하세요")
        if not self.status["ready"]:
            raise Refused("전방 각도 보정이 끝나지 않았습니다")
        if seen_t is None or now - seen_t > self.cfg["START_FRESH"] or self.stop_t > seen_t:
            raise Refused("늦게 도착한 요청이라 시작하지 않았습니다. 다시 누르세요")
        self.beat_t = now
        return self._press(mode, now, "web")

    # ---- 조종자 ----
    @locked
    def login(self, client, password, address, now):
        """맞으면 다시 연결할 때 쓸 표를 돌려준다. PASSWORD_REQUIRED가 false면 비밀번호를 보지 않는다."""
        if self.open:
            return self._enter(client, now)
        if self.password is None:
            raise Refused("비밀번호가 설정되지 않아 제어가 꺼져 있습니다")
        window = self.cfg["LOGIN_WINDOW"]
        for key in list(self.fails):
            self.fails[key] = [t for t in self.fails[key] if now - t < window]
            if not self.fails[key]:
                del self.fails[key]
        mine = self.fails.get(address, [])
        if len(mine) >= self.cfg["LOGIN_TRIES"] or sum(map(len, self.fails.values())) >= self.cfg["LOGIN_TRIES_ALL"]:
            raise Refused(f"여러 번 틀려 잠겼습니다. {window}초 뒤에 다시 시도하세요")
        if not isinstance(password, str) or not hmac.compare_digest(password.encode("utf-8", "replace"), self.password.encode()):
            self.fails[address] = [*mine, now]
            raise Refused("비밀번호가 틀렸습니다")
        self.fails.pop(address, None)
        return self._enter(client, now)

    def _enter(self, client, now):
        self._take(client, now)
        self.token = secrets.token_urlsafe(24)
        return self.token

    def _take(self, client, now):
        self._expire(now)
        if self.holder not in (None, client):
            raise Refused("다른 사람이 조종 중입니다")
        self.holder, self.beat_t, self.token_t = client, now, now

    @locked
    def resume(self, client, token, now):
        """끊겼던 조종자가 돌아옴. 모드는 시작하지 않는다."""
        if not (self.token and isinstance(token, str) and hmac.compare_digest(token.encode("utf-8", "replace"), self.token.encode())
                and now - self.token_t <= self.cfg["RESUME_TIME"]):
            raise Refused("\"조종 시작\"을 다시 누르세요" if self.open else "다시 로그인하세요")
        self._expire(now)
        self.holder, self.beat_t, self.token_t = client, now, now

    @locked
    def beat(self, client, now):
        self._expire(now)           # 이미 끊긴 뒤에 온 신호로 되살리지 않는다
        if client == self.holder:
            self.beat_t = self.token_t = now

    @locked
    def logout(self, client, now):
        if client == self.holder:
            self.holder = self.token = None
            self._watch(now)

    def _expire(self, now):
        if self.holder is not None and now - self.beat_t > self.cfg["BEAT_LOST"]:
            self.holder = None
        self._watch(now)

    def _watch(self, now):
        """조종자가 없는데 웹에서 켠 모드가 돌고 있으면 STOP. 로봇 화면에서 켠 모드(web_on false)는 건드리지 않는다."""
        r, s = self.request, self.status
        if self.holder is not None or r is None or r["mode"] == STOP:
            return
        if s is not None and s["web_seq"] == r["seq"] and s["web_on"] is False:
            return
        self._press(STOP, now, "lost")

    # ---- main에서 받은 값 ----
    def _fresh(self, now):
        return self.status is not None and now - self.status_t <= self.cfg["TIMEOUT_LONG"]

    @locked
    def on_status(self, data, t):
        self.status, self.status_t = data, t
        r = self.request
        if r is None or data["web_seq"] != r["seq"]:
            return
        same = data["mode"] == r["mode"]
        if r["result"] == "pending":
            if not same:
                r["result"] = "rejected"
            elif r["mode"] != STOP:
                r["result"] = "ok"
            else:
                r["seen"] = True            # 이 뒤에 오는 바퀴값까지 0이어야 정지 확인
        elif r["result"] == "ok" and not same:
            r["result"] = "over"            # 그 뒤에 로봇 화면 등에서 모드가 바뀜

    @locked
    def on_wheels(self, data, t):
        r = self.request
        if r and r["seen"] and r["result"] == "pending" and self.status["mode"] == STOP \
                and all(data[k] == 0 for k in ("fl", "rl", "fr", "rr")):
            r["result"] = "ok"

    @locked
    def tick(self, now):
        """지금 보낼 request.mode. 보낼 때가 아니면 None. 새 요청은 바로, 그 뒤에는 같은 값을 REQUEST_HZ로."""
        self._expire(now)
        r = self.request
        if r is None or not self.linked or (self.sent[0] == r["seq"] and now < self.sent[1]):
            return None
        self.sent = r["seq"], now + 1 / self.cfg["REQUEST_HZ"]
        return {k: r[k] for k in ("seq", "mode", "t")}

    # ---- 화면 ----
    @locked
    def view(self, now, client=None):
        r, fresh = self.request, self._fresh(now)
        out = dict(linked=self.linked, open=self.open, password=self.password is not None or self.open, main=fresh,
                   taken=self.holder is not None, mine=client is not None and client == self.holder, request=None)
        e = self.estop_request
        late = self._estop_waiting() and now - e["t"] > self.cfg["CONFIRM_TIME"] and (e["on"] or now - e["t"] < 8)
        out["estop"] = dict(on=self._estop_on(now), late=("on" if e["on"] else "off") if late else None)
        if r is not None:
            result = r["result"]
            if result == "pending" and now - r["t"] > self.cfg["CONFIRM_TIME"]:
                result = "timeout"
            elif result == "ok" and not fresh:
                result = "unknown"          # 확인한 뒤 main이 끊김: 지금도 멈춰 있는지 모른다
            out["request"] = dict(seq=r["seq"], mode=r["mode"], by=r["by"], result=result, age=round(now - r["t"], 1))
        return out
