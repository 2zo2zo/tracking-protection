"""부저 소리를 PC 스피커로 낸다 (윈도우, 우분투). 재생할 방법이 없으면 조용하다."""
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import wave

PLAYERS = (("paplay",), ("pw-play",), ("aplay", "-q"))      # 리눅스의 재생 프로그램. 앞의 것부터 쓴다
LINUX_SECONDS = 30      # 리눅스 재생 프로그램은 반복을 못 해서 길게 만들고, 끝나면 다시 켠다


class Buzzer:
    def __init__(self, enabled, hz=2700, volume=0.25, rate=44100):
        self.on, self.path, self.player, self.playing = False, None, None, None
        self.changed, self.closed, self.thread = threading.Event(), False, None
        if not enabled:
            return
        if sys.platform != "win32":
            self.player = next((p for p in PLAYERS if shutil.which(p[0])), None)
            if self.player is None:
                return
        n = rate // 10 // (rate // hz) * (rate // hz)       # 파형이 딱 이어지는 길이
        tone = [volume * 32767 * (1 if math.sin(math.tau * i / (rate // hz)) >= 0 else -1) for i in range(n)]
        handle, self.path = tempfile.mkstemp(suffix=".wav", prefix="buzzer_")
        os.close(handle)
        with wave.open(self.path, "wb") as f:
            f.setparams((1, 2, rate, 0, "NONE", ""))
            f.writeframes(struct.pack(f"<{n}h", *map(int, tone)) * (LINUX_SECONDS * rate // n if self.player else 1))
        if not self.player:
            self.thread = threading.Thread(target=self._windows, daemon=True)
            self.thread.start()

    def set(self, on):
        if self.player:
            self._play(on)
            return
        if on == self.on:
            return
        self.on = on
        self.changed.set()

    def _windows(self):
        """소리를 끄는 함수가 0.1~0.8초 걸려, 화면과 카메라 영상이 멈추지 않게 따로 돈다. 밀리면 마지막 상태만 따른다."""
        import winsound
        now = False
        while True:
            self.changed.wait()
            self.changed.clear()
            closed, on = self.closed, self.on and not self.closed
            if on != now:
                now = on
                try:
                    if on:
                        winsound.PlaySound(self.path, winsound.SND_FILENAME | winsound.SND_ASYNC | winsound.SND_LOOP
                                           | winsound.SND_NODEFAULT)
                    else:
                        winsound.PlaySound(None, 0)
                except RuntimeError:        # 스피커가 없는 PC
                    pass
            if closed:
                return

    def _play(self, on):
        """재생 프로그램을 켜고 끈다. 소리가 다 끝났으면 이어서 켠다. 오류로 꺼졌으면 다시 울릴 때 켠다."""
        ended = self.playing is not None and self.playing.poll() == 0
        if on and (not self.on or ended):
            self.playing = subprocess.Popen([*self.player, self.path], stdin=subprocess.DEVNULL,
                                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        elif not on and self.playing is not None:
            if self.playing.poll() is None:
                self.playing.kill()
            self.playing.wait()
            self.playing = None
        self.on = on

    def close(self):
        self.set(False)
        if self.thread:
            self.closed = True
            self.changed.set()
            self.thread.join(3)
            self.thread = None
        if self.path:
            try:
                os.remove(self.path)
            except OSError:
                pass
            self.path = None
