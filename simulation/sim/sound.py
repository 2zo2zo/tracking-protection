"""부저 소리를 PC 스피커로 낸다 (윈도우 전용, 다른 곳에서는 조용하다)."""
import math
import os
import struct
import sys
import tempfile
import wave


class Buzzer:
    def __init__(self, enabled, hz=2700, volume=0.25, rate=44100):
        self.on, self.path = False, None
        if not enabled or sys.platform != "win32":
            return
        n = rate // 10 // (rate // hz) * (rate // hz)       # 파형이 딱 이어지는 길이
        tone = [volume * 32767 * (1 if math.sin(math.tau * i / (rate // hz)) >= 0 else -1) for i in range(n)]
        handle, self.path = tempfile.mkstemp(suffix=".wav", prefix="buzzer_")
        os.close(handle)
        with wave.open(self.path, "wb") as f:
            f.setparams((1, 2, rate, 0, "NONE", ""))
            f.writeframes(struct.pack(f"<{n}h", *map(int, tone)))

    def set(self, on):
        if on == self.on:
            return
        self.on = on
        if self.path:
            import winsound
            try:
                if on:
                    winsound.PlaySound(self.path, winsound.SND_FILENAME | winsound.SND_ASYNC | winsound.SND_LOOP
                                       | winsound.SND_NODEFAULT)
                else:
                    winsound.PlaySound(None, 0)
            except RuntimeError:        # 스피커가 없는 PC
                pass

    def close(self):
        self.set(False)
        if self.path:
            try:
                os.remove(self.path)
            except OSError:
                pass
            self.path = None
