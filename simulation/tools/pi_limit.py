"""프로그램을 Raspberry Pi 5만큼 느리게 돌리고 사용량을 잰다 (윈도우 전용).

- 코어 수: 이 PC의 빠른 코어 중 정한 개수에만 묶는다.
- 속도: 몇 ms 단위로 돌리고 멈추기를 되풀이해 고르게 느려지게 한다.
  (윈도우의 CPU 사용률 제한은 0.4초씩 통째로 멈춰서 Pi와 다르다.)
  멈춘 동안 클럭이 떨어지면 속도가 들쭉날쭉하므로, 우선순위가 가장 낮은 작업으로 코어를 깨워 둔다.
- 메모리: Job Object의 한도를 쓴다.
"""
import ctypes
import math
import os
import subprocess
import sys
import threading
import time

GB = 2 ** 30
WARMER = """import ctypes
k = ctypes.windll.kernel32
k.SetPriorityClass(ctypes.c_void_p(-1), 0x40)       # IDLE: 다른 작업이 있으면 바로 비켜준다
while True: pass"""


def bench(seconds=0.4):
    """파이썬 단일 코어의 평균 계산 속도 (백만 회/초). PC와 Pi에서 같은 함수로 재서 비교한다."""
    count, x, start = 0, 0.0, time.perf_counter()
    while (spent := time.perf_counter() - start) < seconds:
        for i in range(2000):
            x = x * 0.5 + math.sqrt(i + x)
        count += 2000
    return count / spent / 1e6


if sys.platform == "win32":
    from ctypes import wintypes as W

    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    ntdll = ctypes.WinDLL("ntdll")
    kernel.CreateJobObjectW.restype = W.HANDLE
    kernel.CreateJobObjectW.argtypes = [W.LPVOID, W.LPCWSTR]
    kernel.SetInformationJobObject.argtypes = [W.HANDLE, ctypes.c_int, W.LPVOID, W.DWORD]
    kernel.QueryInformationJobObject.argtypes = [W.HANDLE, ctypes.c_int, W.LPVOID, W.DWORD, W.LPVOID]
    kernel.AssignProcessToJobObject.argtypes = [W.HANDLE, W.HANDLE]
    kernel.TerminateJobObject.argtypes = [W.HANDLE, W.UINT]
    kernel.CloseHandle.argtypes = [W.HANDLE]
    kernel.GetCurrentProcess.restype = W.HANDLE
    kernel.GetSystemCpuSetInformation.argtypes = [W.LPVOID, W.ULONG, W.LPVOID, W.HANDLE, W.ULONG]
    kernel.OpenProcess.restype = W.HANDLE
    kernel.OpenProcess.argtypes = [W.DWORD, W.BOOL, W.DWORD]
    ntdll.NtResumeProcess.argtypes = [W.HANDLE]
    ntdll.NtSuspendProcess.argtypes = [W.HANDLE]
    ntdll.NtGetNextThread.argtypes = [W.HANDLE, W.HANDLE, W.DWORD, W.ULONG, W.ULONG, ctypes.POINTER(W.HANDLE)]
    kernel.GetThreadContext.argtypes = [W.HANDLE, W.LPVOID]
    kernel.QueryProcessCycleTime.argtypes = [W.HANDLE, ctypes.POINTER(ctypes.c_uint64)]
    kernel.QueryThreadCycleTime.argtypes = [W.HANDLE, ctypes.POINTER(ctypes.c_uint64)]
    kernel.GetCurrentThread.restype = W.HANDLE
    CREATE_SUSPENDED = 0x4
    PROCESS_LIST, EXTENDED_LIMIT = 3, 9
    SUSPEND_RESUME, QUERY_PROCESS, THREAD_CONTEXT = 0x0800, 0x0400, 0x0008
    LIMIT_AFFINITY, LIMIT_JOB_MEMORY, LIMIT_KILL_ON_CLOSE = 0x10, 0x200, 0x2000

    class _Basic(ctypes.Structure):
        _fields_ = [("process_time", ctypes.c_int64), ("job_time", ctypes.c_int64), ("flags", W.DWORD),
                    ("min_ws", ctypes.c_size_t), ("max_ws", ctypes.c_size_t), ("active", W.DWORD),
                    ("affinity", ctypes.c_size_t), ("priority", W.DWORD), ("scheduling", W.DWORD)]

    class _Extended(ctypes.Structure):
        _fields_ = [("basic", _Basic), ("io", ctypes.c_uint64 * 6), ("process_memory", ctypes.c_size_t),
                    ("job_memory", ctypes.c_size_t), ("peak_process", ctypes.c_size_t),
                    ("peak_job", ctypes.c_size_t)]

    class _Processes(ctypes.Structure):
        _fields_ = [("assigned", W.DWORD), ("count", W.DWORD), ("ids", ctypes.c_size_t * 64)]

    def pick_cores(count):
        """서로 다른 빠른 물리 코어 count개의 비트마스크."""
        size = W.ULONG()
        me = kernel.GetCurrentProcess()
        kernel.GetSystemCpuSetInformation(None, 0, ctypes.byref(size), me, 0)
        buf = ctypes.create_string_buffer(size.value)
        if not kernel.GetSystemCpuSetInformation(buf, size, ctypes.byref(size), me, 0):
            raise ctypes.WinError(ctypes.get_last_error())
        raw, found, at = buf.raw, {}, 0
        while at < size.value:
            if int.from_bytes(raw[at + 12:at + 14], "little") == 0:         # 프로세서 그룹 0
                number, core, speed = raw[at + 14], raw[at + 15], raw[at + 18]
                found.setdefault(core, (speed, number))
            at += int.from_bytes(raw[at:at + 4], "little")
        # 가장 빠른 등급에서 번호가 큰 쪽부터 (0번 코어는 윈도우가 많이 쓴다)
        best = sorted(found.values(), reverse=True)[:count]
        return sum(1 << number for _, number in best)

    def _cycle_hz():
        """1초에 세는 사이클 수 (클럭이 변해도 일정하다)."""
        rates = []
        for _ in range(5):      # 도중에 밀려난 측정은 작게 나오므로 가장 큰 값을 쓴다
            a, b, start = ctypes.c_uint64(), ctypes.c_uint64(), time.perf_counter()
            kernel.QueryThreadCycleTime(kernel.GetCurrentThread(), ctypes.byref(a))
            while time.perf_counter() - start < 0.01:
                pass
            kernel.QueryThreadCycleTime(kernel.GetCurrentThread(), ctypes.byref(b))
            rates.append((b.value - a.value) / (time.perf_counter() - start))
        return max(rates)

    def thread_handles(process):
        """프로세스의 모든 스레드."""
        found, last = [], None
        while True:
            h = W.HANDLE()
            if ntdll.NtGetNextThread(process, last, THREAD_CONTEXT, 0, 0, ctypes.byref(h)) != 0:
                return found
            last = h.value
            found.append(last)

    class Job:
        """한도 안에서 도는 프로그램 하나. mask = 쓸 수 있는 코어, memory = 바이트."""

        def __init__(self, mask, memory):
            self.handle = kernel.CreateJobObjectW(None, None)
            self.members, self.hz = {}, _cycle_hz()     # pid -> 핸들
            info = _Extended()
            info.basic.flags = LIMIT_KILL_ON_CLOSE | LIMIT_JOB_MEMORY | LIMIT_AFFINITY
            info.basic.affinity = mask
            info.job_memory = int(memory)
            self._set(EXTENDED_LIMIT, info)

        def _set(self, kind, value):
            if not kernel.SetInformationJobObject(self.handle, kind, ctypes.byref(value), ctypes.sizeof(value)):
                raise ctypes.WinError(ctypes.get_last_error())

        def _get(self, kind, value):
            if not kernel.QueryInformationJobObject(self.handle, kind, ctypes.byref(value),
                                                    ctypes.sizeof(value), None):
                raise ctypes.WinError(ctypes.get_last_error())
            return value

        def start(self, args, **kw):
            """멈춘 상태로 만들어 한도를 건 뒤 시작한다. 자식 프로세스에도 한도가 적용된다."""
            p = subprocess.Popen(args, creationflags=CREATE_SUSPENDED, **kw)
            if not kernel.AssignProcessToJobObject(self.handle, int(p._handle)):
                error = ctypes.WinError(ctypes.get_last_error())
                p.kill()
                raise error
            ntdll.NtResumeProcess(int(p._handle))
            return p

        def cpu_time(self):
            """지금까지 쓴 CPU 시간(초).

            윈도우의 CPU 시간 통계는 타이머 신호 때만 세어, 짧게 끊어 도는 프로그램에서는 틀린다.
            그래서 실제로 쓴 사이클을 읽는다.
            """
            for pid in self.process_ids():
                if pid not in self.members:
                    h = kernel.OpenProcess(QUERY_PROCESS, False, pid)
                    if h:
                        self.members[pid] = h
            total = 0
            for h in self.members.values():     # 끝난 프로세스의 몫도 남는다
                n = ctypes.c_uint64()
                kernel.QueryProcessCycleTime(h, ctypes.byref(n))
                total += n.value
            return total / self.hz

        def process_ids(self):
            v = self._get(PROCESS_LIST, _Processes())
            return list(v.ids[:v.count])

        def peak_memory(self):
            return self._get(EXTENDED_LIMIT, _Extended()).peak_job

        def close(self):
            if self.handle:
                kernel.TerminateJobObject(self.handle, 1)
                kernel.CloseHandle(self.handle)
                for h in self.members.values():
                    kernel.CloseHandle(h)
                self.members, self.handle = {}, None

    class Slowdown(threading.Thread):
        """여러 Job의 프로그램을 함께 ratio배 느리게 만든다. mask = 클럭을 유지할 코어."""

        def __init__(self, jobs, ratio, slice_s, mask=0):
            super().__init__(daemon=True)
            self.jobs, self.slice = list(jobs), slice_s
            self.lock = threading.Lock()
            self.set_ratio(ratio)
            self.stopped = threading.Event()
            self.handles, self.threads = {}, []
            raw = ctypes.create_string_buffer(1232 + 16)        # 64비트 CONTEXT (16바이트 정렬)
            self.context = (ctypes.c_char * 1232).from_buffer(raw, -ctypes.addressof(raw) % 16)
            self.context[0x30:0x34] = (0x100001).to_bytes(4, "little")      # CONTEXT_CONTROL
            self.warm = Job(mask, GB) if mask else None
            for _ in range(bin(mask).count("1")):
                self.warm.start([sys.executable, "-c", WARMER])

        def set_ratio(self, ratio):
            self.ratio = max(1.0, ratio)
            self.on = self.slice / self.ratio       # 한 주기에서 돌리는 시간

        def add(self, job):
            with self.lock:
                self.jobs.append(job)

        def remove(self, job):
            """job.close() 전에 부른다. 닫힌 Job을 조회하지 않게 한다."""
            with self.lock:
                self.jobs.remove(job)

        def _refresh(self):
            """새로 생기거나 끝난 프로세스를 반영한다."""
            with self.lock:
                alive = {pid for j in self.jobs for pid in j.process_ids()}
            for pid in alive - self.handles.keys():
                h = kernel.OpenProcess(SUSPEND_RESUME | QUERY_PROCESS, False, pid)
                if h:
                    self.handles[pid] = h
            for pid in self.handles.keys() - alive:
                kernel.CloseHandle(self.handles.pop(pid))
            for h in self.threads:
                kernel.CloseHandle(h)
            self.threads = [t for h in self.handles.values() for t in thread_handles(h)]

        def _wait_stopped(self):
            """정지 명령은 바로 돌아오지만 실제로는 조금 뒤에 멈춘다. 레지스터를 읽으면 멈출 때까지 기다린다."""
            for h in self.threads:
                kernel.GetThreadContext(h, self.context)

        def run(self):
            clock = time.perf_counter
            next_refresh, turn = 0.0, 0
            base, ran = clock(), 0.0        # 돈 시간의 합 x ratio = 지난 시간이 되도록 맞춘다
            used, start = self.ratio, clock()
            while not self.stopped.is_set():
                if used != self.ratio:      # 지난 시간까지 새 비율로 다시 계산하면 아주 오래 멈춘다
                    used, base, ran = self.ratio, start, 0.0
                if clock() >= next_refresh:
                    self._refresh()
                    next_refresh = clock() + 0.2
                group = list(self.handles.values())
                if self.ratio == 1.0 or not group:
                    time.sleep(0.01)
                    base, ran = clock(), 0.0
                    start = base
                    continue
                time.sleep(self.on)
                for h in group:
                    ntdll.NtSuspendProcess(h)
                self._wait_stopped()
                now = clock()
                ran += now - start
                rest = ran * used - (now - base)
                if rest < -0.05:            # PC가 잠깐 멈췄던 만큼은 만회하지 않는다
                    base, ran, rest = now, 0.0, 0.0
                if rest > 0:
                    time.sleep(rest)
                turn = (turn + 1) % len(group)
                start = clock()             # 다시 돌리는 순간부터 모두 돈 시간으로 센다
                for h in group[turn:] + group[:turn]:   # 먼저 도는 순서를 돌려 가며 공평하게
                    ntdll.NtResumeProcess(h)

        def stop(self):
            self.stopped.set()
            self.join()
            if self.warm:
                self.warm.close()
            for h in [*self.handles.values(), *self.threads]:
                kernel.CloseHandle(h)
            self.handles.clear()
