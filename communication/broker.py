import queue
import signal
import threading

import zmq

from communication.MQ import PUB_ADDR, SUB_ADDR


_context = None
_thread = None


def _run(context, ready):
    # ZeroMQ 소켓은 스레드끼리 나눠 쓰면 안 되므로 만들고 닫는 것까지 이 스레드에서 한다
    frontend = context.socket(zmq.XSUB)
    backend = context.socket(zmq.XPUB)
    try:
        try:
            frontend.bind(PUB_ADDR)
            backend.bind(SUB_ADDR)
        except zmq.ZMQError as e:
            ready.put(e)
            return
        ready.put(None)
        zmq.proxy(frontend, backend)
    except zmq.ContextTerminated:   # stop()이 불림
        pass
    finally:
        frontend.close(linger=0)
        backend.close(linger=0)


def start():
    """브로커를 백그라운드로 켜고 그 스레드를 반환. 이미 켜져 있으면 그대로 둔다. 끌 때는 stop()."""
    global _context, _thread
    if _thread is not None and _thread.is_alive():
        return _thread
    _context = zmq.Context()    # MQ와 따로 써야 stop()이 MQ 소켓을 기다리며 멈추지 않는다
    ready = queue.Queue()
    _thread = threading.Thread(target=_run, args=(_context, ready), daemon=True)
    _thread.start()
    error = ready.get()         # 포트를 열 때까지 기다린다
    if error is not None:
        _close()
        raise RuntimeError(f"브로커를 켤 수 없습니다. main.py나 브로커가 이미 켜져 있는지 확인하세요. ({error})")
    print("[comm] 브로커 시작")
    return _thread


def stop():
    """중계를 멈추고 소켓이 다 닫힐 때까지 기다린다. 켜져 있지 않으면 아무것도 하지 않는다."""
    if _context is None:
        return
    _close()
    print("[comm] 브로커 종료")


def _close():
    global _context, _thread
    _context.term()
    _thread.join()
    _context = _thread = None


if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.SIG_DFL)   # 대기 중에도 Ctrl+C로 바로 꺼지게
    start().join()
