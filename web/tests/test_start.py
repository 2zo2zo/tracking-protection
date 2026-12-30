"""웹 켜기: 네트워크가 이상해도 켜져야 한다."""
import socket
import sys

from web import __main__ as start


def no_name(*a, **k):
    raise socket.gaierror(socket.EAI_NONAME, "Name or service not known")


class NoRoute:
    def __init__(self, *a):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        pass

    def connect(self, address):
        raise OSError("Network is unreachable")


def test_unknown_host_name_keeps_the_outgoing_address(monkeypatch):
    class Route(NoRoute):
        def connect(self, address):
            pass

        def getsockname(self):
            return "192.168.0.7", 1

    monkeypatch.setattr(start.socket, "getaddrinfo", no_name)
    monkeypatch.setattr(start.socket, "socket", Route)
    assert start.addresses() == ["192.168.0.7"]


def test_web_starts_without_name_or_network(monkeypatch, capsys):
    ran = []
    monkeypatch.setattr(start.socket, "getaddrinfo", no_name)
    monkeypatch.setattr(start.socket, "socket", NoRoute)
    monkeypatch.setattr(start.web, "run_app", lambda app, **k: ran.append(k["port"]))
    monkeypatch.setattr(start.signal, "signal", lambda *a: None)
    monkeypatch.setattr(sys, "argv", ["web", "--port", "8123"])
    assert start.addresses() == []
    start.main()
    assert ran == [8123] and "http://localhost:8123" in capsys.readouterr().out
