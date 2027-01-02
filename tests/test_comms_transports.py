from __future__ import annotations

import os
import socket
import sys
import threading
from types import SimpleNamespace

import pytest

from aerial_kit.comms import (
    CrsfLink,
    CrsfParser,
    MemoryTransport,
    SerialTransport,
    TcpTransport,
    TransportClosed,
    TransportTimeout,
    UdpTransport,
    loopback_pair,
)


def test_public_compatibility_imports() -> None:
    from aerial_kit.comms.crsf import CrsfFrame, CrsfParser as NestedParser
    from aerial_kit.comms.crsf.codec import pack_channels

    assert CrsfParser is NestedParser
    assert CrsfFrame(0xC8, 0x16, bytes(22)).encode()
    assert len(pack_channels((992,) * 16)) == 22


def test_memory_transport_read_write_and_close() -> None:
    transport = MemoryTransport()
    assert transport.write(b"abc") == 3
    assert transport.drain_tx() == b"abc"
    transport.feed(b"123456")
    assert transport.available == 6
    assert transport.read(2) == b"12"
    assert transport.poll() == b"3456"
    transport.close()
    with pytest.raises(TransportClosed):
        transport.read()


def test_memory_transport_timeout() -> None:
    transport = MemoryTransport(timeout=0.01)
    assert transport.read(timeout=0.005) == b""
    with pytest.raises(TransportTimeout):
        transport.read_exact(1, timeout=0.005)


def test_loopback_pair_carries_bytes_in_both_directions() -> None:
    left, right = loopback_pair()
    left.write(b"to-right")
    assert right.read() == b"to-right"
    right.write(b"to-left")
    assert left.read() == b"to-left"


def test_link_reader_thread_dispatches_bytes() -> None:
    left, right = loopback_pair(timeout=0.005)
    received = bytearray()
    ready = threading.Event()

    def callback(data: bytes) -> None:
        received.extend(data)
        ready.set()

    left.start_reader(callback)
    try:
        right.write(b"threaded")
        assert ready.wait(1.0)
    finally:
        left.close()
    assert received == b"threaded"


def test_crsf_link_uses_shared_memory_transport() -> None:
    memory = MemoryTransport()
    link = CrsfLink(memory)
    link.send_channels((992,) * 16)
    frames = CrsfParser().feed(memory.drain_tx())
    assert len(frames) == 1
    assert frames[0].frame_type == 0x16


class _FakePort:
    instances: list[_FakePort] = []

    def __init__(self, **kwargs: object) -> None:
        self.kwargs = kwargs
        self.in_waiting = 0
        self.timeout = float(kwargs.get("timeout", 0))
        self.is_open = True
        self.write_calls = 0
        type(self).instances.append(self)

    def write(self, data: bytes) -> int:
        self.write_calls += 1
        if len(type(self).instances) == 1 and self.write_calls == 1:
            raise OSError("unplugged")
        return len(data)

    def read(self, size: int) -> bytes:
        return b""

    def close(self) -> None:
        self.is_open = False


def test_serial_transport_is_lazy_and_reconnects(monkeypatch: pytest.MonkeyPatch) -> None:
    _FakePort.instances.clear()
    fake = SimpleNamespace(
        Serial=_FakePort,
        EIGHTBITS=8,
        PARITY_NONE="N",
        STOPBITS_ONE=1,
    )
    monkeypatch.setitem(sys.modules, "serial", fake)
    transport = SerialTransport("/dev/fake", reconnect_delay=0)
    assert transport.write(b"x") == 1
    assert len(_FakePort.instances) == 2
    assert not _FakePort.instances[0].is_open
    transport.close()


class _LinePort:
    """Fake pyserial port that records every DTR/RTS state the device would see.

    It follows pyserial on POSIX: the kernel asserts both lines when the device
    is opened, then ``open()`` applies the stored DTR and then the stored RTS.
    """

    def __init__(self, states: list[tuple[bool, bool]], failures: int = 0) -> None:
        self.states = states
        self.failures = failures
        self.is_open = False
        self.in_waiting = 0
        self.timeout = 0.0
        self._dtr = True
        self._rts = True
        self._line = (True, True)

    def _drive(self, dtr: bool, rts: bool) -> None:
        if (dtr, rts) != self._line:
            self._line = (dtr, rts)
            self.states.append(self._line)

    @property
    def dtr(self) -> bool:
        return self._dtr

    @dtr.setter
    def dtr(self, value: bool) -> None:
        self._dtr = value
        if self.is_open:
            self._drive(value, self._line[1])

    @property
    def rts(self) -> bool:
        return self._rts

    @rts.setter
    def rts(self, value: bool) -> None:
        self._rts = value
        if self.is_open:
            self._drive(self._line[0], value)

    def open(self) -> None:
        self.is_open = True
        self.states.append(self._line)
        self._drive(self._dtr, self._line[1])
        self._drive(self._line[0], self._rts)

    def close(self) -> None:
        self.is_open = False

    def read(self, size: int) -> bytes:
        return b""

    def write(self, data: bytes) -> int:
        if self.failures:
            raise OSError("unplugged")
        return len(data)


_RESET_STATE = (False, True)  # DTR released, RTS asserted


def _install_line_serial(
    monkeypatch: pytest.MonkeyPatch,
    *,
    url_api: bool,
    first_write_fails: bool = False,
) -> list[list[tuple[bool, bool]]]:
    """Install a fake ``serial`` module; return one state log per opened port."""
    logs: list[list[tuple[bool, bool]]] = []

    def new_port() -> _LinePort:
        logs.append([])
        return _LinePort(logs[-1], int(first_write_fails and len(logs) == 1))

    def serial_for_url(port: str, **kwargs: object) -> _LinePort:
        assert kwargs.pop("do_not_open") is True
        return new_port()

    def serial_class(**kwargs: object) -> _LinePort:
        port = new_port()
        port.open()
        return port

    fake = SimpleNamespace(
        Serial=serial_class, EIGHTBITS=8, PARITY_NONE="N", STOPBITS_ONE=1
    )
    if url_api:
        fake.serial_for_url = serial_for_url
    monkeypatch.setitem(sys.modules, "serial", fake)
    return logs


@pytest.mark.parametrize("url_api", [True, False])
def test_default_serial_open_never_presents_reset_state(
    monkeypatch: pytest.MonkeyPatch, url_api: bool
) -> None:
    logs = _install_line_serial(monkeypatch, url_api=url_api)
    SerialTransport("/dev/radio").close()
    assert logs == [[(True, True), (True, False), (False, False)]]


@pytest.mark.parametrize("url_api", [True, False])
def test_serial_reconnect_never_presents_reset_state(
    monkeypatch: pytest.MonkeyPatch, url_api: bool
) -> None:
    logs = _install_line_serial(monkeypatch, url_api=url_api, first_write_fails=True)
    transport = SerialTransport("/dev/radio", reconnect_delay=0)
    assert transport.write(b"x") == 1
    transport.close()
    assert len(logs) == 2
    for states in logs:
        assert states[-1] == (False, False)
        assert _RESET_STATE not in states


@pytest.mark.parametrize("url_api", [True, False])
@pytest.mark.parametrize("dtr", [False, True])
@pytest.mark.parametrize("rts", [False, True])
def test_serial_open_ends_in_requested_line_states(
    monkeypatch: pytest.MonkeyPatch, url_api: bool, dtr: bool, rts: bool
) -> None:
    logs = _install_line_serial(monkeypatch, url_api=url_api)
    SerialTransport("/dev/radio", dtr=dtr, rts=rts).close()
    assert logs[0][-1] == (dtr, rts)
    # Only a caller who asks for the reset state gets it.
    assert (_RESET_STATE in logs[0]) == ((dtr, rts) == _RESET_STATE)


def test_serial_transport_opens_a_port_without_modem_lines() -> None:
    pytest.importorskip("serial")
    pty = pytest.importorskip("pty")
    primary, secondary = pty.openpty()
    try:
        with SerialTransport(os.ttyname(secondary)) as transport:
            assert transport.write(b"x") == 1
            assert os.read(primary, 1) == b"x"
    finally:
        os.close(primary)
        os.close(secondary)


def test_serial_transport_requires_optional_dependency(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setitem(sys.modules, "serial", None)
    with pytest.raises(ImportError, match=r"aerial-kit\[radio\]"):
        SerialTransport("/dev/missing")


def test_tcp_transport_round_trip() -> None:
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    host, port = server.getsockname()

    def echo() -> None:
        connection, _ = server.accept()
        with connection:
            while data := connection.recv(4096):
                connection.sendall(data)
        server.close()

    thread = threading.Thread(target=echo, daemon=True)
    thread.start()
    transport = TcpTransport.connect(host, port, timeout=1.0)
    try:
        transport.write(b"tcp")
        assert transport.read(3) == b"tcp"
    finally:
        transport.close()
    thread.join(1.0)


def test_udp_transport_round_trip() -> None:
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 0))
    host, port = server.getsockname()

    def echo() -> None:
        data, peer = server.recvfrom(4096)
        server.sendto(data, peer)

    thread = threading.Thread(target=echo, daemon=True)
    thread.start()
    transport = UdpTransport.connect(
        host, port, local_addr=("127.0.0.1", 0), timeout=1.0
    )
    try:
        transport.write(b"udp")
        assert transport.read(3) == b"udp"
    finally:
        transport.close()
        server.close()
    thread.join(1.0)


def test_udp_transport_buffers_one_datagram_for_small_reads() -> None:
    receiver_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver_socket.bind(("127.0.0.1", 0))
    receiver = UdpTransport(receiver_socket, timeout=1.0)
    port = receiver.socket.getsockname()[1]
    sender = UdpTransport.connect(
        "127.0.0.1", port, local_addr=("127.0.0.1", 0), timeout=1.0
    )
    try:
        sender.write(b"abcdef")
        assert receiver.read(1, timeout=1.0) == b"a"
        assert receiver.available == 5
        assert receiver.read(5, timeout=0.0) == b"bcdef"
        assert receiver.available == 0
    finally:
        receiver.close()
        sender.close()


@pytest.mark.parametrize("bad_timeout", [-1.0, float("nan"), float("-inf"), float("inf")])
def test_transports_reject_negative_or_non_finite_timeouts(bad_timeout: float) -> None:
    with pytest.raises(ValueError, match="timeout"):
        MemoryTransport(timeout=bad_timeout)
    with pytest.raises(ValueError, match="timeout"):
        SerialTransport("/dev/null", auto_open=False, timeout=bad_timeout)
    with pytest.raises(ValueError, match="timeout"):
        TcpTransport.connect("127.0.0.1", 1, timeout=bad_timeout)
    with pytest.raises(ValueError, match="timeout"):
        UdpTransport.connect("127.0.0.1", 1, timeout=bad_timeout)

    transport = MemoryTransport(timeout=0.0)
    with pytest.raises(ValueError, match="timeout"):
        transport.read(4, timeout=bad_timeout)
    with pytest.raises(ValueError, match="timeout"):
        transport.read_exact(4, timeout=bad_timeout)


def test_memory_transport_zero_timeout_remains_valid() -> None:
    transport = MemoryTransport(timeout=0.0)
    assert transport.read(4) == b""
    with pytest.raises(TransportTimeout):
        transport.read_exact(4)
