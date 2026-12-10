#!/usr/bin/env python3
# libmavconn
# Copyright 2026, mavros contributors. Licensed as the rest of the package.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
#
"""
WebSocket interoperability tests for libmavconn.

libmavconn has its own small RFC 6455 implementation. These tests run it
against an independent one, the Python "websockets" library, in both
directions (our server with their client, our client with their server),
over plain TCP and over TLS.

Skip cleanly when the library (or the shim) is unavailable.
"""

import asyncio
import ctypes
import importlib.metadata
import importlib.util
import os
import shutil
import socket
import ssl
import struct
import subprocess
import threading
import time

import pytest


def _usable_websockets():
    """Tell whether the library is there and works with this Python."""
    if importlib.util.find_spec("websockets") is None:
        return False
    try:
        version = importlib.metadata.version("websockets")
        major = int(version.split(".")[0])
    except Exception:
        return False
    # 9.x (Ubuntu 22.04) passes loop= to asyncio primitives, which Python 3.10
    # removed: every connection attempt raises inside the library.
    return major >= 10


_HAVE_WEBSOCKETS = _usable_websockets()
pytestmark = pytest.mark.skipif(
    not _HAVE_WEBSOCKETS, reason="no usable python websockets library (need 10 or newer)"
)

if _HAVE_WEBSOCKETS:
    import websockets

_SHIM_PATH = os.environ.get("MAVCONN_E2E_SHIM", "")

FRAMING_OK = 1
HEARTBEAT_ID = 0
HEARTBEAT_CRC_EXTRA = 50
TIMEOUT = 5.0


class RxMsg(ctypes.Structure):
    _fields_ = [
        ("msgid", ctypes.c_uint32),
        ("sysid", ctypes.c_uint8),
        ("compid", ctypes.c_uint8),
        ("seq", ctypes.c_uint8),
        ("len", ctypes.c_uint8),
        ("framing", ctypes.c_uint8),
        ("payload", ctypes.c_uint8 * 255),
    ]


# --------------------------------------------------------------------------
# MAVLink 2 frames, built here so the test does not need pymavlink
# --------------------------------------------------------------------------


def _x25(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def heartbeat(sysid, compid=1, seq=0, custom_mode=0):
    # custom_mode, type, autopilot, base_mode, system_status, mavlink_version
    payload = struct.pack("<IBBBBB", custom_mode, 18, 8, 192, 4, 3)
    head = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, seq, sysid, compid, 0, 0)
    crc = _x25(head[1:] + payload + bytes([HEARTBEAT_CRC_EXTRA]))
    return head + payload + struct.pack("<H", crc)


def parse_frames(data):
    """Split a byte string into MAVLink 2 frames; checks every checksum."""
    frames = []
    while data:
        assert data[0] == 0xFD, f"not a MAVLink 2 frame: {data[:4].hex()}"
        total = 10 + data[1] + 2
        frame, data = data[:total], data[total:]
        assert len(frame) == total, "truncated frame"
        msgid = frame[7] | (frame[8] << 8) | (frame[9] << 16)
        assert msgid == HEARTBEAT_ID
        crc = _x25(frame[1:-2] + bytes([HEARTBEAT_CRC_EXTRA]))
        assert struct.pack("<H", crc) == frame[-2:], "bad checksum"
        frames.append({"sysid": frame[5], "compid": frame[6], "seq": frame[4]})
    return frames


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------


def _free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _wait(pred, timeout=TIMEOUT):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture(scope="module")
def shim():
    if not _SHIM_PATH or not os.path.exists(_SHIM_PATH):
        pytest.skip(f"mavconn e2e shim not available (MAVCONN_E2E_SHIM={_SHIM_PATH!r})")
    lib = ctypes.CDLL(_SHIM_PATH)
    lib.mavconn_url_create.restype = ctypes.c_void_p
    lib.mavconn_url_create.argtypes = [ctypes.c_char_p, ctypes.c_uint8, ctypes.c_uint8]
    lib.mavconn_is_connected.restype = ctypes.c_int
    lib.mavconn_is_connected.argtypes = [ctypes.c_void_p]
    lib.mavconn_peer_count.restype = ctypes.c_int
    lib.mavconn_peer_count.argtypes = [ctypes.c_void_p]
    lib.mavconn_poll_rx.restype = ctypes.c_int
    lib.mavconn_poll_rx.argtypes = [ctypes.c_void_p, ctypes.POINTER(RxMsg), ctypes.c_int]
    lib.mavconn_send_heartbeat.restype = ctypes.c_int
    lib.mavconn_send_heartbeat.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint32,
        ctypes.c_uint8,
    ]
    lib.mavconn_destroy.restype = None
    lib.mavconn_destroy.argtypes = [ctypes.c_void_p]
    return lib


class Link:
    """A libmavconn link opened from a URL."""

    def __init__(self, shim, url, sysid=42, compid=200):
        self.shim = shim
        self.handle = shim.mavconn_url_create(url.encode(), sysid, compid)
        assert self.handle, f"libmavconn could not open {url}"

    def close(self):
        if self.handle:
            self.shim.mavconn_destroy(self.handle)
            self.handle = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def connected(self):
        return self.shim.mavconn_is_connected(self.handle) == 1

    def peers(self):
        return self.shim.mavconn_peer_count(self.handle)

    def send_heartbeat(self, custom_mode=0):
        assert self.shim.mavconn_send_heartbeat(self.handle, 18, 8, 192, custom_mode, 4) == 0

    def recv(self, timeout=TIMEOUT):
        got = RxMsg()
        rc = self.shim.mavconn_poll_rx(self.handle, ctypes.byref(got), int(timeout * 1000))
        return got if rc == 1 else None


@pytest.fixture(scope="module")
def cert(tmp_path_factory):
    """Self-signed certificate for localhost, made by the openssl tool."""
    if shutil.which("openssl") is None:
        pytest.skip("openssl command is not available")

    d = tmp_path_factory.mktemp("tls")
    crt, key = str(d / "cert.pem"), str(d / "key.pem")
    res = subprocess.run(
        [
            "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
            "-keyout", key, "-out", crt, "-days", "1",
            "-subj", "/CN=localhost",
            "-addext", "subjectAltName=DNS:localhost,IP:127.0.0.1",
        ],
        capture_output=True,
    )  # fmt: skip
    if res.returncode != 0:
        pytest.skip("openssl could not make a test certificate")
    return crt, key


def _tls_link_or_skip(shim, url):
    handle = shim.mavconn_url_create(url.encode(), 42, 200)
    if not handle:
        pytest.skip("libmavconn is built without TLS support")
    shim.mavconn_destroy(handle)


class WsServer:
    """
    A "websockets" server in a background thread.

    It records what it receives and, when asked, sends to the last client.
    """

    def __init__(self, port, ssl_context=None, subprotocols=None, **kwargs):
        self.port = port
        self.ssl_context = ssl_context
        self.subprotocols = subprotocols
        self.kwargs = kwargs
        self.received = []
        self.selected = []
        self.clients = 0
        self._ws = None
        self._loop = asyncio.new_event_loop()
        self._stop = None
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        assert self._ready.wait(TIMEOUT), "websockets server did not start"

    def _run(self):
        asyncio.set_event_loop(self._loop)
        self._loop.run_until_complete(self._main())

    async def _handler(self, ws, *_):
        self._ws = ws
        self.clients += 1
        self.selected.append(ws.subprotocol)
        try:
            async for message in ws:
                self.received.append(message)
        except websockets.ConnectionClosed:
            pass

    async def _main(self):
        self._stop = asyncio.Event()
        async with websockets.serve(
            self._handler,
            "127.0.0.1",
            self.port,
            ssl=self.ssl_context,
            subprotocols=self.subprotocols,
            **self.kwargs,
        ):
            self._ready.set()
            await self._stop.wait()

    def call(self, coro_fn):
        """Run a coroutine on the server loop with the last client's socket."""
        fut = asyncio.run_coroutine_threadsafe(coro_fn(self._ws), self._loop)
        return fut.result(TIMEOUT)

    def close(self):
        # Say goodbye to the client first. Shutting down a server that still
        # has connections hangs with websockets 10 on Python 3.12.
        async def bye():
            if self._ws is not None:
                await self._ws.close()

        try:
            asyncio.run_coroutine_threadsafe(bye(), self._loop).result(TIMEOUT)
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join(TIMEOUT)


def _run(coro):
    return asyncio.run(asyncio.wait_for(coro, 20))


# --------------------------------------------------------------------------
# our server, their client
# --------------------------------------------------------------------------


async def _client_session(link, uri, **kwargs):
    async with websockets.connect(uri, **kwargs) as ws:
        result = {"subprotocol": ws.subprotocol}
        assert _wait(lambda: link.peers() == 1)

        # one message per frame
        await ws.send(heartbeat(9, 10, seq=1))
        m = link.recv()
        assert m is not None and m.framing == FRAMING_OK
        assert (m.msgid, m.sysid, m.compid, m.seq) == (HEARTBEAT_ID, 9, 10, 1)

        # several messages in one frame
        await ws.send(heartbeat(9, 10, seq=2) + heartbeat(9, 11, seq=3))
        seqs = [link.recv().seq, link.recv().seq]
        assert seqs == [2, 3]

        # one message cut over two frames, and over a fragmented message
        frame = heartbeat(9, 10, seq=4)
        await ws.send(frame[:7])
        await ws.send(frame[7:])
        assert link.recv().seq == 4
        frame = heartbeat(9, 10, seq=5)
        await ws.send([frame[:3], frame[3:11], frame[11:]])
        assert link.recv().seq == 5

        # ping is answered
        pong = await ws.ping(b"mavros")
        await asyncio.wait_for(pong, TIMEOUT)

        # what we send arrives as valid MAVLink in binary frames
        for i in range(3):
            link.send_heartbeat(custom_mode=i)
        got = b""
        while len(parse_frames(got)) < 3:
            data = await asyncio.wait_for(ws.recv(), TIMEOUT)
            assert isinstance(data, bytes), "a text frame was sent"
            got += data
        assert [f["sysid"] for f in parse_frames(got)] == [42, 42, 42]

        # a text frame is a protocol violation for us: the server hangs up
        result["ws"] = ws
        return result


def test_server_with_websockets_client(shim):
    port = _free_port()
    with Link(shim, f"ws-l://127.0.0.1:{port}") as link:
        # default client: offers no subprotocol, offers compression (which we decline)
        res = _run(_client_session(link, f"ws://127.0.0.1:{port}/"))
        assert res["subprotocol"] is None

        # the close handshake was completed by both sides
        assert res["ws"].close_code in (1000, 1005)
        assert _wait(lambda: link.peers() == 0)

        # a client that asks for the mavlink subprotocol gets it
        res = _run(
            _client_session(link, f"ws://127.0.0.1:{port}/mavlink", subprotocols=["mavlink"])
        )
        assert res["subprotocol"] == "mavlink"
        assert _wait(lambda: link.peers() == 0)

        # of several offered ones only ours is picked
        res = _run(
            _client_session(
                link, f"ws://127.0.0.1:{port}/", subprotocols=["other", "mavlink"]
            )
        )
        assert res["subprotocol"] == "mavlink"


def test_server_closes_on_text_frame(shim):
    port = _free_port()

    async def session(link):
        async with websockets.connect(f"ws://127.0.0.1:{port}/") as ws:
            assert _wait(lambda: link.peers() == 1)
            await ws.send("this is not mavlink")
            with pytest.raises(websockets.ConnectionClosed):
                await asyncio.wait_for(ws.recv(), TIMEOUT)

    with Link(shim, f"ws-l://127.0.0.1:{port}") as link:
        _run(session(link))
        assert _wait(lambda: link.peers() == 0)
        assert link.recv(0.1) is None


def test_server_serves_several_clients(shim):
    port = _free_port()

    async def session(link):
        uri = f"ws://127.0.0.1:{port}/"
        async with websockets.connect(uri) as a, websockets.connect(uri) as b:
            assert _wait(lambda: link.peers() == 2)

            await a.send(heartbeat(1))
            await b.send(heartbeat(2))
            assert sorted([link.recv().sysid, link.recv().sysid]) == [1, 2]

            # a broadcast reaches both
            link.send_heartbeat()
            for ws in (a, b):
                data = await asyncio.wait_for(ws.recv(), TIMEOUT)
                assert parse_frames(data)[0]["sysid"] == 42

    with Link(shim, f"ws-l://127.0.0.1:{port}") as link:
        _run(session(link))
        assert _wait(lambda: link.peers() == 0)


# --------------------------------------------------------------------------
# our client, their server
# --------------------------------------------------------------------------


def _client_against(server, link):
    assert _wait(link.connected), "libmavconn client did not connect"
    assert _wait(lambda: server.clients == 1)

    # our frames are accepted by the library (it checks masking and framing)
    for i in range(3):
        link.send_heartbeat(custom_mode=i)
    assert _wait(lambda: len(parse_frames(b"".join(server.received))) == 3)
    assert all(isinstance(m, bytes) for m in server.received)

    # whole, batched and fragmented messages from the server
    server.call(lambda ws: ws.send(heartbeat(7, seq=1)))
    assert link.recv().seq == 1
    server.call(lambda ws: ws.send(heartbeat(7, seq=2) + heartbeat(7, seq=3)))
    assert [link.recv().seq, link.recv().seq] == [2, 3]
    frame = heartbeat(7, seq=4)
    server.call(lambda ws: ws.send([frame[:5], frame[5:]]))
    assert link.recv().seq == 4

    # the server pings us, we answer
    async def ping(ws):
        await asyncio.wait_for(await ws.ping(), TIMEOUT)

    server.call(ping)


def test_client_with_websockets_server(shim):
    port = _free_port()

    # a server that knows the subprotocol selects it
    server = WsServer(port, subprotocols=["mavlink"])
    try:
        with Link(shim, f"ws://127.0.0.1:{port}/mavlink") as link:
            _client_against(server, link)
            assert server.selected == ["mavlink"]
    finally:
        server.close()

    # a server that does not is fine too; compression is offered by it and not used
    port = _free_port()
    server = WsServer(port)
    try:
        with Link(shim, f"ws://127.0.0.1:{port}/") as link:
            _client_against(server, link)
            assert server.selected == [None]
    finally:
        server.close()


def test_client_reconnects_to_websockets_server(shim):
    port = _free_port()

    with Link(shim, f"ws://127.0.0.1:{port}/") as link:
        # nobody is listening yet
        time.sleep(0.2)
        assert not link.connected()

        for _ in range(2):
            server = WsServer(port)
            try:
                assert _wait(link.connected, 10.0)
                link.send_heartbeat()
                assert _wait(lambda: len(server.received) == 1)
            finally:
                # the server says goodbye with a close frame
                server.close()
            assert _wait(lambda: not link.connected())


# --------------------------------------------------------------------------
# TLS
# --------------------------------------------------------------------------


def test_tls_server_with_websockets_client(shim, cert):
    crt, key = cert
    port = _free_port()
    url = f"wss-l://127.0.0.1:{port}/?cert={crt}&key={key}"
    _tls_link_or_skip(shim, f"wss-l://127.0.0.1:{_free_port()}/?cert={crt}&key={key}")

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.load_verify_locations(crt)

    with Link(shim, url) as link:
        res = _run(
            _client_session(
                link, f"wss://localhost:{port}/", ssl=ctx, subprotocols=["mavlink"]
            )
        )
        assert res["subprotocol"] == "mavlink"
        assert _wait(lambda: link.peers() == 0)

        # a client that does not trust the certificate gives up in the handshake
        async def untrusting():
            with pytest.raises((ssl.SSLError, OSError, websockets.WebSocketException)):
                async with websockets.connect(
                    f"wss://localhost:{port}/", ssl=ssl.create_default_context()
                ):
                    pass

        _run(untrusting())
        assert link.peers() == 0


def test_tls_client_with_websockets_server(shim, cert):
    crt, key = cert
    _tls_link_or_skip(shim, f"wss-l://127.0.0.1:{_free_port()}/?cert={crt}&key={key}")

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(crt, key)

    port = _free_port()
    server = WsServer(port, ssl_context=ctx, subprotocols=["mavlink"])
    try:
        with Link(shim, f"wss://localhost:{port}/?ca={crt}") as link:
            _client_against(server, link)

        # without the CA the certificate is not trusted: no connection, no data
        with Link(shim, f"wss://localhost:{port}/") as link:
            time.sleep(0.5)
            assert not link.connected()
        assert server.clients == 1
    finally:
        server.close()
