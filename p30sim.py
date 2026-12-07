"""Pseudo-terminal simulator of the P30 chassis controller, for tests only.

It never touches a real serial device: it creates a fresh pty pair and the
client under test opens the pty's slave path. It deliberately shares no code
with the package (own CRC, own frame builder, own request parser), so the
codec is cross-checked instead of tested against itself.

Behaviour follows docs/protocol.md: RunUART/ExitUART session (or IntoNET
over tcp with ``tcp=True``), ReadSys reply, DeviceData about every
``interval`` seconds during a session, SetOneCHReboot/SetOneCHMode with
result codes, SetAllCHMode/SetAllCHReboot/SetCHMode/SetFANMode, a presence
map, a little- or big-endian length on its frames, and fault injection
(garbage, bad CRC, no reply or a late reply for chosen subs, fully silent,
firmware-mode frame).
"""

from __future__ import annotations

import os
import pty
import select
import socket
import struct
import termios
import threading
import time
import tty
from typing import Dict, Iterable, List, Optional, Tuple

SOF = b"\xdc\xac"


def _crc_table() -> List[int]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return table


_TABLE = _crc_table()


def sim_crc(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _TABLE[((crc >> 8) ^ byte) & 0xFF]
    return crc


def sim_frame(parent: int, body: bytes, endian: str = "be") -> bytes:
    length = struct.pack(">H" if endian == "be" else "<H", len(body))
    head = SOF + length + bytes([parent]) + body
    return head + struct.pack("<H", sim_crc(head))


def default_channels() -> List[Dict[str, int]]:
    # Boards on even channels, all in USB mode; odd channels empty.
    return [{"present": i % 2 == 0, "mode": 1 if i % 2 == 0 else 0} for i in range(20)]


def read_sys_body(channels, name: bytes = b"P30-SIM", rc: int = 0, fan: int = 2,
                  boot_mode: int = 1) -> bytes:
    if rc != 0:
        return bytes([0x07, rc])
    body = bytes([0x07, 0x00])
    body += struct.pack("<I", 0x12345678)
    body += struct.pack("<f", 1.1)
    body += bytes([0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC])
    body += bytes([192, 0, 2, 50]) + bytes([255, 255, 255, 0]) + bytes([192, 0, 2, 1])
    body += bytes([boot_mode] * 20)  # boot modes
    body += bytes([fan])  # fan speed
    body += bytes(ch.get("raw", ((0x1 if ch["present"] else 0x0) << 4) | ch["mode"]) for ch in channels)
    body += bytes([0x5A])  # unknown [69]
    body += bytes([len(name)]) + name
    return body


def device_data_body(channels, transient: Dict[int, List[int]]) -> bytes:
    body = bytes([0x08])
    for i, ch in enumerate(channels):
        states = transient.get(i)
        state = states.pop(0) if states else (1 if ch["present"] and ch["mode"] else 0)
        current = 0.25 if ch["present"] and ch["mode"] else -1000.0
        body += bytes([state]) + struct.pack("<f", current)
    body += struct.pack("<f", 5.1)  # voltage [101..104]
    body += bytes(5)  # unknown [105..109]
    body += struct.pack("<f", 36.5)  # temperature [110..113]
    return body


class BoxSim:
    def __init__(
        self,
        endian: str = "be",
        interval: float = 0.2,
        stream_without_session: bool = False,
        silent: bool = False,
        no_reply_subs: Iterable[int] = (),
        channels: Optional[List[Dict[str, int]]] = None,
        garbage_before_reply: bytes = b"",
        bad_crc_before_reply: bool = False,
        rc_overrides: Optional[Dict[int, int]] = None,
        result_overrides: Optional[Dict[int, int]] = None,
        firmware_mode_after_run_uart: bool = False,
        firmware_mode_after_sub: Optional[int] = None,
        cooked: bool = False,
        stream_after_raw: bool = False,
        stream_firmware_frame: bool = False,
        no_reply_count: Optional[Dict[int, int]] = None,
        name: bytes = b"P30-SIM",
        reply_delay: Optional[Dict[int, float]] = None,
        tcp: bool = False,
    ) -> None:
        self.endian = endian
        self.interval = interval
        self.stream_without_session = stream_without_session
        self.silent = silent
        self.no_reply_subs = set(no_reply_subs)
        self.channels = channels if channels is not None else default_channels()
        self.garbage_before_reply = garbage_before_reply
        self.bad_crc_before_reply = bad_crc_before_reply
        self.rc_overrides = dict(rc_overrides or {})
        self.result_overrides = dict(result_overrides or {})
        self.firmware_mode_after_sub = 0x02 if firmware_mode_after_run_uart else firmware_mode_after_sub
        # stream_after_raw: hold the stream until the client has switched the
        # (shared) pty termios to raw, i.e. ECHO is off on our slave fd.
        self.stream_after_raw = stream_after_raw
        self.stream_firmware_frame = stream_firmware_frame
        self.no_reply_count = dict(no_reply_count or {})  # first N requests of a sub get no reply
        self.name = name
        self.reply_delay = dict(reply_delay or {})
        self.session = False
        self.fan = 2
        self.boot_mode = 1
        self.transient: Dict[int, List[int]] = {}
        self.rx = bytearray()  # every byte the host sent
        self.requests: List[Tuple[int, int, bytes]] = []  # (parent, sub, data)
        self.request_times: List[float] = []
        self.tx_frames = 0
        self._buf = bytearray()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.tcp = tcp
        self._listener: Optional[socket.socket] = None
        self._conn: Optional[socket.socket] = None
        if tcp:
            # A local listener; the client connects to ``host``.
            self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._listener.bind(("127.0.0.1", 0))
            self._listener.listen(1)
            self.host = "127.0.0.1:%d" % self._listener.getsockname()[1]
            self.master = self.slave = None
            self.path = None
        else:
            self.master, self.slave = pty.openpty()
            # Raw before anything is written: no echo of our own output back
            # to the master, no CR/LF translation of 0x0A/0x0D bytes.
            # ``cooked`` keeps the default termios (ECHO on), as a fresh tty
            # would have.
            if not cooked:
                tty.setraw(self.slave)
            os.set_blocking(self.master, False)
            self.path = os.ttyname(self.slave)
        self._thread = threading.Thread(target=self._run, daemon=True)

    # -- lifecycle ------------------------------------------------------------
    def __enter__(self) -> "BoxSim":
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        self._thread.join(timeout=5)
        if self.tcp:
            if self._conn is not None:
                self._conn.close()
            self._listener.close()
            return
        os.close(self.master)
        os.close(self.slave)

    def subs_received(self) -> List[int]:
        with self._lock:
            return [sub for _, sub, _ in self.requests]

    def bytes_received(self) -> bytes:
        with self._lock:
            return bytes(self.rx)

    # -- I/O --------------------------------------------------------------------
    def _write(self, data: bytes) -> None:
        if self.master is None:
            return  # tcp, nobody connected yet
        view = memoryview(data)
        deadline = time.monotonic() + 1.0
        while view and time.monotonic() < deadline:
            try:
                view = view[os.write(self.master, view):]
            except BlockingIOError:
                time.sleep(0.005)
            except OSError:
                return  # EIO while no slave is open: the bytes are lost

    def _send(self, parent: int, body: bytes) -> None:
        frame = sim_frame(parent, body, self.endian)
        self._write(frame)
        self.tx_frames += 1

    def _reply(self, body: bytes) -> None:
        if self.garbage_before_reply:
            self._write(self.garbage_before_reply)
        if self.bad_crc_before_reply:
            bad = bytearray(sim_frame(0x01, body, self.endian))
            bad[-1] ^= 0xFF
            self._write(bytes(bad))
        self._send(0x01, body)

    def _run(self) -> None:
        next_stream = time.monotonic() + self.interval
        while not self._stop.is_set():
            if self.tcp and self._conn is None:
                ready, _, _ = select.select([self._listener], [], [], 0.02)
                if ready:
                    self._conn, _ = self._listener.accept()
                    self._conn.setblocking(False)
                    self.master = self._conn.fileno()
                continue
            readable, _, _ = select.select([self.master], [], [], 0.02)
            if readable:
                try:
                    data = os.read(self.master, 4096)
                except (BlockingIOError, OSError):
                    data = b""
                if data:
                    with self._lock:
                        self.rx += data
                    self._buf += data
                    self._parse()
            now = time.monotonic()
            if now >= next_stream:
                next_stream = now + self.interval
                held = (self.stream_after_raw and not self.tcp
                        and bool(termios.tcgetattr(self.slave)[3] & termios.ECHO))
                if not self.silent and not held and (self.session or self.stream_without_session):
                    self._send(0x00, device_data_body(self.channels, self.transient))
                    if self.stream_firmware_frame:
                        self._send(0x00, bytes([0x05, 0x01]))

    def _parse(self) -> None:
        while True:
            start = self._buf.find(SOF)
            if start == -1:
                self._buf.clear()
                return
            del self._buf[:start]
            if len(self._buf) < 4:
                return
            (length,) = struct.unpack(">H", self._buf[2:4])
            total = length + 7
            if len(self._buf) < total:
                return
            frame = bytes(self._buf[:total])
            if sim_crc(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
                del self._buf[:1]
                continue
            del self._buf[:total]
            parent, sub, data = frame[4], frame[5], frame[6:-2]
            with self._lock:
                self.requests.append((parent, sub, data))
                self.request_times.append(time.monotonic())
            self._handle(parent, sub, data)

    def _handle(self, parent: int, sub: int, data: bytes) -> None:
        dropped = self.no_reply_count.get(sub, 0) > 0
        if dropped:
            self.no_reply_count[sub] -= 1
        if self.silent or sub in self.no_reply_subs or dropped:
            if self.firmware_mode_after_sub == sub:
                self._send(0x00, bytes([0x05, 0x01]))
            return
        rc = self.rc_overrides.get(sub, 0)
        if sub in self.reply_delay:
            time.sleep(self.reply_delay[sub])  # a slow box: the reply comes late
        if parent != 0x01:
            self._reply(bytes([sub, 1]))
        elif sub == 0x02:
            self.session = rc == 0
            self._reply(bytes([0x02, rc]))
        elif sub == 0x03:
            self.session = False
            self._reply(bytes([0x03, rc]))
        elif sub == 0x04:
            self.session = rc == 0
            self._reply(bytes([0x04, rc]))
        elif sub == 0x07:
            self._reply(read_sys_body(self.channels, self.name, rc, self.fan, self.boot_mode))
        elif sub == 0x09:
            if rc == 0:
                self.boot_mode = data[0]
            self._reply(bytes([0x09, rc]))
        elif sub == 0x0B:
            if rc == 0:
                self.fan = data[0]
            self._reply(bytes([0x0B, rc]))
        elif sub == 0x0F:
            if rc == 0:
                for ch in self.channels:
                    if ch["present"]:
                        ch["mode"] = data[0]
            self._reply(bytes([0x0F, rc]))
        elif sub == 0x11:
            if rc == 0:
                for i, ch in enumerate(self.channels):
                    if ch["present"] and ch["mode"]:
                        self.transient[i] = [2, 2, 3, 3]
            self._reply(bytes([0x11, rc]))
        elif sub == 0x10:
            ch = data[0]
            result = self.result_overrides.get(sub, 0)
            if rc == 0 and result == 0:
                self.transient[ch] = [2, 2, 3, 3]
            self._reply(bytes([0x10, rc, result]) if rc == 0 else bytes([0x10, rc]))
        elif sub == 0x0E:
            ch, mode = data[0], data[1]
            if sub in self.result_overrides:
                result = self.result_overrides[sub]
            elif not self.channels[ch]["present"]:
                result = 3
            elif self.channels[ch]["mode"] == mode:
                result = 2
            else:
                result = 0
                self.channels[ch]["mode"] = mode
            self._reply(bytes([0x0E, rc, result]) if rc == 0 else bytes([0x0E, rc]))
        else:
            self._reply(bytes([sub, self.rc_overrides.get(sub, 2)]))  # default: invalid sub-command
        if self.firmware_mode_after_sub == sub:
            self._send(0x00, bytes([0x05, 0x01]))  # firmware-update-mode message
