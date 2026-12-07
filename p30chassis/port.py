"""Serial port and TCP access with the standard library only (no pyserial).

The port is opened only by ``SerialPort.open`` and only on the path the
operator passed with ``--device``; nothing here enumerates or probes devices.

Open sequence, in order (the first three steps run back to back, before
anything is logged):
1. ``os.open(path, O_RDWR | O_NOCTTY | O_NONBLOCK)``: no controlling tty, no
   wait for carrier.
2. raw mode at once (cfmakeraw equivalent: no ECHO/ICANON/ISIG/IEXTEN, no
   IXON/ICRNL/..., no OPOST), 115200 8N1, ``CLOCAL | CREAD``, HUPCL and
   CRTSCTS cleared, VMIN=0/VTIME=0. A tty starts cooked with ECHO on (and a
   previous user may have left it so): until raw mode is set, every byte the
   box sends would be echoed back to it.
3. ``tcflush(TCIOFLUSH)``: drop anything queued during that window,
   including echo not yet transmitted.
4. ``TIOCMBIC(DTR | RTS)``, then the initial termios flags go to the evidence
   (so the first live run shows whether ECHO was really on).
5. character-device check (``fstat``) and ``TIOCEXCL`` (mandatory).
6. ``TIOCMBIC(DTR | RTS)`` again, then ``TIOCMGET`` for the evidence.

Honest limits (open question #1): user space cannot act before ``open()``
returns. On macOS the serial driver may assert DTR/RTS inside ``open()``, and
between ``open()`` and step 2 (a few microseconds) the line discipline is
still cooked, so a byte arriving in that window could be echoed. Steps 2-3
shrink the window; they cannot close it.
"""

from __future__ import annotations

import errno
import fcntl
import os
import select
import socket
import stat
import struct
import termios
import time
from typing import Callable, Dict, Optional

from . import codec

_MODEM_BITS = getattr(termios, "TIOCM_DTR", 0x002) | getattr(termios, "TIOCM_RTS", 0x004)


def _raw_attrs(attrs):
    """cfmakeraw() equivalent plus 115200 8N1, CLOCAL|CREAD, no HUPCL/CRTSCTS."""
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    iflag = 0  # no IGNBRK BRKINT PARMRK ISTRIP INLCR IGNCR ICRNL IXON IXOFF IXANY
    oflag = 0  # no OPOST
    lflag = 0  # no ECHO ECHONL ICANON ISIG IEXTEN
    clear = termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL
    clear |= getattr(termios, "CRTSCTS", 0)
    cflag = (cflag & ~clear) | termios.CS8 | termios.CREAD | termios.CLOCAL
    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    return [iflag, oflag, cflag, lflag, termios.B115200, termios.B115200, cc]


def _describe_initial(attrs) -> Dict[str, object]:
    iflag, oflag, cflag, lflag = attrs[:4]
    return {
        "event": "port_initial_termios",
        "iflag": iflag,
        "oflag": oflag,
        "cflag": cflag,
        "lflag": lflag,
        "echo": bool(lflag & termios.ECHO),
        "icanon": bool(lflag & termios.ICANON),
        "isig": bool(lflag & termios.ISIG),
        "ixon": bool(iflag & termios.IXON),
        "opost": bool(oflag & termios.OPOST),
        "hupcl": bool(cflag & termios.HUPCL),
        "ispeed": attrs[4],
    }


class PortError(OSError):
    pass


class SerialPort:
    def __init__(self, path: str, log: Callable[[Dict[str, object]], None]) -> None:
        self.path = path
        self._log = log
        self.fd: Optional[int] = None

    # -- open / configure ---------------------------------------------------
    def _ioctl_step(self, name: str, request_name: str, arg: Optional[int]) -> bool:
        request = getattr(termios, request_name, None)
        if request is None:
            self._log({"event": "port_ioctl", "step": name, "ok": False, "error": "unavailable"})
            return False
        try:
            if arg is None:
                fcntl.ioctl(self.fd, request)
            else:
                fcntl.ioctl(self.fd, request, struct.pack("i", arg))
        except OSError as exc:
            # A pty (the test simulator) rejects modem-control ioctls; a real
            # tty should not. Logged with its errno, never fatal.
            self._log(
                {
                    "event": "port_ioctl",
                    "step": name,
                    "ok": False,
                    "errno": exc.errno,
                    "error": errno.errorcode.get(exc.errno, str(exc.errno)),
                }
            )
            return False
        self._log({"event": "port_ioctl", "step": name, "ok": True})
        return True

    def _modem_bits(self) -> Optional[int]:
        request = getattr(termios, "TIOCMGET", None)
        if request is None:
            return None
        try:
            raw = fcntl.ioctl(self.fd, request, struct.pack("i", 0))
        except OSError:
            return None
        return struct.unpack("i", raw)[0]

    def open(self) -> None:
        flags = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
        self.fd = os.open(self.path, flags)
        try:
            try:
                initial = termios.tcgetattr(self.fd)
                termios.tcsetattr(self.fd, termios.TCSANOW, _raw_attrs(initial))
                termios.tcflush(self.fd, termios.TCIOFLUSH)
            except termios.error as exc:
                raise PortError(errno.ENOTTY, "cannot set raw mode on %s: %s" % (self.path, exc))
            self._ioctl_step("deassert_dtr_rts_early", "TIOCMBIC", _MODEM_BITS)
            self._log({"event": "port_opened", "path": self.path})
            self._log(_describe_initial(initial))
            if not stat.S_ISCHR(os.fstat(self.fd).st_mode):
                raise PortError(errno.ENOTTY, "not a character device: %s" % self.path)
            if not self._ioctl_step("exclusive", "TIOCEXCL", None):
                raise PortError(errno.EBUSY, "could not take TIOCEXCL on %s" % self.path)
            self._check_config()
            self._ioctl_step("deassert_dtr_rts_after_config", "TIOCMBIC", _MODEM_BITS)
            bits = self._modem_bits()
            self._log(
                {
                    "event": "port_modem_lines",
                    "available": bits is not None,
                    "dtr": None if bits is None else bool(bits & getattr(termios, "TIOCM_DTR", 0x002)),
                    "rts": None if bits is None else bool(bits & getattr(termios, "TIOCM_RTS", 0x004)),
                }
            )
        except BaseException:
            self.close()
            raise

    def _check_config(self) -> None:
        check = termios.tcgetattr(self.fd)
        speed = termios.B115200
        self._log(
            {
                "event": "port_configured",
                "baud_ok": check[4] == speed and check[5] == speed,
                "cs8": (check[2] & termios.CSIZE) == termios.CS8,
                "parity": bool(check[2] & termios.PARENB),
                "two_stop_bits": bool(check[2] & termios.CSTOPB),
                "hupcl": bool(check[2] & termios.HUPCL),
                "clocal": bool(check[2] & termios.CLOCAL),
                "echo": bool(check[3] & termios.ECHO),
                "icanon": bool(check[3] & termios.ICANON),
                "opost": bool(check[1] & termios.OPOST),
            }
        )

    # -- I/O ------------------------------------------------------------------
    def send_command(self, cmd: codec.Command, timeout: float = 1.0) -> bytes:
        """Write one encoded command."""
        frame = codec.check_transmittable(cmd)
        if self.fd is None:
            raise PortError(errno.EBADF, "port is not open")
        view = memoryview(frame)
        deadline = time.monotonic() + timeout
        while view:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise PortError(errno.ETIMEDOUT, "write timed out after %d of %d bytes"
                                % (len(frame) - len(view), len(frame)))
            _, writable, _ = select.select([], [self.fd], [], remaining)
            if not writable:
                continue
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                continue
            view = view[n:]
        # No tcdrain(): it has no timeout and could block forever on a stalled
        # USB adapter. The reply wait that follows is bounded instead.
        return frame

    def read(self, timeout: float) -> bytes:
        if self.fd is None:
            raise PortError(errno.EBADF, "port is not open")
        readable, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not readable:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def close(self) -> None:
        if self.fd is None:
            return
        fd, self.fd = self.fd, None
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except (OSError, AttributeError):
            pass
        os.close(fd)
        self._log({"event": "port_closed", "path": self.path})


TCP_PORT = 3202


class TcpPort:
    """The box over the network: the client connects to the box, port 3202.

    Same interface as ``SerialPort``. The session is opened with IntoNET.
    """

    def __init__(self, host: str, port: int, log: Callable[[Dict[str, object]], None],
                 connect_timeout: float = 5.0) -> None:
        self.host = host
        self.port = port
        self.path = "%s:%d" % (host, port)
        self._log = log
        self._timeout = connect_timeout
        self.sock: Optional[socket.socket] = None

    def open(self) -> None:
        self.sock = socket.create_connection((self.host, self.port), timeout=self._timeout)
        self.sock.setblocking(False)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._log({"event": "port_opened", "path": self.path, "transport": "tcp"})

    def send_command(self, cmd: codec.Command, timeout: float = 1.0) -> bytes:
        frame = codec.check_transmittable(cmd)
        if self.sock is None:
            raise PortError(errno.EBADF, "socket is not open")
        view = memoryview(frame)
        deadline = time.monotonic() + timeout
        while view:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise PortError(errno.ETIMEDOUT, "write timed out after %d of %d bytes"
                                % (len(frame) - len(view), len(frame)))
            _, writable, _ = select.select([], [self.sock], [], remaining)
            if not writable:
                continue
            try:
                n = self.sock.send(view)
            except BlockingIOError:
                continue
            view = view[n:]
        return frame

    def read(self, timeout: float) -> bytes:
        if self.sock is None:
            raise PortError(errno.EBADF, "socket is not open")
        readable, _, _ = select.select([self.sock], [], [], max(0.0, timeout))
        if not readable:
            return b""
        try:
            data = self.sock.recv(4096)
        except BlockingIOError:
            return b""
        if not data:
            raise PortError(errno.ECONNRESET, "connection closed by the box")
        return data

    def close(self) -> None:
        if self.sock is None:
            return
        sock, self.sock = self.sock, None
        sock.close()
        self._log({"event": "port_closed", "path": self.path})
