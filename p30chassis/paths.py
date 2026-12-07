"""Guards for the two plain files the client opens (evidence, protected channels).

Only ``port.SerialPort`` may open a device, with its own safe sequence. A slip
such as ``--evidence /dev/cu.usbserial-...`` or a policy path that is a
symlink to a tty must never reach a plain ``open()``, which would assert DTR
or block on carrier. So, without opening anything: resolve the real path,
refuse anything under ``/dev/``, and ``stat`` (which does not open) to refuse
anything that exists and is not a regular file. The open itself then uses
``O_NOCTTY | O_NONBLOCK`` and re-checks the opened file with ``fstat``.
"""

from __future__ import annotations

import os
import stat
from typing import IO


class PathRefused(ValueError):
    pass


def check_plain_file(path: str, role: str, must_exist: bool) -> str:
    real = os.path.realpath(path)
    if real == "/dev" or real.startswith("/dev/"):
        raise PathRefused("%s path resolves under /dev: %s" % (role, real))
    try:
        st = os.stat(real)
    except FileNotFoundError:
        if must_exist:
            raise PathRefused("%s file does not exist: %s" % (role, path))
        return real
    except OSError as exc:
        raise PathRefused("cannot stat %s path %s: %s" % (role, path, exc))
    if not stat.S_ISREG(st.st_mode):
        raise PathRefused("%s path is not a regular file: %s" % (role, real))
    return real


def _open_checked(real: str, flags: int, role: str) -> int:
    fd = os.open(real, flags | os.O_NOCTTY | os.O_NONBLOCK, 0o600)
    if not stat.S_ISREG(os.fstat(fd).st_mode):
        os.close(fd)
        raise PathRefused("%s path is not a regular file: %s" % (role, real))
    os.set_blocking(fd, True)
    return fd


def open_append(path: str, role: str) -> IO[str]:
    real = check_plain_file(path, role, must_exist=False)
    fd = _open_checked(real, os.O_WRONLY | os.O_APPEND | os.O_CREAT, role)
    return os.fdopen(fd, "a", encoding="utf-8")


def open_read(path: str, role: str) -> IO[str]:
    real = check_plain_file(path, role, must_exist=True)
    fd = _open_checked(real, os.O_RDONLY, role)
    return os.fdopen(fd, "r", encoding="utf-8")
