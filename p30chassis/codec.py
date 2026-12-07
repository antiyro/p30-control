"""Frame codec for the P30 chassis controller.

See docs/protocol.md. Worked out from the Windows control program; the box
you have may run a different firmware.

Frame: ``DC AC | len(2) | parent(1) | sub(1) | data... | crc16(2)``

* ``len`` is the size of the body (sub + data). The vendor sends it
  big-endian but parses replies little-endian, so we send big-endian and
  accept both on receive, reporting which one matched.
* CRC-16/CCITT-FALSE over ``DC AC`` .. end of body, sent low byte first.

Every request goes out with parent 0x01. Commands whose data layout is known
have a factory that checks it; ``raw`` builds any sub-command with any data.
``check_transmittable`` re-checks a frame's structure (length, parent, CRC)
right before it is written.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

SOF = b"\xdc\xac"
PARENT_HARDWARE = 0x00  # unsolicited frames from the box
PARENT_SYSTEM = 0x01  # requests and their replies
NUM_CHANNELS = 20
# Largest body we accept on receive. The biggest known body is a ReadSys reply
# (71 bytes + a name of at most 255 bytes). The cap stops a big-endian length
# misread as little-endian (0x0072 -> 0x7200) from stalling the stream.
MAX_BODY = 512
NOT_MEASURED = -1000.0

RESPONSE_CODES = {
    0: "ok",
    1: "invalid_parent",
    2: "invalid_sub_command",
    3: "bad_crc",
    4: "in_bootloader",
    5: "boot_failed",
    6: "switch_to_uart_mode",
    7: "switch_to_net_mode",
    8: "setting_failed",
    9: "firmware_error",
}
# A reply with one of these codes means the box is in or near its
# bootloader/firmware path: stop, send no channel command afterwards.
HARD_STOP_RESPONSE_CODES = frozenset({4, 5, 9})

MODES = {"off": 0, "usb": 1, "otg": 2}
MODE_NAMES = {0: "shutdown", 1: "usb_hub", 2: "otg"}

SET_ONE_CH_MODE_RESULTS = {
    0: "changed",
    2: "already_in_mode",
    3: "no_board",
    4: "board_busy_mode_reverted",
    100: "suspended",
    101: "physical_button_held",
}
SET_ONE_CH_REBOOT_RESULTS = {
    0: "rebooted",
    100: "cancelled",
    101: "physical_button_held",
}
DEVICE_DATA_STATES = {2: "shutting_down", 3: "powering_up"}

# Unsolicited (parent 0x00) subs that only occur in firmware-update mode.
FIRMWARE_MODE_SUBS = frozenset({0x02, 0x04, 0x05, 0x06, 0x07, 0x0A})
SUB_DEVICE_DATA = 0x08
SUB_MODE_SWITCH = 0x09


class InvalidCommand(ValueError):
    """Raised for a command that cannot be encoded or transmitted as given."""


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# --------------------------------------------------------------------------
# Encoding.
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class _Spec:
    name: str
    data_len: Optional[int]  # None: layout unknown, any data
    mutating: bool
    channel_arg: bool = False  # data[0] is a channel index


# Every sub-command the Windows program knows. Layouts marked None are not
# known: they can only be sent with ``raw``.
SPECS: Dict[int, _Spec] = {
    0x00: _Spec("RunBoot", None, True),
    0x01: _Spec("FirmwareUpdate", None, True),
    0x02: _Spec("RunUART", 0, False),
    0x03: _Spec("ExitUART", 0, False),
    0x04: _Spec("IntoNET", 0, False),
    0x06: _Spec("Reboot", None, True),
    0x07: _Spec("ReadSys", 0, False),
    0x08: _Spec("GetCHMode", None, False),
    0x09: _Spec("SetCHMode", 1, True),
    0x0A: _Spec("SetDCDC", None, True),
    0x0B: _Spec("SetFANMode", 1, True),
    0x0C: _Spec("GetNetMsg", None, False),
    0x0D: _Spec("SetNetMsg", None, True),
    0x0E: _Spec("SetOneCHMode", 2, True, True),
    0x0F: _Spec("SetAllCHMode", 1 + NUM_CHANNELS, True),
    0x10: _Spec("SetOneCHReboot", 1, True, True),
    0x11: _Spec("SetAllCHReboot", NUM_CHANNELS, True),
    0x12: _Spec("SetDevName", None, True),
    0x64: _Spec("SetOpenVbus", None, True),
}
SUB_BY_NAME = {spec.name.lower(): sub for sub, spec in SPECS.items()}

FAN_SPEEDS = (1, 2, 3)
BOOT_MODES = {"usb": 1, "otg": 2}


@dataclass(frozen=True)
class Command:
    """An encoded request. Build it with the factory functions or ``raw``."""

    name: str
    sub: int
    mutating: bool
    data: bytes
    frame: bytes
    channel: Optional[int] = None


def _spec(sub: int) -> _Spec:
    return SPECS.get(sub) or _Spec("Sub0x%02X" % sub, None, True)


def _check_data(sub: int, data: bytes) -> _Spec:
    spec = SPECS.get(sub)
    if spec is None or spec.data_len is None:
        raise InvalidCommand("0x%02X has no known layout, use raw()" % sub)
    if len(data) != spec.data_len:
        raise InvalidCommand(
            "%s takes exactly %d data byte(s), got %d" % (spec.name, spec.data_len, len(data))
        )
    if spec.channel_arg and not 0 <= data[0] < NUM_CHANNELS:
        raise InvalidCommand("channel index %d is outside 0..%d" % (data[0], NUM_CHANNELS - 1))
    if sub in (0x0E, 0x0F):
        mode = data[1] if sub == 0x0E else data[0]
        if mode not in MODE_NAMES:
            raise InvalidCommand("mode %d is not one of %s" % (mode, sorted(MODE_NAMES)))
    if sub == 0x09 and data[0] not in BOOT_MODES.values():
        raise InvalidCommand("boot mode %d is not one of %s" % (data[0], sorted(BOOT_MODES.values())))
    if sub == 0x0B and data[0] not in FAN_SPEEDS:
        raise InvalidCommand("fan speed %d is not one of %s" % (data[0], list(FAN_SPEEDS)))
    return spec


def _build(sub: int, data: bytes) -> Command:
    if isinstance(sub, bool) or not isinstance(sub, int) or not 0 <= sub <= 0xFF:
        raise InvalidCommand("sub-command must be a byte, got %r" % (sub,))
    data = bytes(data)
    if len(data) + 1 > MAX_BODY:
        raise InvalidCommand("data is too long: %d bytes" % len(data))
    spec = _spec(sub)
    body = bytes([sub]) + data
    head = SOF + struct.pack(">H", len(body)) + bytes([PARENT_SYSTEM]) + body
    frame = head + struct.pack("<H", crc16_ccitt_false(head))
    channel = data[0] if spec.channel_arg and data else None
    return Command(spec.name, sub, spec.mutating, data, frame, channel)


def _encode(sub: int, data: bytes = b"") -> Command:
    _check_data(sub, bytes(data))
    return _build(sub, data)


def raw(sub: int, data: bytes = b"") -> Command:
    """Any sub-command with any data, no layout check."""
    return _build(sub, data)


def run_uart() -> Command:
    return _encode(0x02)


def exit_uart() -> Command:
    return _encode(0x03)


def into_net() -> Command:
    return _encode(0x04)


def read_sys() -> Command:
    return _encode(0x07)


def _channel_int(channel: int) -> int:
    if isinstance(channel, bool) or not isinstance(channel, int):
        raise InvalidCommand("channel must be an int, got %r" % (channel,))
    if not 0 <= channel < NUM_CHANNELS:
        raise InvalidCommand("channel index %d is outside 0..%d" % (channel, NUM_CHANNELS - 1))
    return channel


def _mode(mode: str) -> int:
    if mode not in MODES:
        raise InvalidCommand("mode must be one of %s, got %r" % (sorted(MODES), mode))
    return MODES[mode]


def set_one_ch_reboot(channel: int) -> Command:
    return _encode(0x10, bytes([_channel_int(channel)]))


def set_one_ch_mode(channel: int, mode: str) -> Command:
    return _encode(0x0E, bytes([_channel_int(channel), _mode(mode)]))


def set_all_ch_mode(mode: str) -> Command:
    return _encode(0x0F, bytes([_mode(mode)]) + bytes(NUM_CHANNELS))


def set_all_ch_reboot() -> Command:
    return _encode(0x11, bytes(NUM_CHANNELS))


def set_boot_mode(mode: str) -> Command:
    if mode not in BOOT_MODES:
        raise InvalidCommand("boot mode must be one of %s, got %r" % (sorted(BOOT_MODES), mode))
    return _encode(0x09, bytes([BOOT_MODES[mode]]))


def set_fan(speed: int) -> Command:
    if isinstance(speed, bool) or speed not in FAN_SPEEDS:
        raise InvalidCommand("fan speed must be one of %s, got %r" % (list(FAN_SPEEDS), speed))
    return _encode(0x0B, bytes([speed]))


def check_transmittable(cmd: Command) -> bytes:
    """Re-check a command right before it is written. Returns the frame."""
    if not isinstance(cmd, Command):
        raise InvalidCommand("only codec.Command objects can be transmitted")
    frame = cmd.frame
    if not isinstance(frame, bytes) or len(frame) < 8 or frame[:2] != SOF:
        raise InvalidCommand("malformed frame")
    (length,) = struct.unpack(">H", frame[2:4])
    if len(frame) != length + 7:
        raise InvalidCommand("frame length field does not match frame size")
    if frame[4] != PARENT_SYSTEM:
        raise InvalidCommand("parent 0x%02X is not a request" % frame[4])
    if crc16_ccitt_false(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
        raise InvalidCommand("frame CRC is wrong")
    body = frame[5:-2]
    if (body[0], body[1:]) != (cmd.sub, cmd.data):
        raise InvalidCommand("frame bytes disagree with the command fields")
    if _build(cmd.sub, cmd.data) != cmd:
        raise InvalidCommand("command object was not produced by the codec")
    return frame


# --------------------------------------------------------------------------
# Receiving: parser with resync, dual length endianness.
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class Frame:
    parent: int
    body: bytes  # sub + data
    raw: bytes
    len_endianness: str  # "be", "le", "symmetric" (both read the same) or "ambiguous"

    @property
    def sub(self) -> int:
        return self.body[0]


@dataclass(frozen=True)
class Dropped:
    data: bytes
    reason: str


class FrameParser:
    """Incremental parser. ``feed`` returns a list of ``Frame``/``Dropped``.

    Resync rule (spec): drop leading bytes one by one until ``DC AC``; drop a
    frame whose CRC is bad (only its first byte, so a real frame hidden after
    garbage is still found).
    """

    def __init__(self, max_body: int = MAX_BODY) -> None:
        self._buf = bytearray()
        self._max_body = max_body
        self._dropped = bytearray()
        self._drop_reason = ""

    def _drop(self, n: int, reason: str, out: List[object]) -> None:
        if self._dropped and reason != self._drop_reason:
            self._flush_dropped(out)
        self._dropped += self._buf[:n]
        self._drop_reason = reason
        del self._buf[:n]

    def _flush_dropped(self, out: List[object]) -> None:
        if self._dropped:
            out.append(Dropped(bytes(self._dropped), self._drop_reason))
            self._dropped = bytearray()
            self._drop_reason = ""

    def _candidates(self, at: int) -> List[Tuple[str, int]]:
        raw = bytes(self._buf[at + 2 : at + 4])
        be = int.from_bytes(raw, "big")
        le = int.from_bytes(raw, "little")
        cands = []
        for name, n in (("be", be), ("le", le)):
            if 1 <= n <= self._max_body and all(n != c for _, c in cands):
                cands.append((name, n))
        return cands

    def _try_at(self, at: int):
        """Return (frame_or_None, status) for a frame starting at ``at``.

        status: "ok", "incomplete", "bad".
        """
        buf = self._buf
        if len(buf) - at < 4:
            return None, "incomplete"
        cands = self._candidates(at)
        if not cands:
            return None, "bad"
        matches = []
        incomplete = False
        for name, n in cands:
            total = n + 7
            if len(buf) - at < total:
                incomplete = True
                continue
            raw = bytes(buf[at : at + total])
            if crc16_ccitt_false(raw[:-2]) == struct.unpack("<H", raw[-2:])[0]:
                matches.append((name, n, raw))
        if matches:
            if len(matches) == 1:
                name, n, raw = matches[0]
                if raw[2] == raw[3]:
                    name = "symmetric"
            else:  # both lengths give a valid CRC: take big-endian, say so
                _, n, raw = matches[0]
                name = "ambiguous"
            return Frame(raw[4], raw[5:-2], raw, name), "ok"
        return None, ("incomplete" if incomplete else "bad")

    def _later_frame_exists(self) -> bool:
        pos = self._buf.find(SOF, 1)
        while pos != -1:
            frame, status = self._try_at(pos)
            if status == "ok":
                return True
            pos = self._buf.find(SOF, pos + 1)
        return False

    def feed(self, data: bytes) -> List[object]:
        out: List[object] = []
        self._buf += data
        while self._buf:
            if self._buf[0] != SOF[0]:
                nxt = self._buf.find(SOF[0:1])
                self._drop(len(self._buf) if nxt == -1 else nxt, "no_sync", out)
                continue
            if len(self._buf) < 2:
                break
            if self._buf[1] != SOF[1]:
                self._drop(1, "no_sync", out)
                continue
            frame, status = self._try_at(0)
            if status == "ok":
                self._flush_dropped(out)
                out.append(frame)
                del self._buf[: len(frame.raw)]
            elif status == "bad":
                self._drop(1, "bad_crc_or_length", out)
            else:  # incomplete: wait, unless a complete valid frame follows
                if self._later_frame_exists():
                    self._drop(1, "bad_crc_or_length", out)
                else:
                    break
        self._flush_dropped(out)
        return out

    def pending(self) -> bytes:
        return bytes(self._buf)


# --------------------------------------------------------------------------
# Decoding replies and unsolicited frames. Floats are assumed little-endian
# (the vendor program runs on x86 and parses replies little-endian); this is
# an assumption to confirm on the real box, so raw hex is always reported too.
# --------------------------------------------------------------------------


def _f32(b: bytes):
    value = struct.unpack("<f", b)[0]
    if math.isnan(value) or math.isinf(value):
        return repr(value)
    return round(value, 6)


def _response(body: bytes) -> Dict[str, object]:
    if len(body) < 2:
        return {"response_code": None, "response": "missing"}
    rc = body[1]
    return {"response_code": rc, "response": RESPONSE_CODES.get(rc, "unknown_%d" % rc)}


def _ipv4(b: bytes) -> str:
    return ".".join(str(x) for x in b)


def decode_channel_state(index: int, raw: int) -> Dict[str, object]:
    present_nibble = raw >> 4
    mode = raw & 0x0F
    return {
        "channel": index,
        "raw": raw,
        "board_present": present_nibble != 0,
        "present_nibble": present_nibble,
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, "unknown_%d" % mode),
    }


def decode_read_sys(body: bytes) -> Dict[str, object]:
    out: Dict[str, object] = {"type": "ReadSys_reply"}
    out.update(_response(body))
    out["complete"] = False
    if out["response_code"] != 0 or len(body) < 71:
        out["body_len"] = len(body)
        return out
    name_len = body[70]
    name = body[71 : 71 + name_len]
    out.update(
        {
            "dev_id": struct.unpack("<I", body[2:6])[0],
            "version": _f32(body[6:10]),
            "version_hex": body[6:10].hex(),
            "mac": ":".join("%02x" % x for x in body[10:16]),
            "ip": _ipv4(body[16:20]),
            "netmask": _ipv4(body[20:24]),
            "gateway": _ipv4(body[24:28]),
            "boot_modes": [
                {"channel": i, "mode": m, "mode_name": MODE_NAMES.get(m, "unknown_%d" % m)}
                for i, m in enumerate(body[28:48])
            ],
            "fan_speed": body[48],
            "channels": [decode_channel_state(i, s) for i, s in enumerate(body[49:69])],
            "unknown_69": body[69],
            "name_len": name_len,
            "name": name.decode("ascii", errors="replace"),
            "name_truncated": len(name) != name_len,
            "trailing_hex": body[71 + name_len :].hex(),
            "complete": len(name) == name_len,
        }
    )
    return out


def _decode_result(body: bytes, kind: str, table: Dict[int, str]) -> Dict[str, object]:
    out: Dict[str, object] = {"type": kind}
    out.update(_response(body))
    if len(body) >= 3:
        result = body[2]
        out["result_code"] = result
        out["result"] = table.get(result, "fail_%d" % result)
    else:
        out["result_code"] = None
        out["result"] = None
    out["extra_hex"] = body[3:].hex()
    return out


def decode_set_one_ch_mode(body: bytes) -> Dict[str, object]:
    return _decode_result(body, "SetOneCHMode_reply", SET_ONE_CH_MODE_RESULTS)


def decode_set_one_ch_reboot(body: bytes) -> Dict[str, object]:
    return _decode_result(body, "SetOneCHReboot_reply", SET_ONE_CH_REBOOT_RESULTS)


def decode_device_data(body: bytes) -> Dict[str, object]:
    out: Dict[str, object] = {"type": "DeviceData", "body_len": len(body)}
    if len(body) < 114:
        out["complete"] = False
        out["hex"] = body.hex()
        return out
    channels = []
    for i in range(NUM_CHANNELS):
        off = 1 + 5 * i
        state = body[off]
        current = struct.unpack("<f", body[off + 1 : off + 5])[0]
        channels.append(
            {
                "channel": i,
                "state": state,
                "state_name": DEVICE_DATA_STATES.get(state, "state_%d" % state),
                "current": None if current == NOT_MEASURED else _f32(body[off + 1 : off + 5]),
                "current_measured": current != NOT_MEASURED,
            }
        )
    out.update(
        {
            "complete": True,
            "channels": channels,
            "voltage": _f32(body[101:105]),
            "unknown_105_109_hex": body[105:110].hex(),
            "temperature": _f32(body[110:114]),
            "trailing_hex": body[114:].hex(),
        }
    )
    return out


def decode(frame: Frame) -> Dict[str, object]:
    """Decode by (parent, sub): sub values are reused across parents."""
    parent, sub, body = frame.parent, frame.sub, frame.body
    if parent == PARENT_SYSTEM:
        if sub == 0x07:
            return decode_read_sys(body)
        if sub == 0x0E:
            return decode_set_one_ch_mode(body)
        if sub == 0x10:
            return decode_set_one_ch_reboot(body)
        out = {"type": "%s_reply" % _spec(sub).name, "sub": sub}
        out.update(_response(body))
        out["extra_hex"] = body[2:].hex()
        return out
    if parent == PARENT_HARDWARE:
        if sub == SUB_DEVICE_DATA:
            return decode_device_data(body)
        if sub == SUB_MODE_SWITCH:
            # Layout unknown: the physical button changed channel modes.
            return {"type": "ModeSwitch", "payload_hex": body[1:].hex()}
        if sub in FIRMWARE_MODE_SUBS:
            return {"type": "firmware_mode_message", "sub": sub, "hex": body.hex()}
        return {"type": "unknown_hardware_message", "sub": sub, "hex": body.hex()}
    return {"type": "unknown_parent", "parent": parent, "sub": sub, "hex": body.hex()}


def is_hard_stop(frame: Frame) -> bool:
    """True when a frame shows the box in a bootloader/firmware state."""
    if frame.parent == PARENT_HARDWARE and frame.sub in FIRMWARE_MODE_SUBS:
        return True
    if frame.parent == PARENT_SYSTEM and len(frame.body) >= 2:
        return frame.body[1] in HARD_STOP_RESPONSE_CODES
    return False
