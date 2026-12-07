"""Session driver: one command in flight, matching replies, watchdog, evidence.

Rules enforced here:
* one command in flight at a time; the next is sent only after the previous
  reply arrived or its wait ended;
* a reply matches on (parent 0x01, same sub); unsolicited DeviceData that
  arrives meanwhile is logged and never taken as the reply;
* no automatic retry of anything;
* a wait that ends without the reply is reported as ``unknown_outcome``; a
  reply that arrives later is logged as ``late_reply``;
* a firmware-mode frame or a response code 4/5/9 sets ``hard_stop``: from
  then on ``transact`` refuses to write anything at all (``HardStop``), not
  even ExitUART;
* signals only set a flag (``StopFlag``); waits poll it every 50 ms. The wait
  for a mutating command's reply ignores it (it is bounded by the timeout), so
  a reply about to arrive is not turned into an unknown outcome.
"""

from __future__ import annotations

import json
import time
from datetime import datetime, timezone
from typing import Callable, Dict, IO, Optional

from . import codec
from .paths import open_append
from .port import SerialPort

POLL_S = 0.05
# Read for a moment before every command, so a bootloader/firmware frame the
# box sent right after the previous reply is seen before anything is written.
SETTLE_S = 0.2


class HardStop(Exception):
    """The box showed a bootloader/firmware state: nothing more may be sent."""


class NotSent(Exception):
    """A signal arrived before a command that starts a channel change: it was
    not sent (nothing left the host, so this is not an unknown outcome)."""


class StopFlag:
    def __init__(self) -> None:
        self.signal: Optional[str] = None

    def set(self, name: str) -> None:
        if self.signal is None:
            self.signal = name


class Evidence:
    """JSON lines to stdout and to the evidence file given by the operator."""

    def __init__(self, stdout: IO[str], path: Optional[str]) -> None:
        self._stdout: Optional[IO[str]] = stdout
        self._fh = open_append(path, "evidence") if path else None
        self._t0 = time.monotonic()
        self.stdout_broken = False

    def __call__(self, event: Dict[str, object]) -> None:
        record = {
            "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "t": round(time.monotonic() - self._t0, 4),
        }
        record.update(event)
        line = json.dumps(record, sort_keys=False)
        # The evidence file first: a broken stdout (closed pipe, dropped SSH)
        # must never lose the record or abort a reply wait.
        if self._fh is not None:
            self._fh.write(line + "\n")
            self._fh.flush()
        if self._stdout is not None:
            try:
                self._stdout.write(line + "\n")
                self._stdout.flush()
            except (OSError, ValueError):
                self._stdout = None
                self.stdout_broken = True

    def close(self) -> None:
        if self._fh is not None:
            self._fh.close()
            self._fh = None


class Controller:
    def __init__(
        self,
        port: SerialPort,
        log: Callable[[Dict[str, object]], None],
        stop: StopFlag,
        watchdog_s: float = 5.0,
    ) -> None:
        self.port = port
        self.log = log
        self.stop = stop
        self.watchdog_s = watchdog_s
        self.parser = codec.FrameParser()
        self.session_maybe_open = False
        self.hard_stop = False
        self.in_flight: Optional[codec.Command] = None
        # Set when a hard stop suppressed the USB restore owed after an off.
        self.restore_owed: Optional[Dict[str, object]] = None
        # A mutating command that may have left the host without its reply.
        self.mutating_unanswered: Optional[codec.Command] = None
        self.unanswered_subs = set()
        self.last_rx = time.monotonic()
        self.silence_reported = False
        self.max_gap_s = 0.0
        self.rx_frames = 0
        self.rx_bytes = 0
        self.dropped_bytes = 0
        self.tx_frames = 0
        self.endianness: Dict[str, int] = {}
        self.device_data_frames = 0

    def start_clock(self) -> None:
        self.last_rx = time.monotonic()

    # -- receive ----------------------------------------------------------------
    def _on_frame(self, frame: codec.Frame) -> None:
        now = time.monotonic()
        gap = now - self.last_rx
        self.max_gap_s = max(self.max_gap_s, gap)
        if self.silence_reported:
            self.log({"event": "watchdog_recovered", "gap_s": round(gap, 3)})
        self.last_rx = now
        self.silence_reported = False
        self.rx_frames += 1
        self.endianness[frame.len_endianness] = self.endianness.get(frame.len_endianness, 0) + 1
        decoded = codec.decode(frame)
        if decoded.get("type") == "DeviceData":
            self.device_data_frames += 1
        event: Dict[str, object] = {
            "event": "rx",
            "hex": frame.raw.hex(),
            "parent": frame.parent,
            "sub": frame.sub,
            "len_endianness": frame.len_endianness,
            "gap_s": round(gap, 3),
            "decoded": decoded,
        }
        if frame.parent == codec.PARENT_SYSTEM and frame.sub in self.unanswered_subs:
            event["late_reply"] = True
            self.unanswered_subs.discard(frame.sub)
        self.log(event)
        if codec.is_hard_stop(frame) and not self.hard_stop:
            self.hard_stop = True
            self.log({"event": "hard_stop", "reason": decoded.get("type"), "hex": frame.raw.hex()})

    def _check_silence(self) -> None:
        silence = time.monotonic() - self.last_rx
        self.max_gap_s = max(self.max_gap_s, silence)
        if silence >= self.watchdog_s and not self.silence_reported:
            self.silence_reported = True
            self.log({"event": "watchdog_gap", "silence_s": round(silence, 3), "threshold_s": self.watchdog_s})

    def pump(
        self,
        until: float,
        interruptible: bool = True,
        want: Optional[Callable[[codec.Frame], bool]] = None,
    ) -> Optional[codec.Frame]:
        """Read and log until ``until`` (monotonic) or until ``want`` matches."""
        deferred_logged = False
        while True:
            if self.stop.signal:
                if interruptible:
                    return None
                if not deferred_logged:
                    deferred_logged = True
                    self.log({"event": "signal_deferred", "signal": self.stop.signal,
                              "waiting_for": self.in_flight.name if self.in_flight else None})
            now = time.monotonic()
            if now >= until:
                return None
            self._check_silence()
            data = self.port.read(min(POLL_S, until - now))
            if not data:
                continue
            self.rx_bytes += len(data)
            match = None
            for item in self.parser.feed(data):
                if isinstance(item, codec.Dropped):
                    self.dropped_bytes += len(item.data)
                    self.log({"event": "rx_dropped", "reason": item.reason, "hex": item.data.hex()})
                    continue
                is_match = match is None and want is not None and want(item)
                if is_match:
                    # The reply we wait for is never "late", even if an
                    # earlier wait for the same sub ran out.
                    self.unanswered_subs.discard(item.sub)
                self._on_frame(item)
                if is_match:
                    match = item
            if match is not None:
                return match

    # -- send -----------------------------------------------------------------
    def transact(
        self,
        cmd: codec.Command,
        timeout: float,
        interruptible: bool = True,
        abort_if_signalled: bool = False,
    ) -> Optional[codec.Frame]:
        """Settle, then send ``cmd`` and wait for its reply.

        ``abort_if_signalled`` (first command of a channel change): a signal
        seen up to the moment of the write cancels it with ``NotSent``. The
        owed USB restore and ExitUART never pass it.
        """
        if self.in_flight is not None:
            raise RuntimeError("a command is already in flight: %s" % self.in_flight.name)
        if not self.hard_stop:
            try:
                self.pump(time.monotonic() + SETTLE_S)
            except OSError as exc:
                # A read error must not block the write (e.g. the USB restore
                # owed after an off): the write itself will fail if it must.
                self.log({"event": "settle_read_error", "before": cmd.name,
                          "error": "%s: %s" % (type(exc).__name__, exc)})
        if self.hard_stop:
            self.log({"event": "tx_suppressed", "name": cmd.name, "reason": "hard_stop"})
            raise HardStop(cmd.name)
        if abort_if_signalled and self.stop.signal:
            self.log({"event": "not_sent", "name": cmd.name, "reason": "signal",
                      "signal": self.stop.signal})
            raise NotSent(cmd.name)
        if cmd.mutating:
            interruptible = False
        self.in_flight = cmd
        try:
            if cmd.sub == 0x02:
                self.session_maybe_open = True
            if cmd.mutating:
                self.mutating_unanswered = cmd  # set before the write: it may half-fail
            frame = self.port.send_command(cmd)
            self.tx_frames += 1
            self.log(
                {
                    "event": "tx",
                    "name": cmd.name,
                    "sub": cmd.sub,
                    "tier": cmd.tier,
                    "mutating": cmd.mutating,
                    "channel": cmd.channel,
                    "hex": frame.hex(),
                }
            )
            reply = self.pump(
                time.monotonic() + timeout,
                interruptible=interruptible,
                want=lambda f: f.parent == codec.PARENT_SYSTEM and f.sub == cmd.sub,
            )
            if reply is not None and cmd.mutating:
                self.mutating_unanswered = None
            if reply is None:
                reason = "interrupted" if (interruptible and self.stop.signal) else "timeout"
                self.unanswered_subs.add(cmd.sub)
                self.log(
                    {
                        "event": "no_reply",
                        "name": cmd.name,
                        "reason": reason,
                        "timeout_s": timeout,
                        "outcome": "unknown_outcome",
                        "retried": False,
                        "signal": self.stop.signal,
                    }
                )
            return reply
        finally:
            self.in_flight = None

    def summary(self) -> Dict[str, object]:
        return {
            "tx_frames": self.tx_frames,
            "rx_frames": self.rx_frames,
            "rx_bytes": self.rx_bytes,
            "dropped_bytes": self.dropped_bytes,
            "device_data_frames": self.device_data_frames,
            "len_endianness_seen": dict(self.endianness),
            "max_gap_s": round(self.max_gap_s, 3),
            "hard_stop": self.hard_stop,
            "unparsed_tail_hex": self.parser.pending().hex(),
        }
