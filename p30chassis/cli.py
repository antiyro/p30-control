"""Command line for the P30 chassis controller client. See README.md."""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from typing import Dict, List, Optional, Tuple

from . import codec
from .controller import Controller, Evidence, HardStop, NotSent, StopFlag
from .paths import PathRefused, check_plain_file
from .policy import PolicyError, load_channel_list
from .port import TCP_PORT, SerialPort, TcpPort

EXIT_OK = 0
EXIT_INTERNAL = 1  # internal error, recorded as internal_error
EXIT_REFUSED = 2  # refused before anything was opened (usage, policy)
EXIT_UNKNOWN = 3  # no reply: outcome unknown, never assumed
EXIT_DEVICE_FAILURE = 4  # the box replied with a rejection or a failure result
EXIT_IO = 5  # the port could not be opened or used
EXIT_REFUSED_AFTER_OPEN = 6  # precheck refusal, or hard stop (bootloader/firmware state)
# Hard stop after a power-cycle off frame left the host: the USB restore was
# suppressed, so the channel may be OFF. Used for nothing else; wins over
# every other code.
EXIT_RESTORE_OWED = 7
EXIT_INTERRUPTED = 130

CHANNEL_MODES = ("channel-reboot", "channel-power-cycle", "channel-mode")
BOX_MODES = ("all-mode", "all-reboot", "boot-mode", "fan", "send")
HANDLED_SIGNALS = tuple(
    getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGQUIT") if hasattr(signal, name)
)
MAX_OFF_SECONDS = 30.0


class _Once(argparse.Action):
    """Store a value, but refuse the option if it is given twice."""

    def __call__(self, parser, namespace, values, option_string=None):
        seen = getattr(namespace, "_seen_options", None)
        if seen is None:
            seen = set()
            setattr(namespace, "_seen_options", seen)
        if self.dest in seen:
            parser.error("%s given more than once" % option_string)
        seen.add(self.dest)
        setattr(namespace, self.dest, values)


def _channel(text: str) -> int:
    try:
        value = int(text, 10)
    except ValueError:
        raise argparse.ArgumentTypeError("channel must be a decimal index 0..19")
    if not 0 <= value < codec.NUM_CHANNELS:
        raise argparse.ArgumentTypeError("channel index must be 0..19 (screen 01 = index 0)")
    return value


def _seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError("not a number of seconds")
    if not 0 < value <= 3600:
        raise argparse.ArgumentTypeError("seconds must be in (0, 3600]")
    return value


def _off_seconds(text: str) -> float:
    value = _seconds(text)
    if not 1 <= value <= MAX_OFF_SECONDS:
        raise argparse.ArgumentTypeError("--off-seconds must be in [1, %g]" % MAX_OFF_SECONDS)
    return value


def _host(text: str) -> Tuple[str, int]:
    host, sep, port = text.rpartition(":")
    if not sep:
        return text, TCP_PORT
    try:
        number = int(port, 10)
    except ValueError:
        raise argparse.ArgumentTypeError("--host must be HOST or HOST:PORT")
    if not host or not 0 < number < 65536:
        raise argparse.ArgumentTypeError("--host must be HOST or HOST:PORT")
    return host, number


def _sub(text: str) -> int:
    name = codec.SUB_BY_NAME.get(text.lower())
    if name is not None:
        return name
    try:
        value = int(text, 0)
    except ValueError:
        raise argparse.ArgumentTypeError("--sub must be a number (0x0A, 10) or a name (%s)"
                                         % ", ".join(spec.name for spec in codec.SPECS.values()))
    if not 0 <= value <= 0xFF:
        raise argparse.ArgumentTypeError("--sub must be 0..255")
    return value


def _hex(text: str) -> bytes:
    cleaned = "".join(text.replace(":", " ").replace("-", " ").split())
    if cleaned.lower().startswith("0x"):
        cleaned = cleaned[2:]
    try:
        return bytes.fromhex(cleaned)
    except ValueError:
        raise argparse.ArgumentTypeError("--data must be hex bytes, e.g. 01 or '00 0a ff'")


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    common.add_argument("--device", action=_Once, metavar="PATH",
                        help="serial device path, /dev/cu.* on mac, /dev/ttyUSB0 on linux")
    common.add_argument("--host", action=_Once, type=_host, metavar="HOST[:PORT]",
                        help="talk to the box over tcp instead (port %d by default)" % TCP_PORT)
    common.add_argument("--evidence", action=_Once, metavar="PATH",
                        help="JSON-lines evidence file (appended; required unless --dry-run)")
    common.add_argument("--dry-run", action="store_true",
                        help="print the exact bytes that would be sent; open no device, write no file")
    common.add_argument("--reply-timeout", action=_Once, type=_seconds, default=2.0, metavar="S")
    common.add_argument("--watchdog", action=_Once, type=_seconds, default=5.0, metavar="S",
                        help="silence that is reported as a watchdog gap (vendor: 5 s)")

    parser = argparse.ArgumentParser(
        prog="p30ctl",
        description="p30 chassis controller client. use it at your own risk.",
        allow_abbrev=False,
    )
    sub = parser.add_subparsers(dest="mode", metavar="MODE")
    sub.required = True

    p = sub.add_parser("listen", parents=[common], allow_abbrev=False,
                       help="open the port and only read; send nothing")
    p.add_argument("--seconds", action=_Once, type=_seconds, default=10.0, metavar="S")

    p = sub.add_parser("read", parents=[common], allow_abbrev=False,
                       help="open a session, ReadSys, listen for DeviceData, close")
    p.add_argument("--seconds", action=_Once, type=_seconds, default=5.0, metavar="S")

    modes = sorted(codec.MODES)
    for name, helptext in (
        ("channel-reboot", "SetOneCHReboot on one channel"),
        ("channel-power-cycle", "SetOneCHMode off, wait, then SetOneCHMode usb, on one channel"),
        ("channel-mode", "SetOneCHMode: set one channel to off, usb or otg"),
        ("all-mode", "SetAllCHMode: set every channel to off, usb or otg"),
        ("all-reboot", "SetAllCHReboot: reboot every channel"),
        ("boot-mode", "SetCHMode: mode the channels start in at power on"),
        ("fan", "SetFANMode: fan speed"),
        ("send", "send any sub-command with any data"),
    ):
        p = sub.add_parser(name, parents=[common], allow_abbrev=False, help=helptext)
        if name in CHANNEL_MODES:
            p.add_argument("--channel", action=_Once, type=_channel, required=True, metavar="N",
                           help="channel index 0..19 (screen 01 = index 0)")
            p.add_argument("--confirm-channel", action=_Once, type=_channel, metavar="N",
                           help="optional: must repeat the same index as --channel")
            p.add_argument("--allowed-channels", action=_Once, metavar="PATH",
                           help="optional JSON file: only the channels listed there may be touched")
            p.add_argument("--protected-channels", action=_Once, metavar="PATH",
                           help="optional JSON file: channels that must never be touched")
        if name in ("channel-mode", "all-mode"):
            p.add_argument("--mode", dest="mode_name", action=_Once, choices=modes, required=True)
        elif name == "boot-mode":
            p.add_argument("--mode", dest="mode_name", action=_Once,
                           choices=sorted(codec.BOOT_MODES), required=True)
        elif name == "fan":
            p.add_argument("--speed", action=_Once, type=int, choices=codec.FAN_SPEEDS, required=True)
        elif name == "send":
            p.add_argument("--sub", action=_Once, type=_sub, required=True, metavar="SUB",
                           help="sub-command: 0x0A, 10 or a name like SetDCDC")
            p.add_argument("--data", action=_Once, type=_hex, default=b"", metavar="HEX",
                           help="data bytes after the sub-command, in hex")
        elif name == "channel-power-cycle":
            p.add_argument("--off-seconds", action=_Once, type=_off_seconds, required=True,
                           metavar="S", help="time the channel stays off, 1..30 s")
        p.add_argument("--listen-after", action=_Once, type=_seconds, default=3.0, metavar="S",
                       help="read DeviceData for S seconds after the last reply")
    return parser


def _command(args) -> codec.Command:
    """The one command a mode sends (power-cycle: its off step)."""
    if args.mode == "channel-reboot":
        return codec.set_one_ch_reboot(args.channel)
    if args.mode == "channel-power-cycle":
        return codec.set_one_ch_mode(args.channel, "off")
    if args.mode == "channel-mode":
        return codec.set_one_ch_mode(args.channel, args.mode_name)
    if args.mode == "all-mode":
        return codec.set_all_ch_mode(args.mode_name)
    if args.mode == "all-reboot":
        return codec.set_all_ch_reboot()
    if args.mode == "boot-mode":
        return codec.set_boot_mode(args.mode_name)
    if args.mode == "fan":
        return codec.set_fan(args.speed)
    if args.mode == "send":
        return codec.raw(args.sub, args.data)
    raise ValueError(args.mode)


def _open_command(args) -> codec.Command:
    return codec.into_net() if args.host else codec.run_uart()


def _plan(args) -> List[codec.Command]:
    if args.mode == "listen":
        return []
    plan = [_open_command(args), codec.read_sys()]
    if args.mode != "read":
        plan.append(_command(args))
    if args.mode == "channel-power-cycle":
        plan.append(codec.set_one_ch_mode(args.channel, "usb"))
    if not args.host:
        plan.append(codec.exit_uart())
    return plan


def _refuse(log, reason: str, **extra) -> int:
    event: Dict[str, object] = {"event": "refused", "reason": reason, "opened": False}
    event.update(extra)
    log(event)
    return EXIT_REFUSED


def _check_device_path(device: str) -> Optional[str]:
    # The call-in node /dev/tty.* waits for carrier and is the wrong node for
    # this use: refuse it by name, before any system call touches it.
    if device.startswith("/dev/tty."):
        return "callin_device_refused_use_cu"
    if os.path.realpath(device).startswith("/dev/tty."):
        return "callin_device_refused_use_cu"
    return None


def _validate(args, log) -> Optional[int]:
    """Every refusal that does not need the box happens here, before any open."""
    if args.device and args.host:
        return _refuse(log, "device_and_host")
    if not args.dry_run:
        if not args.device and not args.host:
            return _refuse(log, "device_required")
        if args.device:
            reason = _check_device_path(args.device)
            if reason:
                return _refuse(log, reason)
        if not args.evidence:
            return _refuse(log, "evidence_required")
    if args.mode in CHANNEL_MODES:
        if args.confirm_channel is not None and args.confirm_channel != args.channel:
            return _refuse(log, "confirm_channel_mismatch",
                           channel=args.channel, confirm_channel=args.confirm_channel)
        if args.allowed_channels is not None:
            try:
                allowed = load_channel_list(args.allowed_channels, "allowed")
            except PolicyError as exc:
                return _refuse(log, "allowed_channels_invalid", detail=str(exc))
            if args.channel not in allowed:
                return _refuse(log, "channel_not_allowed", channel=args.channel)
        if args.protected_channels is not None:
            try:
                protected = load_channel_list(args.protected_channels, "protected")
            except PolicyError as exc:
                return _refuse(log, "protected_channels_invalid", detail=str(exc))
            if args.channel in protected:
                return _refuse(log, "channel_protected", channel=args.channel,
                               note=protected[args.channel])
    return None


def _session_open(ctl: Controller, args) -> Optional[int]:
    reply = ctl.transact(_open_command(args), args.reply_timeout)
    if reply is None:
        return EXIT_UNKNOWN
    rc = codec.decode(reply).get("response_code")
    # 6 / 7: "switched to uart / net", what the box may answer to RunUART / IntoNET.
    accepted = (0, 7) if args.host else (0, 6)
    if rc not in accepted:
        ctl.log({"event": "session_not_opened", "response_code": rc})
        return EXIT_DEVICE_FAILURE
    return None


def _read_sys(ctl: Controller, args) -> Tuple[Optional[Dict[str, object]], Optional[int]]:
    reply = ctl.transact(codec.read_sys(), args.reply_timeout)
    if reply is None:
        return None, EXIT_UNKNOWN
    decoded = codec.decode(reply)
    if decoded.get("response_code") != 0 or not decoded.get("complete"):
        return decoded, EXIT_DEVICE_FAILURE
    return decoded, None


def _outcome(cmd: codec.Command, reply) -> Tuple[str, int]:
    if reply is None:
        return "unknown_outcome", EXIT_UNKNOWN
    decoded = codec.decode(reply)
    if decoded.get("response_code") != 0:
        return "device_rejected", EXIT_DEVICE_FAILURE
    if cmd.sub not in (0x0E, 0x10):
        return "done", EXIT_OK  # no result byte is documented for the others
    result = decoded.get("result_code")
    if result is None:
        return "unknown_outcome", EXIT_UNKNOWN
    if result == 0:
        return "done", EXIT_OK
    if cmd.sub == 0x0E and result == 2:
        return "already_in_mode", EXIT_OK
    return "device_reported_failure", EXIT_DEVICE_FAILURE


def _log_outcome(ctl: Controller, cmd: codec.Command, reply, step: str) -> Tuple[int, str]:
    outcome, code = _outcome(cmd, reply)
    ctl.log({
        "event": "command_outcome",
        "step": step,
        "name": cmd.name,
        "channel": cmd.channel,
        "outcome": outcome,
        "decoded": None if reply is None else codec.decode(reply),
    })
    return code, outcome


def _restore_owed(ctl: Controller, channel: int, off_outcome: str) -> None:
    ctl.restore_owed = {"channel": channel, "off_outcome": off_outcome}
    ctl.log({"event": "usb_restore_suppressed", "reason": "hard_stop", "channel": channel,
             "off_outcome": off_outcome})


def _precheck(ctl: Controller, args, sysinfo: Dict[str, object]) -> Optional[int]:
    """Refuse unless the channel's pre-command state is known and expected."""
    state = sysinfo["channels"][args.channel]
    ctl.log({"event": "channel_precheck", "channel": args.channel, "state": state})
    reason = None
    # Until the real box is mapped, only the values the static analysis
    # documents are trusted: presence nibble 0/1, mode 0/1/2.
    if state["present_nibble"] not in (0, 1) or state["mode"] not in codec.MODE_NAMES:
        reason = "unexpected_channel_state"
    elif state["present_nibble"] != 1:
        reason = "no_board_on_channel"
    elif args.mode == "channel-reboot" and state["mode"] == 0:
        reason = "channel_shut_down"
    elif args.mode == "channel-power-cycle" and state["mode"] != codec.MODES["usb"]:
        reason = "channel_not_in_usb_mode"
    if reason:
        ctl.log({"event": "refused", "reason": reason, "opened": True})
        return EXIT_REFUSED_AFTER_OPEN
    return None


def _worst(codes: List[int]) -> int:
    for code in (EXIT_UNKNOWN, EXIT_DEVICE_FAILURE):
        if code in codes:
            return code
    return EXIT_OK


def _run_single(ctl: Controller, args) -> int:
    cmd = _command(args)
    # Mutating: cancelled by a signal before the write, waits through signals after.
    reply = ctl.transact(cmd, args.reply_timeout, abort_if_signalled=cmd.mutating)
    code, _ = _log_outcome(ctl, cmd, reply, args.mode)
    if not ctl.stop.signal:
        ctl.pump(time.monotonic() + args.listen_after)
    return code


def _run_power_cycle(ctl: Controller, args) -> int:
    """off, wait, USB. Once the off frame has left the host, USB is always sent
    exactly once (after the wait, or at once on a signal or an error), unless
    the box shows a bootloader/firmware state (hard stop)."""
    off = codec.set_one_ch_mode(args.channel, "off")
    usb = codec.set_one_ch_mode(args.channel, "usb")
    codes: List[int] = []
    error: Optional[BaseException] = None
    off_outcome = "unknown_outcome"
    # From here on the off frame may leave the host: USB restore is owed.
    try:
        reply = ctl.transact(off, args.reply_timeout, abort_if_signalled=True)
        code, off_outcome = _log_outcome(ctl, off, reply, "off")
        codes.append(code)
        if not ctl.stop.signal and not ctl.hard_stop:
            ctl.log({"event": "off_wait", "seconds": args.off_seconds})
            ctl.pump(time.monotonic() + args.off_seconds)
    except (HardStop, NotSent):
        raise  # NotSent: the off never left the host, no restore is owed
    except Exception as exc:  # noqa: BLE001 - the restore below must still run
        error = exc
        ctl.log({"event": "port_error", "step": "off", "error": "%s: %s" % (type(exc).__name__, exc)})
        if ctl.mutating_unanswered is off:
            codes.append(_log_outcome(ctl, off, None, "off")[0])
    if ctl.hard_stop:
        _restore_owed(ctl, args.channel, off_outcome)
        return EXIT_RESTORE_OWED
    try:
        reply = ctl.transact(usb, args.reply_timeout)
        codes.append(_log_outcome(ctl, usb, reply, "usb_restore")[0])
    except HardStop:
        _restore_owed(ctl, args.channel, off_outcome)
        raise
    except Exception as exc:  # noqa: BLE001
        ctl.log({"event": "port_error", "step": "usb_restore",
                 "error": "%s: %s" % (type(exc).__name__, exc)})
        codes.append(_log_outcome(ctl, usb, None, "usb_restore")[0])
        error = error or exc
    if error is None and not ctl.stop.signal:
        ctl.pump(time.monotonic() + args.listen_after)
    return _worst(codes)


def _run_session(ctl: Controller, args) -> int:
    failure = _session_open(ctl, args)
    if failure is not None:
        return failure
    sysinfo, failure = _read_sys(ctl, args)
    if failure is not None:
        return failure
    if args.mode == "read":
        if not ctl.stop.signal:
            ctl.pump(time.monotonic() + args.seconds)
        return EXIT_OK
    if args.mode in ("channel-reboot", "channel-power-cycle"):
        refused = _precheck(ctl, args, sysinfo)
        if refused is not None:
            return refused
    if ctl.stop.signal:
        return EXIT_INTERRUPTED
    if args.mode == "channel-power-cycle":
        return _run_power_cycle(ctl, args)
    return _run_single(ctl, args)


def _session_error(ctl: Controller, exc: Exception) -> int:
    """An I/O (or internal) error mid-session: record it, never guess."""
    io_error = isinstance(exc, OSError)
    ctl.log({"event": "port_error" if io_error else "internal_error",
             "error": "%s: %s" % (type(exc).__name__, exc)})
    pending = ctl.mutating_unanswered
    if pending is not None:
        ctl.log({"event": "command_outcome", "step": "error", "name": pending.name,
                 "channel": pending.channel, "outcome": "unknown_outcome", "decoded": None})
        return EXIT_UNKNOWN
    return EXIT_IO if io_error else EXIT_INTERNAL


def _alert(stderr, owed: Dict[str, object]) -> None:
    line = ("P30 HARD STOP: controller in bootloader/firmware state; channel %d may be OFF "
            "(USB restore suppressed, off outcome: %s) - escalate, do not retry.\n"
            % (owed["channel"], owed["off_outcome"]))
    try:
        stderr.write(line)
        stderr.flush()
    except (OSError, ValueError):
        pass  # the evidence file already holds restore_owed


def _close_session(ctl: Controller, args) -> None:
    if not ctl.session_maybe_open:
        return
    if ctl.hard_stop:
        # A box in its bootloader/firmware path gets nothing more, not even
        # ExitUART: what 0x03 means to it there is unknown.
        ctl.log({"event": "exit_uart_suppressed", "reason": "hard_stop"})
        return
    # Otherwise always sent once RunUART left the host, even if its reply
    # never came: ExitUART only closes a session. Bounded by the timeout.
    try:
        reply = ctl.transact(codec.exit_uart(), args.reply_timeout, interruptible=False)
    except HardStop:
        ctl.log({"event": "exit_uart_suppressed", "reason": "hard_stop"})
        return
    ctl.session_maybe_open = False
    ctl.log({"event": "session_closed", "exit_uart_reply": reply is not None})


def main(argv: Optional[List[str]] = None, stdout=None, stderr=None) -> int:
    stdout = stdout or sys.stdout
    stderr = stderr or sys.stderr
    args = build_parser().parse_args(argv)
    # A dry run opens nothing, not even the evidence file: it prints to stdout.
    if not args.dry_run and args.evidence:
        try:
            evidence = check_plain_file(args.evidence, "evidence", must_exist=False)
            if args.device and evidence == os.path.realpath(args.device):
                raise PathRefused("evidence path is the device path")
            log = Evidence(stdout, evidence)
        except (PathRefused, OSError) as exc:
            log = Evidence(stdout, None)
            _refuse(log, "evidence_path_refused", detail=str(exc))
            return EXIT_REFUSED
    else:
        log = Evidence(stdout, None)
    try:
        return _main(args, log, stderr)
    finally:
        log.close()


def _main(args, log, stderr) -> int:
    log({"event": "start", "mode": args.mode, "dry_run": args.dry_run, "device": args.device,
         "host": None if not args.host else "%s:%d" % args.host,
         "channel": getattr(args, "channel", None), "off_seconds": getattr(args, "off_seconds", None)})
    refused = _validate(args, log)
    if refused is not None:
        return refused
    plan = _plan(args)
    if args.dry_run:
        for step, cmd in enumerate(plan):
            log({"event": "dry_run_tx", "step": step, "name": cmd.name, "mutating": cmd.mutating,
                 "channel": cmd.channel, "hex": codec.check_transmittable(cmd).hex()})
        log({"event": "result", "outcome": "dry_run", "opened": False, "tx_planned": len(plan)})
        return EXIT_OK

    stop = StopFlag()
    previous = {}
    for signum in HANDLED_SIGNALS:
        previous[signum] = signal.signal(signum, lambda n, _f: stop.set(signal.Signals(n).name))
    if hasattr(signal, "SIGPIPE"):
        previous[signal.SIGPIPE] = signal.signal(signal.SIGPIPE, signal.SIG_IGN)
    port = TcpPort(args.host[0], args.host[1], log) if args.host else SerialPort(args.device, log)
    ctl = Controller(port, log, stop, watchdog_s=args.watchdog)
    try:
        try:
            port.open()
        except OSError as exc:
            log({"event": "result", "mode": args.mode, "outcome": "port_error", "error": str(exc),
                 "exit_code": EXIT_IO})
            return EXIT_IO
        ctl.start_clock()
        try:
            try:
                if args.mode == "listen":
                    ctl.pump(time.monotonic() + args.seconds)
                    code = EXIT_OK
                else:
                    code = _run_session(ctl, args)
            except HardStop:
                code = EXIT_REFUSED_AFTER_OPEN
            except NotSent:
                code = EXIT_INTERRUPTED
            except Exception as exc:  # noqa: BLE001 - always end with evidence
                code = _session_error(ctl, exc)
        finally:
            try:
                _close_session(ctl, args)
            except OSError as exc:
                log({"event": "session_close_error", "error": str(exc)})
            port.close()
        # Precedence: a channel possibly left OFF (7) over everything, then
        # hard stop (6), then interruption of an otherwise clean run (130).
        if ctl.restore_owed is not None:
            code = EXIT_RESTORE_OWED
        elif ctl.hard_stop:
            code = EXIT_REFUSED_AFTER_OPEN
        elif stop.signal and code == EXIT_OK:
            code = EXIT_INTERRUPTED
        log({"event": "result", "mode": args.mode, "exit_code": code, "signal": stop.signal,
             "restore_owed": ctl.restore_owed, "summary": ctl.summary()})
        if ctl.restore_owed is not None:
            _alert(stderr, ctl.restore_owed)
        return code
    finally:
        port.close()
        for signum, handler in previous.items():
            signal.signal(signum, handler)
