"""End-to-end tests of p30ctl.py against the pty simulator (p30sim.py).

Hermetic: every run opens only the slave side of a pty the test just created,
or a path in a fresh temporary directory that does not exist. No real serial
device is ever named, opened or probed.
"""

import io
import json
import os
import signal
import stat
import subprocess
import sys
import tempfile
import termios
import time
import types
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from p30chassis import cli, codec, port as port_mod  # noqa: E402
import p30sim  # noqa: E402

P30CTL = os.path.join(HERE, "p30ctl.py")
FAST = ["--reply-timeout", "1.0"]
OFF, USB = 0, 1


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.evidence = os.path.join(self.tmp.name, "evidence.jsonl")
        self.protected = self.policy("protected", [5])
        self.allowed = self.policy("allowed", [2, 3, 4, 5, 6])
        self.allowed_devices = set()

    def policy(self, kind, channels, numbering="index0", raw=None):
        path = os.path.join(self.tmp.name, "%s-%d.json" % (kind, len(os.listdir(self.tmp.name))))
        doc = {"schema": "p30-%s-channels/v1" % kind, kind: channels}
        if numbering:
            doc["numbering"] = numbering
        with open(path, "w") as fh:
            fh.write(raw if raw is not None else json.dumps(doc))
        return path

    def _guard(self, args):
        # Safety net for the test suite itself: --device may only name the
        # simulator's own pty or a path inside this test's temp directory.
        if "--device" in args:
            dev = args[args.index("--device") + 1]
            ok = dev in self.allowed_devices or dev.startswith(self.tmp.name + os.sep)
            assert ok, "test tried to use a device outside the simulator: %s" % dev
        if "--host" in args:
            host = args[args.index("--host") + 1]
            assert host.startswith("127.0.0.1:"), "test tried to reach a real host: %s" % host

    def run_cli(self, args, timeout=30):
        self._guard(args)
        proc = subprocess.run([sys.executable, "-B", P30CTL] + args, capture_output=True,
                              text=True, timeout=timeout)
        return proc.returncode, self.events(proc.stdout), proc.stderr

    def popen_cli(self, args):
        self._guard(args)
        return subprocess.Popen([sys.executable, "-B", P30CTL] + args, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True)

    def sim_args(self, sim, mode, *extra):
        self.allowed_devices.add(sim.path)
        return [mode, "--device", sim.path, "--evidence", self.evidence] + FAST + list(extra)

    def channel_args(self, sim, mode, channel, *extra, confirm=None, allowed=None, protected=None):
        args = self.sim_args(sim, mode, "--channel", str(channel),
                             "--confirm-channel", str(channel if confirm is None else confirm),
                             "--allowed-channels", allowed or self.allowed,
                             "--protected-channels", protected or self.protected,
                             "--listen-after", "0.3", *extra)
        if mode == "channel-power-cycle" and "--off-seconds" not in extra:
            args += ["--off-seconds", "1"]
        if mode == "channel-mode" and "--mode" not in extra:
            args += ["--mode", "usb"]
        return args

    @staticmethod
    def events(text):
        return [json.loads(line) for line in text.splitlines() if line.strip()]

    def evidence_events(self):
        if not os.path.exists(self.evidence):
            return []
        with open(self.evidence) as fh:
            return self.events(fh.read())

    @staticmethod
    def of(events, name):
        return [e for e in events if e.get("event") == name]

    @staticmethod
    def wait_for(predicate, seconds=10):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            time.sleep(0.02)
        return predicate()


class ListenTest(Base):
    def test_listen_sends_nothing(self):
        with p30sim.BoxSim(stream_without_session=True, interval=0.1) as sim:
            code, events, err = self.run_cli(self.sim_args(sim, "listen", "--seconds", "1"))
            time.sleep(0.2)
            self.assertEqual(sim.bytes_received(), b"", "listen mode must transmit nothing")
        self.assertEqual(code, 0, err)
        self.assertEqual(self.of(events, "tx"), [])
        rx = self.of(events, "rx")
        self.assertGreaterEqual(len(rx), 5)
        self.assertEqual({e["decoded"]["type"] for e in rx}, {"DeviceData"})
        result = self.of(events, "result")[-1]
        self.assertEqual(result["summary"]["tx_frames"], 0)
        self.assertEqual(result["summary"]["len_endianness_seen"], {"be": len(rx)})
        self.assertEqual(self.evidence_events(), events)  # same lines as stdout

    def test_listen_with_echo_on_initial_termios_sends_nothing(self):
        # The pty starts cooked (ECHO on), like a fresh tty. The box streams as
        # soon as the client has switched it to raw; nothing may come back.
        with p30sim.BoxSim(cooked=True, stream_without_session=True, stream_after_raw=True,
                           interval=0.05) as sim:
            code, events, err = self.run_cli(self.sim_args(sim, "listen", "--seconds", "1"))
            time.sleep(0.2)
            self.assertEqual(sim.bytes_received(), b"")
        self.assertEqual(code, 0, err)
        initial = self.of(events, "port_initial_termios")[0]
        self.assertTrue(initial["echo"])
        self.assertTrue(initial["icanon"])
        conf = self.of(events, "port_configured")[0]
        self.assertEqual((conf["echo"], conf["icanon"], conf["opost"]), (False, False, False))
        self.assertGreaterEqual(len(self.of(events, "rx")), 5)

    def test_listen_silent_box_reports_watchdog_gap(self):
        with p30sim.BoxSim(silent=True) as sim:
            code, events, _ = self.run_cli(self.sim_args(sim, "listen", "--seconds", "1",
                                                         "--watchdog", "0.3"))
            self.assertEqual(sim.bytes_received(), b"")
        self.assertEqual(code, 0)
        self.assertEqual(len(self.of(events, "watchdog_gap")), 1)
        self.assertGreaterEqual(self.of(events, "result")[-1]["summary"]["max_gap_s"], 0.9)

    def test_listen_hard_stop_exits_6(self):
        with p30sim.BoxSim(stream_without_session=True, stream_firmware_frame=True,
                           interval=0.1) as sim:
            code, events, _ = self.run_cli(self.sim_args(sim, "listen", "--seconds", "0.5"))
            self.assertEqual(sim.bytes_received(), b"")
        self.assertEqual(code, cli.EXIT_REFUSED_AFTER_OPEN)
        self.assertTrue(self.of(events, "hard_stop"))

    def test_port_open_sequence_is_recorded(self):
        with p30sim.BoxSim() as sim:
            code, events, _ = self.run_cli(self.sim_args(sim, "listen", "--seconds", "0.2"))
        self.assertEqual(code, 0)
        steps = [e["step"] for e in self.of(events, "port_ioctl")]
        self.assertEqual(steps, ["deassert_dtr_rts_early", "exclusive", "deassert_dtr_rts_after_config"])
        exclusive = [e for e in self.of(events, "port_ioctl") if e["step"] == "exclusive"][0]
        self.assertTrue(exclusive["ok"])
        conf = self.of(events, "port_configured")[0]
        self.assertEqual((conf["baud_ok"], conf["cs8"], conf["parity"], conf["hupcl"]),
                         (True, True, False, False))
        self.assertEqual(len(self.of(events, "port_closed")), 1)


class PortOrderTest(unittest.TestCase):
    """Deterministic: raw mode and the flush come right after open()."""

    def test_raw_and_flush_before_any_other_step(self):
        calls = []
        names = {getattr(termios, n): n for n in ("TIOCMBIC", "TIOCEXCL", "TIOCMGET", "TIOCNXCL")
                 if hasattr(termios, n)}
        cooked = [termios.ICRNL | termios.IXON, termios.OPOST,
                  termios.CS7 | termios.HUPCL | termios.PARENB | getattr(termios, "CRTSCTS", 0),
                  termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN,
                  termios.B9600, termios.B9600, [0] * 32]
        state = {"attrs": cooked}

        def tcsetattr(fd, when, attrs):
            calls.append(("tcsetattr", when))
            state["set"] = attrs
            state["attrs"] = attrs

        fake_termios = types.SimpleNamespace(**{k: getattr(termios, k) for k in dir(termios) if k.isupper()})
        fake_termios.error = termios.error
        fake_termios.tcgetattr = lambda fd: calls.append(("tcgetattr",)) or list(state["attrs"])
        fake_termios.tcsetattr = tcsetattr
        fake_termios.tcflush = lambda fd, q: calls.append(("tcflush", q))
        fake_os = types.SimpleNamespace(
            O_RDWR=os.O_RDWR, O_NOCTTY=os.O_NOCTTY, O_NONBLOCK=os.O_NONBLOCK,
            open=lambda path, flags: calls.append(("open", flags)) or 99,
            fstat=lambda fd: types.SimpleNamespace(st_mode=stat.S_IFCHR | 0o600),
            close=lambda fd: calls.append(("close",)),
            write=mock.Mock(side_effect=AssertionError("write during open")),
        )
        fake_fcntl = types.SimpleNamespace(
            ioctl=lambda fd, req, *a: calls.append(("ioctl", names.get(req, req))) or b"\0\0\0\0")
        with mock.patch.object(port_mod, "termios", fake_termios), \
                mock.patch.object(port_mod, "os", fake_os), \
                mock.patch.object(port_mod, "fcntl", fake_fcntl):
            events = []
            sp = port_mod.SerialPort("/fake/never-opened", events.append)
            sp.open()
            sp.close()
        self.assertEqual(calls[0], ("open", os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
        self.assertEqual(calls[1:4], [("tcgetattr",), ("tcsetattr", termios.TCSANOW),
                                      ("tcflush", termios.TCIOFLUSH)])
        later = calls[4:]
        self.assertEqual(later[0], ("ioctl", "TIOCMBIC"))
        self.assertIn(("ioctl", "TIOCEXCL"), later)
        self.assertEqual(events[0]["event"], "port_ioctl")  # nothing logged before raw+flush
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = state["set"]
        self.assertEqual((iflag, oflag, lflag), (0, 0, 0))
        self.assertEqual(cflag & termios.CSIZE, termios.CS8)
        for bit in (termios.HUPCL, termios.PARENB, termios.CSTOPB, getattr(termios, "CRTSCTS", 0)):
            self.assertFalse(cflag & bit)
        self.assertTrue(cflag & termios.CLOCAL and cflag & termios.CREAD)
        self.assertEqual((ispeed, ospeed), (termios.B115200, termios.B115200))
        self.assertEqual((cc[termios.VMIN], cc[termios.VTIME]), (0, 0))
        initial = [e for e in events if e["event"] == "port_initial_termios"][0]
        self.assertEqual((initial["echo"], initial["icanon"], initial["ixon"], initial["hupcl"]),
                         (True, True, True, True))


class ReadTest(Base):
    def test_read_big_endian(self):
        with p30sim.BoxSim(interval=0.1) as sim:
            code, events, err = self.run_cli(self.sim_args(sim, "read", "--seconds", "0.6"))
            subs = sim.subs_received()
        self.assertEqual(code, 0, err)
        self.assertEqual(subs, [0x02, 0x07, 0x03])
        self.assertEqual([e["hex"] for e in self.of(events, "tx")],
                         ["dcac000101024b24", "dcac00010107ee74", "dcac000101036a34"])
        sysinfo = [e for e in self.of(events, "rx") if e["decoded"]["type"] == "ReadSys_reply"][0]
        self.assertEqual(sysinfo["len_endianness"], "be")
        self.assertEqual(sysinfo["decoded"]["name"], "P30-SIM")
        self.assertGreaterEqual(self.of(events, "result")[-1]["summary"]["device_data_frames"], 3)

    def test_read_little_endian_with_garbage_and_bad_crc(self):
        with p30sim.BoxSim(endian="le", garbage_before_reply=b"\x00\x55\xdc\x01",
                           bad_crc_before_reply=True, interval=0.1) as sim:
            code, events, err = self.run_cli(self.sim_args(sim, "read", "--seconds", "0.3"))
        self.assertEqual(code, 0, err)
        rx = self.of(events, "rx")
        self.assertTrue(all(e["len_endianness"] == "le" for e in rx))
        self.assertIn("ReadSys_reply", [e["decoded"]["type"] for e in rx])
        self.assertTrue(self.of(events, "rx_dropped"))
        self.assertTrue(self.of(events, "session_closed")[0]["exit_uart_reply"])

    def test_read_silent_box_is_unknown_and_still_closes(self):
        with p30sim.BoxSim(silent=True) as sim:
            code, events, _ = self.run_cli(self.sim_args(sim, "read"))
            subs = sim.subs_received()
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(subs, [0x02, 0x03])  # RunUART once, then ExitUART
        self.assertTrue(all(e["outcome"] == "unknown_outcome" and e["retried"] is False
                            for e in self.of(events, "no_reply")))

    def test_read_hard_stop_sends_nothing_more(self):
        for kwargs, expected in (({"firmware_mode_after_sub": 0x02}, [0x02]),
                                 ({"firmware_mode_after_sub": 0x07}, [0x02, 0x07]),
                                 ({"rc_overrides": {0x02: 4}}, [0x02]),
                                 ({"rc_overrides": {0x07: 9}}, [0x02, 0x07])):
            with p30sim.BoxSim(interval=0.1, **kwargs) as sim:
                code, events, _ = self.run_cli(self.sim_args(sim, "read", "--seconds", "0.3"))
                time.sleep(0.1)
                subs = sim.subs_received()
            self.assertEqual(code, cli.EXIT_REFUSED_AFTER_OPEN, kwargs)
            self.assertEqual(subs, expected, kwargs)
            self.assertEqual(self.of(events, "exit_uart_suppressed")[0]["reason"], "hard_stop")


class ChannelTest(Base):
    def test_reboot_happy_path(self):
        with p30sim.BoxSim(interval=0.1) as sim:
            code, events, err = self.run_cli(self.channel_args(sim, "channel-reboot", 4))
            requests = list(sim.requests)
        self.assertEqual(code, 0, err)
        self.assertEqual([(s, d) for _, s, d in requests],
                         [(0x02, b""), (0x07, b""), (0x10, b"\x04"), (0x03, b"")])
        outcome = self.of(events, "command_outcome")[0]
        self.assertEqual((outcome["outcome"], outcome["decoded"]["result"]), ("done", "rebooted"))
        states = [e["decoded"]["channels"][4]["state_name"] for e in self.of(events, "rx")
                  if e["decoded"]["type"] == "DeviceData"]
        self.assertIn("shutting_down", states)

    def test_channel_mode(self):
        with p30sim.BoxSim(interval=0.1) as sim:
            code, events, err = self.run_cli(self.channel_args(sim, "channel-mode", 4, "--mode", "otg"))
            requests = list(sim.requests)
            mode = sim.channels[4]["mode"]
        self.assertEqual(code, 0, err)
        self.assertEqual([(s, d) for _, s, d in requests],
                         [(0x02, b""), (0x07, b""), (0x0E, b"\x04\x02"), (0x03, b"")])
        self.assertEqual(mode, 2)
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "done")

    def test_channel_mode_results(self):
        with p30sim.BoxSim() as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-mode", 4, "--mode", "usb"))
        self.assertEqual((code, self.of(events, "command_outcome")[0]["outcome"]), (0, "already_in_mode"))
        with p30sim.BoxSim() as sim:  # odd channels are empty in the simulator
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-mode", 3, "--mode", "otg"))
        self.assertEqual(code, cli.EXIT_DEVICE_FAILURE)
        self.assertEqual(self.of(events, "command_outcome")[0]["decoded"]["result"], "no_board")

    def test_policy_files_and_confirm_are_optional(self):
        with p30sim.BoxSim() as sim:
            code, _, err = self.run_cli(self.sim_args(sim, "channel-reboot", "--channel", "4",
                                                      "--listen-after", "0.1"))
            subs = sim.subs_received()
        self.assertEqual(code, 0, err)
        self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03])

    def test_refusals_before_open(self):
        empty_allowed = self.policy("allowed", [])
        dup = self.policy("allowed", None, raw='{"schema": "p30-allowed-channels/v1", "numbering":'
                                               ' "index0", "allowed": [], "allowed": [4]}')
        cases = [
            (dict(channel=7, protected=self.policy("protected", [])), "channel_not_allowed"),
            (dict(channel=8), "channel_not_allowed"),
            (dict(channel=4, allowed=empty_allowed), "channel_not_allowed"),
            (dict(channel=5), "channel_protected"),  # allowed and protected: refused
            (dict(channel=4, allowed=dup), "allowed_channels_invalid"),
            (dict(channel=4, allowed=self.policy("allowed", [4], numbering=None)),
             "allowed_channels_invalid"),
            (dict(channel=4, protected=self.policy("protected", [], numbering="screen1")),
             "protected_channels_invalid"),
            (dict(channel=4, protected=os.path.join(self.tmp.name, "missing.json")),
             "protected_channels_invalid"),
            (dict(channel=4, confirm=6), "confirm_channel_mismatch"),
        ]
        with p30sim.BoxSim() as sim:
            for mode in cli.CHANNEL_MODES:
                for kwargs, reason in cases:
                    kwargs = dict(kwargs)
                    channel = kwargs.pop("channel")
                    code, events, _ = self.run_cli(self.channel_args(sim, mode, channel, **kwargs))
                    self.assertEqual(code, cli.EXIT_REFUSED, (mode, reason))
                    self.assertEqual(self.of(events, "refused")[0]["reason"], reason)
                    self.assertEqual(self.of(events, "port_opened"), [])
            time.sleep(0.1)
            self.assertEqual(sim.bytes_received(), b"")

    def test_argument_refusals(self):
        with p30sim.BoxSim() as sim:
            args = self.channel_args(sim, "channel-reboot", 4)
            i = args.index("--channel")
            code, _, err = self.run_cli(args[:i] + args[i + 2:])
            self.assertEqual(code, 2)
            self.assertIn("--channel", err)
            for bad in (["--channel", "6"], ["--chan", "4"]):
                self.assertEqual(self.run_cli(args + bad)[0], 2, bad)
            pc = self.channel_args(sim, "channel-power-cycle", 4)
            i = pc.index("--off-seconds")
            for seconds in ("0.5", "31", "abc"):
                self.assertEqual(self.run_cli(pc[:i + 1] + [seconds] + pc[i + 2:])[0], 2, seconds)
            self.assertEqual(self.run_cli(pc[:i] + pc[i + 2:])[0], 2)
            self.assertEqual(sim.bytes_received(), b"")

    def test_precheck_refusals_after_readsys(self):
        cases = [
            ("channel-reboot", 3, {}, "no_board_on_channel"),
            ("channel-reboot", 4, {"mode": 0}, "channel_shut_down"),
            ("channel-reboot", 4, {"raw": 0x21}, "unexpected_channel_state"),
            ("channel-reboot", 4, {"raw": 0x13}, "unexpected_channel_state"),
            ("channel-power-cycle", 4, {"mode": 2}, "channel_not_in_usb_mode"),
            ("channel-power-cycle", 4, {"mode": 0}, "channel_not_in_usb_mode"),
            ("channel-power-cycle", 3, {}, "no_board_on_channel"),
        ]
        for mode, channel, change, reason in cases:
            channels = p30sim.default_channels()
            channels[channel].update(change)
            with p30sim.BoxSim(channels=channels) as sim:
                code, events, _ = self.run_cli(self.channel_args(sim, mode, channel))
                subs = sim.subs_received()
            self.assertEqual(code, cli.EXIT_REFUSED_AFTER_OPEN, (mode, reason))
            self.assertEqual(subs, [0x02, 0x07, 0x03])
            self.assertEqual([e["reason"] for e in self.of(events, "refused")], [reason])

    def test_timeout_is_unknown_outcome_without_retry(self):
        with p30sim.BoxSim(no_reply_subs={0x10}) as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-reboot", 4))
            subs = sim.subs_received()
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03])
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "unknown_outcome")

    def test_late_reply_is_logged_as_late(self):
        with p30sim.BoxSim(reply_delay={0x10: 1.4}) as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-reboot", 4))
            subs = sim.subs_received()
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03])
        late = [e for e in self.of(events, "rx") if e.get("late_reply")]
        self.assertEqual([e["decoded"]["result"] for e in late], ["rebooted"])

    def test_device_failure_and_rejection(self):
        with p30sim.BoxSim(result_overrides={0x10: 101}) as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-reboot", 4))
        self.assertEqual(code, cli.EXIT_DEVICE_FAILURE)
        self.assertEqual(self.of(events, "command_outcome")[0]["decoded"]["result"], "physical_button_held")
        with p30sim.BoxSim(rc_overrides={0x10: 8}) as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-reboot", 4))
        self.assertEqual(code, cli.EXIT_DEVICE_FAILURE)
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "device_rejected")

    def test_hard_stop_sends_nothing_more(self):
        cases = [
            ("channel-reboot", {"firmware_mode_after_sub": 0x02}, [0x02]),
            ("channel-reboot", {"rc_overrides": {0x02: 4}}, [0x02]),
            ("channel-reboot", {"firmware_mode_after_sub": 0x07}, [0x02, 0x07]),
            ("channel-reboot", {"rc_overrides": {0x07: 5}}, [0x02, 0x07]),
            ("channel-reboot", {"firmware_mode_after_sub": 0x10}, [0x02, 0x07, 0x10]),
            ("channel-power-cycle", {"firmware_mode_after_sub": 0x07}, [0x02, 0x07]),
        ]  # a hard stop after the off frame: PowerCycleTest.test_hard_stop_after_off_*
        for mode, kwargs, expected in cases:
            with p30sim.BoxSim(**kwargs) as sim:
                code, events, _ = self.run_cli(self.channel_args(sim, mode, 4))
                time.sleep(0.1)
                subs = sim.subs_received()
            self.assertEqual(code, cli.EXIT_REFUSED_AFTER_OPEN, (mode, kwargs))
            self.assertEqual(subs, expected, (mode, kwargs))
            self.assertTrue(self.of(events, "hard_stop"))
            self.assertEqual(self.of(events, "exit_uart_suppressed")[0]["reason"], "hard_stop")
            self.assertIsNone(self.of(events, "result")[-1]["restore_owed"])

    def test_signal_during_mutating_wait_keeps_waiting(self):
        # SIGTERM, SIGHUP and SIGQUIT: the reply wait runs to its timeout,
        # then unknown outcome, ExitUART and a final record.
        for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT):
            with p30sim.BoxSim(no_reply_subs={0x10}) as sim:
                args = self.channel_args(sim, "channel-reboot", 4)
                args[args.index("--reply-timeout") + 1] = "2.5"
                proc = self.popen_cli(args)
                self.assertTrue(self.wait_for(lambda: 0x10 in sim.subs_received()))
                sent = time.monotonic()
                proc.send_signal(sig)
                out, err = proc.communicate(timeout=30)
                waited = time.monotonic() - sent
                subs = sim.subs_received()
            events = self.events(out)
            name = signal.Signals(sig).name
            self.assertEqual(proc.returncode, cli.EXIT_UNKNOWN, (name, err))
            self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03], name)
            self.assertGreater(waited, 1.5, name)
            self.assertEqual(self.of(events, "signal_deferred")[0]["signal"], name)
            self.assertEqual(self.of(events, "no_reply")[0]["reason"], "timeout")
            self.assertEqual(self.of(events, "result")[-1]["signal"], name)
            self.assertEqual(self.evidence_events()[-1]["event"], "result")

    def test_sigint_then_reply_is_still_taken(self):
        with p30sim.BoxSim(reply_delay={0x10: 1.2}) as sim:
            args = self.channel_args(sim, "channel-reboot", 4)
            args[args.index("--reply-timeout") + 1] = "4"
            proc = self.popen_cli(args)
            self.assertTrue(self.wait_for(lambda: 0x10 in sim.subs_received()))
            proc.send_signal(signal.SIGINT)
            out, _ = proc.communicate(timeout=30)
            subs = sim.subs_received()
        events = self.events(out)
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "done")
        self.assertEqual(proc.returncode, cli.EXIT_INTERRUPTED)
        self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03])

    def test_broken_stdout_keeps_the_evidence(self):
        with p30sim.BoxSim(interval=0.1) as sim:
            proc = self.popen_cli(self.channel_args(sim, "channel-reboot", 4))
            proc.stdout.close()  # the reader goes away (dropped SSH, closed pipe)
            proc.wait(timeout=30)
            subs = sim.subs_received()
        self.assertEqual(proc.returncode, 0, proc.stderr.read())
        self.assertEqual(subs, [0x02, 0x07, 0x10, 0x03])
        events = self.evidence_events()
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "done")
        self.assertEqual(events[-1]["event"], "result")


class SignalBeforeChangeTest(Base):
    def test_signal_during_settle_cancels_the_first_mutating_command(self):
        from p30chassis import controller as ctl_mod
        for mode, sub_ in (("channel-reboot", 0x10), ("channel-power-cycle", 0x0E)):
            real_pump = ctl_mod.Controller.pump
            calls = {"settle": 0}

            def pump(self_, until, interruptible=True, want=None):
                if want is None and self_.in_flight is None and until - time.monotonic() <= 0.25:
                    calls["settle"] += 1
                    if calls["settle"] == 3:  # RunUART, ReadSys, then the channel command
                        os.kill(os.getpid(), signal.SIGINT)
                        time.sleep(0.01)
                return real_pump(self_, until, interruptible, want)

            with p30sim.BoxSim() as sim:
                out = io.StringIO()
                argv = self.channel_args(sim, mode, 4)
                with mock.patch.object(ctl_mod.Controller, "pump", autospec=True, side_effect=pump):
                    code = cli.main(argv, stdout=out)
                time.sleep(0.1)
                subs = sim.subs_received()
            events = self.events(out.getvalue())
            self.assertEqual(code, cli.EXIT_INTERRUPTED, mode)
            self.assertEqual(subs, [0x02, 0x07, 0x03], mode)
            self.assertNotIn(sub_, subs)
            self.assertEqual(self.of(events, "not_sent")[0]["signal"], "SIGINT")
            self.assertEqual(self.of(events, "command_outcome"), [])
            self.assertEqual(self.of(events, "usb_restore_suppressed"), [])


class PowerCycleTest(Base):
    @staticmethod
    def mode_requests(sim):
        return [(d[0], d[1]) for _, s, d in sim.requests if s == 0x0E]

    def test_happy_path(self):
        with p30sim.BoxSim(interval=0.1) as sim:
            code, events, err = self.run_cli(self.channel_args(sim, "channel-power-cycle", 4,
                                                               "--off-seconds", "1.5"))
            subs = sim.subs_received()
            modes = self.mode_requests(sim)
            times = [t for (_, s, _), t in zip(sim.requests, sim.request_times) if s == 0x0E]
            final_mode = sim.channels[4]["mode"]
        self.assertEqual(code, 0, err)
        self.assertEqual(subs, [0x02, 0x07, 0x0E, 0x0E, 0x03])
        self.assertEqual(modes, [(4, OFF), (4, USB)])
        self.assertGreaterEqual(times[1] - times[0], 1.4)
        self.assertEqual(final_mode, USB)
        steps = [(e["step"], e["outcome"]) for e in self.of(events, "command_outcome")]
        self.assertEqual(steps, [("off", "done"), ("usb_restore", "done")])
        self.assertIsNone(self.of(events, "result")[-1]["restore_owed"])

    def test_hard_stop_after_off_is_loud_restore_owed(self):
        cases = [({"firmware_mode_after_sub": 0x0E}, "done"),        # off took, then firmware frame
                 ({"rc_overrides": {0x0E: 5}}, "device_rejected"),  # off answered "boot failed"
                 ({"rc_overrides": {0x0E: 9}}, "device_rejected")]
        for kwargs, off_outcome in cases:
            with p30sim.BoxSim(**kwargs) as sim:
                proc = self.popen_cli(self.channel_args(sim, "channel-power-cycle", 4))
                out, err = proc.communicate(timeout=30)
                time.sleep(0.1)
                subs = sim.subs_received()
            events = self.events(out)
            self.assertEqual(proc.returncode, cli.EXIT_RESTORE_OWED, (kwargs, err))
            self.assertEqual(subs, [0x02, 0x07, 0x0E], kwargs)  # no USB, no ExitUART
            owed = {"channel": 4, "off_outcome": off_outcome}
            result = self.of(events, "result")[-1]
            self.assertEqual((result["exit_code"], result["restore_owed"]), (7, owed), kwargs)
            self.assertEqual(self.evidence_events()[-1]["restore_owed"], owed)
            self.assertEqual(self.of(events, "usb_restore_suppressed")[0]["off_outcome"], off_outcome)
            self.assertIn("channel 4 may be OFF", err)
            self.assertIn("escalate, do not retry", err)
            os.unlink(self.evidence)

    def test_restore_owed_wins_over_a_signal(self):
        # Firmware frame after the off, and a SIGINT during the off wait: still 7.
        with p30sim.BoxSim(firmware_mode_after_sub=0x0E, reply_delay={0x0E: 0.5}) as sim:
            proc = self.popen_cli(self.channel_args(sim, "channel-power-cycle", 4))
            self.assertTrue(self.wait_for(lambda: 0x0E in sim.subs_received()))
            proc.send_signal(signal.SIGINT)
            out, err = proc.communicate(timeout=30)
            subs = sim.subs_received()
        self.assertEqual(proc.returncode, cli.EXIT_RESTORE_OWED, err)
        self.assertEqual(subs, [0x02, 0x07, 0x0E])
        self.assertEqual(self.of(self.events(out), "result")[-1]["signal"], "SIGINT")
        self.assertIn("may be OFF", err)

    def test_off_without_reply_still_restores_usb(self):
        with p30sim.BoxSim(no_reply_count={0x0E: 1}) as sim:
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-power-cycle", 4))
            modes = self.mode_requests(sim)
            subs = sim.subs_received()
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(modes, [(4, OFF), (4, USB)])  # off never retried, USB once
        self.assertEqual(subs[-1], 0x03)
        steps = [(e["step"], e["outcome"]) for e in self.of(events, "command_outcome")]
        # The simulator dropped the off request entirely, so USB was still set.
        self.assertEqual(steps, [("off", "unknown_outcome"), ("usb_restore", "already_in_mode")])

    def test_usb_without_reply_is_unknown(self):
        # Off answered, the USB restore not.
        with p30sim.BoxSim() as sim:
            original = sim._handle

            def handle(parent, sub, data):
                if sub == 0x0E and data[1] == USB:
                    return
                original(parent, sub, data)

            sim._handle = handle
            code, events, _ = self.run_cli(self.channel_args(sim, "channel-power-cycle", 4))
            modes = self.mode_requests(sim)
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(modes, [(4, OFF), (4, USB)])
        steps = [(e["step"], e["outcome"]) for e in self.of(events, "command_outcome")]
        self.assertEqual(steps, [("off", "done"), ("usb_restore", "unknown_outcome")])

    def test_signal_during_off_wait_restores_usb_at_once(self):
        with p30sim.BoxSim() as sim:
            proc = self.popen_cli(self.channel_args(sim, "channel-power-cycle", 4,
                                                    "--off-seconds", "20"))
            self.assertTrue(self.wait_for(lambda: len(self.mode_requests(sim)) == 1))
            time.sleep(0.3)
            proc.send_signal(signal.SIGHUP)
            out, err = proc.communicate(timeout=30)
            modes = self.mode_requests(sim)
            times = [t for (_, s, _), t in zip(sim.requests, sim.request_times) if s == 0x0E]
            subs = sim.subs_received()
        self.assertEqual(modes, [(4, OFF), (4, USB)], err)
        self.assertLess(times[1] - times[0], 5)
        self.assertEqual(subs[-1], 0x03)
        self.assertEqual(proc.returncode, cli.EXIT_INTERRUPTED)
        steps = [(e["step"], e["outcome"]) for e in self.of(self.events(out), "command_outcome")]
        self.assertEqual(steps, [("off", "done"), ("usb_restore", "done")])

    def test_io_error_after_off_still_attempts_usb(self):
        real_read = port_mod.SerialPort.read
        # The off is not answered, so the outcome cannot race the injected EIO.
        with p30sim.BoxSim(no_reply_count={0x0E: 1}) as sim:
            self.allowed_devices.add(sim.path)

            def failing_read(self_, timeout):
                if any(m == (4, OFF) for m in self.mode_requests(sim)):
                    raise OSError(5, "Input/output error")
                return real_read(self_, timeout)

            out = io.StringIO()
            argv = self.channel_args(sim, "channel-power-cycle", 4)
            with mock.patch.object(port_mod.SerialPort, "read", autospec=True, side_effect=failing_read):
                code = cli.main(argv, stdout=out)
            time.sleep(0.1)
            modes = self.mode_requests(sim)
        events = self.events(out.getvalue())
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(modes, [(4, OFF), (4, USB)])
        steps = [(e["step"], e["outcome"]) for e in self.of(events, "command_outcome")]
        self.assertEqual(steps, [("off", "unknown_outcome"), ("usb_restore", "unknown_outcome")])
        self.assertEqual(events[-1]["event"], "result")


class IoErrorTest(Base):
    def reboot_argv(self, sim):
        self.allowed_devices.add(sim.path)
        return self.channel_args(sim, "channel-reboot", 4)

    def test_eio_after_mutating_tx_is_unknown_outcome(self):
        real_read = port_mod.SerialPort.read
        with p30sim.BoxSim(no_reply_subs={0x10}) as sim:
            def failing_read(self_, timeout):
                if 0x10 in sim.subs_received():
                    raise OSError(5, "Input/output error")
                return real_read(self_, timeout)

            out = io.StringIO()
            argv = self.reboot_argv(sim)
            with mock.patch.object(port_mod.SerialPort, "read", autospec=True, side_effect=failing_read):
                code = cli.main(argv, stdout=out)
            subs = sim.subs_received()
        events = self.events(out.getvalue())
        self.assertEqual(code, cli.EXIT_UNKNOWN)
        self.assertEqual(subs.count(0x10), 1)
        self.assertEqual(self.of(events, "port_error")[0]["error"], "OSError: [Errno 5] Input/output error")
        self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "unknown_outcome")
        self.assertEqual(len(self.of(events, "port_closed")), 1)
        self.assertEqual(self.of(events, "result")[-1]["exit_code"], cli.EXIT_UNKNOWN)

    def test_eio_before_mutating_tx_is_io_error(self):
        with p30sim.BoxSim() as sim:
            out = io.StringIO()
            argv = self.reboot_argv(sim)
            with mock.patch.object(port_mod.SerialPort, "read", autospec=True,
                                   side_effect=OSError(5, "Input/output error")):
                code = cli.main(argv, stdout=out)
            subs = sim.subs_received()
        events = self.events(out.getvalue())
        self.assertEqual(code, cli.EXIT_IO)
        self.assertNotIn(0x10, subs)
        self.assertEqual(self.of(events, "command_outcome"), [])

    def test_tiocexcl_failure_is_fatal_and_sends_nothing(self):
        real_step = port_mod.SerialPort._ioctl_step

        def step(self_, name, request_name, arg):
            if name == "exclusive":
                self_._log({"event": "port_ioctl", "step": name, "ok": False, "error": "EBUSY"})
                return False
            return real_step(self_, name, request_name, arg)

        with p30sim.BoxSim() as sim:
            out = io.StringIO()
            argv = self.reboot_argv(sim)
            with mock.patch.object(port_mod.SerialPort, "_ioctl_step", autospec=True, side_effect=step):
                code = cli.main(argv, stdout=out)
            time.sleep(0.1)
            self.assertEqual(sim.bytes_received(), b"")
        events = self.events(out.getvalue())
        self.assertEqual(code, cli.EXIT_IO)
        self.assertEqual(self.of(events, "tx"), [])
        self.assertEqual(len(self.of(events, "port_closed")), 1)
        self.assertEqual(self.of(events, "result")[-1]["outcome"], "port_error")


class PlainFileGuardTest(Base):
    """Evidence and policy paths never reach a plain open() of a non-file."""

    def test_fifo_and_dev_paths_refused_without_opening(self):
        fifo = os.path.join(self.tmp.name, "fifo")
        os.mkfifo(fifo)
        link = os.path.join(self.tmp.name, "link-to-fifo")
        os.symlink(fifo, link)
        dev = os.path.join(self.tmp.name, "never-opened")
        for evidence in (fifo, link, "/dev/null"):
            # A blocking open of the FIFO would hang: a quick exit 2 proves
            # it was refused before any open.
            code, events, _ = self.run_cli(["listen", "--device", dev, "--evidence", evidence],
                                           timeout=10)
            self.assertEqual(code, cli.EXIT_REFUSED, evidence)
            self.assertEqual(self.of(events, "refused")[0]["reason"], "evidence_path_refused")
        for kind in ("allowed", "protected"):
            for path in (fifo, link, "/dev/null"):
                files = {"allowed": self.allowed, "protected": self.protected}
                files[kind] = path
                code, events, _ = self.run_cli(["channel-reboot", "--dry-run", "--channel", "4",
                                                "--confirm-channel", "4",
                                                "--allowed-channels", files["allowed"],
                                                "--protected-channels", files["protected"]], timeout=10)
                self.assertEqual(code, cli.EXIT_REFUSED, (kind, path))
                self.assertEqual(self.of(events, "refused")[0]["reason"], "%s_channels_invalid" % kind)
        self.assertFalse(os.path.exists(dev))

    def test_evidence_equal_to_device_refused(self):
        dev = os.path.join(self.tmp.name, "same")
        alias = os.path.join(self.tmp.name, ".", "same")
        code, _, _ = self.run_cli(["listen", "--device", dev, "--evidence", alias])
        self.assertEqual(code, cli.EXIT_REFUSED)
        self.assertFalse(os.path.exists(dev))

    def test_callin_tty_node_refused_by_name(self):
        # Refused on the string alone: no system call ever names this path.
        out = io.StringIO()
        with mock.patch("os.open", side_effect=AssertionError("os.open called")), \
                mock.patch("os.path.realpath", side_effect=AssertionError("path resolved")):
            code = cli.main(["listen", "--device", "/dev/tty.p30-test-name-only"], stdout=out)
        self.assertEqual(code, cli.EXIT_REFUSED)
        self.assertEqual(self.of(self.events(out.getvalue()), "refused")[0]["reason"],
                         "callin_device_refused_use_cu")


class BoxCommandTest(Base):
    def run_box(self, mode, *extra, **sim_kwargs):
        with p30sim.BoxSim(interval=0.1, **sim_kwargs) as sim:
            code, events, err = self.run_cli(self.sim_args(sim, mode, "--listen-after", "0.1", *extra))
            requests = [(s, d) for _, s, d in sim.requests]
            state = {"fan": sim.fan, "boot_mode": sim.boot_mode,
                     "modes": [ch["mode"] for ch in sim.channels]}
        return code, events, err, requests, state

    def test_happy_paths(self):
        cases = [
            (["all-mode", "--mode", "otg"], (0x0F, b"\x02" + bytes(20))),
            (["all-reboot"], (0x11, bytes(20))),
            (["boot-mode", "--mode", "otg"], (0x09, b"\x02")),
            (["fan", "--speed", "3"], (0x0B, b"\x03")),
            (["send", "--sub", "0x0B", "--data", "01"], (0x0B, b"\x01")),
            (["send", "--sub", "setallchreboot", "--data", "00" * 20], (0x11, bytes(20))),
        ]
        for argv, request in cases:
            code, events, err, requests, state = self.run_box(*argv)
            self.assertEqual(code, 0, (argv, err))
            self.assertEqual(requests, [(0x02, b""), (0x07, b""), request, (0x03, b"")], argv)
            self.assertEqual(self.of(events, "command_outcome")[0]["outcome"], "done", argv)
            if argv[0] == "all-mode":
                self.assertEqual(state["modes"], [2 if i % 2 == 0 else 0 for i in range(20)])
            if argv[0] == "fan":
                self.assertEqual(state["fan"], 3)
            if argv[0] == "boot-mode":
                self.assertEqual(state["boot_mode"], 2)
        self.assertTrue(any(e["decoded"].get("type") == "DeviceData"
                            and e["decoded"]["channels"][0]["state_name"] == "shutting_down"
                            for e in self.of(self.run_box("all-reboot")[1], "rx")))

    def test_send_unknown_layout(self):
        # The simulator does not know SetDCDC: it answers "bad sub".
        code, events, _, requests, _ = self.run_box("send", "--sub", "SetDCDC", "--data", "01 02")
        self.assertEqual(code, cli.EXIT_DEVICE_FAILURE)
        self.assertEqual(requests[2], (0x0A, b"\x01\x02"))
        outcome = self.of(events, "command_outcome")[0]
        self.assertEqual((outcome["name"], outcome["outcome"]), ("SetDCDC", "device_rejected"))

    def test_send_hard_stop(self):
        code, events, _, requests, _ = self.run_box("send", "--sub", "RunBoot",
                                                    rc_overrides={0x00: 4})
        self.assertEqual(code, cli.EXIT_REFUSED_AFTER_OPEN)
        self.assertEqual([s for s, _ in requests], [0x02, 0x07, 0x00])  # no ExitUART after it
        self.assertEqual(self.of(events, "exit_uart_suppressed")[0]["reason"], "hard_stop")

    def test_argument_refusals(self):
        with p30sim.BoxSim() as sim:
            for argv in (["send", "--sub", "nope"], ["send", "--sub", "256"],
                         ["send", "--sub", "0x0A", "--data", "zz"], ["fan", "--speed", "4"],
                         ["all-mode", "--mode", "boot"], ["boot-mode", "--mode", "off"], ["fan"]):
                code, _, _ = self.run_cli(self.sim_args(sim, *argv))
                self.assertEqual(code, 2, argv)
            self.assertEqual(sim.bytes_received(), b"")


class TcpTest(Base):
    def tcp_args(self, sim, mode, *extra):
        return [mode, "--host", sim.host, "--evidence", self.evidence] + FAST + list(extra)

    def test_read_over_tcp(self):
        with p30sim.BoxSim(interval=0.1, tcp=True) as sim:
            code, events, err = self.run_cli(self.tcp_args(sim, "read", "--seconds", "0.5"))
            subs = sim.subs_received()
        self.assertEqual(code, 0, err)
        self.assertEqual(subs, [0x04, 0x07])  # IntoNET, ReadSys, no ExitUART
        self.assertEqual(self.of(events, "port_opened")[0]["transport"], "tcp")
        self.assertTrue(any(e["decoded"]["type"] == "DeviceData" for e in self.of(events, "rx")))

    def test_reboot_over_tcp(self):
        with p30sim.BoxSim(interval=0.1, tcp=True) as sim:
            code, events, err = self.run_cli(self.tcp_args(sim, "channel-reboot", "--channel", "4",
                                                           "--listen-after", "0.1"))
            subs = sim.subs_received()
        self.assertEqual(code, 0, err)
        self.assertEqual(subs, [0x04, 0x07, 0x10])

    def test_connection_refused_is_io_error(self):
        with p30sim.BoxSim(tcp=True) as sim:
            host = sim.host
        code, events, _ = self.run_cli(["read", "--host", host, "--evidence", self.evidence] + FAST)
        self.assertEqual(code, cli.EXIT_IO)

    def test_device_and_host_refused(self):
        dev = os.path.join(self.tmp.name, "dev")
        code, events, _ = self.run_cli(["read", "--device", dev, "--host", "127.0.0.1:1",
                                        "--evidence", self.evidence])
        self.assertEqual((code, self.of(events, "refused")[0]["reason"]), (2, "device_and_host"))


class DryRunTest(Base):
    def test_dry_run_opens_nothing(self):
        missing = os.path.join(self.tmp.name, "no-such-device")
        evidence = os.path.join(self.tmp.name, "dry-evidence.jsonl")
        code, events, err = self.run_cli(["channel-power-cycle", "--dry-run", "--device", missing,
                                          "--evidence", evidence, "--channel", "4",
                                          "--confirm-channel", "4", "--off-seconds", "5",
                                          "--allowed-channels", self.allowed,
                                          "--protected-channels", self.protected])
        self.assertEqual(code, 0, err)
        self.assertEqual([e["hex"] for e in self.of(events, "dry_run_tx")],
                         ["dcac000101024b24", "dcac00010107ee74",
                          bytes.fromhex("dcac0003010e0400").hex() + self.crc_hex("dcac0003010e0400"),
                          bytes.fromhex("dcac0003010e0401").hex() + self.crc_hex("dcac0003010e0401"),
                          "dcac000101036a34"])
        self.assertFalse(os.path.exists(missing))
        self.assertFalse(os.path.exists(evidence))

    def test_dry_run_over_tcp(self):
        code, events, err = self.run_cli(["fan", "--dry-run", "--host", "127.0.0.1:1", "--speed", "1"])
        self.assertEqual(code, 0, err)
        self.assertEqual([e["hex"] for e in self.of(events, "dry_run_tx")],
                         [codec.into_net().frame.hex(), "dcac00010107ee74", "dcac0002010b01831e"])

    @staticmethod
    def crc_hex(head_hex):
        crc = p30sim.sim_crc(bytes.fromhex(head_hex))
        return bytes([crc & 0xFF, crc >> 8]).hex()

    def test_dry_run_in_process_opens_only_the_policy_files(self):
        out = io.StringIO()
        real_open = os.open
        policies = {os.path.realpath(self.allowed), os.path.realpath(self.protected)}
        opened = []

        def guarded_open(path, flags, *rest):
            opened.append(path)
            if path not in policies or flags & (os.O_WRONLY | os.O_RDWR):
                raise AssertionError("dry run opened %s" % path)
            return real_open(path, flags, *rest)

        with mock.patch("os.open", side_effect=guarded_open), \
                mock.patch("p30chassis.port.SerialPort.open",
                           side_effect=AssertionError("port opened")) as port_open:
            for argv in (["listen", "--dry-run"], ["read", "--dry-run"],
                         ["channel-reboot", "--dry-run", "--channel", "4", "--confirm-channel", "4",
                          "--allowed-channels", self.allowed, "--protected-channels", self.protected]):
                self.assertEqual(cli.main(argv, stdout=out), 0)
        self.assertEqual(set(opened), policies)
        port_open.assert_not_called()
        self.assertEqual(len(self.of(self.events(out.getvalue()), "dry_run_tx")), 0 + 3 + 4)

    def test_missing_device_or_evidence_refused(self):
        code, events, _ = self.run_cli(["listen", "--evidence", self.evidence])
        self.assertEqual((code, self.of(events, "refused")[0]["reason"]), (2, "device_required"))
        dev = os.path.join(self.tmp.name, "dev")
        code, events, _ = self.run_cli(["listen", "--device", dev])
        self.assertEqual((code, self.of(events, "refused")[0]["reason"]), (2, "evidence_required"))
        self.assertFalse(os.path.exists(dev))


if __name__ == "__main__":
    unittest.main()
