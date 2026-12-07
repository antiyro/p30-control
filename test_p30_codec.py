"""Offline tests of the P30 codec and protected-channels policy.

No device, no pty: pure bytes. Spec vectors come from
docs/protocol.md (static analysis of the vendor program).
"""

import inspect
import json
import os
import struct
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from p30chassis import codec, port  # noqa: E402
from p30chassis.policy import PolicyError, load_channel_list  # noqa: E402
import p30sim  # noqa: E402

# Spec test vectors: (builder, frame hex).
VECTORS = [
    (lambda: codec.run_uart(), "DC AC 00 01 01 02 4B 24"),
    (lambda: codec.read_sys(), "DC AC 00 01 01 07 EE 74"),
    (lambda: codec.exit_uart(), "DC AC 00 01 01 03 6A 34"),
    (lambda: codec.set_one_ch_reboot(4), "DC AC 00 02 01 10 04 AF 91"),
    (lambda: codec.set_one_ch_mode(0, "otg"), "DC AC 00 03 01 0E 00 02 2D 22"),
    (lambda: codec.set_one_ch_mode(0, "usb"), "DC AC 00 03 01 0E 00 01 4E 12"),
    (lambda: codec.set_one_ch_mode(0, "off"), "DC AC 00 03 01 0E 00 00 6F 02"),
    (lambda: codec.set_fan(1), "DC AC 00 02 01 0B 01 83 1E"),
]
FAN_LOW = "DC AC 00 02 01 0B 01 83 1E"


def _forge(parent, sub, data=b""):
    """Build a frame by hand, outside the package."""
    body = bytes([sub]) + data
    head = codec.SOF + struct.pack(">H", len(body)) + bytes([parent]) + body
    return head + struct.pack("<H", p30sim.sim_crc(head))


class CrcTest(unittest.TestCase):
    def test_check_value(self):
        self.assertEqual(codec.crc16_ccitt_false(b"123456789"), 0x29B1)
        self.assertEqual(p30sim.sim_crc(b"123456789"), 0x29B1)


class EncodeTest(unittest.TestCase):
    def test_spec_vectors(self):
        for build, hexstr in VECTORS:
            cmd = build()
            self.assertEqual(cmd.frame, bytes.fromhex(hexstr), cmd.name)
            self.assertEqual(codec.check_transmittable(cmd), cmd.frame)

    def test_flags(self):
        self.assertFalse(codec.run_uart().mutating)
        self.assertFalse(codec.read_sys().mutating)
        self.assertFalse(codec.into_net().mutating)
        reboot = codec.set_one_ch_reboot(19)
        self.assertEqual((reboot.mutating, reboot.channel), (True, 19))
        self.assertEqual(codec.set_one_ch_mode(3, "otg").channel, 3)
        self.assertIsNone(codec.set_all_ch_reboot().channel)

    def test_box_commands(self):
        cases = [
            (codec.into_net(), 0x04, b""),
            (codec.set_all_ch_mode("otg"), 0x0F, b"\x02" + bytes(20)),
            (codec.set_all_ch_mode("off"), 0x0F, b"\x00" + bytes(20)),
            (codec.set_all_ch_reboot(), 0x11, bytes(20)),
            (codec.set_boot_mode("usb"), 0x09, b"\x01"),
            (codec.set_boot_mode("otg"), 0x09, b"\x02"),
            (codec.set_fan(3), 0x0B, b"\x03"),
        ]
        for cmd, sub, data in cases:
            self.assertEqual((cmd.sub, cmd.data), (sub, data), cmd.name)
            self.assertEqual(cmd.frame, _forge(0x01, sub, data), cmd.name)
            self.assertEqual(codec.check_transmittable(cmd), cmd.frame)

    def test_every_known_sub_has_a_name(self):
        for sub in (0x00, 0x01, 0x02, 0x03, 0x04, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C,
                    0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x64):
            self.assertIn(sub, codec.SPECS)
            self.assertEqual(codec.SUB_BY_NAME[codec.SPECS[sub].name.lower()], sub)

    def test_raw_sends_anything(self):
        for sub in range(256):
            for data in (b"", b"\x00", bytes(21)):
                cmd = codec.raw(sub, data)
                self.assertEqual(cmd.frame, _forge(0x01, sub, data))
                self.assertEqual(codec.check_transmittable(cmd), cmd.frame)
        self.assertEqual(codec.raw(0x0A, b"\x01").name, "SetDCDC")
        self.assertEqual(codec.raw(0x13).name, "Sub0x13")
        self.assertTrue(codec.raw(0x13).mutating)
        self.assertFalse(codec.raw(0x0C).mutating)  # GetNetMsg
        for bad in (-1, 256, True, "1", None):
            with self.assertRaises(codec.InvalidCommand, msg=repr(bad)):
                codec.raw(bad)
        with self.assertRaises(codec.InvalidCommand):
            codec.raw(0x0A, bytes(codec.MAX_BODY))

    def test_unknown_layouts_need_raw(self):
        for sub in (0x00, 0x01, 0x06, 0x08, 0x0A, 0x0C, 0x0D, 0x12, 0x64, 0x13):
            with self.assertRaises(codec.InvalidCommand, msg="sub 0x%02X" % sub):
                codec._encode(sub, b"")

    def test_wrong_lengths_refused(self):
        with self.assertRaises(codec.InvalidCommand):
            codec._encode(0x02, b"\x00")  # RunUART takes no data
        with self.assertRaises(codec.InvalidCommand):
            codec._encode(0x10, b"\x00\x00")
        with self.assertRaises(codec.InvalidCommand):
            codec._encode(0x11, bytes(19))

    def test_bounds(self):
        for bad in (-1, 20, 255, True, "3", 3.0, None):
            with self.assertRaises(codec.InvalidCommand, msg=repr(bad)):
                codec.set_one_ch_reboot(bad)
            with self.assertRaises(codec.InvalidCommand, msg=repr(bad)):
                codec.set_one_ch_mode(bad, "usb")
        for bad_mode in ("fan", 1, "OTG", None, "boot"):
            with self.assertRaises(codec.InvalidCommand):
                codec.set_one_ch_mode(0, bad_mode)
            with self.assertRaises(codec.InvalidCommand):
                codec.set_all_ch_mode(bad_mode)
        with self.assertRaises(codec.InvalidCommand):
            codec._encode(0x0E, b"\x00\x03")  # mode 3 does not exist
        with self.assertRaises(codec.InvalidCommand):
            codec._encode(0x10, b"\x14")  # channel 20
        for bad in (0, 4, True, "1"):
            with self.assertRaises(codec.InvalidCommand, msg=repr(bad)):
                codec.set_fan(bad)
        for bad in ("off", "USB", 1):
            with self.assertRaises(codec.InvalidCommand, msg=repr(bad)):
                codec.set_boot_mode(bad)

    def test_port_interfaces_match(self):
        def public(cls):
            return {n for n, _ in inspect.getmembers(cls, inspect.isfunction) if not n.startswith("_")}
        self.assertEqual(public(port.SerialPort), {"open", "close", "read", "send_command"})
        self.assertEqual(public(port.TcpPort), public(port.SerialPort))


class TransmitGuardTest(unittest.TestCase):
    def test_rejects_non_command(self):
        for obj in (b"\xdc\xac\x00\x01\x01\x06", bytes.fromhex(FAN_LOW), "x", None):
            with self.assertRaises(codec.InvalidCommand):
                codec.check_transmittable(obj)

    def test_rejects_broken_commands(self):
        base = codec.read_sys()
        broken = [
            codec.Command("ReadSys", 0x07, False, b"", _forge(0x01, 0x06)),  # frame is another sub
            codec.Command("ReadSys", 0x07, False, b"", _forge(0x00, 0x07)),  # wrong parent
            codec.Command("ReadSys", 0x07, False, b"", base.frame[:-1] + b"\x00"),  # bad CRC
            codec.Command("ReadSys", 0x07, False, b"", base.frame[:-1]),  # truncated
            codec.Command("RunUART", 0x02, False, b"", base.frame),  # fields disagree
            codec.Command("ReadSys", 0x07, True, b"", base.frame),  # flag forged
            codec.Command("SetOneCHReboot", 0x10, True, b"\x05",
                          codec.set_one_ch_reboot(4).frame, 5),
        ]
        for cmd in broken:
            with self.assertRaises(codec.InvalidCommand, msg=cmd.frame.hex()):
                codec.check_transmittable(cmd)

    def test_port_refuses_raw_bytes_before_touching_fd(self):
        events = []
        sp = port.SerialPort("/nonexistent/never-opened", events.append)
        with self.assertRaises(codec.InvalidCommand):
            sp.send_command(bytes.fromhex(FAN_LOW))
        self.assertIsNone(sp.fd)


class ParserTest(unittest.TestCase):
    def frames(self, items):
        return [i for i in items if isinstance(i, codec.Frame)]

    def test_big_and_little_endian(self):
        body = p30sim.read_sys_body(p30sim.default_channels())
        for endian in ("be", "le"):
            raw = p30sim.sim_frame(0x01, body, endian)
            frames = self.frames(codec.FrameParser().feed(raw))
            self.assertEqual(len(frames), 1)
            self.assertEqual(frames[0].len_endianness, endian)
            self.assertEqual(frames[0].body, body)

    def test_symmetric_length(self):
        body = bytes([0x08]) + bytes(256)  # len 0x0101 reads the same both ways
        frames = self.frames(codec.FrameParser().feed(p30sim.sim_frame(0x00, body)))
        self.assertEqual(frames[0].len_endianness, "symmetric")

    def test_short_reply_little_endian(self):
        raw = p30sim.sim_frame(0x01, bytes([0x02, 0x00]), "le")
        frames = self.frames(codec.FrameParser().feed(raw))
        self.assertEqual((frames[0].sub, frames[0].len_endianness), (0x02, "le"))

    def test_garbage_and_bad_crc_resync(self):
        good = p30sim.sim_frame(0x01, bytes([0x07, 0x00]))
        bad = bytearray(good)
        bad[-1] ^= 0xFF
        stream = b"\x00\xdc\x11\xac" + bytes(bad) + b"\xdc" + good
        items = codec.FrameParser().feed(stream)
        frames = self.frames(items)
        self.assertEqual([f.raw for f in frames], [good])
        dropped = b"".join(i.data for i in items if isinstance(i, codec.Dropped))
        self.assertEqual(dropped, b"\x00\xdc\x11\xac" + bytes(bad) + b"\xdc")

    def test_byte_at_a_time_and_split(self):
        bodies = [bytes([0x02, 0x00]), p30sim.device_data_body(p30sim.default_channels(), {}),
                  bytes([0x10, 0x00, 0x00])]
        stream = b"".join(p30sim.sim_frame(0x01 if b[0] != 8 else 0x00, b, "le") for b in bodies)
        parser = codec.FrameParser()
        got = []
        for i in range(len(stream)):
            got += self.frames(parser.feed(stream[i:i + 1]))
        self.assertEqual([f.body for f in got], bodies)
        parser = codec.FrameParser()
        got = self.frames(parser.feed(stream[:7])) + self.frames(parser.feed(stream[7:]))
        self.assertEqual(len(got), 3)
        self.assertEqual(parser.pending(), b"")

    def test_oversize_length_dropped(self):
        good = p30sim.sim_frame(0x01, bytes([0x03, 0x00]))
        items = codec.FrameParser().feed(b"\xdc\xac\xff\xff\x01\x07" + good)
        self.assertEqual([f.raw for f in self.frames(items)], [good])

    def test_incomplete_garbage_header_does_not_stall(self):
        # A fake header announcing 0x0030 bytes, then a complete valid frame.
        good = p30sim.sim_frame(0x01, bytes([0x07, 0x01]))
        items = codec.FrameParser().feed(b"\xdc\xac\x00\x30\x01" + good)
        self.assertEqual([f.raw for f in self.frames(items)], [good])

    def test_incomplete_frame_waits(self):
        good = p30sim.sim_frame(0x01, bytes([0x07, 0x01]))
        parser = codec.FrameParser()
        self.assertEqual(parser.feed(good[:-1]), [])
        self.assertEqual(self.frames(parser.feed(good[-1:]))[0].raw, good)


class DecodeTest(unittest.TestCase):
    def decode(self, parent, body):
        frame = self.parse(p30sim.sim_frame(parent, body))
        return codec.decode(frame)

    def parse(self, raw):
        return [i for i in codec.FrameParser().feed(raw) if isinstance(i, codec.Frame)][0]

    def test_read_sys(self):
        channels = p30sim.default_channels()
        channels[3] = {"present": True, "mode": 2}
        d = self.decode(0x01, p30sim.read_sys_body(channels, b"BOX-A"))
        self.assertTrue(d["complete"])
        self.assertEqual(d["dev_id"], 0x12345678)
        self.assertEqual(d["version"], 1.1)
        self.assertEqual(d["mac"], "02:00:00:aa:bb:cc")
        self.assertEqual((d["ip"], d["netmask"], d["gateway"]), ("192.0.2.50", "255.255.255.0", "192.0.2.1"))
        self.assertEqual(d["fan_speed"], 2)
        self.assertEqual(d["name"], "BOX-A")
        self.assertEqual(d["unknown_69"], 0x5A)
        self.assertEqual(len(d["channels"]), 20)
        self.assertEqual(d["channels"][3]["mode_name"], "otg")
        self.assertTrue(d["channels"][0]["board_present"])
        self.assertFalse(d["channels"][1]["board_present"])
        self.assertEqual(d["channels"][1]["raw"], 0x00)

    def test_read_sys_error_and_short(self):
        d = self.decode(0x01, bytes([0x07, 0x04]))
        self.assertEqual((d["response"], d["complete"]), ("in_bootloader", False))
        self.assertTrue(codec.is_hard_stop(self.parse(p30sim.sim_frame(0x01, bytes([0x07, 0x04])))))
        d = self.decode(0x01, bytes([0x07, 0x00]) + bytes(10))
        self.assertFalse(d["complete"])
        truncated = p30sim.read_sys_body(p30sim.default_channels(), b"LONGNAME")[:-3]
        d = self.decode(0x01, truncated)
        self.assertTrue(d["name_truncated"])
        self.assertFalse(d["complete"])

    def test_results(self):
        self.assertEqual(self.decode(0x01, bytes([0x10, 0, 0]))["result"], "rebooted")
        self.assertEqual(self.decode(0x01, bytes([0x10, 0, 101]))["result"], "physical_button_held")
        self.assertEqual(self.decode(0x01, bytes([0x10, 0, 7]))["result"], "fail_7")
        self.assertEqual(self.decode(0x01, bytes([0x0E, 0, 2]))["result"], "already_in_mode")
        self.assertEqual(self.decode(0x01, bytes([0x0E, 0, 4]))["result"], "board_busy_mode_reverted")
        self.assertEqual(self.decode(0x01, bytes([0x0E, 0, 100]))["result"], "suspended")
        d = self.decode(0x01, bytes([0x0E, 8]))
        self.assertEqual((d["response"], d["result"]), ("setting_failed", None))

    def test_device_data(self):
        channels = p30sim.default_channels()
        d = self.decode(0x00, p30sim.device_data_body(channels, {2: [3]}))
        self.assertTrue(d["complete"])
        self.assertEqual(d["voltage"], 5.1)
        self.assertEqual(d["temperature"], 36.5)
        self.assertEqual(d["channels"][2]["state_name"], "powering_up")
        self.assertIsNone(d["channels"][1]["current"])
        self.assertFalse(d["channels"][1]["current_measured"])
        self.assertEqual(d["channels"][0]["current"], 0.25)
        json.dumps(d)  # always JSON-serialisable
        self.assertFalse(self.decode(0x00, bytes([0x08, 1, 2]))["complete"])

    def test_dispatch_on_parent_and_sub(self):
        self.assertEqual(self.decode(0x00, bytes([0x09, 1, 2]))["type"], "ModeSwitch")
        self.assertEqual(self.decode(0x01, bytes([0x09, 0]))["type"], "SetCHMode_reply")
        self.assertEqual(self.decode(0x01, bytes([0x08, 0]))["type"], "GetCHMode_reply")
        self.assertEqual(self.decode(0x01, bytes([0x13, 0, 7]))["extra_hex"], "07")
        fw = self.parse(p30sim.sim_frame(0x00, bytes([0x05, 1])))
        self.assertEqual(codec.decode(fw)["type"], "firmware_mode_message")
        self.assertTrue(codec.is_hard_stop(fw))
        dd = self.parse(p30sim.sim_frame(0x00, p30sim.device_data_body(p30sim.default_channels(), {})))
        self.assertFalse(codec.is_hard_stop(dd))

    def test_nan_float_is_json_safe(self):
        body = bytearray(p30sim.device_data_body(p30sim.default_channels(), {}))
        body[101:105] = struct.pack("<f", float("nan"))
        d = codec.decode_device_data(bytes(body))
        json.loads(json.dumps(d, allow_nan=False))


class PolicyTest(unittest.TestCase):
    def write(self, doc):
        fh = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        self.addCleanup(os.unlink, fh.name)
        with fh:
            fh.write(doc if isinstance(doc, str) else json.dumps(doc))
        return fh.name

    def test_valid(self):
        for kind in ("allowed", "protected"):
            path = self.write({"schema": "p30-%s-channels/v1" % kind, "numbering": "index0",
                               "_comment": "x", kind: [0, {"channel": 7, "reason": "bench"}]})
            self.assertEqual(load_channel_list(path, kind), {0: "", 7: "bench"})
        empty = self.write({"schema": "p30-allowed-channels/v1", "numbering": "index0", "allowed": []})
        self.assertEqual(load_channel_list(empty, "allowed"), {})

    def test_refusals(self):
        good = {"schema": "p30-protected-channels/v1", "numbering": "index0", "protected": []}
        bad_docs = [
            "not json",
            [],
            dict(good, schema="other"),
            dict(good, schema="p30-allowed-channels/v1"),
            {k: v for k, v in good.items() if k != "numbering"},
            dict(good, numbering="screen1"),
            dict(good, protected=None),
            dict(good, protected=[20]),
            dict(good, protected=[-1]),
            dict(good, protected=[True]),
            dict(good, protected=["3"]),
            dict(good, protected=[3, 3]),
            dict(good, protected=[{"reason": "no channel"}]),
            dict(good, protected=[{"channel": 3, "chanel": 4}]),
            dict(good, allowed=[1]),  # unknown key
            # duplicate keys: json.load would silently keep the last one
            '{"schema": "p30-protected-channels/v1", "numbering": "index0",'
            ' "protected": [4], "protected": []}',
            '{"schema": "p30-protected-channels/v1", "numbering": "index0",'
            ' "protected": [{"channel": 4, "channel": 5}]}',
        ]
        for doc in bad_docs:
            with self.assertRaises(PolicyError, msg=repr(doc)):
                load_channel_list(self.write(doc), "protected")
        with self.assertRaises(PolicyError):
            load_channel_list("/nonexistent/protected.json", "protected")

    def test_example_files_are_fail_closed(self):
        here = os.path.dirname(os.path.abspath(__file__))
        protected = load_channel_list(os.path.join(here, "protected-channels.example.json"), "protected")
        self.assertEqual(set(protected), set(range(20)))
        allowed = load_channel_list(os.path.join(here, "allowed-channels.example.json"), "allowed")
        self.assertEqual(allowed, {})


if __name__ == "__main__":
    unittest.main()
