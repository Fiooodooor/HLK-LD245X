"""Profile, recording, simulated UART and LD2420 desktop regressions."""

import struct
import tempfile
import time
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

from capture import Capture
from ld2420 import (
    DEFAULT,
    HEAD,
    IDS,
    TAIL,
    HardwareError,
    export,
    profile,
    settings,
    transaction,
)
from radar import END, REPORT, Decoder
from viewer import Viewer


class FakePort:
    """Return fragmented ACKs following unrelated bytes."""

    def __init__(self):
        self.timeout = 0
        self.write_timeout = None
        self.rx = bytearray()
        self.params = dict(
            zip(IDS, settings(profile(DEFAULT).find("ParamSetting").attrib))
        )
        self.commands = []
        self.refuse = None
        self.ignore = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        n = min(n, 3)
        result = self.rx[:n]
        del self.rx[:n]
        return bytes(result)

    def reset_input_buffer(self):
        self.rx.clear()

    def write(self, packet):
        assert packet.startswith(HEAD) and packet.endswith(TAIL)
        size, cmd = struct.unpack_from("<HH", packet, 4)
        assert size + 10 == len(packet)
        payload = packet[8:-4]
        self.commands.append((cmd, payload))
        data = b""
        if cmd == 255:
            assert payload == b"\1\0"
            data = b"\x02\0\x20\0"
        elif cmd == 0:
            data = b"\x06\0v1.5.4"
        elif cmd == 8:
            address = struct.unpack("<H", payload)[0]
            data = struct.pack("<I", self.params[address])
        elif cmd == 7:
            address, value = struct.unpack("<HI", payload)
            if not self.ignore and self.refuse != cmd:
                self.params[address] = value
        elif cmd not in (254, 0x12):
            raise AssertionError(f"Unexpected command {cmd}")
        self.rx.extend(
            b"\x91ON\r\n"
            + HEAD
            + struct.pack("<HHH", 4 + len(data), cmd + 256, int(self.refuse == cmd))
            + data
            + TAIL
        )
        return len(packet)


class Transactions(unittest.TestCase):
    def setUp(self):
        self.port = FakePort()

    def test_change_only_differences_in_order(self):
        port = self.port
        previous = transaction(port, "read")
        self.assertEqual(previous[0], "v1.5.4")
        self.assertEqual(previous[1][:4], (0, 12, 30, 60000))
        self.assertEqual([cmd for cmd, _ in port.commands[:3]], [255, 255, 0])
        modified = list(previous[1])
        modified[:4] = 14, 15, 20, 1234
        modified[-1] = 5432
        updated = transaction(port, "write", previous, tuple(modified))
        self.assertEqual(tuple(modified), updated[1])
        self.assertEqual(
            [struct.unpack("<HI", p) for cmd, p in port.commands if cmd == 7],
            [(1, 15), (0, 14), (4, 20), (16, 1234), (47, 5432)],
        )
        self.assertEqual(port.commands[-1], (254, b""))
        self.assertEqual(port.timeout, 0)
        self.assertIsNone(port.write_timeout)

    def test_refusal_closes_session(self):
        self.port.refuse = 8
        with self.assertRaises(HardwareError):
            transaction(self.port, "read")
        self.assertEqual(self.port.commands[-1][0], 254)

    def test_stale_before_write_and_failed_verification(self):
        port = self.port
        previous = transaction(port, "read")
        desired = (1,) + previous[1][1:]
        port.params[0] = 2
        with self.assertRaisesRegex(HardwareError, "changed"):
            transaction(port, "write", previous, desired)
        self.assertNotIn(7, [cmd for cmd, _ in port.commands])
        port.params[0] = 0
        port.ignore = True
        with self.assertRaisesRegex(HardwareError, "Readback"):
            transaction(port, "write", previous, desired)
        self.assertEqual(port.commands[-1][0], 254)

    def test_output_modes(self):
        for mode, code in (("energy", 4), ("status", 100)):
            transaction(self.port, mode)
            self.assertEqual(
                self.port.commands[-2], (0x12, bytes([0, 0, code, 0, 0, 0]))
            )

    def test_invalid_settings_send_nothing(self):
        for wrong in [(15, 0, 30), (0, 15, 256), (0, 16, 30)]:
            with self.assertRaises(ValueError):
                transaction(self.port, "write", ("v1", ()), wrong + (0,) * 32)
        self.assertFalse(self.port.commands)


class FilesAndSamples(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "test"

    def test_profile(self):
        root = profile(DEFAULT)
        root.find("DataReplay").set("SaveFilePath", r"Z:\not-accessed")
        values = settings(root.find("ParamSetting").attrib)
        self.assertEqual(len(values), 35)
        self.assertEqual(values[19], 40000)
        export(self.path, root, (1,) + values[1:], (2, 7, 9), 115200)
        saved = profile(self.path)
        self.assertEqual(saved.get("BaudRate"), "115200")
        self.assertEqual(saved.find("ParamSetting").get("GateMin"), "1")
        self.assertEqual(saved.find("NoiseScan").get("ScanTime"), "9")
        self.assertEqual(
            saved.find("DataReplay").get("SaveFilePath"), r"Z:\not-accessed"
        )

    def test_invalid_xml(self):
        for content in [
            b"<!DOCTYPE x><AppConfig/>",
            b"<AppConfig/>",
            b"x" * 65537,
            DEFAULT.read_bytes().replace(b"60000", b"-1"),
        ]:
            self.path.write_bytes(content)
            with self.assertRaises(ValueError):
                profile(self.path)

    def test_raw_and_sketch(self):
        values = tuple(i * 4000 for i in range(16))
        packet = REPORT + struct.pack("<HBH16H", 35, 1, 234, *values) + END
        d = Decoder("LD2420", "Radar UART")
        d.feed(packet[:23], 0)
        self.assertFalse(d.energies)
        d.feed(packet[23:] + packet, 1)
        self.assertEqual(d.energies, [values, values])
        self.assertEqual(d.targets(1)[0].distance, 2.34)
        d = Decoder("LD2420", "Arduino")
        d.feed(
            b"Gates: 1 2\r\nGates: "
            + b" ".join(str(v).encode() for v in values)
            + b"\r\nOFF\r\n",
            0,
        )
        self.assertEqual(d.energies, [values])
        self.assertFalse(d.targets(0))

    def test_scan_roundtrip(self):
        capture = Capture("Demo", 6, 7, 2)
        for t in (5, 5.75, 7):
            self.assertTrue(capture.add(t, range(16)))
        self.assertFalse(capture.add(7.1, range(16)))
        capture.save(self.path)
        result = Capture.load(self.path)
        self.assertEqual(result.source, "Demo")
        self.assertEqual(result.rows, capture.rows)
        self.assertEqual(result.rows[-1], (2.0, (6, 7)))
        for line in ["nan,Demo,1", "1,Demo,1", "0,Demo,65536", "0,Demo,1\n1,Arduino,3"]:
            self.path.write_text("seconds,source,gate0\n" + line, encoding="utf-8")
            with self.assertRaises(ValueError):
                Capture.load(self.path)


class Desktop(unittest.TestCase):
    def test_studio(self):
        root = tk.Tk()
        root.withdraw()
        viewer = Viewer(root, "LD2420")
        root.after_cancel(viewer.timer)
        viewer.show_studio()
        s = viewer.studio
        s.window.attributes("-alpha", 0)
        self.addCleanup(viewer.close)
        self.addCleanup(setattr, s, "scanning", False)
        self.addCleanup(setattr, s, "unsaved", False)
        root.update()
        now = time.monotonic()
        s.tick(now)
        self.assertTrue(s.live.find_all())
        self.assertEqual(s.options(), (6, 7, 20))
        self.assertEqual(s.values()[:3], (0, 12, 30))
        s.command("write")
        self.assertIsNone(s.pending)
        s.show("Noise scan")
        s.toggle_scan()
        s.tick(now + 0.2)
        s.tick(now + 0.4)
        s.toggle_scan()
        self.assertEqual(len(s.capture.rows), 2)
        s.show("Replay")
        root.update()
        s.tick(now + 0.6)
        self.assertTrue(s.plot.find_all())
        s.show("Settings")
        with patch("studio.messagebox.askyesno", return_value=False):
            self.assertFalse(s.discard())
        s.unsaved = False
        viewer.disconnect()
        self.assertIsNone(s.snapshot)
