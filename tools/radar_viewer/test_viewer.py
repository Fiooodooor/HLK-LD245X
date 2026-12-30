"""Wire examples and desktop smoke tests. No physical serial device is opened."""

import os
import time
import tkinter as tk
import unittest
from unittest.mock import patch

import serial

from radar import MODELS, STALE, Decoder, Target, default_baud
from viewer import Viewer

SKETCH = b"T:1:x=-3000:y=+4000:v=-125:d=5000:l=-37:valid=1\r\n"
TRACK = bytes.fromhex("AA FF 03 00 0E 03 B1 86 10 00 40 01") + bytes(16) + b"\x55\xcc"
CARS = bytes.fromhex(
    "F4 F3 F2 F1 0C 00 02 01 8A 28 00 3C 15 76 1E 01 3C 0F F8 F7 F6 F5"
)
IDLE = bytes.fromhex("F4 F3 F2 F1 00 00 F8 F7 F6 F5")
ENERGY = (
    bytes.fromhex("F4 F3 F2 F1 23 00 01 2C 01")
    + bytes(32)
    + bytes.fromhex("F8 F7 F6 F5")
)


class Reports(unittest.TestCase):
    def test_baud(self):
        for model in MODELS:
            self.assertEqual(default_baud(model, "Arduino"), 115200)
        self.assertEqual(default_baud("LD2450", "Radar UART"), 256000)
        self.assertEqual(default_baud("LD2451", "Radar UART"), 115200)

    def test_arduino_slots_and_expiry(self):
        d = Decoder("LD2450", "Arduino")
        d.feed(b"Starting\r\n" + SKETCH[:4], 0)
        self.assertEqual(d.targets(0), [])
        d.feed(SKETCH[4:], 0)
        (target,) = d.targets(0)
        self.assertEqual((target.distance, target.speed), (5, -1.25))
        self.assertAlmostEqual(target.angle, -36.87, places=2)
        d.feed(SKETCH.replace(b"T:1", b"T:2"), 1)
        self.assertEqual([t.slot for t in d.targets(1)], [1, 2])
        self.assertEqual([t.slot for t in d.targets(STALE)], [2])
        d.feed(SKETCH.replace(b"T:1", b"T:2").replace(b"valid=1", b"valid=0"), 2)
        self.assertEqual(d.targets(2), [])

    def test_vehicle_sketch_uses_polar_fields(self):
        d = Decoder("LD2451", "Arduino")
        d.feed(b"Approaching vehicle\r\nT:4:x=+39:y=+7:v=+60:d=40:l=10:valid=1\r\n", 0)
        self.assertEqual(d.targets(0), [Target(4, 40, 10, 60)])

    def test_raw_packets_at_every_split(self):
        for model, report, count in (
            ("LD2450", TRACK, 1),
            ("LD2451", CARS, 2),
            ("LD2420", ENERGY, 1),
        ):
            for cut in range(1, len(report)):
                with self.subTest(model=model, cut=cut):
                    d = Decoder(model, "Radar UART")
                    d.feed(b"\xfd\xfc\xfb\xfa" + report[:cut], 0)
                    self.assertFalse(d.targets(0))
                    d.feed(report[cut:], 1)
                    self.assertEqual(len(d.targets(1)), count)
                    self.assertFalse(d.buffer)

    def test_sign_and_resolution(self):
        d = Decoder("LD2450", "Radar UART")
        d.feed(TRACK, 1)
        (target,) = d.targets(1)
        self.assertAlmostEqual(target.distance, 1.883, delta=0.005)
        self.assertLess(target.angle, 0)
        self.assertEqual(target.speed, -0.16)
        d.feed(TRACK[:4] + bytes(24) + TRACK[-2:], 1)
        self.assertFalse(d.targets(1))

    def test_vehicle_resync(self):
        d = Decoder("LD2451", "Radar UART")
        d.feed(CARS[:-1] + b"\0" + CARS[:4] + b"\xff\xff" + CARS, 0)
        targets = [Target(0, 40, 10, 60), Target(1, 30, -10, -60)]
        self.assertEqual(d.targets(0), targets)
        d.feed(CARS[:10] + b"\xff" + CARS[11:], 1)
        self.assertEqual(d.last, 0)
        d.feed(CARS + CARS[:4] + b"\x02\0\0\0" + CARS[-4:], 1)
        self.assertFalse(d.targets(1))

    def test_vehicle_idle_at_every_split(self):
        for cut in range(1, len(IDLE)):
            with self.subTest(cut=cut):
                d = Decoder("LD2451", "Radar UART")
                d.feed(CARS, 0)
                d.feed(IDLE[:cut], 0.5)
                self.assertEqual(len(d.targets(0.5)), 2)
                self.assertEqual(d.last, 0)
                d.feed(IDLE[cut:], 1)
                self.assertEqual(d.targets(1), [])
                self.assertEqual(d.last, 1)
                self.assertFalse(d.buffer)

    def test_vehicle_idle_resync(self):
        d = Decoder("LD2451", "Radar UART")
        d.feed(CARS, 0)
        targets = [Target(0, 40, 10, 60), Target(1, 30, -10, -60)]
        d.feed(IDLE[:-1] + b"\0", 0.5)
        self.assertEqual(d.targets(0.5), targets)
        self.assertEqual(d.last, 0)
        d.feed(IDLE, 1)
        self.assertEqual(d.targets(1), [])
        self.assertEqual(d.last, 1)
        d.feed(CARS, 1.5)
        self.assertEqual(d.targets(1.5), targets)
        self.assertEqual(d.last, 1.5)

    def test_presence(self):
        d = Decoder("LD2420", "Radar UART")
        d.feed(b"ON\r\nRange 151\r\n", 0)
        self.assertEqual(d.targets(0), [Target(0, 1.51)])
        d.feed(b"OFF\r\nRange 30\r\n", 0)
        self.assertFalse(d.targets(0))
        d.feed(ENERGY, 1)
        self.assertEqual(d.targets(1), [Target(0, 3)])
        d = Decoder("LD2420", "Arduino")
        d.feed(b"Gate 0 energy = 100\r\nON, distance (cm) = 220\r\n", 0)
        self.assertEqual(d.targets(0), [Target(0, 2.2)])

    def test_noise_is_bounded(self):
        for source in ("Arduino", "Radar UART"):
            d = Decoder("LD2420", source)
            d.feed(b"x" * 10000, 0)
            self.assertLessEqual(len(d.buffer), 160)
            self.assertIsNone(d.last)


class Desktop(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.viewer = Viewer(self.root)
        self.addCleanup(self.viewer.close)

    def step(self):
        self.root.after_cancel(self.viewer.timer)
        self.viewer.tick()

    def test_demo(self):
        self.root.attributes("-alpha", 0)
        self.root.deiconify()
        self.root.update()
        for model in MODELS:
            self.viewer.model.set(model)
            self.viewer.configure()
            self.step()
            self.assertIsNone(self.viewer.device)
            self.assertGreater(len(self.viewer.canvas.find_all()), 10)

    @patch("viewer.ports", return_value=["test"])
    def test_serial(self, _ports):
        v = self.viewer
        v.source.set("Arduino")
        v.configure()
        v.port.set("test")
        loop = serial.serial_for_url("loop://", timeout=0)
        with patch("serial.Serial", return_value=loop) as open_port:
            v.toggle()
            open_port.assert_called_once_with("test", 115200, timeout=0)
            loop.write(SKETCH)
            self.step()
            self.assertEqual(v.decoder.targets(time.monotonic())[0].slot, 1)
            v.toggle()
            self.assertFalse(loop.is_open)
        with patch("serial.Serial", side_effect=serial.SerialException("port busy")):
            v.toggle()
            self.assertIn("port busy", v.status)
            self.assertIsNone(v.device)

    @unittest.skipUnless(hasattr(os, "openpty"), "Requires POSIX pseudo terminals")
    @patch("viewer.ports", return_value=[])
    def test_posix_port(self, _ports):
        master, slave = os.openpty()
        try:
            v = self.viewer
            v.source.set("Radar UART")
            v.model.set("LD2451")
            v.configure()
            v.port.set(os.ttyname(slave))
            v.toggle()
            self.assertIsNotNone(v.device, v.status)
            os.write(master, CARS)
            deadline = time.monotonic() + 2
            while v.decoder.last is None and time.monotonic() < deadline:
                self.step()
                time.sleep(0.01)
            self.assertEqual(len(v.decoder.targets(time.monotonic())), 2)
            v.disconnect()
        finally:
            os.close(slave)
            os.close(master)


if __name__ == "__main__":
    unittest.main()
