"""Exercise the Linux CLI over a pseudo-terminal, including nonstandard baud."""

import json
import os
import select
import subprocess
import sys
import tempfile
import time
import unittest


@unittest.skipUnless(
    __name__ == "__main__", "Run via CTest with the built radar executable"
)
class Monitor(unittest.TestCase):
    def line(self, stream):
        self.assertTrue(select.select([stream], [], [], 3)[0], "Serial timeout")
        line = stream.readline()
        self.assertTrue(line, "Monitor exited early")
        return line

    def start(self, model, baud, *args):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        self.proc = subprocess.Popen(
            [BINARY, model, os.ttyname(slave), *args],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )
        self.addCleanup(self.stop)
        self.assertIn(f"at {baud}".encode(), self.line(self.proc.stderr))
        self.master = master

    def stop(self):
        self.proc.terminate()
        self.proc.wait(timeout=2)
        self.proc.stdout.close()
        self.proc.stderr.close()

    def report(self, data):
        os.write(self.master, data)
        result = json.loads(self.line(self.proc.stdout))
        self.assertFalse(select.select([self.master], [], [], 0)[0], "Unexpected TX")
        return result

    def test_tracking(self):
        self.start("LD2450", 256000)
        head = bytes.fromhex("AA FF 03 00")
        tail = bytes.fromhex("55 CC")
        os.write(self.master, b"noise" + head[:2])
        time.sleep(0.03)
        body = bytes.fromhex("0E 03 B1 86 10 00 40 01") + bytes(16)
        (target,) = self.report(head[2:] + body + tail)
        self.assertEqual(
            (target["x"], target["y"], target["velocity"]), (-782, 1713, -16)
        )
        self.assertEqual(self.report(head + bytes(24) + tail), [])

    def test_all_vehicles(self):
        self.start("LD2451", 115200)
        packet = bytes.fromhex("F4 F3 F2 F1 20 00 06 01")
        packet += bytes.fromhex("8A 28 00 3C 15 76 1E 01 3C 0F") * 3
        targets = self.report(packet + bytes.fromhex("F8 F7 F6 F5"))
        self.assertEqual([t["velocity"] for t in targets], [60, -60] * 3)

    def test_presence(self):
        self.start("LD2420", 256000, "256000")
        self.assertTrue(self.report(b"ON\r\n")[0]["valid"])
        self.assertEqual(self.report(b"Range 142\r\n")[0]["distance"], 142)
        self.assertEqual(self.report(b"OFF\r\n"), [])

    def test_reject_non_serial_paths(self):
        with tempfile.TemporaryDirectory() as directory:
            alias = os.path.join(directory, "ttyUSB0")
            os.symlink("/dev/null", alias)
            for path in ("/dev/null", "/dev/pts/../zero", alias, __file__):
                with self.subTest(path=path):
                    result = subprocess.run(
                        [BINARY, "LD2450", path], capture_output=True, timeout=2
                    )
                    self.assertEqual(result.returncode, 1)
                    self.assertIn(b"Unsupported serial device", result.stderr)

    def test_bad_arguments(self):
        for model, baud in [
            ("LD2450", "0"),
            ("LD2450", "115200x"),
            ("unknown", "9600"),
        ]:
            result = subprocess.run([BINARY, model, "/dev/null", baud], timeout=2)
            self.assertEqual(result.returncode, 2)


if __name__ == "__main__":
    BINARY = sys.argv.pop(1)
    unittest.main()
