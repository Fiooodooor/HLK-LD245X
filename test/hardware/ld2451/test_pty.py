"""Linux CLI test. A PTY emulates the radar. No physical serial port."""

import json
import os
import select
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from protocol import request
from test_uart import A0, FE, FF, frame


@unittest.skipUnless(
    sys.platform.startswith("linux"), "requires Linux PTY and pySerial"
)
class Integration(unittest.TestCase):
    def exercise(self, script, code, blocks=3):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "experiment"
            master, slave = os.openpty()
            try:
                cmd = [
                    sys.executable,
                    str(Path(__file__).with_name("uart.py")),
                    "--port",
                    os.ttyname(slave),
                    "--out",
                    str(out),
                    "--guard-ms",
                    "20",
                    "--blocks",
                    str(blocks),
                    "--gaps",
                    "3",
                    "--timeout-ms",
                    "300",
                    "--late-ms",
                    "700",
                ]
                with subprocess.Popen(
                    cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE
                ) as proc:
                    try:
                        for name, response in script:
                            data = b""
                            while len(data) < len(request(name)):
                                self.assertTrue(
                                    select.select([master], [], [], 8)[0], name
                                )
                                data += os.read(master, 1024)
                            self.assertEqual(data, request(name))
                            if response == "stop":
                                proc.send_signal(signal.SIGINT)
                                response = A0
                            if response == "late":
                                time.sleep(0.45)
                                response = A0
                            if response:
                                os.write(master, frame(response)[:6])
                                time.sleep(0.003)
                                os.write(master, frame(response)[6:])
                        _, errs = proc.communicate(timeout=8)
                        self.assertEqual(proc.returncode, code, errs.decode())
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                return json.loads((out / "summary.json").read_text(encoding="utf-8"))
            finally:
                os.close(master)
                os.close(slave)

    def test_real_serial_driver(self):
        r = self.exercise(
            [("FF", FF), ("A0", A0), ("A0", "late"), ("A0", None), ("FE", FE)], 1
        )
        self.assertEqual(r["A0"]["outcomes"], {"on_time": 1, "late": 1, "silent": 1})
        self.assertEqual(r["state"], "complete")

    def test_clean_run(self):
        r = self.exercise([("FF", FF), ("A0", A0), ("FE", FE)], 0, blocks=1)
        self.assertEqual(r["A0"]["outcomes"], {"on_time": 1})
        self.assertEqual(r["state"], "complete")

    def test_stop(self):
        r = self.exercise([("FF", FF), ("A0", "stop"), ("FE", FE)], 130)
        self.assertEqual(r["state"], "interrupted")
        self.assertEqual(r["A0"]["n"], 1)
        self.assertEqual(r["controls"]["FE"]["outcomes"], {"on_time": 1})
