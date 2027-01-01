import csv
import io
import json
import random
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import baseline
import protocol as p
from metrics import Stats, interval, rebuild
from uart import MS, Bench, schedule

FF = "ff 01 00 00 01 00 00 00"
A0 = "a0 01 00 00 51 24 13 01 14 01 07 25"
FE = "fe 01 00 00"


def frame(body, head=p.CMD):
    b = bytes.fromhex(body)
    return head + len(b).to_bytes(2, "little") + b + p.TAIL[head]


class Logs(unittest.TestCase):
    def test_published_traces(self):
        report = baseline.audit(Path(__file__).parent)
        wire = report["wire"]
        self.assertEqual(wire["all_rows"]["attempts"], 571)
        self.assertEqual(wire["all_rows"]["retries_ok"], 19)
        self.assertEqual(
            wire["all_rows"]["latency_ms"],
            {"p50": 39, "p95": 71, "p99": 81, "p100": 83},
        )
        self.assertEqual(
            wire["categories"],
            {"ok": 547, "negative_control": 4, "inconclusive": 1, "unexpected": 19},
        )
        self.assertEqual(wire["excluding_controls"]["attempts"], 567)
        first = wire["first_attempts_excluding_controls"]
        self.assertEqual((first["no_valid_ack"], first["attempts"]), (20, 548))
        follow = report["followup"]
        self.assertEqual(
            [(b["gap_ms"], b["ack_ok"], b["attempts"]) for b in follow["a0_batches"]],
            [(70, 25, 25), (200, 24, 25)],
        )
        (failed,) = [row for row in follow["failed"] if row["cmd"] == "A0"]
        self.assertEqual((failed["rx"], failed["late_rx"]), (0, 0))

    def test_control_context_and_retries(self):
        rows, _ = baseline.parse(
            f"""+12s 115200 fe 00 OK {FE} 22 ms
+13s 115200 a3 00 FAIL 1000 ms
+13s outside session 0.35 no positive ACK
+14s 115200 ff 00 01 00 OK {FF} 54 ms
+14s 115200 a3 00 FAIL 1000 ms
+15s 115200 a0 00 FAIL 1004 ms
+15s retry 0xa0
+15s 115200 a0 00 OK {A0} 42 ms
+15s RX 115200 30 idle 3 moving 0""".splitlines()
        )
        self.assertEqual(
            [r["category"] for r in rows if not r["ok"]],
            ["negative_control", "inconclusive", "unexpected"],
        )
        self.assertEqual(baseline.summarize(rows)["retries_ok"], 1)

    def test_redaction_and_result(self):
        rows, batches = baseline.parse(
            f"""115200 a5 00 01 00 OK a5 01 00 00 [redacted] 30 ms
115200 a0 00 OK {A0} 83 ms
115200 ff 00 01 00 OK {FF} 39 ms
115200 a0 00 FAIL 1005 ms
RECEIVED during 0 late 0 ACK type False
RESULT 0.2 0 1""".splitlines()
        )
        self.assertEqual(rows[-1]["late_rx"], 0)
        self.assertEqual(batches[0]["attempts"], 1)
        self.assertEqual(batches[0]["gap_ms"], 200)
        self.assertIsNone(batches[0]["latency_ms"]["p99"])

    def test_reject_inconsistent(self):
        for line in [
            "115200 a0 00 OK fe 01 00 00 1 ms",
            "115200 ff 00 FAIL ? ms",
            "retry 0xfe",
            "RESULT 0.2 1 1",
            "115200 fe 00 OK fe 01 01 00 1 ms",
        ]:
            with self.subTest(line=line), self.assertRaises(ValueError):
                baseline.parse([f"115200 fe 00 OK {FE} 69 ms", line])

    def test_csv_crosscheck(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            for name in ("wire", "followup"):
                (base / (name + ".log")).write_text(f"115200 a0 00 OK {A0} 39 ms\n")
            csvfile = base / "commands.csv"
            header = "hex,attempts,ack_ok,no_valid_ack,retries\n"
            csvfile.write_text(header + "A0,1,1,0,0\n")
            self.assertEqual(baseline.audit(base)["wire"]["all_rows"]["ack_ok"], 1)
            csvfile.write_text(header + "A0,2,1,1,1\n")
            with self.assertRaises(ValueError):
                baseline.audit(base)


class Frames(unittest.TestCase):
    def test_allowlist(self):
        for name, body in {
            "FF": "0400ff000100",
            "A0": "0200a000",
            "FE": "0200fe00",
        }.items():
            self.assertEqual(p.request(name).hex(), "fdfcfbfa" + body + "04030201")
        for code in set(range(256)) - {0xFF, 0xFE, 0xA0}:
            with self.assertRaises(KeyError):
                p.request(f"{code:02X}")

    def test_split_stale(self):
        raw = frame(A0)
        for i in range(1, len(raw)):
            dec = p.Decoder()
            self.assertEqual(list(dec.feed(raw[:i], 1)), [])
            (event,) = dec.feed(raw[i:], 3)
            self.assertEqual(p.classify(event, "A0", 2), "stale")
            self.assertEqual(p.classify(event, "A0", 1), "valid")

    def test_resync_and_reports(self):
        raw = (
            b"\x00\xfd"
            + frame("", p.DATA)
            + p.CMD
            + b"\xff\xff"
            + frame(A0)[:-1]
            + b"\x11"
            + p.CMD
            + b"\x3f\0xxx"
            + frame(A0)
            + frame(FE)
        )
        for seed in range(20):
            dec, rng, events, i = p.Decoder(), random.Random(seed), [], 0
            while i < len(raw):
                j = i + rng.randrange(1, 21)
                events.extend(dec.feed(raw[i:j], i))
                i = j
            kinds = [p.classify(e, "A0", 0) for e in events]
            self.assertEqual(kinds.count("valid"), 1)
            for k in (
                "other_command",
                "report",
                "bad_length",
                "bad_footer",
                "truncated",
            ):
                self.assertIn(k, kinds)

    def test_wrong_payload(self):
        for b, kind in [
            (FE, "other_command"),
            (A0.replace("a0 01", "a0 00"), "other_command"),
            ("a0 01 01 00", "negative_status"),
            (A0[:11], "bad_payload_size"),
            (A0.replace("51 24", "50 24"), "wrong_model"),
        ]:
            (event,) = p.Decoder().feed(frame(b), 1)
            self.assertEqual(p.classify(event, "A0", 0), kind)


class Fake:
    def __init__(self, scripts):
        self.scripts = iter(scripts)
        self.writes, self.queued, self.now = [], [], 0

    def write(self, data):
        self.writes.append(data)
        for delay, rx in next(self.scripts):
            self.queued.append((self.now + delay * MS, rx))
        self.queued.sort()
        return len(data)

    def sleep(self, seconds):
        self.now += max(1, round(seconds * 1e9))

    @property
    def in_waiting(self):
        if self.queued and self.queued[0][0] <= self.now:
            return len(self.queued[0][1])
        return 0

    def read(self, size):
        return self.queued.pop(0)[1]


class Experiment(unittest.TestCase):
    def bench(self, scripts, blocks=1):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        a = SimpleNamespace(
            guard_ms=5,
            late_ms=5,
            timeout_ms=10,
            blocks=blocks,
            gaps=[2],
            seed=2,
            session_size=50,
            out=Path(d.name),
        )
        self.raw, self.table, self.fake = io.StringIO(), io.StringIO(), Fake(scripts)
        return Bench(
            self.fake, a, self.raw, self.table, lambda: self.fake.now, self.fake.sleep
        )

    def test_deadlines(self):
        for delay, result in [
            (10, "on_time"),
            (11, "late"),
            (15, "late"),
            (16, "silent"),
        ]:
            with self.subTest(delay=delay):
                b = self.bench([[(delay, frame(A0))]])
                b.last_end = 0
                self.assertEqual(b.exchange("A0", gap=0), result)
                self.assertEqual(
                    b.stats.report()["A0"]["deadline_misses"], int(delay > 10)
                )

    def test_read_finishing_after_window(self):
        # The host can wake up after the deadline with a response already queued.
        for reply in [frame(A0), frame("a0 01 01 00")]:
            b = self.bench([[(16, reply)]])
            b.last_end = 0
            b.sleep = lambda seconds: self.fake.sleep(0.017)
            self.assertEqual(b.exchange("A0", gap=0), "silent")
            self.assertIn("after_window", self.raw.getvalue())

    def test_recovery(self):
        entry, exit_ = [(1, frame(FF))], [(1, frame(FE))]
        b = self.bench(
            [
                entry,
                [(16, frame(A0))],
                exit_,
                entry,
                [(2, frame(A0)[:7]), (12, frame(A0)[7:])],
                exit_,
            ],
            2,
        )
        b.run()
        rows = list(csv.DictReader(self.table.getvalue().splitlines()))
        self.assertEqual(rebuild(io.StringIO(self.table.getvalue())), b.stats.report())
        self.assertEqual([r["command"] for r in rows], ["FF", "A0", "FE"] * 2)
        self.assertEqual(rows[1]["outcome"], "silent")
        self.assertEqual(rows[4]["outcome"], "late")
        self.assertEqual(float(rows[4]["actual_gap_ms"]), 2)
        self.assertEqual(float(rows[4]["latency_ms"]), 12)
        self.assertEqual(b.idle_events["orphan_ack"], 1)
        events = [json.loads(s) for s in self.raw.getvalue().splitlines()]
        self.assertEqual(
            [bytes.fromhex(e["hex"]) for e in events if e["kind"] == "TX"],
            self.fake.writes,
        )
        self.assertEqual(b.stats.report()["A0"]["no_valid_ack"], 1)

    def test_control_failure(self):
        b = self.bench([[], [(1, frame(FE))]])
        with self.assertRaisesRegex(RuntimeError, "FF"):
            b.run()
        self.assertEqual(self.fake.writes, [p.request("FF"), p.request("FE")])
        b = self.bench([[(1, frame(FF))], [(1, frame(A0))], []])
        with self.assertRaisesRegex(RuntimeError, "FE"):
            b.run()

    def test_reports_noise_negative_status(self):
        b = self.bench(
            [
                [(1, frame("", p.DATA) + frame(FF))],
                [(1, frame("a0 01 01 00"))],
                [(1, frame(A0) * 2)],
            ]
        )
        b.last_end = 0
        self.assertEqual(b.exchange("A0", gap=0), "rx_no_valid_ack")
        self.assertEqual(b.exchange("A0", gap=0), "negative_status")
        self.assertEqual(b.exchange("A0", gap=0), "on_time")
        self.assertIn("duplicate", self.raw.getvalue())

    def test_balanced_reproducible(self):
        gaps = [0, 70, 100, 200]
        trials = list(schedule(gaps, 10, 123))
        self.assertEqual(trials, list(schedule(gaps, 10, 123)))
        self.assertNotEqual(trials, list(schedule(gaps, 10, 124)))
        for i in range(1, 11):
            self.assertEqual(sorted(g for k, _, g in trials if k == i), gaps)

    def test_empty_and_wilson(self):
        self.assertIsNone(Stats().report()["A0"]["valid_latency_ms"])
        self.assertAlmostEqual(interval(0, 1000)[1], 0.003827, places=5)
        self.assertAlmostEqual(interval(4, 10)[0], 0.16818, places=5)


if __name__ == "__main__":
    unittest.main()
