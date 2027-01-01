"""Read-only LD2451 ACK reliability test, Python 3.10+."""

import argparse
import csv
import json
import platform
import random
import signal
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from metrics import Stats
from protocol import Decoder, classify, request

MS = 1_000_000
FIELDS = (
    "id session block position command previous gap_ms actual_gap_ms tx_interval_ms "
    "tx_ns write_ms first_rx_ms rx_bytes outcome latency_ms ack_payload events"
).split()


def schedule(gaps, blocks, seed):
    rng = random.Random(seed)
    for block in range(1, blocks + 1):
        order = list(gaps)
        rng.shuffle(order)
        for pos, gap in enumerate(order, 1):
            yield block, pos, gap


def utc():
    return datetime.now(timezone.utc).isoformat()


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


class Bench:
    def __init__(
        self, port, args, raw, table, clock=time.monotonic_ns, sleep=time.sleep
    ):
        self.port, self.args = port, args
        self.raw, self.table = raw, csv.DictWriter(table, FIELDS)
        self.table.writeheader()
        self.now, self.sleep = clock, sleep
        self.decoder, self.stats = Decoder(), Stats()
        self.seq = self.session = 0
        self.previous, self.last_tx, self.last_end = "", None, None
        self.stop = False
        self.idle_events = Counter()

    def log(self, ns, kind, **values):
        self.raw.write(
            json.dumps(
                dict(ns=ns, id=self.seq, kind=kind, **values), separators=(",", ":")
            )
            + "\n"
        )

    def read(self, phase):
        available = self.port.in_waiting
        if not available:
            return None
        data = self.port.read(min(available, 4096))
        stamp = self.now()
        if not data:
            return None
        self.log(stamp, "RX", phase=phase, hex=data.hex())
        return stamp, len(data), list(self.decoder.feed(data, stamp))

    def idle(self, until, cancellable=False):
        # Read through pauses. Never flush the input queue between probes.
        while True:
            batch = self.read("idle")
            if batch:
                for event in batch[2]:
                    kind = "orphan_ack" if event.kind == "ack" else event.kind
                    self.idle_events[kind] += 1
                    extra = {}
                    if (
                        kind == "orphan_ack"
                        and self.previous
                        and self.last_tx is not None
                    ):
                        extra = dict(
                            previous=self.previous,
                            since_tx_ms=(event.end - self.last_tx) / MS,
                            matches_previous=classify(
                                event, self.previous, self.last_tx
                            )
                            == "valid",
                        )
                    self.log(
                        event.end,
                        kind,
                        start_ns=event.start,
                        body=event.body.hex(),
                        **extra,
                    )
            left = until - self.now()
            if left <= 0 or (cancellable and self.stop):
                return
            if not batch:
                self.sleep(min(0.001, left / 1e9))

    def exchange(self, name, gap=None, block=0, position=0):
        if gap is not None:
            self.idle(self.last_end + gap * MS, cancellable=True)
        else:
            self.idle(self.now())
        if self.stop and name == "A0":
            return None
        self.seq += 1
        frame = request(name)
        start = self.now()
        try:
            written = self.port.write(frame)
        except Exception:
            self.log(start, "TX_error", requested=frame.hex())
            raise
        sent = self.now()
        self.log(
            start,
            "TX",
            hex=frame[:written].hex(),
            write_end_ns=sent,
            command=name,
            session=self.session,
            block=block,
            position=position,
            gap_ms=gap,
        )
        if written != len(frame):
            raise OSError("short UART write")
        deadline = start + self.args.timeout_ms * MS
        limit = deadline + self.args.late_ms * MS
        first, ack, count, marks = None, None, 0, Counter()
        while True:
            batch = self.read("waiting")
            if batch:
                stamp, size, events = batch
                if stamp <= limit:
                    count += size
                    if first is None:
                        first = stamp
                for event in events:
                    kind = classify(event, name, start)
                    if event.end > limit:
                        kind = "after_window"
                    elif kind == "valid":
                        if ack is not None:
                            kind = "duplicate"
                        else:
                            ack = event
                            continue
                    marks[kind] += 1
                    self.log(
                        event.end, kind, start_ns=event.start, body=event.body.hex()
                    )
            left = limit - self.now()
            if ack is not None or left <= 0:
                break
            if not batch:
                self.sleep(min(0.001, left / 1e9))
        if ack:
            outcome = "on_time" if ack.end <= deadline else "late"
        elif marks["negative_status"]:
            outcome = "negative_status"
        else:
            outcome = "rx_no_valid_ack" if count else "silent"
        row = dict(
            id=self.seq,
            session=self.session,
            block=block,
            position=position,
            command=name,
            previous=self.previous,
            gap_ms="" if gap is None else gap,
            actual_gap_ms="" if self.last_end is None else (start - self.last_end) / MS,
            tx_interval_ms="" if self.last_tx is None else (start - self.last_tx) / MS,
            tx_ns=start,
            write_ms=(sent - start) / MS,
            first_rx_ms="" if first is None else (first - start) / MS,
            rx_bytes=count,
            outcome=outcome,
            latency_ms=(ack.end - start) / MS if ack else "",
            ack_payload=ack.body.hex() if ack else "",
            events=json.dumps(marks),
        )
        self.table.writerow(row)
        self.log(self.now(), "result", outcome=outcome, latency_ms=row["latency_ms"])
        self.stats.add(row)
        self.previous, self.last_tx, self.last_end = (
            name,
            start,
            ack.end if ack else limit,
        )
        return outcome

    def run(self):
        a = self.args
        self.idle(self.now() + a.guard_ms * MS)
        plan = iter(schedule(a.gaps, a.blocks, a.seed))
        remaining = a.blocks * len(a.gaps)
        while remaining and not self.stop:
            self.session += 1
            try:
                opened = self.exchange("FF")
                if opened not in ("on_time", "late"):
                    raise RuntimeError(
                        "FF not confirmed, no probes sent in this session"
                    )
                for _ in range(min(remaining, a.session_size)):
                    if self.stop:
                        break
                    block, position, gap = next(plan)
                    outcome = self.exchange("A0", gap, block, position)
                    if outcome is None:
                        break
                    remaining -= 1
                    if outcome not in ("on_time", "late"):
                        # Isolate unresolved A0 before asking the same question again.
                        break
            finally:
                self.idle(self.now() + a.guard_ms * MS)
                closed = self.exchange("FE")
                self.idle(self.now() + a.guard_ms * MS)
                if closed not in ("on_time", "late"):
                    raise RuntimeError("FE not confirmed, verify radar session state")
            self.checkpoint("running")
            print(f"session {self.session}, A0 remaining {remaining}", flush=True)

    def checkpoint(self, state, error=None):
        data = dict(
            state=state,
            utc=utc(),
            error=error,
            idle_events=dict(self.idle_events),
            **self.stats.report(),
        )
        save(self.args.out / "summary.json", data)
        return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="e.g. COM5 or /dev/ttyUSB0")
    parser.add_argument("--out", required=True, type=Path, help="new directory")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--blocks", type=int, default=1000, help="trials per gap")
    parser.add_argument(
        "--gaps",
        type=int,
        nargs="+",
        default=[0, 20, 70, 100, 200],
        help="minimum ms from previous valid ACK to start of A0 write",
    )
    parser.add_argument("--seed", type=int, default=2451)
    parser.add_argument("--session-size", type=int, default=50)
    parser.add_argument("--timeout-ms", type=int, default=1000)
    parser.add_argument(
        "--late-ms", type=int, default=250, help="additional receive window"
    )
    parser.add_argument(
        "--guard-ms", type=int, default=250, help="pause before and after FE"
    )
    parser.add_argument("--note", default="", help="adapter, firmware, setup")
    a = parser.parse_args()
    if (
        min(a.baud, a.blocks, a.session_size, a.timeout_ms, a.guard_ms) <= 0
        or a.late_ms < 0
        or min(a.gaps) < 0
        or len(set(a.gaps)) != len(a.gaps)
    ):
        parser.error("invalid timing, duplicate gaps or non-positive count")
    try:
        import serial
    except ImportError:
        parser.error("install pyserial from requirements.txt")
    if a.out.exists():
        parser.error("output already exists, choose another directory")
    a.out.mkdir(parents=True)
    save(
        a.out / "run.json",
        dict(
            vars(a),
            out=str(a.out),
            start_utc=utc(),
            monotonic_ns=time.monotonic_ns(),
            system=platform.platform(),
            python=sys.version,
            pyserial=serial.VERSION,
        ),
    )
    with (
        (a.out / "raw.jsonl").open("x", encoding="utf-8", buffering=1) as raw,
        (a.out / "attempts.csv").open(
            "x", encoding="utf-8", newline="", buffering=1
        ) as table,
    ):
        port = serial.Serial(
            port=None,
            baudrate=a.baud,
            timeout=0,
            write_timeout=1,
            bytesize=8,
            parity="N",
            stopbits=1,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        port.port = a.port
        port.dtr = port.rts = False
        bench = Bench(port, a, raw, table)

        def stop(*_):
            bench.stop = True

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        try:
            with port:
                bench.run()
        except Exception as exc:
            bench.checkpoint("error", str(exc))
            print(f"Aborted: {exc}. Check session state and raw log.", file=sys.stderr)
            return 2
        result = bench.checkpoint("interrupted" if bench.stop else "complete")
        print(json.dumps(result["A0"], indent=2))
        if bench.stop:
            return 130
        return int(
            any(
                g["deadline_misses"]
                for g in [result["A0"], *result["controls"].values()]
            )
        )


if __name__ == "__main__":
    sys.exit(main())
