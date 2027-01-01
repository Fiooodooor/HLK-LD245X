"""Offline audit of the published LD2451 wire.log and followup.log (no pySerial)."""

import argparse
import csv
import json
import math
import re
from collections import Counter
from pathlib import Path

ROW = re.compile(r"(\d+) ((?:[0-9a-f]{2} )+)(OK|FAIL) (.*?)(\d+) ms", re.I)
ACK_LEN = {"FF": 8, "FE": 4, "A0": 12, "12": 8, "13": 8}


def parse(lines):
    rows, batches, session = [], [], []
    pending = None
    for no, raw in enumerate(lines, 1):
        s = re.sub(r"^\+\d+s\s+", "", " ".join(raw.split()))
        m = ROW.fullmatch(s)
        if m:
            baud, request, result, reply, ms = m.groups()
            tx = bytes.fromhex(request)
            if len(tx) < 2 or tx[1]:
                raise ValueError(f"line {no}: bad TX")
            cmd = f"{tx[0]:02X}"
            ok = result.upper() == "OK"
            if ok:
                redacted = cmd == "A5" and reply.strip().endswith("[redacted]")
                ack = bytes.fromhex(
                    reply.replace("[redacted]", "") if redacted else reply
                )
                size = (4 if redacted else 10) if cmd == "A5" else ACK_LEN.get(cmd, 4)
                if (
                    len(ack) != size
                    or ack[:4] != bytes([tx[0], 1, 0, 0])
                    or (cmd == "A0" and ack[4:6] != b"\x51\x24")
                ):
                    raise ValueError(f"line {no}: invalid OK payload for {cmd}")
            if pending is not None and (
                pending != cmd
                or rows[-1]["tx"] != tx.hex()
                or rows[-1]["baud"] != int(baud)
            ):
                raise ValueError(f"line {no}: retry mismatch")
            row = dict(
                line=no,
                cmd=cmd,
                tx=tx.hex(),
                baud=int(baud),
                ok=ok,
                ms=int(ms),
                retry=pending is not None,
                category="ok"
                if ok
                else ("inconclusive" if cmd == "A3" else "unexpected"),
            )
            pending = None
            rows.append(row)
            if cmd == "FF" and ok:
                session = []
            if cmd == "A0":
                session.append(row)
        elif s.lower().startswith("retry "):
            pending = f"{int(s.split()[1], 0):02X}"
            if not rows or rows[-1]["ok"] or rows[-1]["cmd"] != pending:
                raise ValueError(f"line {no}: orphan retry")
        elif s.startswith(("Issue-A3-after-FE ", "outside session ")):
            if (
                len(rows) < 2
                or rows[-2]["cmd"] != "FE"
                or not rows[-2]["ok"]
                or rows[-1]["cmd"] != "A3"
                or rows[-1]["ok"]
            ):
                raise ValueError(f"line {no}: inconsistent negative control")
            rows[-1]["category"] = "negative_control"
        elif s.startswith("RECEIVED during "):
            a = re.fullmatch(
                r"RECEIVED during (\d+) late (\d+) ACK type (True|False)", s
            )
            if not a or not rows or rows[-1]["ok"]:
                raise ValueError(f"line {no}: invalid RX annotation")
            rows[-1].update(rx=int(a[1]), late_rx=int(a[2]), ack_type=a[3] == "True")
        elif re.fullmatch(r"RESULT [\d.]+ \d+ \d+", s):
            _, gap, successes, total = s.split()
            if (sum(r["ok"] for r in session), len(session)) != (
                int(successes),
                int(total),
            ):
                raise ValueError(f"line {no}: RESULT mismatch")
            batches.append(dict(gap_ms=round(float(gap) * 1000), **summarize(session)))
            session = []
        elif re.match(r"^\d+\s", s) or (s.startswith("RESULT ") and "/" not in s):
            raise ValueError(f"line {no}: malformed log row {s}")
    if pending is not None or not rows:
        raise ValueError("empty or incomplete log")
    return rows, batches


def summarize(rows):
    times = sorted(r["ms"] for r in rows if r["ok"])
    return dict(
        attempts=len(rows),
        ack_ok=len(times),
        no_valid_ack=len(rows) - len(times),
        retries=sum(r["retry"] for r in rows),
        retries_ok=sum(r["retry"] and r["ok"] for r in rows),
        latency_ms={
            f"p{p}": times[math.ceil(p * len(times) / 100) - 1] if times else None
            for p in (50, 95, 99, 100)
        },
    )


def audit(directory):
    out = {}
    for name in ("wire", "followup"):
        with (directory / (name + ".log")).open(encoding="utf-8-sig") as src:
            rows, batches = parse(src)
        groups = {
            c: summarize([r for r in rows if r["cmd"] == c])
            for c in sorted({r["cmd"] for r in rows})
        }
        if name == "wire":
            with (directory / "commands.csv").open(
                encoding="utf-8-sig", newline=""
            ) as src:
                checks = list(csv.DictReader(src))
            if sorted(r["hex"].upper() for r in checks) != sorted(groups):
                raise ValueError("commands.csv: command set mismatch")
            for c in checks:
                for k in ("attempts", "ack_ok", "no_valid_ack", "retries"):
                    if int(c[k]) != groups[c["hex"].upper()][k]:
                        raise ValueError(f"commands.csv mismatch: {c['hex']} {k}")
        included = [r for r in rows if r["category"] != "negative_control"]
        out[name] = dict(
            all_rows=summarize(rows),
            excluding_controls=summarize(included),
            first_attempts_excluding_controls=summarize(
                [r for r in included if not r["retry"]]
            ),
            categories=Counter(r["category"] for r in rows),
            by_command=groups,
            failed=[r for r in rows if not r["ok"]],
            a0_batches=batches,
        )
    return out


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "directory",
        type=Path,
        help="directory with wire.log, followup.log, commands.csv",
    )
    print(json.dumps(audit(cli.parse_args().directory), indent=2))
