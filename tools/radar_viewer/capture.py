"""Time-stamped LD2420 gate samples, independent of Tk and pySerial."""

import csv
import math
from dataclasses import dataclass, field

from ld2420 import number, scan_options

MAX_ROWS = 100000


@dataclass
class Capture:
    source: str
    first: int
    last: int
    seconds: int
    rows: list = field(default_factory=list)
    started: float | None = None

    @property
    def gates(self):
        return range(self.first, self.last + 1)

    def add(self, now, levels):
        if self.started is None:
            self.started = now
        elapsed = now - self.started
        if elapsed > self.seconds or len(self.rows) >= MAX_ROWS:
            return False
        self.rows.append((elapsed, tuple(levels[self.first : self.last + 1])))
        return True

    def save(self, path):
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["seconds", "source", *(f"gate{i}" for i in self.gates)])
            for t, values in self.rows:
                writer.writerow([f"{t:.6f}", self.source, *values])

    @classmethod
    def load(cls, path):
        with open(path, newline="", encoding="utf-8-sig") as file:
            reader = csv.reader(file, strict=True)
            head = next(reader, [])
            if head[:2] != ["seconds", "source"] or not 3 <= len(head) <= 18:
                raise ValueError("Select an LD2420 scan CSV.")
            first, last, _ = scan_options(
                dict(GateMin=head[2][4:], GateMax=head[-1][4:], ScanTime=1)
            )
            result = cls("", first, last, 3600)
            if head[2:] != [f"gate{i}" for i in result.gates]:
                raise ValueError("Missing or repeated gate column.")
            for i, row in enumerate(reader):
                if (
                    i >= MAX_ROWS
                    or len(row) != len(head)
                    or row[1] not in ("Demo", "Arduino", "Radar UART")
                ):
                    raise ValueError(f"Invalid or oversized recording at line {i + 2}.")
                t = float(row[0])
                if i == 0:
                    result.source = row[1]
                previous = result.rows[-1][0] if i else 0
                if (
                    row[1] != result.source
                    or not math.isfinite(t)
                    or not previous <= t <= 3600
                    or (not i and t != 0)
                ):
                    raise ValueError(f"Invalid source or time at line {i + 2}.")
                result.rows.append(
                    (t, tuple(number(v, "Energy", 65535) for v in row[2:]))
                )
            if not result.rows:
                raise ValueError("Empty scan.")
            return result
