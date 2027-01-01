"""Streaming statistics. Quantiles use nearest ranks on a 0.1 ms histogram."""

import math
from collections import Counter, defaultdict


def interval(k, n):
    if not n:
        return None
    z = 1.959964
    p = k / n
    center = p + z * z / (2 * n)
    radius = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return [
        round(max(0, min(1, (center + sign * radius) / (1 + z * z / n))), 7)
        for sign in (-1, 1)
    ]


class Histogram:
    def __init__(self):
        self.bins = Counter()
        self.maximum = None

    def add(self, ms):
        if ms != "":
            v = float(ms)
            self.bins[round(v * 10)] += 1
            self.maximum = v if self.maximum is None else max(v, self.maximum)

    def summary(self):
        n = self.bins.total()
        if not n:
            return None
        result = {"n": n, "max": self.maximum}
        seen = 0
        for key, count in sorted(self.bins.items()):
            seen += count
            for q in (50, 95, 99):
                if 100 * seen >= q * n:
                    result.setdefault(f"p{q}", key / 10)
        return result


class Group:
    def __init__(self):
        self.counts = Counter()
        self.latency = Histogram()
        self.gap = Histogram()

    def add(self, row):
        self.counts[row["outcome"]] += 1
        self.latency.add(row["latency_ms"])
        self.gap.add(row["actual_gap_ms"])

    def report(self):
        n = self.counts.total()
        missed = n - self.counts["on_time"]
        absent = missed - self.counts["late"]
        return dict(
            n=n,
            outcomes=dict(self.counts),
            deadline_misses=missed,
            deadline_miss_rate=missed / n if n else None,
            deadline_wilson95=interval(missed, n),
            no_valid_ack=absent,
            no_valid_rate=absent / n if n else None,
            no_valid_wilson95=interval(absent, n),
            valid_latency_ms=self.latency.summary(),
            actual_gap_ms=self.gap.summary(),
        )


class Stats:
    def __init__(self):
        self.all = Group()
        self.gaps = defaultdict(Group)
        self.controls = defaultdict(Group)
        self.predecessors = defaultdict(Group)

    def add(self, row):
        if row["command"] == "A0":
            self.all.add(row)
            self.gaps[int(row["gap_ms"])].add(row)
            self.predecessors[row["previous"]].add(row)
        else:
            self.controls[row["command"]].add(row)

    def report(self):
        def groups(values):
            return {str(k): v.report() for k, v in sorted(values.items())}

        return dict(
            A0=self.all.report(),
            by_gap_ms=groups(self.gaps),
            by_previous=groups(self.predecessors),
            controls=groups(self.controls),
        )


def rebuild(source):
    """Rebuild from the complete rows of a CSV. Never treats unfinished TX as lost."""
    import csv

    stats = Stats()
    allowed = {"on_time", "late", "silent", "negative_status", "rx_no_valid_ack"}
    for index, row in enumerate(csv.DictReader(source, strict=True), 1):
        if (
            None in row
            or None in row.values()
            or int(row["id"]) != index
            or row["command"] not in {"FF", "A0", "FE"}
            or row["outcome"] not in allowed
            or (row["outcome"] in {"on_time", "late"}) != bool(row["latency_ms"])
        ):
            raise ValueError(f"incomplete or inconsistent attempt {index}")
        stats.add(row)
    return stats.report()


if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser(
        description="Rebuild statistics from completed UART attempts"
    )
    parser.add_argument("csv_file")
    with open(parser.parse_args().csv_file, newline="", encoding="utf-8-sig") as src:
        print(json.dumps(rebuild(src), indent=2))
