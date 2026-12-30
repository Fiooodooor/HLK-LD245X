"""Incremental, read-only decoding for the bundled Arduino sketches and radar UARTs."""

import math
import re
import struct
from dataclasses import dataclass

MODELS = ("LD2450", "LD2451", "LD2420")
SOURCES = ("Demo", "Arduino", "Radar UART")
STALE = 1.6
TRACK = b"\xaa\xff\x03\x00"
REPORT = b"\xf4\xf3\xf2\xf1"
END = b"\xf8\xf7\xf6\xf5"
LINE = re.compile(
    rb"T:(\d{1,5}):x=([+-]?\d{1,5}):y=([+-]?\d{1,5}):v=([+-]?\d{1,5})"
    rb":d=(\d{1,5}):l=([+-]?\d{1,5}):valid=([01])"
)


@dataclass(frozen=True)
class Target:
    slot: int
    distance: float | None  # metres, or presence without a range
    angle: float | None = None  # degrees from forward, positive to the right
    speed: float | None = None  # m/s for LD2450, km/h for LD2451


def default_baud(model, source):
    return 256000 if source == "Radar UART" and model == "LD2450" else 115200


def position(slot, x, y, speed):
    return Target(
        slot, math.hypot(x, y) / 1000, math.degrees(math.atan2(x, y)), speed / 100
    )


def signed(word):
    # The LD2450 sets bit 15 for *positive* magnitudes.
    return (word & 0x7FFF) if word & 0x8000 else -word


class Decoder:
    def __init__(self, model, source):
        self.model = model
        self.direct = source == "Radar UART"
        self.buffer = bytearray()
        self.slots = {}
        self.last = None
        self.energies = []

    def targets(self, now):
        return [
            target for _, (t, target) in sorted(self.slots.items()) if now - t < STALE
        ]

    def _replace(self, targets, now):
        self.slots = {target.slot: (now, target) for target in targets}
        self.last = now

    def _line(self, line, now):
        if self.model == "LD2420":
            if line.startswith(b"Gates: ") and not self.direct:
                parts = line[7:].split()
                if len(parts) == 16 and all(
                    p.isdigit() and int(p) <= 65535 for p in parts
                ):
                    self.energies.append(tuple(map(int, parts)))
                    self.last = now
            elif line == b"OFF":
                self._replace([], now)
            elif line == b"ON":
                self._replace([Target(0, None)], now)
            elif match := re.fullmatch(
                rb"(ON, distance \(cm\) = |Range )(\d{1,5})", line
            ):
                if match[1] == b"Range " and not self.slots:
                    return
                cm = int(match[2])
                if cm <= 32767:
                    self._replace([Target(0, cm / 100 if cm else None)], now)
            return

        match = LINE.fullmatch(line)
        if not match:
            return
        slot, x, y, speed, distance, angle, valid = map(int, match.groups())
        if slot >= (3 if self.model == "LD2450" else 5):
            return
        self.last = now
        if not valid:
            self.slots.pop(slot, None)
        elif self.model == "LD2450":
            self.slots[slot] = (now, position(slot, x, y, speed))
        else:
            # Arduino's Cartesian fields are rounded to whole metres for LD2451.
            self.slots[slot] = (now, Target(slot, distance, angle, speed))

    def _payload(self, data, now):
        if self.model == "LD2450":
            targets = []
            for slot, (x, y, speed, resolution) in enumerate(
                struct.iter_unpack("<4H", data)
            ):
                if resolution:
                    targets.append(position(slot, signed(x), signed(y), signed(speed)))
        elif self.model == "LD2451":
            if not data:
                # Some LD2451 units report idle with a zero-length payload.
                self._replace([], now)
                return
            if data[0] * 5 + 2 != len(data) or data[1] > 1:
                return
            targets = []
            for slot, (angle, distance, direction, speed, _) in enumerate(
                struct.iter_unpack("5B", data[2:])
            ):
                if direction > 1:
                    return
                targets.append(
                    Target(slot, distance, angle - 128, -speed if direction else speed)
                )
        else:
            present, cm = struct.unpack_from("<BH", data)
            if present > 1 or (present and cm > 32767):
                return
            self.energies.append(struct.unpack_from("<16H", data, 3))
            targets = [Target(0, cm / 100 if cm else None)] if present else []
        self._replace(targets, now)

    def feed(self, chunk, now):
        """Keep partial packets between non-blocking reads. Never send commands."""
        self.energies.clear()
        buf = self.buffer
        buf.extend(chunk)
        header = TRACK if self.model == "LD2450" else REPORT
        while buf:
            start = buf.find(header) if self.direct else -1
            if not self.direct or self.model == "LD2420":
                newline = buf.find(b"\n")
                if newline >= 0 and (start < 0 or newline < start):
                    if newline <= 160:
                        self._line(bytes(buf[:newline]).strip(), now)
                    del buf[: newline + 1]
                    continue
                if start < 0:
                    if len(buf) > 160:
                        del buf[:-3]
                    return
            if start < 0:
                del buf[:-3]
                return
            del buf[:start]
            if len(buf) < 6:
                return
            if header == TRACK:
                offset, size, footer = 4, 24, b"\x55\xcc"
            else:
                offset, size, footer = 6, int.from_bytes(buf[4:6], "little"), END
                if self.model == "LD2420":
                    valid = size == 35
                elif self.model == "LD2451" and size == 0:
                    valid = True
                else:
                    valid = 2 <= size <= 512 and (size - 2) % 5 == 0
                    if valid and len(buf) > 6:
                        valid = size == 2 + 5 * buf[6]
                if not valid:
                    del buf[0]
                    continue
            end = offset + size
            if len(buf) < end + len(footer):
                return
            if not buf.startswith(footer, end):
                del buf[0]
                continue
            self._payload(buf[offset:end], now)
            del buf[: end + len(footer)]


def demo(model, seconds):
    if model == "LD2420":
        return (
            [Target(0, 3.8 + 2 * math.sin(seconds * 0.6))] if seconds % 12 < 10 else []
        )
    if model == "LD2451":
        return [
            Target(0, 91 - (seconds * 12) % 80, -13, 43),
            Target(1, 14 + (seconds * 8) % 80, 11, -29),
        ]
    return [
        Target(
            0,
            3.8 + 0.6 * math.cos(seconds),
            -36 + 12 * math.sin(seconds / 2),
            -0.6 * math.sin(seconds),
        ),
        Target(1, 2.3 + math.sin(seconds / 2), 24, 0.5 * math.cos(seconds / 2)),
        Target(
            2,
            5 + 0.4 * math.sin(seconds),
            41 + 8 * math.cos(seconds / 3),
            0.4 * math.cos(seconds),
        ),
    ]
