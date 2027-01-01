"""LD2451 command allowlist and incremental decoder. All times are monotonic ns."""

from dataclasses import dataclass

CMD = bytes.fromhex("fd fc fb fa")
DATA = bytes.fromhex("f4 f3 f2 f1")
TAIL = {CMD: bytes.fromhex("04 03 02 01"), DATA: bytes.fromhex("f8 f7 f6 f5")}
TX = {
    "FF": bytes.fromhex("ff 00 01 00"),
    "A0": bytes.fromhex("a0 00"),
    "FE": bytes.fromhex("fe 00"),
}
SIZES = {"FF": 8, "FE": 4, "A0": 12}


def request(name):
    body = TX[name]
    return CMD + len(body).to_bytes(2, "little") + body + TAIL[CMD]


@dataclass(frozen=True)
class Event:
    kind: str
    start: int
    end: int
    body: bytes


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.stamps = []

    def pop(self, n):
        del self.buf[:n]
        del self.stamps[:n]

    def feed(self, chunk, timestamp):
        self.buf.extend(chunk)
        self.stamps.extend([timestamp] * len(chunk))
        b = self.buf
        while len(b) >= 4:
            offsets = [i for h in TAIL if (i := b.find(h)) >= 0]
            skip = min(offsets, default=len(b) - 3)
            if skip:
                yield Event(
                    "noise", self.stamps[0], self.stamps[skip - 1], bytes(b[:skip])
                )
                self.pop(skip)
                continue
            if len(b) < 6:
                break
            head = bytes(b[:4])
            size = int.from_bytes(b[4:6], "little")
            total = size + 10
            if size > 64 or (head == CMD and size < 4):
                reason = "bad_length"
            elif len(b) < total:
                # A truncated frame must not hide a second complete LD2451 ACK.
                i = b.find(CMD, 6)
                if i < 0 or len(b) < i + 6:
                    break
                j = i + 10 + int.from_bytes(b[i + 4 : i + 6], "little")
                if j > len(b) or b[j - 4 : j] != TAIL[CMD]:
                    break
                reason = "truncated"
            elif b[total - 4 : total] != TAIL[head]:
                reason = "bad_footer"
            else:
                event = Event(
                    "ack" if head == CMD else "report",
                    self.stamps[0],
                    self.stamps[total - 1],
                    bytes(b[6 : total - 4]),
                )
                self.pop(total)
                yield event
                continue
            yield Event(reason, self.stamps[0], timestamp, bytes(b[:6]))
            self.pop(1)


def classify(event, name, start_ns):
    if event.kind != "ack":
        return event.kind
    if event.start < start_ns:
        return "stale"
    b = event.body
    if b[:2] != bytes([TX[name][0], 1]):
        return "other_command"
    if b[2:4] != b"\0\0":
        return "negative_status"
    if len(b) != SIZES[name]:
        return "bad_payload_size"
    if name == "A0" and b[4:6] != b"\x51\x24":
        return "wrong_model"
    return "valid"
