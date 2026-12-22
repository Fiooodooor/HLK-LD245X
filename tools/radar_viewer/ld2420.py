"""LD2420 application settings, vendor XML profiles and direct UART transactions."""

import re
import struct
import time
import xml.etree.ElementTree as ET
from pathlib import Path

GATES = range(16)
KEYS = (
    "GateMin",
    "GateMax",
    "ObjectDisappearDelayTime",
    *(f"TriggerGate{i}Threshold" for i in GATES),
    *(f"KeepGate{i}Threshold" for i in GATES),
)
IDS = (0, 1, 4, *range(0x10, 0x20), *range(0x20, 0x30))
DEFAULT = Path(__file__).with_name("ld2420-example.xml")
HEAD = bytes.fromhex("FD FC FB FA")
TAIL = bytes.fromhex("04 03 02 01")


def number(value, name, maximum, minimum=0):
    text = str(value).strip()
    if not re.fullmatch(r"[0-9]{1,10}", text) or not minimum <= int(text) <= maximum:
        raise ValueError(f"{name} must be an integer from {minimum} to {maximum}.")
    return int(text)


def settings(fields):
    values = tuple(
        number(fields.get(k), k, 15 if i < 2 else 65535) for i, k in enumerate(KEYS)
    )
    if values[0] > values[1]:
        raise ValueError("The first gate must not exceed the last gate.")
    return values


def scan_options(fields):
    first = number(fields.get("GateMin"), "First scan gate", 15)
    last = number(fields.get("GateMax"), "Last scan gate", 15)
    if first > last:
        raise ValueError("The scan gate range is reversed.")
    return first, last, number(fields.get("ScanTime"), "Scan duration (s)", 3600, 1)


def profile(path):
    # Only read the explicitly selected XML. Never follow saved paths or entities.
    with open(path, "rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536 or b"<!" in raw or b"\0" in raw:
        raise ValueError("Expected a small UTF-8 AppConfig without DTDs or entities.")
    try:
        root = ET.fromstring(raw.decode("utf-8-sig"))
    except ET.ParseError as exc:
        raise ValueError(f"Invalid XML: {exc}") from exc
    if root.tag != "AppConfig" or len(root.findall("ParamSetting")) != 1:
        raise ValueError("Expected AppConfig with one ParamSetting section.")
    settings(root.find("ParamSetting").attrib)
    number(root.get("BaudRate"), "Baud rate", 4000000, 1)
    for section in ("DataProcess", "DataReplay", "NoiseScan"):
        elem = root.find(section)
        if elem is None:
            elem = ET.SubElement(root, section)
        if section == "NoiseScan":
            for key, default in (
                ("GateMin", "0"),
                ("GateMax", "15"),
                ("ScanTime", "20"),
            ):
                elem.attrib.setdefault(key, default)
            scan_options(elem.attrib)
        number(
            elem.attrib.setdefault("PeakValueShowMax", "10000"),
            "Plot maximum",
            4294967295,
            1,
        )
    return root


def export(path, root, values, scan, baud):
    for name, value in zip(KEYS, values):
        root.find("ParamSetting").set(name, str(value))
    for name, value in zip(("GateMin", "GateMax", "ScanTime"), scan):
        root.find("NoiseScan").set(name, str(value))
    root.set("BaudRate", str(baud))
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


class HardwareError(Exception):
    pass


def send(port, command, data=b""):
    packet = HEAD + struct.pack("<HH", 2 + len(data), command) + data + TAIL
    if port.write(packet) != len(packet):
        raise HardwareError("Short serial write.")


def exchange(port, command, data=b""):
    send(port, command, data)
    end = time.monotonic() + 1
    buf = bytearray()
    while time.monotonic() < end:
        buf.extend(port.read(min(1024, port.in_waiting or 1)))
        while True:
            start = buf.find(HEAD)
            if start == -1:
                del buf[:-3]
                break
            del buf[:start]
            if len(buf) < 6:
                break
            size = int.from_bytes(buf[4:6], "little")
            if not 4 <= size <= 512:
                del buf[0]
                continue
            if len(buf) < size + 10:
                break
            if not buf.startswith(TAIL, 6 + size):
                del buf[0]
                continue
            code, status = struct.unpack_from("<HH", buf, 6)
            if code != 0x100 + command:
                del buf[: size + 10]
                continue
            if status:
                raise HardwareError(
                    f"Command {command:04X} rejected (status {status})."
                )
            return bytes(buf[10 : 6 + size])
    raise HardwareError(
        f"No valid reply to {command:04X}. Check model, baud rate and wiring."
    )


def read_settings(port):
    values = []
    for address in IDS:
        data = exchange(port, 8, struct.pack("<H", address))
        if len(data) != 4:
            raise HardwareError(f"Invalid reply for parameter {address:04X}.")
        values.append(int.from_bytes(data, "little"))
    return settings(dict(zip(KEYS, values)))


def transaction(port, action, previous=None, desired=None):
    """Own the serial port for the whole configuration session, including CLOSE."""
    if action not in ("read", "write", "energy", "status"):
        raise ValueError("Unknown command.")
    if action == "write":
        if previous is None or desired is None or len(desired) != len(KEYS):
            raise ValueError("Read the module before writing.")
        desired = settings(dict(zip(KEYS, desired)))
        if desired[2] > 255:
            raise ValueError("This UART protocol supports delays of up to 255 seconds.")
    timeout, write_timeout = port.timeout, port.write_timeout
    try:
        port.timeout = 0.03
        port.write_timeout = 1
        send(port, 0xFF, b"\x01\x00")
        try:
            time.sleep(0.1)
            port.reset_input_buffer()
            opened = exchange(port, 0xFF, b"\x01\x00")
            if len(opened) != 4 or int.from_bytes(opened[:2], "little") != 2:
                raise HardwareError("Expected LD2420 protocol version 2.")
            version = exchange(port, 0)
            if (
                len(version) < 3
                or int.from_bytes(version[:2], "little") != len(version) - 2
            ):
                raise HardwareError("Invalid LD2420 firmware reply.")
            firmware = version[2:].rstrip(b"\0").decode("ascii")
            if action in ("energy", "status"):
                exchange(
                    port, 0x12, struct.pack("<HI", 0, 4 if action == "energy" else 0x64)
                )
                return firmware, None
            current = read_settings(port)
            if action == "write":
                if (firmware, current) != previous:
                    raise HardwareError(
                        "Settings changed on the device. Read again before writing."
                    )
                changes = [
                    (addr, new)
                    for addr, old, new in zip(IDS, current, desired)
                    if old != new
                ]
                # Increase the upper bound before moving the lower bound above it.
                if desired[0] > current[1]:
                    changes.sort(key=lambda pair: pair[0] != 1)
                for address, value in changes:
                    exchange(port, 7, struct.pack("<HI", address, value))
                current = read_settings(port)
                if current != desired:
                    raise HardwareError("Readback differs from requested values.")
            return firmware, current
        finally:
            exchange(port, 0xFE)
    finally:
        port.timeout = timeout
        port.write_timeout = write_timeout
