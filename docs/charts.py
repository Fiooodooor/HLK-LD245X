"""Rebuild the three guide charts with Python 3.10+ and no dependencies."""

import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import escape

DOCS = Path(__file__).resolve().parent
ROOT = DOCS.parent
WHITE, MUTED, GRID = "#f3f8ff", "#adc1d4", "#284059"
MINT, GOLD = "#21ebcb", "#ffba56"


def label(x, y, text, color=MUTED, size=17, anchor="start"):
    return (f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" '
            f'font-size="{size}">{escape(str(text))}</text>')


def line(x1, y1, x2, y2, color=GRID, width=1):
    return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" '
            f'stroke="{color}" stroke-width="{width}"/>')


def save(name, height, title, elements):
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="880" height="{height}" viewBox="0 0 880 {height}" '
        'role="img" aria-labelledby="title" font-family="Arial, sans-serif">',
        f'<title id="title">{escape(title)}</title>',
        f'<rect width="880" height="{height}" rx="18" fill="#091829"/>',
        label(32, 45, title, WHITE, 24),
        *elements,
        "</svg>",
    ]
    (DOCS / "assets" / f"{name}.svg").write_text(
        "\n".join(svg) + "\n", encoding="utf-8", newline="\n"
    )


def position():
    # README tracking example. Plot coordinates in metres at 66 pixels per metre.
    items = []
    for i in range(-4, 5):
        x = 340 + 66 * i
        items += [line(x, 86, x, 416), label(x, 444, i, anchor="middle")]
    for i in range(6):
        y = 416 - 66 * i
        items += [line(76, y, 604, y), label(56, y + 6, i, anchor="end")]
    items += [
        label(76, 75, "Forward (m)"),
        label(340, 479, "Lateral position (m)", anchor="middle"),
        line(340, 416, 340, 86, MUTED, 2),
        '<path d="M340 416 V152 H142 Z" fill="#21ebcb" fill-opacity=".09"/>',
        '<path d="M142 416 V152 H340" stroke="#adc1d4" stroke-dasharray="6 6" fill="none"/>',
        line(340, 416, 142, 152, MINT, 4),
        '<path d="M280 336 A100 100 0 0 1 340 316" fill="none" stroke="#ffba56" stroke-width="3"/>',
        '<circle cx="142" cy="152" r="9" fill="#21ebcb"/>',
        '<circle cx="340" cy="416" r="8" fill="#ffffff"/>',
        label(161, 133, "Target", MINT, 19),
        label(356, 403, "Radar", WHITE, 19),
        label(282, 300, "−37°", GOLD, 20),
        label(183, 282, "5 m", MINT, 21),
        line(634, 86, 634, 416),
    ]
    for i, (field, value) in enumerate([
        ("Position", "−3 m, +4 m"), ("Range", "5.00 m"),
        ("Bearing", "−37°"), ("Radial speed", "−1.25 m/s"),
    ]):
        items += [label(668, 112 + 83 * i, field), label(668, 146 + 83 * i, value, WHITE, 25)]
    save("ld2450-position", 500, "LD2450   /   Tracking example", items)


def acknowledgements():
    with (ROOT / "test/hardware/ld2451/commands.csv").open(encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    unit = 506 / max(int(row["attempts"]) for row in rows)
    items = [
        label(32, 86, "Cmd"), label(105, 86, "Valid ACK", MINT),
        label(264, 86, "No valid ACK", GOLD), label(840, 86, "Valid / attempts", anchor="end"),
    ]
    for i, row in enumerate(rows):
        y = 118 + 33 * i
        ok, total = int(row["ack_ok"]), int(row["attempts"])
        if ok + int(row["no_valid_ack"]) != total:
            raise ValueError(row)
        split, stop = 105 + round(unit * ok), 105 + round(unit * total)
        items += [
            label(32, y + 6, row["hex"], WHITE),
            line(105, y, stop, y, GOLD, 15), line(105, y, split, y, MINT, 15),
            label(840, y + 6, f"{ok} / {total}", WHITE, 18, "end"),
        ]
    items.append(label(32, 532, "One unit   /   V1.13.25070114   /   Includes retries and negative tests"))
    save("ld2451-acks", 558, "LD2451   /   UART command attempts", items)


def gates():
    profile = ET.parse(ROOT / "tools/radar_viewer/ld2420-example.xml").find("ParamSetting")
    low, high = int(profile.attrib["GateMin"]), int(profile.attrib["GateMax"])
    items = [label(98, 83, "Trigger  ●", MINT), label(255, 83, "Hold  ■", GOLD),
             label(826, 83, "Shaded gates outside selection", anchor="end")]
    for gate in range(16):
        x = 110 + 46 * gate
        if not low <= gate <= high:
            items.append(f'<rect x="{x - 23}" y="110" width="46" height="300" fill="#23364c"/>')
        items.append(label(x, 439, gate, anchor="middle"))
    for i, tick in enumerate(("100", "1,000", "10,000", "100,000")):
        y = 410 - 100 * i
        items += [label(77, y + 6, tick, anchor="end"), line(87, y, 823, y)]
    for key, color in (("Trigger", MINT), ("Keep", GOLD)):
        points, markers = [], []
        for gate in range(16):
            threshold = int(profile.attrib[f"{key}Gate{gate}Threshold"])
            if not 100 <= threshold <= 100000:
                raise ValueError("Update the logarithmic scale for this profile")
            x, y = 110 + 46 * gate, round(410 - 100 * math.log10(threshold / 100), 2)
            points.append(f"{x},{y}")
            if key == "Trigger":
                markers.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{color}"/>')
            else:
                markers.append(f'<rect x="{x - 5}" y="{y - 5}" width="10" height="10" fill="{color}"/>')
        items.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="{color}" stroke-width="3"/>')
        items.extend(markers)
    items.append(label(455, 478, "Gate index", anchor="middle"))
    save("ld2420-gates", 500, "LD2420   /   Profile thresholds on a log scale", items)


if __name__ == "__main__":
    position()
    acknowledgements()
    gates()
