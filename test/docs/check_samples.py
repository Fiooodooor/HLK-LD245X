"""Compare the reading guide with the native formatter and the viewer."""

import json
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path("tools/radar_viewer").resolve()))
from radar import Decoder


def decode(model, line, expected):
    decoder = Decoder(model, "Arduino")
    decoder.feed((line + "\n").encode(), 1)
    targets = decoder.targets(1)
    actual = [(t.distance, round(t.angle) if t.angle is not None else None, t.speed)
              for t in targets]
    if decoder.last is None or actual != expected:
        sys.exit(f"{model}: {line!r} gave {actual}, expected {expected}")


if __name__ == "__main__":
    samples = json.load(sys.stdin)
    with tempfile.TemporaryDirectory() as work:
        binary = Path(work) / "samples"
        subprocess.run(["c++", "-std=c++17", "-DARDUINO=100", "-Itest/stubs", "-Isrc",
                        "test/docs/samples.cpp", "src/RadarTarget.cpp", "-o", binary], check=True)
        person, obj, vehicle = subprocess.check_output([binary], text=True).splitlines()

    for line in (person, vehicle, "OFF"):
        if line not in samples["guide"]:
            sys.exit(f"docs/arduino/reading.md: expected {line}")
    if person not in samples["readme"] or person not in samples["viewer"]:
        sys.exit(f"README.md and docs/radar-viewer.md must include {person}")
    if json.loads(obj) != samples["json"]:
        sys.exit(f"docs/arduino/reading.md: expected {obj}")

    decode("LD2450", person, [(5, -37, -1.25)])
    decode("LD2451", vehicle, [(40, 10, 60)])
    on, = (s for s in samples["guide"] if s.startswith("ON, distance"))
    decode("LD2420", on, [(3, None, None)])
    decode("LD2420", "OFF", [])
