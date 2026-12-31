"""Rebuild in two empty directories. Never overwrite the working tree."""

import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASSETS = Path("docs/assets")
CHARTS = {"ld2450-position.svg", "ld2451-acks.svg", "ld2420-gates.svg"}


def rebuild():
    with tempfile.TemporaryDirectory() as work:
        root = Path(work)
        for name in ("docs/charts.py", "test/hardware/ld2451/commands.csv",
                     "tools/radar_viewer/ld2420-example.xml"):
            (root / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, root / name)
        assets = root / ASSETS
        assets.mkdir()
        subprocess.run([sys.executable, "docs/charts.py"], cwd=root, check=True)
        return {p.name: p.read_bytes() for p in assets.glob("*.svg")}


if __name__ == "__main__":
    first, second = rebuild(), rebuild()
    if first.keys() != CHARTS or second.keys() != CHARTS:
        sys.exit(f"Expected {sorted(CHARTS)}, got {sorted(first)} and {sorted(second)}")
    for name in sorted(CHARTS):
        if first[name] != second[name]:
            sys.exit(f"{name} differs between runs")
        if ET.fromstring(first[name]).tag != "{http://www.w3.org/2000/svg}svg":
            sys.exit(f"{name} is not an SVG document")
        if first[name] != (ROOT / ASSETS / name).read_bytes():
            sys.exit(f"{name} is stale. Run python3 docs/charts.py and commit the result.")
        print(f"{name} reproduced twice")
