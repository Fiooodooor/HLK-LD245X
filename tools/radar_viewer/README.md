# Radar Viewer source

See the [Python Radar Viewer guide](../../docs/radar-viewer.md) for Windows and
Linux setup, serial connections and screenshots.

- [Try the demo](../../docs/radar-viewer.md#try-it-without-hardware)
- [Connect an Arduino or a direct radar UART](../../docs/radar-viewer.md#live-connection)
- [Read LD2420 settings, scan gates and replay CSV files](../../docs/radar-viewer.md#ld2420-studio)

## Tests

From the repository root, use a Python environment with Tk and
[pySerial](requirements.txt) installed.

```sh
python -m unittest discover -s tools/radar_viewer -v
```

The desktop tests need a display. For headless Linux use
`xvfb-run -a python -m unittest discover -s tools/radar_viewer -v`.
Tests use simulated data, a pySerial loopback and a POSIX pseudo-terminal
where available.
