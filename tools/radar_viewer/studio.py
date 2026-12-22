"""LD2420 settings and measurement window sharing the viewer's serial connection."""

import csv
import math
import time
import tkinter as tk
from bisect import bisect_right
from concurrent.futures import ThreadPoolExecutor
from tkinter import filedialog, messagebox, ttk

from capture import MAX_ROWS, Capture
from ld2420 import (
    DEFAULT,
    GATES,
    KEYS,
    export,
    number,
    profile,
    scan_options,
    settings,
    transaction,
)
from radar import STALE
from theme import BG, GRID, MINT, MUTED, PANEL, TEXT

ORANGE = "#ffb870"
BLUE = "#88baff"
SCAN = ("GateMin", "GateMax", "ScanTime")


class Studio:
    def __init__(self, viewer):
        self.viewer = viewer
        w = self.window = tk.Toplevel(viewer.root, bg=BG)
        w.title("HLK  /  LD2420 studio")
        w.geometry("1010x730")
        w.minsize(890, 675)
        w.protocol("WM_DELETE_WINDOW", w.withdraw)
        self.pending = None
        self.snapshot = None
        self.capture = None
        self.scanning = False
        self.unsaved = False
        self.playing = False
        self.position = 0
        self.cursor = None
        self.latest = None
        self.last = 0
        self.rendered = 0
        self.frozen = False
        self.chart_max = tk.StringVar(w, "Log")
        self.tabs = {}
        self.pages = {}
        self.fields = {}
        self.scan_fields = {}
        self.controls = []
        self.entries = []
        self.gate = tk.StringVar(w, "6")
        self.worker = ThreadPoolExecutor(max_workers=1)
        header = self.row(w)
        self.text(header, "LD2420", 22, TEXT, True).pack(side="left", padx=(0, 16))
        self.connection = self.text(header, "", 14, MINT)
        self.connection.pack(side="left")
        nav = self.row(w)
        self.body = tk.Frame(w, bg=BG)
        self.body.pack(fill="both", expand=True, padx=18, pady=8)
        self.footer = self.text(w, "", 13, MUTED)
        self.footer.configure(wraplength=850, justify="left", anchor="w", height=2)
        self.footer.pack(fill="x", padx=20, pady=(0, 6))
        for name in ("Live energy", "Settings", "Noise scan", "Replay"):
            self.pages[name] = tk.Frame(self.body, bg=BG)
            self.tabs[name] = self.btn(nav, name, lambda tab=name: self.show(tab))
        self.btn(nav, "Save XML", self.save_xml, right=True)
        self.btn(nav, "Open XML", self.load_xml, right=True)
        self.make_settings()
        self.make_charts()
        self.load_xml(DEFAULT)
        self.show("Live energy")
        self.note(
            "Example profile loaded. Read the sensor or open XML to compare thresholds."
        )

    def row(self, parent):
        frame = tk.Frame(parent, bg=BG)
        frame.pack(fill="x", padx=18 if parent is self.window else 0, pady=6)
        return frame

    def text(self, parent, text, size=13, color=MUTED, bold=False):
        return tk.Label(
            parent,
            bg=parent["bg"],
            fg=color,
            text=text,
            font=(self.viewer.font, -size, "bold" if bold else "normal"),
        )

    def btn(self, parent, text, command, primary=False, right=False):
        b = tk.Button(
            parent,
            text=text,
            command=command,
            bg=MINT if primary else GRID,
            fg=BG if primary else TEXT,
            relief="flat",
            activebackground=BLUE,
            activeforeground=BG,
            cursor="hand2",
            font=(self.viewer.font, -14, "bold"),
            borderwidth=0,
            padx=14,
            pady=9,
        )
        b.pack(side="right" if right else "left", padx=(0, 6))
        self.controls.append(b)
        return b

    def entry(self, parent, mapping, key, width=7):
        field = tk.StringVar(self.window)
        mapping[key] = field
        widget = tk.Entry(
            parent,
            textvariable=field,
            font=(self.viewer.font, -15),
            width=width,
            bg=GRID,
            fg=TEXT,
            insertbackground=TEXT,
            relief="flat",
            justify="center",
        )
        self.entries.append(widget)
        return widget

    def field(self, row, name, mapping, key, width=7):
        self.text(row, name).pack(side="left", padx=(0, 6))
        self.entry(row, mapping, key, width).pack(side="left", padx=(0, 18), ipady=5)

    def note(self, message, error=False):
        self.footer.configure(text=message, fg=ORANGE if error else MUTED)

    def show(self, name):
        self.active = name
        for key, page in self.pages.items():
            page.pack_forget()
            self.tabs[key].configure(
                bg=MINT if key == name else GRID, fg=BG if key == name else TEXT
            )
        self.pages[name].pack(fill="both", expand=True)
        self.cursor = None
        self.rendered = 0

    def make_settings(self):
        p = self.pages["Settings"]
        line = self.row(p)
        for key, title in zip(KEYS, ("First gate", "Last gate", "Absence delay (s)")):
            self.field(line, title, self.fields, key)
        self.btn(line, "Write changes", lambda: self.command("write"), True, True)
        self.btn(line, "Read sensor", lambda: self.command("read"), right=True)
        self.summary = self.text(p, "", 13, BLUE)
        self.summary.pack(anchor="w", pady=6)
        grid = tk.Frame(p, bg=BG)
        grid.pack(fill="both", expand=True)
        for half in range(2):
            box = tk.Frame(grid, bg=PANEL, padx=12, pady=8)
            box.pack(
                side="left",
                fill="both",
                expand=True,
                padx=(0, 6) if not half else (6, 0),
            )
            for col, (label, color) in enumerate(
                zip(
                    ("GATE", "OFFSET", "TRIGGER", "HOLD", "ENERGY"),
                    (MUTED, MUTED, ORANGE, BLUE, MINT),
                )
            ):
                box.columnconfigure(col, weight=1)
                self.text(box, label, 12, color, True).grid(row=0, column=col, pady=6)
            for i in range(8):
                idx = half * 8 + i
                box.rowconfigure(i + 1, weight=1)
                self.text(box, f"{idx:02d}", 15, TEXT, True).grid(row=i + 1, column=0)
                self.text(box, f"{idx * 0.7:.1f} m").grid(row=i + 1, column=1)
                for col, key in ((2, KEYS[3 + idx]), (3, KEYS[19 + idx])):
                    self.entry(box, self.fields, key).grid(
                        row=i + 1, column=col, ipady=4, padx=4
                    )
                val = self.text(box, "-", 14, MINT)
                val.grid(row=i + 1, column=4)
                if not idx:
                    self.energy_labels = []
                self.energy_labels.append(val)
        line = self.row(p)
        self.text(line, "XML only").pack(side="left", padx=(0, 16))
        for key, title in (
            ("BaudRate", "Baud"),
            ("TakeEffectFrameCount", "Trigger frames"),
            ("LoseEffectFrameCount", "Hold frames"),
        ):
            self.field(line, title, self.fields, key)
        self.btn(line, "Use baud", self.apply_baud, right=True)

    def make_charts(self):
        p = self.pages["Live energy"]
        line = self.row(p)
        self.btn(line, "Energy mode", lambda: self.command("energy"))
        self.btn(line, "Status mode", lambda: self.command("status"))
        self.pause = self.btn(line, "Freeze graph", self.freeze)
        ttk.Combobox(
            line,
            values=("Auto", "XML limit", "Log"),
            textvariable=self.chart_max,
            width=10,
            state="readonly",
        ).pack(side="right")
        self.text(line, "Scale").pack(side="right", padx=8)
        self.live = tk.Canvas(p, bg=PANEL, highlightthickness=0)
        self.live.pack(fill="both", expand=True, pady=6)
        self.live.bind("<Motion>", self.hover)
        self.live.bind("<Leave>", lambda e: setattr(self, "cursor", None))
        line = self.row(p)
        for title, color in (
            ("Energy", MINT),
            ("Trigger threshold", ORANGE),
            ("Hold threshold", BLUE),
        ):
            self.text(line, title, 14, color, True).pack(side="left", padx=(0, 24))
        self.level = self.text(line, "", 14, TEXT)
        self.level.pack(side="right")
        p = self.pages["Noise scan"]
        line = self.row(p)
        for key, title in zip(SCAN, ("First gate", "Last gate", "Seconds")):
            self.field(line, title, self.scan_fields, key, 5)
        self.start = self.btn(line, "Start scan", self.toggle_scan, True)
        self.btn(line, "Save CSV", self.save_csv, right=True)
        self.btn(line, "View scan", lambda: self.show("Replay"), right=True)
        self.progress = ttk.Progressbar(p, maximum=1)
        self.progress.pack(fill="x", pady=6)
        self.scan_plot = tk.Canvas(p, bg=PANEL, highlightthickness=0)
        self.scan_plot.pack(fill="both", expand=True, pady=6)
        self.scan_info = self.text(
            p, "Scan an empty area. All selected gates are sampled simultaneously.", 14
        )
        self.scan_info.pack(anchor="w", pady=7)
        p = self.pages["Replay"]
        line = self.row(p)
        self.btn(line, "Open CSV", self.load_csv)
        self.play = self.btn(line, "Play", self.playback, True)
        self.btn(line, "Rewind", self.rewind)
        self.text(line, "Gate").pack(side="left", padx=8)
        self.choose = ttk.Combobox(
            line, textvariable=self.gate, width=5, state="readonly"
        )
        self.choose.pack(side="left")
        self.readout = self.text(line, "", 14, MINT)
        self.readout.pack(side="right")
        self.plot = tk.Canvas(p, bg=PANEL, highlightthickness=0)
        self.plot.pack(fill="both", expand=True, pady=6)
        self.plot.bind("<Motion>", self.hover)
        self.plot.bind("<Leave>", lambda e: setattr(self, "cursor", None))
        self.plot.bind("<Button-1>", self.seek)
        self.replay_info = self.text(p, "Open a CSV or record a noise scan.", 14)
        self.replay_info.pack(anchor="w", pady=7)

    def values(self):
        return settings({key: var.get() for key, var in self.fields.items()})

    def options(self):
        return scan_options({k: v.get() for k, v in self.scan_fields.items()})

    def populate(self, values):
        for key, value in zip(KEYS, values):
            self.fields[key].set(str(value))

    def load_xml(self, path=None):
        if not path:
            path = filedialog.askopenfilename(
                parent=self.window, filetypes=[("AppConfig", "*.xml")]
            )
        if not path:
            return
        try:
            root = profile(path)
            fields = root.find("ParamSetting").attrib
            self.populate(settings(fields))
            for key in ("TakeEffectFrameCount", "LoseEffectFrameCount"):
                self.fields[key].set(fields.get(key, ""))
            self.fields["BaudRate"].set(root.get("BaudRate"))
            for k, v in self.scan_fields.items():
                v.set(root.find("NoiseScan").get(k))
            self.xml = root
            self.summary.configure(
                text="XML profile   /   Gate offset 0.70 m   /   Edit values locally before saving or writing."
            )
            self.note("XML loaded into the editor. No device settings changed.")
        except (ValueError, OSError) as exc:
            self.note(str(exc), True)

    def save_xml(self):
        try:
            values = self.values()
            scan = self.options()
            baud = number(self.fields["BaudRate"].get(), "Baud", 4000000, 1)
            for key in ("TakeEffectFrameCount", "LoseEffectFrameCount"):
                value = self.fields[key].get()
                if value:
                    number(value, key, 65535)
                    self.xml.find("ParamSetting").set(key, value)
                else:
                    self.xml.find("ParamSetting").attrib.pop(key, None)
            path = filedialog.asksaveasfilename(
                parent=self.window,
                defaultextension=".xml",
                filetypes=[("AppConfig", "*.xml")],
            )
            if path:
                export(path, self.xml, values, scan, baud)
                self.note("Saved XML. No commands were sent to the sensor.")
        except (ValueError, OSError) as exc:
            self.note(str(exc), True)

    def apply_baud(self):
        v = self.viewer
        if v.device or v.source.get() != "Radar UART":
            self.note(
                "Disconnect and select Radar UART before copying the profile baud rate.",
                True,
            )
            return
        try:
            v.baud.set(number(self.fields["BaudRate"].get(), "Baud", 4000000, 1))
            self.note(
                "Baud copied to the connection controls. Connect in the main window."
            )
        except ValueError as exc:
            self.note(str(exc), True)

    def lock(self, busy):
        v = self.viewer
        for widget in self.controls + self.entries + [v.button]:
            widget.configure(state="disabled" if busy else "normal")
        for field in (v.model, v.source):
            field.configure(state="disabled" if busy else "readonly")

    def command(self, action):
        v = self.viewer
        if self.pending or self.scanning:
            self.note("Finish the current operation first.", True)
            return
        if (
            v.device is None
            or v.source.get() != "Radar UART"
            or v.model.get() != "LD2420"
        ):
            self.note(
                "Select LD2420 and Radar UART, then connect directly in the main window.",
                True,
            )
            return
        desired = None
        if action == "write":
            if not self.snapshot:
                self.note(
                    "Read this device before writing. Load XML after reading to apply a saved profile.",
                    True,
                )
                return
            try:
                desired = self.values()
            except ValueError as exc:
                self.note(str(exc), True)
                return
            changed = [
                f"{k}    {a} -> {b}"
                for k, a, b in zip(KEYS, self.snapshot[1], desired)
                if a != b
            ]
            if not changed:
                self.note("No changes to write.")
                return
            preview = "\n".join(changed[:10])
            if len(changed) > 10:
                preview += f"\n... and {len(changed) - 10} more"
            if not messagebox.askyesno(
                "Write LD2420 parameters?",
                f"Write {len(changed)} settings to {v.port.get()} and verify them?\n\n{preview}\n\n"
                "Use only with the LD2420 application parameter map. Interrupted writes can apply partially.",
                parent=self.window,
                default="no",
            ):
                return
        elif action != "read":
            if not messagebox.askyesno(
                "Change radar output?",
                f"Switch the LD2420 on {v.port.get()} to {action} mode?",
                parent=self.window,
                default="no",
            ):
                return
        # Modal confirmations keep the Tk event loop running, including unplug detection.
        if v.device is None:
            self.note("The sensor disconnected. Reconnect before trying again.", True)
            return
        self.lock(True)
        self.note("Waiting for module acknowledgements...")
        self.action = action
        self.pending = self.worker.submit(
            transaction, v.device, action, self.snapshot, desired
        )

    def finish(self):
        try:
            firmware, values = self.pending.result()
            if values is not None:
                self.snapshot = firmware, values
                self.populate(values)
                self.summary.configure(
                    text=f"LD2420   /   {firmware}   /   {self.viewer.port.get()}   /   35 parameters read from sensor"
                )
                self.note(
                    "Write verified by readback."
                    if self.action == "write"
                    else "Device parameters loaded. XML-only fields were kept."
                )
            else:
                self.note(f"{firmware}   /   Output mode acknowledged: {self.action}")
        except Exception as exc:
            self.snapshot = None
            self.note(
                f"{exc} Read again before writing. Check the sensor if a transaction was interrupted.",
                True,
            )
        finally:
            self.pending = None
            self.lock(False)
            if self.viewer.decoder:
                self.viewer.decoder.buffer.clear()
            self.latest = None

    def disconnected(self):
        self.snapshot = None
        self.latest = None
        self.frozen = False
        self.pause.configure(text="Freeze graph")
        if self.scanning:
            self.stop_scan("Input changed. Scan stopped.")
        self.summary.configure(
            text="Local settings   /   Read this device before writing."
        )

    def freeze(self):
        self.frozen = not self.frozen
        self.pause.configure(text="Resume" if self.frozen else "Freeze graph")
        self.rendered = 0

    def sample(self, now, levels):
        self.latest = levels
        self.last = now
        if not self.scanning:
            return
        if not self.capture.add(now, levels):
            self.progress["value"] = 1
            self.stop_scan(
                "Sample limit reached."
                if len(self.capture.rows) >= MAX_ROWS
                else "Scan finished."
            )
            return
        for i in self.capture.gates:
            self.totals[i] += levels[i]
            self.peaks[i] = max(self.peaks[i], levels[i])

    def toggle_scan(self):
        if self.scanning:
            self.stop_scan("Stopped. Save CSV or view the recorded samples.")
            return
        try:
            options = self.options()
        except ValueError as exc:
            self.note(str(exc), True)
            return
        if self.latest is None or time.monotonic() - self.last > STALE:
            self.note(
                "No gate data yet. Use Demo or connect a module reporting energy.", True
            )
            return
        if not self.discard():
            return
        self.use_capture(Capture(self.viewer.source.get(), *options))
        self.scanning = True
        self.start.configure(text="Stop scan")
        self.progress["value"] = 0
        self.note(
            "Recording selected gates simultaneously. Keep the detection area empty."
        )

    def discard(self):
        return not (self.unsaved or self.scanning) or messagebox.askyesno(
            "Unsaved recording",
            "Discard the current scan?",
            parent=self.window,
            default="no",
        )

    def stop_scan(self, message):
        self.scanning = False
        self.unsaved = bool(self.capture.rows)
        self.start.configure(text="Start scan")
        self.note(message)

    def use_capture(self, capture):
        self.capture = capture
        self.unsaved = False
        self.gate.set(str(capture.first))
        self.choose.configure(values=tuple(capture.gates))
        self.rewind()
        self.graph_key = None
        self.peaks = [0] * 16
        self.totals = [0] * 16
        for _, levels in capture.rows:
            for i, value in zip(capture.gates, levels):
                self.peaks[i] = max(self.peaks[i], value)
                self.totals[i] += value
        self.progress["value"] = 1 if capture.rows else 0

    def save_csv(self):
        if self.scanning or not self.capture or not self.capture.rows:
            self.note("Finish a scan before saving.", True)
            return
        path = filedialog.asksaveasfilename(
            parent=self.window,
            defaultextension=".csv",
            initialfile=time.strftime("LD2420_%Y%m%d_%H%M%S.csv"),
            filetypes=[("Scan", "*.csv")],
        )
        if path:
            try:
                self.capture.save(path)
                self.unsaved = False
                self.note(f"Saved {len(self.capture.rows)} samples.")
            except OSError as exc:
                self.note(str(exc), True)

    def load_csv(self):
        if self.scanning:
            self.note("Stop the scan before opening a file.", True)
            return
        path = filedialog.askopenfilename(
            parent=self.window, filetypes=[("Scan", "*.csv")]
        )
        if path and self.discard():
            try:
                self.use_capture(Capture.load(path))
                self.note(
                    "Click to seek. Hover over the chart to inspect individual samples."
                )
            except (csv.Error, ValueError, OSError) as exc:
                self.note(str(exc), True)

    def playback(self):
        if not self.capture or not self.capture.rows or self.scanning:
            self.note("Load a CSV or finish a noise scan first.", True)
            return
        if self.position >= self.capture.rows[-1][0]:
            self.position = 0
        self.playing = not self.playing
        self.play_start = time.monotonic() - self.position
        self.play.configure(text="Pause" if self.playing else "Play")

    def rewind(self):
        self.position = 0
        self.playing = False
        self.play.configure(text="Play")

    def hover(self, event):
        self.cursor = event.x

    def seek(self, event):
        if self.capture and self.capture.rows:
            width = max(1, self.plot.winfo_width() - 100)
            self.position = (
                max(0, min(1, (event.x - 72) / width)) * self.capture.rows[-1][0]
            )
            self.play_start = time.monotonic() - self.position

    def label(self, c, x, y, text, color=MUTED, anchor="center", size=13):
        c.create_text(
            x, y, text=text, fill=color, anchor=anchor, font=(self.viewer.font, -size)
        )

    def axes(self, c, maximum, log=False):
        w, h = c.winfo_width(), c.winfo_height()
        c.delete("all")
        height = max(1, h - 115)

        def y(value):
            if log:
                return h - 55 - height * math.log1p(value) / math.log1p(maximum)
            return h - 55 - height * min(1, value / maximum)

        for i in range(5):
            n = math.expm1(i * math.log1p(maximum) / 4) if log else maximum * i / 4
            self.label(c, 62, y(n), f"{n:.0f}", anchor="e", size=12)
            c.create_line(72, y(n), w - 28, y(n), fill=GRID)
        return w, h, y

    def bars(self, scan=False):
        c = self.scan_plot if scan else self.live
        if scan:
            if not self.capture or not self.capture.rows:
                c.delete("all")
                self.label(
                    c,
                    c.winfo_width() / 2,
                    c.winfo_height() / 2,
                    "Waiting for a scan",
                    TEXT,
                    size=18,
                )
                return
            gates = self.capture.gates
            n = len(self.capture.rows)
            levels = [total / n for total in self.totals]
            peaks = self.peaks
            hold = None
            title = f"{self.capture.source}     /     Mean energy and peak by gate"
            self.scan_info.configure(
                text=f"{n} samples   /   {self.capture.rows[-1][0]:.1f} s   /   Mint = mean     Orange = peak"
            )
        else:
            if not self.latest or time.monotonic() - self.last > STALE:
                c.delete("all")
                self.label(
                    c,
                    c.winfo_width() / 2,
                    c.winfo_height() / 2,
                    "Waiting for all 16 gate energies",
                    TEXT,
                    size=18,
                )
                self.level.configure(text="")
                return
            gates = GATES
            levels = self.latest
            try:
                values = self.values()
                peaks = values[3:19]
                hold = values[19:]
                title = f"Gate energy    /    Active profile gates {values[0]} to {values[1]}"
            except ValueError:
                peaks = [0] * 16
                hold = None
                title = "Gate energy    /    Correct the settings to show thresholds"
        maximum = max(4, max(levels), max(peaks), max(hold or (0,)))
        if not scan and self.chart_max.get() == "XML limit":
            maximum = int(self.xml.find("DataProcess").get("PeakValueShowMax"))
        w, h, y = self.axes(c, maximum, not scan and self.chart_max.get() == "Log")
        self.label(c, 24, 28, title, TEXT, "w", 16)
        step = (w - 100) / len(gates)
        picked = None
        for col, i in enumerate(gates):
            x = 72 + step * (col + 0.5)
            if self.cursor is not None and abs(self.cursor - x) < step / 2:
                picked = i
            r = min(36, step * 0.31)
            c.create_rectangle(
                x - r,
                y(levels[i]),
                x + r,
                y(0),
                fill=TEXT if i == picked else MINT,
                outline="",
            )
            if peaks[i]:
                c.create_line(
                    x - r - 3, y(peaks[i]), x + r + 3, y(peaks[i]), fill=ORANGE, width=3
                )
            if hold and hold[i]:
                c.create_line(
                    x - r - 3, y(hold[i]), x + r + 3, y(hold[i]), fill=BLUE, width=2
                )
            self.label(c, x, h - 36, f"{i:02d}", TEXT)
            self.label(c, x, h - 16, f"{levels[i]:.0f}", MINT, size=12)
        if not scan:
            i = picked if picked is not None else max(gates, key=lambda j: levels[j])
            self.level.configure(text=f"Gate {i:02d}   /   {levels[i]}")

    def replay(self):
        c = self.plot
        if not self.capture or not self.capture.rows or self.scanning:
            c.delete("all")
            self.readout.configure(text="")
            self.replay_info.configure(text="Finish a scan or open a CSV recording.")
            return
        rows = self.capture.rows
        gate = int(self.gate.get())
        idx = gate - self.capture.first
        duration = rows[-1][0]
        w, h = c.winfo_width(), c.winfo_height()
        key = (id(rows), gate, w, h)

        def x(t):
            return 72 + (w - 100) * t / max(0.001, duration)

        if self.graph_key != key:
            self.graph_key = key
            w, h, y = self.axes(c, max(4, self.peaks[gate]))
            self.label(
                c,
                24,
                28,
                f"{self.capture.source}    /    Gate {gate:02d}    /    {len(rows)} samples",
                TEXT,
                "w",
                16,
            )
            for i in range(6):
                t = duration * i / 5
                self.label(c, x(t), h - 30, f"{t:.1f} s", size=12)
            # Preserve narrow peaks even when thousands of samples share a pixel.
            columns = {}
            for t, levels in rows:
                pixel = round(x(t))
                value = levels[idx]
                low, high = columns.get(pixel, (value, value))
                columns[pixel] = (min(low, value), max(high, value))
            points = []
            for px, (low, high) in columns.items():
                points.extend((px, y(low), px, y(high)))
            c.create_line(*points, fill=MINT, width=2)
            self.replay_info.configure(
                text=f"Mean {self.totals[gate] / len(rows):.1f}   /   Peak {self.peaks[gate]}   /   Hover to inspect, click to seek"
            )
        c.delete("marker")
        c.create_line(
            x(self.position),
            52,
            x(self.position),
            h - 50,
            fill=ORANGE,
            width=2,
            tags="marker",
        )
        pos = self.position
        if self.cursor is not None:
            pos = duration * max(0, min(1, (self.cursor - 72) / max(1, w - 100)))
            c.create_line(
                x(pos), 52, x(pos), h - 50, fill=TEXT, dash=(4, 4), tags="marker"
            )
        t, levels = rows[max(0, bisect_right(rows, pos, key=lambda row: row[0]) - 1)]
        self.readout.configure(text=f"{t:.2f} s     /     Energy {levels[idx]}")

    def tick(self, now):
        if self.pending and self.pending.done():
            self.finish()
        if now - self.rendered < 0.09:
            return
        self.rendered = now
        source = self.viewer.source.get()
        if source == "Demo":
            levels = tuple(
                round(
                    (9000 / (i + 1) ** 1.5) * (1.2 + math.sin(now * 3 + i) ** 2)
                    + 4000 * math.exp(-((i - 6 - 4 * math.sin(now / 2)) ** 2))
                )
                for i in GATES
            )
            self.sample(now, levels)
        if self.scanning:
            elapsed = (
                now - self.capture.started if self.capture.started is not None else 0
            )
            self.progress["value"] = min(1, elapsed / self.capture.seconds)
            if now - self.last > STALE:
                self.stop_scan("Gate stream stopped. The recording is incomplete.")
            elif elapsed >= self.capture.seconds or len(self.capture.rows) >= MAX_ROWS:
                self.stop_scan("Scan finished. View or save the recording.")
        if self.playing:
            self.position = min(now - self.play_start, self.capture.rows[-1][0])
            if self.position >= self.capture.rows[-1][0]:
                self.playing = False
                self.play.configure(text="Play")
        if not self.window.winfo_viewable():
            return
        desc = (
            "SIMULATION"
            if source == "Demo"
            else (
                f"{source}   /   {self.viewer.port.get()}   /   {self.viewer.baud.get()} baud"
                if self.viewer.device
                else "Disconnected"
            )
        )
        self.connection.configure(text=desc)
        if self.active == "Settings":
            for i, widget in enumerate(self.energy_labels):
                widget.configure(
                    text=str(self.latest[i])
                    if self.latest and now - self.last < STALE
                    else "-"
                )
        elif self.active == "Live energy" and not self.frozen:
            self.bars()
        elif self.active == "Noise scan":
            self.bars(True)
        elif self.active == "Replay":
            self.replay()
