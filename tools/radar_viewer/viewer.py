"""Live desktop viewer. Run python viewer.py --demo to try it without hardware."""

import argparse
import math
import time
import tkinter as tk
from tkinter import ttk

from radar import MODELS, SOURCES, STALE, Decoder, default_baud, demo
from theme import BG, COLORS, GRID, MINT, MUTED, PANEL, TEXT

RANGES = {"LD2450": (3, 6, 9), "LD2451": (25, 50, 100, 150), "LD2420": (4, 8, 12)}


def ports():
    from serial.tools.list_ports import comports

    return [port.device for port in sorted(comports())]


class Viewer:
    def __init__(self, root, model="LD2450", source="Demo", port="", baud=None):
        self.root = root
        root.title("HLK  /  Radar viewer")
        root.geometry("1000x660")
        root.minsize(850, 560)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.device = None
        self.studio = None
        self.decoder = None
        self.started = time.monotonic()
        self.status = ""
        self.font = (
            "Segoe UI"
            if root.tk.call("tk", "windowingsystem") == "win32"
            else "DejaVu Sans"
        )
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(
            "TCombobox",
            fieldbackground=GRID,
            foreground=TEXT,
            arrowcolor=TEXT,
            background=GRID,
            bordercolor=GRID,
            lightcolor=GRID,
            darkcolor=GRID,
            insertcolor=TEXT,
            padding=6,
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", GRID), ("disabled", PANEL)],
            foreground=[("disabled", MUTED)],
            selectbackground=[("readonly", GRID)],
            selectforeground=[("readonly", TEXT)],
        )
        root.option_add("*TCombobox*Listbox.background", PANEL)
        root.option_add("*TCombobox*Listbox.foreground", TEXT)

        bar = tk.Frame(root, bg=BG)
        bar.pack(fill="x", padx=20, pady=(16, 10))
        self.model = self.field(bar, 0, "SENSOR", model, MODELS, 10)
        self.source = self.field(bar, 1, "INPUT", source, SOURCES, 12)
        self.port = self.field(bar, 2, "PORT", port, (), 15)
        self.port.configure(postcommand=self.refresh_ports)
        self.baud = self.field(
            bar, 3, "BAUD", "", (9600, 115200, 230400, 256000, 460800), 9
        )
        self.scale = self.field(bar, 4, "RANGE (m)", "", (), 6)
        self.button = tk.Button(
            bar,
            command=self.toggle,
            relief="flat",
            borderwidth=0,
            bg=MINT,
            fg=BG,
            activebackground=TEXT,
            cursor="hand2",
            font=(self.font, -14, "bold"),
            width=12,
            pady=6,
        )
        self.button.grid(row=1, column=5, sticky="nsew")
        self.canvas = tk.Canvas(root, bg=BG, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        for field in (self.model, self.source):
            field.bind("<<ComboboxSelected>>", self.configure)
        self.tools = tk.Button(
            root,
            text="LD2420 studio",
            command=self.show_studio,
            bg=GRID,
            fg=TEXT,
            activebackground=MINT,
            font=(self.font, -14, "bold"),
            relief="flat",
            cursor="hand2",
        )
        self.configure()
        if baud is not None:
            self.baud.set(baud)
        if port and source != "Demo":
            self.toggle()
        self.tick()

    def field(self, bar, col, label, value, options, width):
        bar.columnconfigure(col, weight=2 if col == 2 else 1)
        tk.Label(bar, text=label, bg=BG, fg=MUTED, font=(self.font, -11, "bold")).grid(
            row=0, column=col, sticky="w", pady=(0, 5)
        )
        box = ttk.Combobox(
            bar,
            values=options,
            state="readonly",
            width=width,
            font=(self.font, -14),
            exportselection=False,
        )
        box.set(value)
        box.grid(row=1, column=col, sticky="nsew", padx=(0, 12))
        return box

    def show_studio(self):
        from studio import Studio

        if self.studio is None:
            self.studio = Studio(self)
        self.studio.window.deiconify()
        self.studio.window.lift()

    def refresh_ports(self):
        try:
            self.port.configure(values=ports())
        except (ImportError, OSError) as exc:
            self.status = f"Cannot list ports ({exc}). Install pyserial or type the port manually."

    def configure(self, event=None):
        self.disconnect()
        model, source = self.model.get(), self.source.get()
        if model == "LD2420":
            self.tools.place(
                relx=1, rely=1, x=-40, y=-74, anchor="se", width=232, height=38
            )
        else:
            self.tools.place_forget()
            if self.studio:
                self.studio.window.withdraw()
        self.baud.set(default_baud(model, source))
        self.scale.configure(values=RANGES[model])
        self.scale.set({"LD2450": 6, "LD2451": 100, "LD2420": 8}[model])
        if source == "Demo":
            self.button.configure(text="Restart demo")
            self.started = time.monotonic()
        else:
            self.refresh_ports()

    def disconnect(self):
        if self.studio:
            self.studio.disconnected()
        if self.device is not None:
            try:
                self.device.close()
            except OSError:
                pass
        self.device = self.decoder = None
        self.status = "Choose a port and connect. Close other serial monitors first."
        self.button.configure(text="Connect")
        for field in (self.port, self.baud):
            field.configure(
                state="disabled" if self.source.get() == "Demo" else "normal"
            )

    def toggle(self):
        if self.source.get() == "Demo":
            self.started = time.monotonic()
            return
        if self.device is not None:
            self.disconnect()
            return
        try:
            import serial

            port = self.port.get().strip()
            baud = int(self.baud.get())
            if not port or not 1 <= baud <= 4_000_000:
                raise ValueError(
                    "Select a port and enter a baud rate from 1 to 4000000."
                )
            self.device = serial.Serial(port, baud, timeout=0)
        except (ImportError, OSError, ValueError, OverflowError) as exc:
            self.status = f"Cannot connect: {exc}"
            return
        self.decoder = Decoder(self.model.get(), self.source.get())
        self.started = time.monotonic()
        self.button.configure(text="Disconnect")
        for field in (self.port, self.baud):
            field.configure(state="disabled")

    def close(self):
        if self.studio and self.studio.pending:
            self.root.bell()
            return
        if self.studio:
            if not self.studio.discard():
                return
            self.studio.worker.shutdown(wait=False)
        self.root.after_cancel(self.timer)
        self.disconnect()
        self.root.destroy()

    def tick(self):
        now = time.monotonic()
        targets = []
        if self.source.get() == "Demo":
            targets = demo(self.model.get(), now - self.started)
            self.status = "Simulated data   /   Select Arduino or Radar UART for a live connection."
        elif self.studio and self.studio.pending:
            self.status = "LD2420 configuration session in progress"
        elif self.device is not None:
            try:
                # Read only available bytes. A silent or busy UART must not block Tk.
                chunk = self.device.read(min(8192, self.device.in_waiting))
                if chunk:
                    self.decoder.feed(chunk, now)
                    if self.studio and self.model.get() == "LD2420":
                        for energy in self.decoder.energies:
                            self.studio.sample(now, energy)
                targets = self.decoder.targets(now)
                last = self.decoder.last
                if last is None:
                    self.status = (
                        "Waiting for a report. Check input, sensor and baud rate."
                    )
                elif now - last >= STALE:
                    self.status = (
                        f"No recent reports   /   Last reading {now - last:.1f} s ago"
                    )
                else:
                    self.status = f"Receiving   /   {self.port.get()}   /   {self.baud.get()} baud"
            except OSError as exc:
                self.disconnect()
                self.status = f"Disconnected: {exc}"
        if self.studio and self.model.get() == "LD2420":
            self.studio.tick(now)
        self.draw(targets)
        self.timer = self.root.after(50, self.tick)

    def label(self, x, y, text, size=13, color=MUTED, anchor="w", bold=False, **kwargs):
        self.canvas.create_text(
            x,
            y,
            text=text,
            fill=color,
            anchor=anchor,
            font=(self.font, -size, "bold" if bold else "normal"),
            **kwargs,
        )

    def dot(self, x, y, radius, color):
        self.canvas.create_oval(
            x - radius, y - radius, x + radius, y + radius, fill=color, outline=""
        )

    def draw(self, targets):
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 300 or h < 200:
            return
        split = w - 292
        model = self.model.get()
        limit = int(self.scale.get())
        c.create_rectangle(20, 10, split - 14, h - 54, fill=PANEL, outline="")
        c.create_rectangle(split, 10, w - 20, h - 54, fill=PANEL, outline="")
        self.label(42, 42, model, 21, TEXT, bold=True)
        self.label(split - 36, 42, self.source.get().upper(), 12, MINT, "e", True)
        self.label(split + 20, 42, "Targets", 20, TEXT, bold=True)
        self.label(w - 40, 42, str(len(targets)), 21, MINT, "e", True)
        cx, cy = (split + 6) / 2, h - 102
        radius = min(cx - 60, cy - 98)
        if model != "LD2420":
            cy -= (cy - 98 - radius) / 2
        if model == "LD2420":
            # A range-only sensor cannot provide a bearing.
            for i in range(5):
                x = cx - radius + 2 * radius * i / 4
                c.create_line(x, cy / 2, x, cy / 2 + 20, fill=MUTED)
                self.label(x, cy / 2 + 40, f"{limit * i / 4:g} m", anchor="center")
            c.create_line(cx - radius, cy / 2, cx + radius, cy / 2, fill=GRID, width=8)
            if (
                targets
                and targets[0].distance is not None
                and targets[0].distance <= limit
            ):
                x = cx - radius + 2 * radius * targets[0].distance / limit
                c.create_line(cx - radius, cy / 2, x, cy / 2, fill=MINT, width=8)
                self.dot(x, cy / 2, 9, MINT)
            self.label(
                cx, cy - 25, "Range only   /   No bearing reported", anchor="center"
            )
        else:
            for angle in range(-90, 91, 30):
                a = math.radians(angle)
                dx, dy = math.sin(a), -math.cos(a)
                c.create_line(cx, cy, cx + radius * dx, cy + radius * dy, fill=GRID)
                self.label(
                    cx + (radius + 22) * dx,
                    cy + (radius + 20) * dy,
                    f"{angle}\u00b0",
                    12,
                    anchor="center",
                )
            for i in range(1, 5):
                r = radius * i / 4
                c.create_arc(
                    cx - r,
                    cy - r,
                    cx + r,
                    cy + r,
                    start=0,
                    extent=180,
                    style="arc",
                    outline="#36566b",
                    width=1,
                )
                self.label(cx + 7, cy - r + 11, f"{limit * i / 4:g} m", 12)
            self.dot(cx, cy, 5, TEXT)
            self.label(cx, cy + 23, "SENSOR", 11, anchor="center", bold=True)

        if not targets:
            recent = (
                self.decoder
                and self.decoder.last is not None
                and time.monotonic() - self.decoder.last < STALE
            )
            empty = (
                "No targets"
                if recent or self.source.get() == "Demo"
                else "No current readings"
            )
            self.label(split + 20, 97, empty, 15)
        for i, t in enumerate(targets):
            color = COLORS[t.slot % len(COLORS)]
            outside = t.distance is not None and t.distance > limit
            if t.angle is not None:
                outside = outside or abs(t.angle) > 90
                if not outside:
                    a = math.radians(t.angle)
                    x = cx + radius * t.distance / limit * math.sin(a)
                    y = cy - radius * t.distance / limit * math.cos(a)
                    c.create_line(cx, cy, x, y, fill=color, dash=(3, 6))
                    self.dot(x, y, 11, color)
                    self.label(x, y, str(t.slot), 13, BG, "center", True)
            if i >= 5:
                continue
            y = 93 + i * min(82, (h - 145) / 5)
            c.create_line(split + 20, y - 27, w - 40, y - 27, fill=GRID)
            self.dot(split + 32, y, 11, color)
            self.label(split + 32, y, str(t.slot), 13, BG, "center", True)
            distance = "Present" if t.distance is None else f"{t.distance:.2f} m"
            self.label(split + 55, y, distance, 18, TEXT, bold=True)
            if t.angle is not None:
                self.label(w - 40, y, f"{t.angle:+.0f}\u00b0", 15, anchor="e")
                speed = (
                    f"{t.speed:+.2f} m/s"
                    if model == "LD2450"
                    else f"{t.speed:+.0f} km/h"
                )
                self.label(split + 55, y + 23, speed, 13, color)
            if outside:
                self.label(w - 40, y + 23, "Off plot", 12, anchor="e")
        self.dot(
            28, h - 27, 4, MINT if self.device or self.source.get() == "Demo" else MUTED
        )
        self.label(42, h - 27, self.status, 13, TEXT, width=w - 62)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=MODELS, default=MODELS[0])
    parser.add_argument(
        "--port", help="Arduino log or sensor port, e.g. COM4 or /dev/ttyUSB0"
    )
    parser.add_argument("--baud", type=int)
    parser.add_argument(
        "--studio",
        action="store_true",
        help="Open the LD2420 configuration and scan window",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--direct", action="store_true", help="Read the radar UART directly"
    )
    mode.add_argument(
        "--demo", action="store_true", help="Start with simulated reports"
    )
    args = parser.parse_args()
    if args.demo and (args.port or args.baud):
        parser.error("--demo does not use a serial port or baud rate")
    source = (
        "Radar UART" if args.direct else "Arduino" if args.port or args.baud else "Demo"
    )
    root = tk.Tk()
    viewer = Viewer(
        root,
        "LD2420" if args.studio else args.model,
        source,
        args.port or "",
        args.baud,
    )
    if args.studio:
        viewer.show_studio()
    root.mainloop()


if __name__ == "__main__":
    main()
