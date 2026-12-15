#!/usr/bin/env python3
"""
DraftBot GUI Controller
=======================
A Tkinter-based graphical interface for controlling the DraftBot
5-bar linkage drawing robot over serial.

Usage:
    python gui/main.py

Requirements:
    pip install pyserial>=3.5
    (Tkinter is included with most Python installations)
"""

import math
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext

import serial
import serial.tools.list_ports


# ── Colours & Styling ────────────────────────────────────────

BG              = "#1e1e2e"
BG_LIGHT        = "#2a2a3d"
BG_CARD         = "#313145"
FG              = "#cdd6f4"
FG_DIM          = "#6c7086"
ACCENT          = "#89b4fa"
ACCENT_HOVER    = "#74c7ec"
GREEN           = "#a6e3a1"
RED             = "#f38ba8"
YELLOW          = "#f9e2af"
ORANGE          = "#fab387"
MAUVE           = "#cba6f7"
TEAL            = "#94e2d5"
SURFACE         = "#45475a"

FONT_FAMILY     = "Segoe UI"
FONT            = (FONT_FAMILY, 10)
FONT_BOLD       = (FONT_FAMILY, 10, "bold")
FONT_TITLE      = (FONT_FAMILY, 14, "bold")
FONT_SECTION    = (FONT_FAMILY, 11, "bold")
FONT_MONO       = ("Consolas", 9)
FONT_BIG_BUTTON = (FONT_FAMILY, 11, "bold")


# ── Robot Constants (mirrored from firmware) ─────────────────

BASE_DISTANCE = 42.5
L1            = 100.0
L2            = 132.0
PEN_OFFSET    = 68.0
LINK_WIDTH    = 20.0
LEFT_HOME_DEG = 180.0
RIGHT_HOME_DEG= 0.0


# ══════════════════════════════════════════════════════════════
#  MAIN APPLICATION
# ══════════════════════════════════════════════════════════════

class DraftBotGUI:
    """Main GUI application for the DraftBot controller."""

    # ── construction ─────────────────────────────────────────

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("DraftBot Controller")
        self.root.configure(bg=BG)
        self.root.minsize(960, 700)

        # Serial state
        self.serial_port: serial.Serial | None = None
        self.serial_thread: threading.Thread | None = None
        self.serial_running = False
        self.connected = False

        # Robot state tracking
        self.is_homed = False
        self.pen_is_up = True
        self.is_busy = False

        # Apply styling
        self._configure_styles()

        # Build the UI
        self._build_ui()

        # Populate serial port list
        self._refresh_ports()

        # Handle close
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ── ttk styles ───────────────────────────────────────────

    def _configure_styles(self):
        style = ttk.Style()
        style.theme_use("clam")

        style.configure(".", background=BG, foreground=FG, font=FONT)
        style.configure("TFrame", background=BG)
        style.configure("Card.TFrame", background=BG_CARD)
        style.configure("TLabel", background=BG, foreground=FG, font=FONT)
        style.configure("Card.TLabel", background=BG_CARD, foreground=FG)
        style.configure("Title.TLabel", background=BG, foreground=ACCENT,
                         font=FONT_TITLE)
        style.configure("Section.TLabel", background=BG_CARD, foreground=ACCENT,
                         font=FONT_SECTION)
        style.configure("Dim.TLabel", background=BG_CARD, foreground=FG_DIM,
                         font=FONT)
        style.configure("Status.TLabel", background=BG, foreground=FG_DIM,
                         font=FONT)

        # Buttons
        style.configure("Accent.TButton", background=ACCENT, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Accent.TButton",
                  background=[("active", ACCENT_HOVER), ("disabled", SURFACE)])

        style.configure("Green.TButton", background=GREEN, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Green.TButton",
                  background=[("active", TEAL), ("disabled", SURFACE)])

        style.configure("Red.TButton", background=RED, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Red.TButton",
                  background=[("active", ORANGE), ("disabled", SURFACE)])

        style.configure("Yellow.TButton", background=YELLOW, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Yellow.TButton",
                  background=[("active", ORANGE), ("disabled", SURFACE)])

        style.configure("Mauve.TButton", background=MAUVE, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Mauve.TButton",
                  background=[("active", ACCENT), ("disabled", SURFACE)])

        style.configure("Teal.TButton", background=TEAL, foreground=BG,
                         font=FONT_BOLD, padding=(12, 6))
        style.map("Teal.TButton",
                  background=[("active", GREEN), ("disabled", SURFACE)])

        style.configure("Small.TButton", background=SURFACE, foreground=FG,
                         font=FONT, padding=(8, 4))
        style.map("Small.TButton",
                  background=[("active", BG_LIGHT)])

        # Combobox
        style.configure("TCombobox", fieldbackground=BG_LIGHT,
                         background=SURFACE, foreground=FG, font=FONT,
                         arrowcolor=ACCENT)

        # Entry
        style.configure("TEntry", fieldbackground=BG_LIGHT, foreground=FG,
                         font=FONT, insertcolor=FG)

        # Separator
        style.configure("TSeparator", background=SURFACE)

        # LabelFrame
        style.configure("TLabelframe", background=BG_CARD, foreground=ACCENT)
        style.configure("TLabelframe.Label", background=BG_CARD,
                         foreground=ACCENT, font=FONT_SECTION)

    # ── build top-level UI ───────────────────────────────────

    def _build_ui(self):
        # Title bar
        title_frame = ttk.Frame(self.root)
        title_frame.pack(fill=tk.X, padx=16, pady=(12, 4))
        ttk.Label(title_frame, text="⬡  DraftBot Controller",
                  style="Title.TLabel").pack(side=tk.LEFT)

        self.status_label = ttk.Label(title_frame, text="● Disconnected",
                                       style="Status.TLabel")
        self.status_label.pack(side=tk.RIGHT)

        # Main horizontal panes
        main = ttk.Frame(self.root)
        main.pack(fill=tk.BOTH, expand=True, padx=12, pady=8)

        # Left column – controls
        left = ttk.Frame(main)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        self._build_connection_card(left)
        self._build_home_card(left)
        self._build_pen_card(left)
        self._build_move_card(left)
        self._build_step_card(left)
        self._build_shape_card(left)
        self._build_raw_card(left)

        # Right column – serial log + canvas preview
        right = ttk.Frame(main)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(6, 0))

        self._build_preview_card(right)
        self._build_log_card(right)

    # ── Connection Card ──────────────────────────────────────

    def _build_connection_card(self, parent):
        card = self._card(parent, "🔌  Serial Connection")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(row, text="Port:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 6))

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(row, textvariable=self.port_var,
                                        width=22, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(0, 6))

        ttk.Button(row, text="⟳", style="Small.TButton", width=3,
                   command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 6))

        self.connect_btn = ttk.Button(row, text="Connect",
                                       style="Green.TButton",
                                       command=self._toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=(0, 6))

        ttk.Label(row, text="Baud: 115200", style="Dim.TLabel").pack(
            side=tk.RIGHT)

    # ── Home Card ────────────────────────────────────────────

    def _build_home_card(self, parent):
        card = self._card(parent, "🏠  Homing")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X)

        ttk.Button(row, text="HOME", style="Accent.TButton",
                   command=lambda: self._send("HOME")).pack(
            side=tk.LEFT, padx=(0, 8))

        ttk.Button(row, text="HOME TEST (no switches)",
                   style="Small.TButton",
                   command=lambda: self._send("HOME TEST")).pack(
            side=tk.LEFT, padx=(0, 8))

        self.home_status = ttk.Label(row, text="Not homed",
                                      style="Dim.TLabel")
        self.home_status.pack(side=tk.RIGHT)

    # ── Pen Card ─────────────────────────────────────────────

    def _build_pen_card(self, parent):
        card = self._card(parent, "🖊  Pen Control")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X)

        ttk.Button(row, text="PEN UP  ↑", style="Teal.TButton",
                   command=lambda: self._send("PEN UP")).pack(
            side=tk.LEFT, padx=(0, 8))

        ttk.Button(row, text="PEN DOWN  ↓", style="Mauve.TButton",
                   command=lambda: self._send("PEN DOWN")).pack(
            side=tk.LEFT, padx=(0, 8))

        self.pen_status = ttk.Label(row, text="Pen: UP",
                                     style="Dim.TLabel")
        self.pen_status.pack(side=tk.RIGHT)

    # ── Move Card ────────────────────────────────────────────

    def _build_move_card(self, parent):
        card = self._card(parent, "📐  Move (mm)")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X)

        ttk.Label(row, text="X:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.move_x = ttk.Entry(row, width=8)
        self.move_x.insert(0, "90")
        self.move_x.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(row, text="Y:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.move_y = ttk.Entry(row, width=8)
        self.move_y.insert(0, "130")
        self.move_y.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Button(row, text="MOVE", style="Accent.TButton",
                   command=self._do_move).pack(side=tk.LEFT)

    # ── Step Card ────────────────────────────────────────────

    def _build_step_card(self, parent):
        card = self._card(parent, "⚙  Step Motor")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X)

        ttk.Label(row, text="Motor:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.step_motor_var = tk.StringVar(value="L")
        motor_combo = ttk.Combobox(row, textvariable=self.step_motor_var,
                                    values=["L", "R"], width=4,
                                    state="readonly")
        motor_combo.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(row, text="Steps:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.step_count = ttk.Entry(row, width=8)
        self.step_count.insert(0, "+100")
        self.step_count.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Button(row, text="STEP", style="Yellow.TButton",
                   command=self._do_step).pack(side=tk.LEFT)

    # ── Shape Card ───────────────────────────────────────────

    def _build_shape_card(self, parent):
        card = self._card(parent, "✦  Draw Shape")

        # Row 1: shape type
        r1 = ttk.Frame(card, style="Card.TFrame")
        r1.pack(fill=tk.X, pady=(0, 6))

        ttk.Label(r1, text="Shape:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.shape_var = tk.StringVar(value="CIRCLE")
        shape_combo = ttk.Combobox(r1, textvariable=self.shape_var,
                                    values=["SQUARE", "TRIANGLE", "CIRCLE",
                                            "ROBO"],
                                    width=12, state="readonly")
        shape_combo.pack(side=tk.LEFT)

        # Row 2: centre + size
        r2 = ttk.Frame(card, style="Card.TFrame")
        r2.pack(fill=tk.X, pady=(0, 6))

        ttk.Label(r2, text="Center X:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.shape_cx = ttk.Entry(r2, width=6)
        self.shape_cx.insert(0, "90")
        self.shape_cx.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(r2, text="Y:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.shape_cy = ttk.Entry(r2, width=6)
        self.shape_cy.insert(0, "130")
        self.shape_cy.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(r2, text="Size:", style="Card.TLabel").pack(
            side=tk.LEFT, padx=(0, 4))
        self.shape_size = ttk.Entry(r2, width=6)
        self.shape_size.insert(0, "40")
        self.shape_size.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Button(r2, text="DRAW", style="Green.TButton",
                   command=self._do_shape).pack(side=tk.LEFT)

        # Quick preset buttons
        r3 = ttk.Frame(card, style="Card.TFrame")
        r3.pack(fill=tk.X)

        ttk.Label(r3, text="Quick:", style="Dim.TLabel").pack(
            side=tk.LEFT, padx=(0, 6))

        for shape in ("SQUARE", "TRIANGLE", "CIRCLE", "ROBO"):
            ttk.Button(r3, text=shape, style="Small.TButton",
                       command=lambda s=shape: self._quick_shape(s)).pack(
                side=tk.LEFT, padx=(0, 4))

    # ── Raw Command Card ─────────────────────────────────────

    def _build_raw_card(self, parent):
        card = self._card(parent, "⌨  Raw Command")

        row = ttk.Frame(card, style="Card.TFrame")
        row.pack(fill=tk.X)

        self.raw_entry = ttk.Entry(row, width=40)
        self.raw_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 8))
        self.raw_entry.bind("<Return>", lambda _: self._do_raw())

        ttk.Button(row, text="Send", style="Accent.TButton",
                   command=self._do_raw).pack(side=tk.LEFT)

    # ── Preview Canvas Card ──────────────────────────────────

    def _build_preview_card(self, parent):
        card = self._card(parent, "🗺  Workspace Preview")

        self.canvas = tk.Canvas(card, bg="#181825", highlightthickness=0,
                                 height=300)
        self.canvas.pack(fill=tk.BOTH, expand=True, pady=(0, 4))

        self.canvas.bind("<Configure>", self._draw_workspace)
        self.canvas.bind("<Button-1>", self._canvas_click)

        ttk.Label(card, text="Click to set MOVE target • grid = 20 mm",
                  style="Dim.TLabel").pack()

    # ── Log Card ─────────────────────────────────────────────

    def _build_log_card(self, parent):
        card = self._card(parent, "📋  Serial Log")

        self.log_text = scrolledtext.ScrolledText(
            card, height=12, bg="#181825", fg=GREEN,
            insertbackground=FG, font=FONT_MONO, wrap=tk.WORD,
            relief=tk.FLAT, state=tk.DISABLED
        )
        self.log_text.pack(fill=tk.BOTH, expand=True)

        self.log_text.tag_configure("sent", foreground=ACCENT)
        self.log_text.tag_configure("recv", foreground=GREEN)
        self.log_text.tag_configure("error", foreground=RED)
        self.log_text.tag_configure("info", foreground=FG_DIM)

        btn_row = ttk.Frame(card, style="Card.TFrame")
        btn_row.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(btn_row, text="Clear Log", style="Small.TButton",
                   command=self._clear_log).pack(side=tk.RIGHT)

    # ── card helper ──────────────────────────────────────────

    def _card(self, parent, title: str) -> ttk.Frame:
        outer = ttk.Frame(parent)
        outer.pack(fill=tk.X, pady=(0, 6))

        card = ttk.Frame(outer, style="Card.TFrame", padding=10)
        card.pack(fill=tk.X)

        ttk.Label(card, text=title, style="Section.TLabel").pack(
            anchor=tk.W, pady=(0, 6))

        return card

    # ══════════════════════════════════════════════════════════
    #  SERIAL CONNECTION
    # ══════════════════════════════════════════════════════════

    def _refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        names = [p.device for p in ports]
        self.port_combo["values"] = names
        if names and not self.port_var.get():
            self.port_var.set(names[0])

    def _toggle_connection(self):
        if self.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("No Port", "Select a serial port first.")
            return

        try:
            self.serial_port = serial.Serial(port, 115200, timeout=0.1)
            time.sleep(0.1)  # let the Arduino reset
        except serial.SerialException as exc:
            messagebox.showerror("Connection Error", str(exc))
            return

        self.connected = True
        self.serial_running = True
        self.serial_thread = threading.Thread(target=self._serial_reader,
                                               daemon=True)
        self.serial_thread.start()

        self.connect_btn.configure(text="Disconnect", style="Red.TButton")
        self.status_label.configure(text=f"● Connected ({port})",
                                     foreground=GREEN)
        self._log(f"Connected to {port} @ 115200 baud", "info")

    def _disconnect(self):
        self.serial_running = False
        if self.serial_thread:
            self.serial_thread.join(timeout=2)
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()

        self.serial_port = None
        self.connected = False
        self.is_homed = False
        self.is_busy = False

        self.connect_btn.configure(text="Connect", style="Green.TButton")
        self.status_label.configure(text="● Disconnected", foreground=FG_DIM)
        self.home_status.configure(text="Not homed", foreground=FG_DIM)
        self._log("Disconnected", "info")

    # ── serial reader thread ─────────────────────────────────

    def _serial_reader(self):
        """Continuously read lines from the serial port."""
        while self.serial_running:
            try:
                if self.serial_port and self.serial_port.is_open:
                    line = self.serial_port.readline()
                    if line:
                        decoded = line.decode("utf-8", errors="replace").strip()
                        if decoded:
                            self.root.after(0, self._handle_response, decoded)
            except (serial.SerialException, OSError):
                self.root.after(0, self._disconnect)
                break

    def _handle_response(self, line: str):
        """Process a line received from the Arduino."""
        tag = "recv"

        if line.startswith("ERROR"):
            tag = "error"
        elif line.startswith("READY"):
            tag = "info"

        self._log(f"← {line}", tag)

        # Track robot state from responses
        upper = line.upper()

        if "OK HOME" in upper:
            self.is_homed = True
            self.is_busy = False
            self.home_status.configure(text="✓ Homed", foreground=GREEN)

        elif "OK PEN UP" in upper:
            self.pen_is_up = True
            self.pen_status.configure(text="Pen: UP ↑", foreground=TEAL)

        elif "OK PEN DOWN" in upper:
            self.pen_is_up = False
            self.pen_status.configure(text="Pen: DOWN ↓", foreground=MAUVE)

        elif upper.startswith("DONE"):
            self.is_busy = False

        elif upper.startswith("OK") and "STARTED" in upper:
            self.is_busy = True

        elif upper.startswith("ERROR"):
            self.is_busy = False

    # ══════════════════════════════════════════════════════════
    #  COMMAND SENDING
    # ══════════════════════════════════════════════════════════

    def _send(self, command: str):
        """Send a raw command string over serial."""
        if not self.connected or not self.serial_port:
            messagebox.showwarning("Not Connected",
                                    "Connect to the Arduino first.")
            return

        cmd = command.strip()
        self._log(f"→ {cmd}", "sent")

        try:
            self.serial_port.write((cmd + "\n").encode("utf-8"))
        except serial.SerialException as exc:
            self._log(f"Send error: {exc}", "error")
            self._disconnect()

    def _do_move(self):
        x = self.move_x.get().strip()
        y = self.move_y.get().strip()
        if not x or not y:
            messagebox.showwarning("Input Error", "Enter both X and Y.")
            return
        self._send(f"MOVE {x} {y}")
        self._draw_workspace()

    def _do_step(self):
        motor = self.step_motor_var.get()
        steps = self.step_count.get().strip()
        if not steps:
            messagebox.showwarning("Input Error", "Enter step count.")
            return
        # Ensure it has a sign prefix
        if steps[0] not in ('+', '-'):
            steps = '+' + steps
        self._send(f"STEP {motor} {steps}")

    def _do_shape(self):
        shape = self.shape_var.get()
        cx = self.shape_cx.get().strip()
        cy = self.shape_cy.get().strip()
        sz = self.shape_size.get().strip()
        if not all([cx, cy, sz]):
            messagebox.showwarning("Input Error",
                                    "Fill in center X, Y and size.")
            return
        self._send(f"SHAPE {shape} {cx} {cy} {sz}")
        self._draw_workspace()

    def _quick_shape(self, shape: str):
        """Set the shape combo and send with current coordinates."""
        self.shape_var.set(shape)
        self._do_shape()

    def _do_raw(self):
        cmd = self.raw_entry.get().strip()
        if cmd:
            self._send(cmd)
            self.raw_entry.delete(0, tk.END)

    # ══════════════════════════════════════════════════════════
    #  WORKSPACE PREVIEW
    # ══════════════════════════════════════════════════════════

    def _draw_workspace(self, event=None):
        """Draw a schematic top-down view of the robot workspace."""
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 10 or h < 10:
            return

        # Workspace in mm: roughly X ∈ [-100, 160], Y ∈ [-20, 280]
        ws_x_min, ws_x_max = -100, 160
        ws_y_min, ws_y_max = -20, 280
        ws_w = ws_x_max - ws_x_min
        ws_h = ws_y_max - ws_y_min

        margin = 20
        scale = min((w - 2 * margin) / ws_w, (h - 2 * margin) / ws_h)

        def to_canvas(mx, my):
            cx = margin + (mx - ws_x_min) * scale
            cy = h - margin - (my - ws_y_min) * scale
            return cx, cy

        # Grid lines (every 20 mm)
        for gx in range(ws_x_min, ws_x_max + 1, 20):
            x1, y1 = to_canvas(gx, ws_y_min)
            x2, y2 = to_canvas(gx, ws_y_max)
            c.create_line(x1, y1, x2, y2, fill="#252536", width=1)
        for gy in range(ws_y_min, ws_y_max + 1, 20):
            x1, y1 = to_canvas(ws_x_min, gy)
            x2, y2 = to_canvas(ws_x_max, gy)
            c.create_line(x1, y1, x2, y2, fill="#252536", width=1)

        # Axes
        ax0x, ax0y = to_canvas(0, 0)
        axx, axy = to_canvas(ws_x_max, 0)
        ayx, ayy = to_canvas(0, ws_y_max)
        c.create_line(ax0x, ax0y, axx, axy, fill=SURFACE, width=1, dash=(4, 4))
        c.create_line(ax0x, ax0y, ayx, ayy, fill=SURFACE, width=1, dash=(4, 4))

        # Motor positions
        lm_x, lm_y = to_canvas(0, 0)
        rm_x, rm_y = to_canvas(BASE_DISTANCE, 0)
        r = 5
        c.create_oval(lm_x - r, lm_y - r, lm_x + r, lm_y + r,
                       fill=ACCENT, outline="")
        c.create_text(lm_x, lm_y + 14, text="L Motor", fill=FG_DIM,
                       font=FONT_MONO)
        c.create_oval(rm_x - r, rm_y - r, rm_x + r, rm_y + r,
                       fill=ORANGE, outline="")
        c.create_text(rm_x, rm_y + 14, text="R Motor", fill=FG_DIM,
                       font=FONT_MONO)

        # Draw shape preview (the currently entered shape parameters)
        try:
            cx_val = float(self.shape_cx.get())
            cy_val = float(self.shape_cy.get())
            sz_val = float(self.shape_size.get())
            shape_name = self.shape_var.get()

            pts = self._generate_shape_preview(shape_name, cx_val, cy_val,
                                                sz_val)
            if pts and len(pts) >= 2:
                canvas_pts = [to_canvas(px, py) for px, py in pts]
                for i in range(len(canvas_pts) - 1):
                    c.create_line(canvas_pts[i][0], canvas_pts[i][1],
                                   canvas_pts[i + 1][0], canvas_pts[i + 1][1],
                                   fill=MAUVE, width=2)
                # center marker
                ccx, ccy = to_canvas(cx_val, cy_val)
                c.create_line(ccx - 4, ccy - 4, ccx + 4, ccy + 4,
                               fill=YELLOW, width=1)
                c.create_line(ccx - 4, ccy + 4, ccx + 4, ccy - 4,
                               fill=YELLOW, width=1)
        except (ValueError, AttributeError):
            pass

        # Move target preview
        try:
            mx_val = float(self.move_x.get())
            my_val = float(self.move_y.get())
            mtx, mty = to_canvas(mx_val, my_val)
            c.create_oval(mtx - 4, mty - 4, mtx + 4, mty + 4,
                           fill=GREEN, outline="")
            c.create_text(mtx + 10, mty, text=f"({mx_val:.0f},{my_val:.0f})",
                           fill=GREEN, font=FONT_MONO, anchor=tk.W)
        except (ValueError, AttributeError):
            pass

        # Store transform for click handling
        self._ws_transform = (ws_x_min, ws_y_min, scale, margin, w, h)

    def _canvas_click(self, event):
        """Set MOVE coordinates from a canvas click."""
        if not hasattr(self, '_ws_transform'):
            return
        ws_x_min, ws_y_min, scale, margin, w, h = self._ws_transform
        mx = ws_x_min + (event.x - margin) / scale
        my = ws_y_min + (h - margin - event.y) / scale
        self.move_x.delete(0, tk.END)
        self.move_x.insert(0, f"{mx:.1f}")
        self.move_y.delete(0, tk.END)
        self.move_y.insert(0, f"{my:.1f}")
        self._draw_workspace()

    def _generate_shape_preview(self, shape, cx, cy, size):
        """Generate preview points for a shape (Python-side approximation)."""
        pts = []
        if shape == "SQUARE":
            hs = size / 2
            pts = [(cx - hs, cy + hs), (cx + hs, cy + hs),
                   (cx + hs, cy - hs), (cx - hs, cy - hs),
                   (cx - hs, cy + hs)]
        elif shape == "TRIANGLE":
            bw = 2 * size / math.sqrt(3)
            top_y = cy + (2 / 3) * size
            bot_y = cy - (1 / 3) * size
            pts = [(cx, top_y), (cx - bw / 2, bot_y),
                   (cx + bw / 2, bot_y), (cx, top_y)]
        elif shape == "CIRCLE":
            r = size / 2
            segments = 36
            for i in range(segments + 1):
                theta = 2 * math.pi * i / segments
                pts.append((cx + r * math.cos(theta),
                            cy + r * math.sin(theta)))
        elif shape == "ROBO":
            # Simplified – just show a bounding box
            letter_h = size
            text_w = ((7 - 1) * 0.8 + 0.6) * letter_h
            x0 = cx - text_w / 2
            y0 = cy - letter_h / 2
            pts = [(x0, y0), (x0 + text_w, y0),
                   (x0 + text_w, y0 + letter_h),
                   (x0, y0 + letter_h), (x0, y0)]
        return pts

    # ══════════════════════════════════════════════════════════
    #  LOGGING
    # ══════════════════════════════════════════════════════════

    def _log(self, message: str, tag: str = "info"):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, message + "\n", tag)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _clear_log(self):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    # ── shutdown ─────────────────────────────────────────────

    def _on_close(self):
        if self.connected:
            self._disconnect()
        self.root.destroy()


# ══════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════

def main():
    root = tk.Tk()

    # Set DPI awareness on Windows for sharp rendering
    try:
        from ctypes import windll
        windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    app = DraftBotGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
