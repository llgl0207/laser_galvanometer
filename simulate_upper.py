#!/usr/bin/env python3
"""GUI simulator for upper-computer CDC commands.

Protocol:
  Byte 0   : 0xFF
  Byte 1   : fire flag (0 or 1)
  Byte 2-5 : pitch angle float32 little-endian
  Byte 6-9 : yaw angle float32 little-endian
  Byte 10  : 0xFE
"""

from __future__ import annotations

import math
import struct
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:  # pragma: no cover
    raise SystemExit("pyserial is required. Install it with: pip install -r requirements.txt") from exc


FRAME_HEAD = 0xFF
FRAME_TAIL = 0xFE


def pack_frame(fire: int, pitch: float, yaw: float) -> bytes:
    return struct.pack("<BBffB", FRAME_HEAD, 1 if fire else 0, float(pitch), float(yaw), FRAME_TAIL)


def list_serial_port_names() -> list[str]:
    return [port.device for port in list_ports.comports()]


class UpperSimulatorApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Upper Command Simulator")
        self.root.geometry("920x620")
        self.root.minsize(860, 560)

        self.serial_port: serial.Serial | None = None
        self.loop_active = False
        self.loop_start = 0.0
        self.last_send = 0.0
        self.dragging = False

        self.port_var = tk.StringVar()
        self.baud_var = tk.IntVar(value=115200)
        self.fire_var = tk.IntVar(value=0)
        self.mode_var = tk.StringVar(value="single")
        self.auto_send_var = tk.IntVar(value=1)
        self.yaw_var = tk.DoubleVar(value=0.0)
        self.pitch_var = tk.DoubleVar(value=0.0)
        self.radius_var = tk.DoubleVar(value=0.05)
        self.hz_var = tk.DoubleVar(value=2.0)
        self.yaw_start_var = tk.DoubleVar(value=-0.08)
        self.yaw_end_var = tk.DoubleVar(value=0.08)
        self.status_var = tk.StringVar(value="Disconnected")
        self.drag_range_var = tk.DoubleVar(value=0.17)
        self.drag_scale_var = tk.DoubleVar(value=1.0)

        self._build_ui()
        self._refresh_ports()
        self._update_canvas()
        self.root.after(30, self._tick)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(0, weight=1)

        left = ttk.Frame(self.root, padding=12)
        right = ttk.Frame(self.root, padding=12)
        left.grid(row=0, column=0, sticky="nsew")
        right.grid(row=0, column=1, sticky="nsew")
        left.columnconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        conn_box = ttk.LabelFrame(left, text="Connection", padding=10)
        conn_box.grid(row=0, column=0, columnspan=2, sticky="ew")
        conn_box.columnconfigure(1, weight=1)

        ttk.Label(conn_box, text="Port").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(conn_box, textvariable=self.port_var, state="readonly", width=18)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(8, 8))
        ttk.Button(conn_box, text="Refresh", command=self._refresh_ports).grid(row=0, column=2)
        ttk.Label(conn_box, text="Baud").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(conn_box, textvariable=self.baud_var, width=12).grid(row=1, column=1, sticky="w", padx=(8, 8), pady=(8, 0))
        self.connect_btn = ttk.Button(conn_box, text="Connect", command=self._toggle_connection)
        self.connect_btn.grid(row=1, column=2, pady=(8, 0))
        ttk.Label(conn_box, textvariable=self.status_var).grid(row=2, column=0, columnspan=3, sticky="w", pady=(8, 0))

        mode_box = ttk.LabelFrame(left, text="Control", padding=10)
        mode_box.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        mode_box.columnconfigure(1, weight=1)

        ttk.Label(mode_box, text="Mode").grid(row=0, column=0, sticky="w")
        ttk.Combobox(
            mode_box,
            textvariable=self.mode_var,
            state="readonly",
            values=("single", "circle", "sweep"),
            width=12,
        ).grid(row=0, column=1, sticky="w", padx=(8, 0))

        ttk.Checkbutton(mode_box, text="Fire", variable=self.fire_var).grid(row=0, column=2, padx=(16, 0), sticky="w")
        ttk.Checkbutton(mode_box, text="Auto Send", variable=self.auto_send_var).grid(row=0, column=3, padx=(16, 0), sticky="w")

        self._add_float_entry(mode_box, "Yaw", self.yaw_var, 1, 0)
        self._add_float_entry(mode_box, "Pitch", self.pitch_var, 2, 0)
        self._add_float_entry(mode_box, "Radius", self.radius_var, 3, 0)
        self._add_float_entry(mode_box, "Hz", self.hz_var, 4, 0)
        self._add_float_entry(mode_box, "Yaw Start", self.yaw_start_var, 5, 0)
        self._add_float_entry(mode_box, "Yaw End", self.yaw_end_var, 6, 0)

        ttk.Label(mode_box, text="Drag Range (rad)").grid(row=7, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(mode_box, textvariable=self.drag_range_var, width=10).grid(row=7, column=1, sticky="w", padx=(8, 0), pady=(8, 0))
        ttk.Label(mode_box, text="Drag Scale").grid(row=7, column=2, sticky="w", pady=(8, 0))
        ttk.Entry(mode_box, textvariable=self.drag_scale_var, width=10).grid(row=7, column=3, sticky="w", padx=(8, 0), pady=(8, 0))

        button_row = ttk.Frame(left)
        button_row.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        ttk.Button(button_row, text="Send Once", command=self._send_once).pack(side=tk.LEFT)
        ttk.Button(button_row, text="Start Loop", command=self._start_loop).pack(side=tk.LEFT, padx=(8, 0))
        ttk.Button(button_row, text="Stop Loop", command=self._stop_loop).pack(side=tk.LEFT, padx=(8, 0))
        ttk.Button(button_row, text="Center Pad", command=self._center_pad).pack(side=tk.LEFT, padx=(8, 0))

        canvas_box = ttk.LabelFrame(right, text="Drag Pad", padding=10)
        canvas_box.grid(row=0, column=0, sticky="nsew")
        canvas_box.rowconfigure(0, weight=1)
        canvas_box.columnconfigure(0, weight=1)

        self.canvas = tk.Canvas(canvas_box, width=360, height=360, bg="#12151d", highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.canvas.bind("<Button-1>", self._on_canvas_press)
        self.canvas.bind("<B1-Motion>", self._on_canvas_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_canvas_release)

        info_box = ttk.LabelFrame(right, text="Hint", padding=10)
        info_box.grid(row=1, column=0, sticky="ew", pady=(12, 0))
        ttk.Label(
            info_box,
            text="Drag the knob to adjust yaw/pitch quickly. Use the input boxes for precise values.",
            wraplength=360,
            justify="left",
        ).grid(row=0, column=0, sticky="w")

    def _add_float_entry(self, parent: ttk.Frame, label: str, var: tk.Variable, row: int, column: int) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=column, sticky="w", pady=(8, 0))
        ttk.Entry(parent, textvariable=var, width=12).grid(row=row, column=column + 1, sticky="w", padx=(8, 0), pady=(8, 0))

    def _refresh_ports(self) -> None:
        ports = list_serial_port_names()
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _toggle_connection(self) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            finally:
                self.serial_port = None
            self.connect_btn.configure(text="Connect")
            self.status_var.set("Disconnected")
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Port", "Please select a serial port first.")
            return

        try:
            self.serial_port = serial.Serial(port, baudrate=int(self.baud_var.get()), timeout=1)
        except Exception as exc:  # pragma: no cover
            messagebox.showerror("Connection failed", str(exc))
            self.serial_port = None
            return

        self.connect_btn.configure(text="Disconnect")
        self.status_var.set(f"Connected to {port}")

    def _is_connected(self) -> bool:
        return self.serial_port is not None and self.serial_port.is_open

    def _send_frame(self, fire: int, pitch: float, yaw: float) -> None:
        if not self._is_connected():
            self.status_var.set("Disconnected")
            return

        try:
            self.serial_port.write(pack_frame(fire, pitch, yaw))
            self.serial_port.flush()
            self.status_var.set(f"Sent: fire={fire} pitch={pitch:.4f} yaw={yaw:.4f}")
        except Exception as exc:  # pragma: no cover
            self.status_var.set(f"Send failed: {exc}")

    def _read_current_target(self) -> tuple[int, float, float]:
        fire = 1 if self.fire_var.get() else 0
        pitch = float(self.pitch_var.get())
        yaw = float(self.yaw_var.get())
        return fire, pitch, yaw

    def _send_once(self) -> None:
        fire, pitch, yaw = self._read_current_target()
        self._send_frame(fire, pitch, yaw)

    def _start_loop(self) -> None:
        if not self._is_connected():
            messagebox.showwarning("Connection", "Please connect the serial port first.")
            return
        if not self.loop_active:
            self.loop_active = True
            self.loop_start = time.monotonic()
            self.last_send = 0.0
            self.status_var.set("Loop started")

    def _stop_loop(self) -> None:
        self.loop_active = False
        self.status_var.set("Loop stopped")

    def _center_pad(self) -> None:
        self.yaw_var.set(0.0)
        self.pitch_var.set(0.0)
        self._update_canvas()

    def _canvas_center(self) -> tuple[float, float]:
        return 180.0, 180.0

    def _canvas_radius(self) -> float:
        return 132.0

    def _value_to_canvas(self, yaw: float, pitch: float) -> tuple[float, float]:
        scale = max(float(self.drag_range_var.get()) * float(self.drag_scale_var.get()), 1e-6)
        radius = self._canvas_radius()
        cx, cy = self._canvas_center()
        x = cx + (yaw / scale) * radius
        y = cy - (pitch / scale) * radius
        return x, y

    def _canvas_to_value(self, x: float, y: float) -> tuple[float, float]:
        scale = max(float(self.drag_range_var.get()) * float(self.drag_scale_var.get()), 1e-6)
        radius = self._canvas_radius()
        cx, cy = self._canvas_center()
        yaw = ((x - cx) / radius) * scale
        pitch = ((cy - y) / radius) * scale
        yaw = max(-scale, min(scale, yaw))
        pitch = max(-scale, min(scale, pitch))
        return yaw, pitch

    def _update_canvas(self) -> None:
        self.canvas.delete("all")
        cx, cy = self._canvas_center()
        radius = self._canvas_radius()
        self.canvas.create_oval(cx - radius, cy - radius, cx + radius, cy + radius, outline="#2a3446", width=2)
        self.canvas.create_line(cx - radius, cy, cx + radius, cy, fill="#364156", width=1)
        self.canvas.create_line(cx, cy - radius, cx, cy + radius, fill="#364156", width=1)
        self.canvas.create_text(cx, 18, text="Yaw/Pitch Pad", fill="#b9c4d6", font=("Segoe UI", 10, "bold"))

        x, y = self._value_to_canvas(float(self.yaw_var.get()), float(self.pitch_var.get()))
        knob_r = 12
        self.canvas.create_oval(x - knob_r, y - knob_r, x + knob_r, y + knob_r, fill="#4cc9f0", outline="#ffffff", width=2)
        self.canvas.create_text(12, 340, anchor="w", text=f"Yaw={float(self.yaw_var.get()):+.4f}   Pitch={float(self.pitch_var.get()):+.4f}", fill="#d9e2f1")

    def _on_canvas_press(self, event: tk.Event) -> None:
        self.dragging = True
        self._set_from_canvas(event.x, event.y)

    def _on_canvas_drag(self, event: tk.Event) -> None:
        if self.dragging:
            self._set_from_canvas(event.x, event.y)

    def _on_canvas_release(self, event: tk.Event) -> None:
        self.dragging = False
        self._set_from_canvas(event.x, event.y)

    def _set_from_canvas(self, x: float, y: float) -> None:
        yaw, pitch = self._canvas_to_value(x, y)
        self.yaw_var.set(round(yaw, 5))
        self.pitch_var.set(round(pitch, 5))
        self._update_canvas()
        if self.auto_send_var.get() and self._is_connected():
            self._send_once()

    def _tick(self) -> None:
        if self.loop_active and self._is_connected():
            mode = self.mode_var.get()
            now = time.monotonic()
            hz = max(float(self.hz_var.get()), 0.001)
            period = 1.0 / hz
            if now - self.last_send >= period:
                self.last_send = now
                fire = 1 if self.fire_var.get() else 0

                if mode == "single":
                    pitch = float(self.pitch_var.get())
                    yaw = float(self.yaw_var.get())
                elif mode == "circle":
                    phase = 2.0 * math.pi * hz * (now - self.loop_start)
                    radius = float(self.radius_var.get())
                    pitch = float(self.pitch_var.get()) + radius * math.sin(phase)
                    yaw = float(self.yaw_var.get()) + radius * math.cos(phase)
                else:
                    phase = math.sin(2.0 * math.pi * hz * (now - self.loop_start))
                    center_pitch = float(self.pitch_var.get())
                    yaw_start = float(self.yaw_start_var.get())
                    yaw_end = float(self.yaw_end_var.get())
                    yaw = yaw_start + (yaw_end - yaw_start) * 0.5 * (phase + 1.0)
                    pitch = center_pitch

                self._send_frame(fire, pitch, yaw)

        self._update_canvas()
        self.root.after(30, self._tick)


def main() -> int:
    root = tk.Tk()
    app = UpperSimulatorApp(root)
    root.mainloop()
    if app.serial_port is not None:
        try:
            app.serial_port.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
