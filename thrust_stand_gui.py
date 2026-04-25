#!/usr/bin/env python3
"""
Simple serial GUI for Amaltheia thrust stand firmware.

Expected command protocol:
  ARM
  DISARM
  SET <1000-2000>
  STREAM <1-200>
  STATUS
  TARE
  CAL <grams>
  TELEM
  PING
  HX

Expected telemetry format from firmware:
  DATA,<ms>,<sample>,<armed>,<pwm_us>,<raw_counts>,<thrust_mg>[,<battery_v>]
  STATUS,<ms>,<armed>,<pwm_us>,<stream_hz>,<raw_counts>,<thrust_mg>[,<battery_v>]
"""

from __future__ import annotations

import csv
import datetime as dt
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except Exception as exc:  # pragma: no cover
    serial = None
    list_ports = None
    SERIAL_IMPORT_ERROR = str(exc)
else:
    SERIAL_IMPORT_ERROR = ""


class ThrustStandGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Amaltheia Thrust Stand")
        self.root.geometry("980x700")

        self.ser: serial.Serial | None = None
        self.arduino_ser: serial.Serial | None = None
        self.rx_buffer = ""
        self.arduino_rx_buffer = ""
        self.logging_enabled = False
        self.log_rows: list[list[str]] = []

        self.connection_var = tk.StringVar(value="Disconnected")
        self.arduino_connection_var = tk.StringVar(value="Disconnected")
        self.status_var = tk.StringVar(value="Idle")
        self.armed_var = tk.StringVar(value="0")
        self.pwm_var = tk.StringVar(value="1000")
        self.sample_var = tk.StringVar(value="0")
        self.time_ms_var = tk.StringVar(value="0")
        self.stream_var = tk.StringVar(value="20")
        self.cal_grams_var = tk.StringVar(value="500")
        self.raw_counts_var = tk.StringVar(value="0")
        self.thrust_mg_var = tk.StringVar(value="0")
        self.battery_v_var = tk.StringVar(value="0.000")
        self.arduino_line_var = tk.StringVar(value="-")

        self.baud_var = tk.StringVar(value="115200")
        self.port_var = tk.StringVar(value="COM12")
        self.arduino_baud_var = tk.StringVar(value="115200")
        self.arduino_port_var = tk.StringVar(value="COM11")
        self.set_pwm_var = tk.DoubleVar(value=1000.0)
        self.set_pwm_display_var = tk.StringVar(value="1000")
        self.manual_pwm_var = tk.StringVar(value="1000")
        self.manual_pwm_editing = False
        self.use_timer_var = tk.BooleanVar(value=False)
        self.hold_seconds_var = tk.StringVar(value="2.0")
        self.timer_status_var = tk.StringVar(value="Timer: off")
        self.idle_pwm_us = 1100
        self.auto_idle_after_id: str | None = None
        self.timer_tick_after_id: str | None = None
        self.auto_idle_deadline_monotonic = 0.0
        self.log_btn_text = tk.StringVar(value="Start Log")
        self.sweep_max_pwm_var = tk.StringVar(value="1999")
        self.sweep_step_us_var = tk.StringVar(value="25")
        self.sweep_update_ms_var = tk.StringVar(value="100")
        self.sweep_auto_log_var = tk.BooleanVar(value=True)
        self.sweep_auto_arm_var = tk.BooleanVar(value=True)
        self.sweep_status_var = tk.StringVar(value="Sweep: idle")
        self.sweep_after_id: str | None = None
        self.sweep_active = False
        self.sweep_start_pwm = 1100
        self.sweep_max_pwm = 1999
        self.sweep_step_us = 25
        self.sweep_update_ms = 100
        self.sweep_current_pwm = 1100
        self.sweep_shutdown_after_ids: list[str] = []

        self._build_ui()
        self._sync_pwm_controls(1000)
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(20, self._poll_serial)

    def _build_ui(self) -> None:
        container = ttk.Frame(self.root, padding=10)
        container.pack(fill=tk.BOTH, expand=True)

        conn = ttk.LabelFrame(container, text="Connection", padding=8)
        conn.pack(fill=tk.X)

        ttk.Label(conn, text="STM Port").grid(row=0, column=0, sticky=tk.W, padx=(0, 6))
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var, width=28, state="readonly")
        self.port_combo.grid(row=0, column=1, sticky=tk.W)

        ttk.Button(conn, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=6)

        ttk.Label(conn, text="Baud").grid(row=0, column=3, sticky=tk.W, padx=(10, 6))
        ttk.Entry(conn, textvariable=self.baud_var, width=10).grid(row=0, column=4, sticky=tk.W)

        self.connect_btn = ttk.Button(conn, text="Connect", command=self._toggle_connection)
        self.connect_btn.grid(row=0, column=5, padx=(10, 0))

        ttk.Label(conn, text="State:").grid(row=0, column=6, sticky=tk.E, padx=(16, 4))
        ttk.Label(conn, textvariable=self.connection_var).grid(row=0, column=7, sticky=tk.W)

        ttk.Label(conn, text="Arduino Port").grid(row=1, column=0, sticky=tk.W, padx=(0, 6), pady=(8, 0))
        self.arduino_port_combo = ttk.Combobox(conn, textvariable=self.arduino_port_var, width=28, state="readonly")
        self.arduino_port_combo.grid(row=1, column=1, sticky=tk.W, pady=(8, 0))

        ttk.Label(conn, text="Baud").grid(row=1, column=3, sticky=tk.W, padx=(10, 6), pady=(8, 0))
        ttk.Entry(conn, textvariable=self.arduino_baud_var, width=10).grid(row=1, column=4, sticky=tk.W, pady=(8, 0))

        self.arduino_connect_btn = ttk.Button(conn, text="Connect", command=self._toggle_arduino_connection)
        self.arduino_connect_btn.grid(row=1, column=5, padx=(10, 0), pady=(8, 0))

        ttk.Label(conn, text="State:").grid(row=1, column=6, sticky=tk.E, padx=(16, 4), pady=(8, 0))
        ttk.Label(conn, textvariable=self.arduino_connection_var).grid(row=1, column=7, sticky=tk.W, pady=(8, 0))

        cmd = ttk.LabelFrame(container, text="Control", padding=8)
        cmd.pack(fill=tk.X, pady=(10, 0))

        ttk.Button(cmd, text="ARM", command=lambda: self._send("ARM")).grid(row=0, column=0, padx=4, pady=4)
        ttk.Button(cmd, text="DISARM", command=self._disarm).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(cmd, text="STATUS", command=lambda: self._send("STATUS")).grid(row=0, column=2, padx=4, pady=4)
        ttk.Button(cmd, text="TARE", command=lambda: self._send("TARE")).grid(row=0, column=3, padx=4, pady=4)
        ttk.Button(cmd, text="TELEM", command=lambda: self._send("TELEM")).grid(row=0, column=4, padx=4, pady=4)
        ttk.Button(cmd, text="PING", command=lambda: self._send("PING")).grid(row=0, column=5, padx=4, pady=4)
        ttk.Button(cmd, text="HX?", command=lambda: self._send("HX")).grid(row=0, column=6, padx=4, pady=4)
        ttk.Label(cmd, text="Cal g").grid(row=0, column=7, sticky=tk.E, padx=(16, 4), pady=4)
        cal_entry = ttk.Entry(cmd, textvariable=self.cal_grams_var, width=8)
        cal_entry.grid(row=0, column=8, sticky=tk.W, padx=(0, 4), pady=4)
        cal_entry.bind("<Return>", lambda _event: self._send_cal())
        ttk.Button(cmd, text="CAL", command=self._send_cal).grid(row=0, column=9, padx=4, pady=4)

        ttk.Label(cmd, text="PWM us").grid(row=1, column=0, sticky=tk.W, padx=4)
        pwm_scale = ttk.Scale(
            cmd,
            from_=1000,
            to=2000,
            variable=self.set_pwm_var,
            command=self._on_pwm_slider,
            orient=tk.HORIZONTAL,
            length=260,
        )
        pwm_scale.grid(row=1, column=1, columnspan=2, sticky=tk.W, padx=4, pady=4)
        ttk.Label(cmd, textvariable=self.set_pwm_display_var, width=6).grid(row=1, column=3, sticky=tk.W, padx=(2, 8))
        pwm_entry = ttk.Entry(cmd, textvariable=self.manual_pwm_var, width=8)
        pwm_entry.grid(row=1, column=4, sticky=tk.W, padx=(0, 4))
        pwm_entry.bind("<FocusIn>", self._on_manual_pwm_focus_in)
        pwm_entry.bind("<FocusOut>", self._on_manual_pwm_focus_out)
        pwm_entry.bind("<KeyRelease>", self._on_manual_pwm_keyrelease)
        pwm_entry.bind("<Return>", lambda _event: self._set_pwm())
        ttk.Button(cmd, text="SET PWM", command=self._set_pwm).grid(row=1, column=5, padx=4, pady=4)

        ttk.Label(cmd, text="Stream Hz").grid(row=1, column=6, sticky=tk.E, padx=(20, 4))
        ttk.Entry(cmd, textvariable=self.stream_var, width=8).grid(row=1, column=7, sticky=tk.W, padx=(0, 4))
        ttk.Button(cmd, text="SET STREAM", command=self._set_stream).grid(row=1, column=8, padx=4)

        ttk.Checkbutton(cmd, text="Use Timer", variable=self.use_timer_var).grid(
            row=2, column=0, sticky=tk.W, padx=4, pady=(4, 2)
        )
        ttk.Label(cmd, text="Hold s").grid(row=2, column=1, sticky=tk.E, padx=(8, 4), pady=(4, 2))
        hold_entry = ttk.Entry(cmd, textvariable=self.hold_seconds_var, width=8)
        hold_entry.grid(row=2, column=2, sticky=tk.W, padx=(0, 4), pady=(4, 2))
        hold_entry.bind("<Return>", lambda _event: self._set_pwm())
        ttk.Button(cmd, text="Cancel Timer", command=self._cancel_auto_idle_timer).grid(
            row=2, column=3, sticky=tk.W, padx=4, pady=(4, 2)
        )
        ttk.Label(cmd, textvariable=self.timer_status_var).grid(
            row=2, column=4, columnspan=5, sticky=tk.W, padx=4, pady=(4, 2)
        )

        preset_row = ttk.Frame(cmd)
        preset_row.grid(row=3, column=0, columnspan=9, sticky=tk.W, pady=(8, 2))
        ttk.Label(preset_row, text="Presets").pack(side=tk.LEFT, padx=(0, 6))
        for pwm in range(1100, 2001, 100):
            ttk.Button(
                preset_row,
                text=str(pwm),
                width=6,
                command=lambda value=pwm: self._set_preset_pwm(value),
            ).pack(side=tk.LEFT, padx=2)

        sweep = ttk.LabelFrame(cmd, text="Sweep", padding=6)
        sweep.grid(row=4, column=0, columnspan=10, sticky=tk.EW, padx=2, pady=(8, 2))

        ttk.Label(sweep, text="Start").grid(row=0, column=0, sticky=tk.W, padx=(0, 4))
        ttk.Label(sweep, text=str(self.sweep_start_pwm)).grid(row=0, column=1, sticky=tk.W, padx=(0, 10))

        ttk.Label(sweep, text="Max").grid(row=0, column=2, sticky=tk.W, padx=(0, 4))
        ttk.Entry(sweep, textvariable=self.sweep_max_pwm_var, width=8).grid(row=0, column=3, sticky=tk.W, padx=(0, 10))

        ttk.Label(sweep, text="Step us").grid(row=0, column=4, sticky=tk.W, padx=(0, 4))
        ttk.Entry(sweep, textvariable=self.sweep_step_us_var, width=8).grid(row=0, column=5, sticky=tk.W, padx=(0, 10))

        ttk.Label(sweep, text="Update ms").grid(row=0, column=6, sticky=tk.W, padx=(0, 4))
        ttk.Entry(sweep, textvariable=self.sweep_update_ms_var, width=8).grid(row=0, column=7, sticky=tk.W, padx=(0, 10))

        ttk.Checkbutton(sweep, text="Auto Log", variable=self.sweep_auto_log_var).grid(
            row=0, column=8, sticky=tk.W, padx=(0, 8)
        )
        ttk.Checkbutton(sweep, text="Auto ARM", variable=self.sweep_auto_arm_var).grid(
            row=0, column=9, sticky=tk.W, padx=(0, 8)
        )
        ttk.Button(sweep, text="Start Sweep", command=self._start_sweep).grid(row=0, column=10, padx=(4, 4))
        ttk.Button(sweep, text="Stop Sweep", command=self._stop_sweep).grid(row=0, column=11, padx=(4, 0))
        ttk.Label(sweep, textvariable=self.sweep_status_var).grid(
            row=1, column=0, columnspan=12, sticky=tk.W, pady=(6, 0)
        )

        telem = ttk.LabelFrame(container, text="Telemetry", padding=8)
        telem.pack(fill=tk.X, pady=(10, 0))

        self._kv_label(telem, 0, "Status", self.status_var)
        self._kv_label(telem, 1, "Time ms", self.time_ms_var)
        self._kv_label(telem, 2, "Sample", self.sample_var)
        self._kv_label(telem, 3, "Armed", self.armed_var)
        self._kv_label(telem, 4, "PWM us", self.pwm_var)
        self._kv_label(telem, 5, "Raw counts", self.raw_counts_var)
        self._kv_label(telem, 6, "Thrust mg", self.thrust_mg_var)
        self._kv_label(telem, 7, "Battery V", self.battery_v_var)
        ttk.Label(telem, text="Arduino:").grid(row=2, column=0, sticky=tk.W, padx=(0, 4), pady=(6, 2))
        ttk.Label(telem, textvariable=self.arduino_line_var, width=62).grid(
            row=2, column=1, columnspan=7, sticky=tk.W, padx=(0, 14), pady=(6, 2)
        )

        log_frame = ttk.LabelFrame(container, text="Serial Log", padding=8)
        log_frame.pack(fill=tk.BOTH, expand=True, pady=(10, 0))

        btn_row = ttk.Frame(log_frame)
        btn_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(btn_row, textvariable=self.log_btn_text, command=self._toggle_logging).pack(side=tk.LEFT)
        ttk.Button(btn_row, text="Save CSV", command=self._save_csv).pack(side=tk.LEFT, padx=6)
        ttk.Button(btn_row, text="Clear Log", command=self._clear_log).pack(side=tk.LEFT)

        self.log_text = tk.Text(log_frame, height=16, wrap=tk.NONE)
        self.log_text.pack(fill=tk.BOTH, expand=True, side=tk.LEFT)
        self.log_text.configure(state=tk.DISABLED)

        yscroll = ttk.Scrollbar(log_frame, orient=tk.VERTICAL, command=self.log_text.yview)
        yscroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_text.configure(yscrollcommand=yscroll.set)

    @staticmethod
    def _kv_label(parent: ttk.LabelFrame, row: int, key: str, value_var: tk.StringVar) -> None:
        ttk.Label(parent, text=f"{key}:").grid(row=row // 4, column=(row % 4) * 2, sticky=tk.W, padx=(0, 4), pady=2)
        ttk.Label(parent, textvariable=value_var, width=14).grid(
            row=row // 4, column=(row % 4) * 2 + 1, sticky=tk.W, padx=(0, 14), pady=2
        )

    @staticmethod
    def _normalize_battery_v(raw_value: str) -> str:
        text = raw_value.strip()
        if not text:
            return ""
        try:
            value = float(text)
        except ValueError:
            return text
        if value > 100.0:
            value /= 1000.0
        return f"{value:.3f}"

    def _refresh_ports(self) -> None:
        ports: list[str] = []
        if list_ports is not None:
            ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        self.arduino_port_combo["values"] = ports
        preferred_stm = "COM12"
        preferred_arduino = "COM11"
        if ports and self.port_var.get() not in ports:
            if preferred_stm in ports:
                self.port_var.set(preferred_stm)
            elif preferred_arduino in ports and len(ports) > 1:
                self.port_var.set(ports[0] if ports[0] != preferred_arduino else ports[1])
            else:
                self.port_var.set(ports[0])
        if ports and self.arduino_port_var.get() not in ports:
            if preferred_arduino in ports and preferred_arduino != self.port_var.get():
                self.arduino_port_var.set(preferred_arduino)
            elif preferred_stm in ports and preferred_stm != self.port_var.get():
                self.arduino_port_var.set(preferred_stm)
            else:
                fallback = ports[0]
                if len(ports) > 1 and fallback == self.port_var.get():
                    fallback = ports[1]
                self.arduino_port_var.set(fallback)
        if not ports:
            self.port_var.set("")
            self.arduino_port_var.set("")

    def _toggle_connection(self) -> None:
        if self.ser and self.ser.is_open:
            self._disconnect()
            return
        self._connect()

    def _connect(self) -> None:
        if serial is None:
            messagebox.showerror("Missing Dependency", f"pyserial import failed:\n{SERIAL_IMPORT_ERROR}")
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("No Port", "Select a COM port first.")
            return

        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Baud", "Baud must be an integer.")
            return

        if self.arduino_ser is not None and self.arduino_ser.is_open and port == self.arduino_port_var.get().strip():
            messagebox.showwarning("Port In Use", "The Arduino link is already using that COM port.")
            return

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=0, write_timeout=0.5)
        except Exception as exc:
            messagebox.showerror("Connect Failed", str(exc))
            return

        self.connection_var.set(f"Connected: {port} @ {baud}")
        self.connect_btn.configure(text="Disconnect")
        self._append_log(f"# [STM] Connected to {port} @ {baud}")
        self._send("STATUS")

    def _disconnect(self) -> None:
        if self.sweep_active:
            self._stop_sweep_internal("Stopped (STM disconnected)")
        self._cancel_auto_idle_timer()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.rx_buffer = ""
        self.connection_var.set("Disconnected")
        self.connect_btn.configure(text="Connect")
        self._append_log("# [STM] Disconnected")

    def _toggle_arduino_connection(self) -> None:
        if self.arduino_ser and self.arduino_ser.is_open:
            self._disconnect_arduino()
            return
        self._connect_arduino()

    def _connect_arduino(self) -> None:
        if serial is None:
            messagebox.showerror("Missing Dependency", f"pyserial import failed:\n{SERIAL_IMPORT_ERROR}")
            return

        port = self.arduino_port_var.get().strip()
        if not port:
            messagebox.showwarning("No Port", "Select an Arduino COM port first.")
            return

        try:
            baud = int(self.arduino_baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Baud", "Arduino baud must be an integer.")
            return

        if self.ser is not None and self.ser.is_open and port == self.port_var.get().strip():
            messagebox.showwarning("Port In Use", "The STM link is already using that COM port.")
            return

        try:
            self.arduino_ser = serial.Serial(port=port, baudrate=baud, timeout=0, write_timeout=0.5)
        except Exception as exc:
            messagebox.showerror("Connect Failed", str(exc))
            return

        self.arduino_connection_var.set(f"Connected: {port} @ {baud}")
        self.arduino_connect_btn.configure(text="Disconnect")
        self._append_log(f"# [ARD] Connected to {port} @ {baud}")

    def _disconnect_arduino(self) -> None:
        if self.arduino_ser is not None:
            try:
                self.arduino_ser.close()
            except Exception:
                pass
        self.arduino_ser = None
        self.arduino_rx_buffer = ""
        self.arduino_connection_var.set("Disconnected")
        self.arduino_line_var.set("-")
        self.arduino_connect_btn.configure(text="Connect")
        self._append_log("# [ARD] Disconnected")

    def _send(self, cmd: str) -> None:
        if self.ser is None or not self.ser.is_open:
            self._append_log(f"! Not connected. Dropped command: {cmd}")
            return
        try:
            payload = (cmd.strip() + "\n").encode("ascii")
            self.ser.write(payload)
            self._append_log(f"[STM] > {cmd.strip()}")
        except Exception as exc:
            self._append_log(f"! TX error: {exc}")
            self._disconnect()

    def _normalize_pwm(self, pwm: int) -> int:
        return max(1000, min(2000, pwm))

    def _parse_hold_seconds(self) -> float | None:
        try:
            seconds = float(self.hold_seconds_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Timer", "Hold time must be a number of seconds.")
            return None
        if seconds <= 0.0:
            messagebox.showwarning("Bad Timer", "Hold time must be greater than zero.")
            return None
        return seconds

    def _sync_pwm_controls(self, pwm: int, update_manual: bool = True) -> None:
        pwm = self._normalize_pwm(pwm)
        self.set_pwm_var.set(float(pwm))
        self.set_pwm_display_var.set(str(pwm))
        if update_manual and not self.manual_pwm_editing:
            self.manual_pwm_var.set(str(pwm))

    def _on_pwm_slider(self, raw_value: str) -> None:
        try:
            pwm = int(round(float(raw_value)))
        except (TypeError, ValueError):
            return
        pwm = self._normalize_pwm(pwm)
        self.set_pwm_display_var.set(str(pwm))

        manual_text = self.manual_pwm_var.get().strip()
        if not self.manual_pwm_editing:
            if manual_text != str(pwm):
                self.manual_pwm_var.set(str(pwm))
            return

        if manual_text.isdigit() and (1000 <= int(manual_text) <= 2000):
            if int(manual_text) != pwm:
                self.manual_pwm_var.set(str(pwm))

    def _on_manual_pwm_focus_in(self, _event: tk.Event) -> None:
        self.manual_pwm_editing = True

    def _on_manual_pwm_focus_out(self, _event: tk.Event) -> None:
        self.manual_pwm_editing = False
        text = self.manual_pwm_var.get().strip()
        if not text:
            self.manual_pwm_var.set(self.set_pwm_display_var.get())
            return
        try:
            pwm = int(text)
        except ValueError:
            self.manual_pwm_var.set(self.set_pwm_display_var.get())
            return
        pwm = self._normalize_pwm(pwm)
        self._sync_pwm_controls(pwm, update_manual=True)

    def _on_manual_pwm_keyrelease(self, _event: tk.Event) -> None:
        text = self.manual_pwm_var.get().strip()
        if not text or not text.isdigit():
            return
        pwm = int(text)
        if 1000 <= pwm <= 2000:
            slider_pwm = int(round(float(self.set_pwm_var.get())))
            if slider_pwm != pwm:
                self.set_pwm_var.set(float(pwm))
            self.set_pwm_display_var.set(str(pwm))

    def _update_timer_status(self) -> None:
        if self.auto_idle_after_id is None:
            self.timer_status_var.set("Timer: off")
            return

        remaining = self.auto_idle_deadline_monotonic - time.monotonic()
        if remaining <= 0.0:
            self.timer_status_var.set("Timer: expiring...")
            return

        self.timer_status_var.set(f"Timer: {remaining:.1f}s -> idle {self.idle_pwm_us}")
        self.timer_tick_after_id = self.root.after(100, self._update_timer_status)

    def _cancel_auto_idle_timer(self) -> None:
        if self.auto_idle_after_id is not None:
            try:
                self.root.after_cancel(self.auto_idle_after_id)
            except Exception:
                pass
            self.auto_idle_after_id = None

        if self.timer_tick_after_id is not None:
            try:
                self.root.after_cancel(self.timer_tick_after_id)
            except Exception:
                pass
            self.timer_tick_after_id = None

        self.timer_status_var.set("Timer: off")

    def _start_auto_idle_timer(self, seconds: float) -> None:
        self._cancel_auto_idle_timer()
        self.auto_idle_deadline_monotonic = time.monotonic() + seconds
        delay_ms = int(seconds * 1000.0)
        if delay_ms < 1:
            delay_ms = 1
        self.auto_idle_after_id = self.root.after(delay_ms, self._auto_set_idle)
        self._update_timer_status()

    def _auto_set_idle(self) -> None:
        self.auto_idle_after_id = None
        if self.timer_tick_after_id is not None:
            try:
                self.root.after_cancel(self.timer_tick_after_id)
            except Exception:
                pass
            self.timer_tick_after_id = None
        self.timer_status_var.set(f"Timer complete -> SET {self.idle_pwm_us}")
        self._set_pwm_command(self.idle_pwm_us, allow_timer=False)

    def _set_pwm_command(self, pwm: int, allow_timer: bool = True) -> None:
        pwm = self._normalize_pwm(pwm)
        hold_seconds: float | None = None

        if allow_timer and self.use_timer_var.get():
            hold_seconds = self._parse_hold_seconds()
            if hold_seconds is None:
                return

        self._sync_pwm_controls(pwm)
        self._send(f"SET {pwm}")

        if allow_timer and self.use_timer_var.get() and hold_seconds is not None:
            self._start_auto_idle_timer(hold_seconds)
        else:
            self._cancel_auto_idle_timer()

    def _set_preset_pwm(self, pwm: int) -> None:
        if self.sweep_active:
            self._stop_sweep_internal("Stopped (manual PWM)")
        self._set_pwm_command(pwm)

    def _set_pwm(self) -> None:
        try:
            pwm = int(self.manual_pwm_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad PWM", "PWM must be an integer 1000..2000.")
            return
        if self.sweep_active:
            self._stop_sweep_internal("Stopped (manual PWM)")
        self._set_pwm_command(pwm)

    def _set_stream(self) -> None:
        try:
            hz = int(self.stream_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Stream Rate", "Stream Hz must be an integer 1..200.")
            return
        hz = max(1, min(200, hz))
        self.stream_var.set(str(hz))
        self._send(f"STREAM {hz}")

    def _send_cal(self) -> None:
        try:
            grams = float(self.cal_grams_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Calibration", "Calibration mass must be a number in grams.")
            return
        if grams <= 0.0:
            messagebox.showwarning("Bad Calibration", "Calibration mass must be greater than zero.")
            return
        grams_i = int(round(grams))
        if grams_i <= 0:
            messagebox.showwarning("Bad Calibration", "Calibration mass must be greater than zero.")
            return
        self.cal_grams_var.set(str(grams_i))
        self._send(f"CAL {grams_i}")

    def _disarm(self) -> None:
        if self.sweep_active:
            self._stop_sweep_internal("Stopped (disarmed)")
        self._send("DISARM")
        self._cancel_auto_idle_timer()
        self._sync_pwm_controls(1000)

    def _cancel_sweep_shutdown_queue(self) -> None:
        if not self.sweep_shutdown_after_ids:
            return
        for after_id in self.sweep_shutdown_after_ids:
            try:
                self.root.after_cancel(after_id)
            except Exception:
                pass
        self.sweep_shutdown_after_ids.clear()

    def _queue_sweep_shutdown(self) -> None:
        self._cancel_sweep_shutdown_queue()
        self._cancel_auto_idle_timer()
        self._sync_pwm_controls(1000)
        self._append_log("# Sweep shutdown queued: SET 1000 -> DISARM -> DISARM")

        self.sweep_shutdown_after_ids.append(self.root.after(80, lambda: self._send("SET 1000")))
        self.sweep_shutdown_after_ids.append(self.root.after(220, lambda: self._send("DISARM")))
        self.sweep_shutdown_after_ids.append(self.root.after(360, lambda: self._send("DISARM")))

    def _parse_sweep_config(self) -> tuple[int, int, int, int] | None:
        start_pwm = self.sweep_start_pwm

        try:
            max_pwm = int(self.sweep_max_pwm_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Sweep Max", "Sweep max PWM must be an integer 1100..1999.")
            return None
        if max_pwm < start_pwm or max_pwm > 1999:
            messagebox.showwarning("Bad Sweep Max", "Sweep max PWM must be in 1100..1999.")
            return None

        try:
            step_us = int(self.sweep_step_us_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Sweep Step", "Sweep step must be an integer 1..500 us.")
            return None
        if step_us < 1 or step_us > 500:
            messagebox.showwarning("Bad Sweep Step", "Sweep step must be in 1..500 us.")
            return None

        try:
            update_ms = int(self.sweep_update_ms_var.get().strip())
        except ValueError:
            messagebox.showwarning("Bad Sweep Rate", "Sweep update must be an integer 10..5000 ms.")
            return None
        if update_ms < 10 or update_ms > 5000:
            messagebox.showwarning("Bad Sweep Rate", "Sweep update must be in 10..5000 ms.")
            return None

        self.sweep_max_pwm_var.set(str(max_pwm))
        self.sweep_step_us_var.set(str(step_us))
        self.sweep_update_ms_var.set(str(update_ms))
        return start_pwm, max_pwm, step_us, update_ms

    def _start_sweep(self) -> None:
        if self.ser is None or not self.ser.is_open:
            messagebox.showwarning("No STM Link", "Connect STM first before starting a sweep.")
            return
        if self.sweep_active:
            messagebox.showinfo("Sweep Running", "A sweep is already in progress.")
            return

        cfg = self._parse_sweep_config()
        if cfg is None:
            return
        start_pwm, max_pwm, step_us, update_ms = cfg

        self.sweep_start_pwm = start_pwm
        self.sweep_max_pwm = max_pwm
        self.sweep_step_us = step_us
        self.sweep_update_ms = update_ms
        self.sweep_current_pwm = start_pwm
        self._cancel_sweep_shutdown_queue()

        if self.sweep_auto_log_var.get():
            if not self.logging_enabled:
                self._toggle_logging()
            else:
                self.log_rows.clear()
                self._append_log("# Logging reset for sweep")

        self._cancel_auto_idle_timer()
        if self.sweep_auto_arm_var.get():
            self._send("ARM")
        if start_pwm >= max_pwm:
            self._stop_sweep_internal("Complete")
            self._queue_sweep_shutdown()
            return
        else: 
            self.sweep_active = True
            self._set_pwm_command(start_pwm, allow_timer=False)
            self.sweep_status_var.set(
                f"Sweep: running {start_pwm}->{max_pwm} step {step_us} every {update_ms} ms"
            )
            self._append_log(f"# Sweep started: start={start_pwm} max={max_pwm} step={step_us} dt_ms={update_ms}")



        self.sweep_after_id = self.root.after(update_ms, self._sweep_tick)

    def _sweep_tick(self) -> None:
        if not self.sweep_active:
            return

        next_pwm = self.sweep_current_pwm + self.sweep_step_us
        if next_pwm > self.sweep_max_pwm:
            next_pwm = self.sweep_max_pwm

        self.sweep_current_pwm = next_pwm
        self._set_pwm_command(next_pwm, allow_timer=False)

        if next_pwm >= self.sweep_max_pwm:
            self._stop_sweep_internal("Complete")
            self._queue_sweep_shutdown()
            if self.logging_enabled:
                self.sweep_shutdown_after_ids.append(self.root.after(520, self._toggle_logging))
            self.sweep_shutdown_after_ids.append(
                self.root.after(
                    680,
                    lambda: self._save_csv(
                        default_name=(
                            f"sweep_{self.sweep_start_pwm}_{self.sweep_max_pwm}"
                            f"_step{self.sweep_step_us}_dt{self.sweep_update_ms}_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
                        )
                    ),
                )
            )
            return

        self.sweep_after_id = self.root.after(self.sweep_update_ms, self._sweep_tick)

    def _stop_sweep_internal(self, reason: str = "Stopped") -> None:
        if self.sweep_after_id is not None:
            try:
                self.root.after_cancel(self.sweep_after_id)
            except Exception:
                pass
        self.sweep_after_id = None
        self._cancel_sweep_shutdown_queue()

        was_active = self.sweep_active
        self.sweep_active = False
        self.sweep_status_var.set(f"Sweep: {reason} at {self.sweep_current_pwm} us")
        if was_active:
            self._append_log(f"# Sweep {reason.lower()}: pwm={self.sweep_current_pwm}")

    def _stop_sweep(self) -> None:
        self._stop_sweep_internal("Stopped")
        self._queue_sweep_shutdown()

    def _poll_serial(self) -> None:
        if self.ser is not None and self.ser.is_open:
            try:
                waiting = self.ser.in_waiting
                if waiting > 0:
                    chunk = self.ser.read(waiting).decode("ascii", errors="ignore")
                    if chunk:
                        self.rx_buffer += chunk
                        while "\n" in self.rx_buffer:
                            line, self.rx_buffer = self.rx_buffer.split("\n", 1)
                            self._handle_stm_line(line.strip())
            except Exception as exc:
                self._append_log(f"! [STM] RX error: {exc}")
                self._disconnect()

        if self.arduino_ser is not None and self.arduino_ser.is_open:
            try:
                waiting = self.arduino_ser.in_waiting
                if waiting > 0:
                    chunk = self.arduino_ser.read(waiting).decode("ascii", errors="ignore")
                    if chunk:
                        self.arduino_rx_buffer += chunk
                        while "\n" in self.arduino_rx_buffer:
                            line, self.arduino_rx_buffer = self.arduino_rx_buffer.split("\n", 1)
                            self._handle_arduino_line(line.strip())
            except Exception as exc:
                self._append_log(f"! [ARD] RX error: {exc}")
                self._disconnect_arduino()

        self.root.after(20, self._poll_serial)

    def _handle_stm_line(self, line: str) -> None:
        if not line:
            return

        self._append_log(f"[STM] < {line}")

        if line.startswith("DATA,"):
            parts = line.split(",")
            if len(parts) in (7, 8):
                if len(parts) == 8:
                    _, time_ms, sample, armed, pwm, raw_counts, _thrust_mg, battery_v = parts
                else:
                    _, time_ms, sample, armed, pwm, raw_counts, _thrust_mg = parts
                    battery_v = ""
                battery_v_norm = self._normalize_battery_v(battery_v)
                self.time_ms_var.set(time_ms)
                self.sample_var.set(sample)
                self.armed_var.set(armed)
                self.pwm_var.set(pwm)
                self.raw_counts_var.set(raw_counts)
                if battery_v_norm:
                    self.battery_v_var.set(battery_v_norm)
                self.status_var.set("Streaming")
                self._append_csv_row(
                    "STM",
                    "DATA",
                    line,
                    time_ms,
                    sample,
                    armed,
                    pwm,
                    self.stream_var.get(),
                    raw_counts,
                    "",
                    battery_v_norm,
                )

        elif line.startswith("STATUS,"):
            parts = line.split(",")
            if len(parts) in (7, 8):
                if len(parts) == 8:
                    _, time_ms, armed, pwm, stream_hz, raw_counts, _thrust_mg, battery_v = parts
                else:
                    _, time_ms, armed, pwm, stream_hz, raw_counts, _thrust_mg = parts
                    battery_v = ""
                battery_v_norm = self._normalize_battery_v(battery_v)
                self.time_ms_var.set(time_ms)
                self.armed_var.set(armed)
                self.pwm_var.set(pwm)
                self.stream_var.set(stream_hz)
                self.raw_counts_var.set(raw_counts)
                if battery_v_norm:
                    self.battery_v_var.set(battery_v_norm)
                self.status_var.set("Status")
                self._append_csv_row(
                    "STM",
                    "STATUS",
                    line,
                    time_ms,
                    "",
                    armed,
                    pwm,
                    stream_hz,
                    raw_counts,
                    "",
                    battery_v_norm,
                )
        elif line.startswith("ERR"):
            self.status_var.set(line)
            self._append_csv_row("STM", "ERR", line)
        elif line.startswith("OK"):
            self.status_var.set(line)
            self._append_csv_row("STM", "OK", line)
        elif line == "PONG":
            self.status_var.set("PONG")
            self._append_csv_row("STM", "PONG", line)
        elif line.startswith("HX,"):
            parts = line.split(",")
            if len(parts) == 5:
                _, ready, raw, zero, cpg_milli = parts
                self.status_var.set(f"HX ready={ready} zero={zero} cpgx1000={cpg_milli}")
                self.raw_counts_var.set(raw)
            self._append_csv_row("STM", "HX", line)
        elif line.startswith("THRUST_STAND_READY"):
            self.status_var.set("Ready")
            self._append_csv_row("STM", "READY", line)
        else:
            self._append_csv_row("STM", "LINE", line)

    def _handle_arduino_line(self, line: str) -> None:
        if not line:
            return

        self.arduino_line_var.set(line)
        self._append_log(f"[ARD] < {line}")

        if line.startswith("ARD_READY,"):
            parts = line.split(",")
            if len(parts) == 3:
                try:
                    zero_factor = int(parts[1])
                    calibration_factor = float(parts[2])
                except ValueError:
                    self._append_csv_row("ARD", "ARD_LINE", line)
                    return

                self.arduino_line_var.set(f"ready zero={zero_factor} cal={calibration_factor:.3f}")
                self._append_csv_row("ARD", "ARD_READY", line)
                return

            self._append_csv_row("ARD", "ARD_LINE", line)
            return

        if line.startswith("ARD,"):
            parts = [part.strip() for part in line.split(",")]
            if len(parts) >= 5:
                try:
                    grams = float(parts[1])
                    raw_counts = int(parts[2])
                    zero_factor = int(parts[3])
                    calibration_factor = float(parts[4])
                except ValueError:
                    self._append_csv_row("ARD", "ARD_LINE", line)
                    return

                thrust_mg = int(round(grams * 1000.0))
                self.thrust_mg_var.set(str(thrust_mg))
                self.arduino_line_var.set(
                    f"{grams:.3f} g raw={raw_counts} zero={zero_factor} cal={calibration_factor:.3f}"
                )
                self._append_csv_row(
                    "ARD",
                    "ARD_DATA",
                    line,
                    raw_counts=str(raw_counts),
                    thrust_mg=str(thrust_mg),
                )
                return

            self._append_csv_row("ARD", "ARD_LINE", line)
            return

        # Some Arduino sketches emit plain grams like "12.3 g" without an ARD prefix.
        grams_line = line.strip()
        if grams_line.lower().endswith(" g"):
            grams_text = grams_line[:-2].strip()
            try:
                grams = float(grams_text)
            except ValueError:
                self._append_csv_row("ARD", "ARD_LINE", line)
                return

            thrust_mg = int(round(grams * 1000.0))
            self.thrust_mg_var.set(str(thrust_mg))
            self._append_csv_row(
                "ARD",
                "ARD_DATA",
                line,
                thrust_mg=str(thrust_mg),
            )
            return

        self._append_csv_row("ARD", "ARD_LINE", line)

    def _append_csv_row(
        self,
        source: str,
        packet_type: str,
        raw_line: str = "",
        time_ms: str = "",
        sample: str = "",
        armed: str = "",
        pwm: str = "",
        stream_hz: str = "",
        raw_counts: str = "",
        thrust_mg: str = "",
        battery_v: str = "",
    ) -> None:
        if not self.logging_enabled:
            return
        self.log_rows.append(
            [
                dt.datetime.now().isoformat(timespec="milliseconds"),
                source,
                packet_type,
                raw_line,
                time_ms,
                sample,
                armed,
                pwm,
                stream_hz,
                raw_counts,
                thrust_mg,
                battery_v,
            ]
        )

    def _append_log(self, text: str) -> None:
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _toggle_logging(self) -> None:
        self.logging_enabled = not self.logging_enabled
        if self.logging_enabled:
            self.log_rows.clear()
            self.log_btn_text.set("Stop Log")
            self._append_log("# Logging enabled")
        else:
            self.log_btn_text.set("Start Log")
            self._append_log("# Logging disabled")

    def _save_csv(self, default_name: str | None = None) -> None:
        if not self.log_rows:
            messagebox.showinfo("No Data", "No logged rows to save.")
            return
        if not default_name:
            default_name = f"thrust_stand_log_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
        out_path = filedialog.asksaveasfilename(
            title="Save telemetry log",
            defaultextension=".csv",
            initialfile=default_name,
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not out_path:
            return

        try:
            with open(out_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(
                    [
                        "pc_time_iso",
                        "source",
                        "packet_type",
                        "raw_line",
                        "mcu_time_ms",
                        "sample",
                        "armed",
                        "pwm_us",
                        "stream_hz",
                        "raw_counts",
                        "thrust_mg",
                        "battery_voltage_v",
                    ]
                )
                writer.writerows(self.log_rows)
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))
            return

        self._append_log(f"# Saved CSV: {out_path} ({len(self.log_rows)} rows)")

    def _clear_log(self) -> None:
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _on_close(self) -> None:
        self._stop_sweep_internal("Stopped (closing)")
        self._disconnect()
        self._disconnect_arduino()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    ttk.Style().theme_use("clam")
    ThrustStandGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
