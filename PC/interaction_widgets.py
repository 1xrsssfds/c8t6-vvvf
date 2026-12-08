#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Operator handles and the live U-V waveform window."""
from __future__ import annotations

import csv
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from collections import deque

try:
    from .railway_speedometer import RailwaySpeedometer
except ImportError:
    from railway_speedometer import RailwaySpeedometer

try:
    from .square_wave_model import SquareWaveModel
except ImportError:
    from square_wave_model import SquareWaveModel

try:
    from .protocol_utils import (
        WAVE_STREAM_MAGIC, WAVE_STREAM_TYPE_PWM,
        WAVE_STREAM_TYPE_EVENT, WAVE_STREAM_TYPE_DTC_COMPACT, WAVE_STREAM_TYPE_RESET,
        decode_wave_stream_frame, choose_scope_trigger,
        SQUARE_DUTY_SCALE,
    )
except ImportError:
    from protocol_utils import (
        WAVE_STREAM_MAGIC, WAVE_STREAM_TYPE_PWM,
        WAVE_STREAM_TYPE_EVENT, WAVE_STREAM_TYPE_DTC_COMPACT, WAVE_STREAM_TYPE_RESET,
        decode_wave_stream_frame, choose_scope_trigger,
        SQUARE_DUTY_SCALE,
    )

def _iter_dtc_compact_records(payload, count):
    """Yield (delta_ticks_8us, gate_state) from DTC compact event payload."""
    offset = 0
    for _ in range(int(count)):
        if offset >= len(payload):
            raise ValueError("DTC compact event payload is truncated")
        header = payload[offset]
        offset += 1
        delta_code = (header >> 3) & 0x1F
        state = header & 0x07
        if delta_code == 31:
            if offset + 2 > len(payload):
                raise ValueError("DTC extended event is truncated")
            delta_ticks = payload[offset] | (payload[offset + 1] << 8)
            offset += 2
        else:
            delta_ticks = delta_code
        yield delta_ticks, state
    if offset != len(payload):
        raise ValueError("DTC compact event payload has trailing bytes")


class TractionLever(tk.Canvas):
    NOTCHES = [
        (0, "紧急制动"), (1, "B8"), (2, "B7"), (3, "B6"), (4, "B5"),
        (5, "B4"), (6, "B3"), (7, "B2"), (8, "B1"), (9, "滑行"),
        (10, "惰行"), (11, "P1"), (12, "P2"), (13, "P3"), (14, "P4"), (15, "P5"),
    ]

    def __init__(self, parent, command, initial=10, width=250, height=510):
        super().__init__(parent, width=width, height=height, background="white", highlightthickness=1,
                         highlightbackground="#b8b8b8")
        self.command = command
        self.value = initial
        self.bind("<Button-1>", self._pick)
        self.bind("<B1-Motion>", self._pick)
        self.bind("<Configure>", lambda _e: self.redraw())
        self.redraw()

    def _y_for(self, value):
        height = max(self.winfo_reqheight(), self.winfo_height(), 180)
        top, bottom = 14, height - 16
        return top + (bottom - top) * value / 15.0

    def _pick(self, event):
        height = max(self.winfo_reqheight(), self.winfo_height(), 180)
        top, bottom = 14, height - 16
        value = int(round((event.y - top) * 15.0 / max(1, bottom - top)))
        value = max(0, min(15, value))
        if value != self.value:
            self.value = value
            self.redraw()
            self.command(value)

    def set_value(self, value, notify=False):
        value = max(0, min(15, int(value)))
        changed = value != self.value
        self.value = value
        self.redraw()
        if changed and notify:
            self.command(value)

    def redraw(self):
        self.delete("all")
        width = max(self.winfo_reqwidth(), self.winfo_width(), 150)
        height = max(self.winfo_reqheight(), self.winfo_height(), 180)
        top, bottom = 14, height - 16
        rail_x = 22
        self.create_line(rail_x, top, rail_x, bottom, fill="#444", width=4)
        for value, label in self.NOTCHES:
            y = self._y_for(value)
            col = "#b22222" if value == 0 else ("#2266aa" if value >= 11 else ("#a66a00" if value <= 8 else "#555"))
            self.create_line(rail_x - 6, y, rail_x + 7, y, fill=col, width=1)
            self.create_text(rail_x + 14, y, text=label, anchor="w", fill=col,
                             font=("TkDefaultFont", 8 if height < 300 else 9,
                                   "bold" if value == self.value else "normal"))
        y = self._y_for(self.value)
        self.create_oval(rail_x - 8, y - 6, rail_x + 8, y + 6, fill="#f2cf38", outline="#222", width=1)


class DirectionLever(tk.Canvas):
    """Vertical two-position direction handle, aligned beside the traction slider."""
    POSITIONS = [(0, "前进", "U-V-W"), (1, "反转", "U-W-V")]

    def __init__(self, parent, command, initial=0, width=250, height=510):
        super().__init__(parent, width=width, height=height, background="white",
                         highlightthickness=1, highlightbackground="#b8b8b8")
        self.command = command
        self.value = 1 if int(initial) else 0
        self.bind("<Button-1>", self._pick)
        self.bind("<B1-Motion>", self._pick)
        self.bind("<Configure>", lambda _event: self.redraw())
        self.redraw()

    def _pick(self, event):
        height = max(self.winfo_reqheight(), self.winfo_height(), 180)
        top, bottom = 30, height - 42
        new_value = 0 if event.y < (top + bottom) / 2.0 else 1
        if new_value == self.value:
            return
        if self.command(new_value):
            self.value = new_value
            self.redraw()

    def set_value(self, value):
        self.value = 1 if int(value) else 0
        self.redraw()

    def redraw(self):
        self.delete("all")
        w = max(self.winfo_reqwidth(), self.winfo_width(), 120)
        h = max(self.winfo_reqheight(), self.winfo_height(), 180)
        compact = h < 300
        rail_x = 28 if compact else 46
        top, bottom = (24, h - 38) if compact else (42, h - 42)
        self.create_line(rail_x, top, rail_x, bottom, fill="#444", width=5)
        for value, title, sequence in self.POSITIONS:
            y = top if value == 0 else bottom
            color = "#176b3a" if value == 0 else "#a52a2a"
            selected = value == self.value
            self.create_line(rail_x - 10, y, rail_x + 12, y, fill=color, width=3)
            self.create_text(rail_x + (16 if compact else 28), y - (8 if compact else 13),
                             text=title, anchor="w", fill=color,
                             font=("TkDefaultFont", 9 if compact else 13,
                                   "bold" if selected else "normal"))
            self.create_text(rail_x + (16 if compact else 28), y + (8 if compact else 12),
                             text=sequence, anchor="w", fill="#334155",
                             font=("TkDefaultFont", 8 if compact else 10))
            if selected:
                radius = 8 if compact else 13
                self.create_oval(rail_x - radius, y - radius, rail_x + radius, y + radius,
                                 fill="#f3ce45", outline="#222", width=1 if compact else 2)
        knob_y = top if self.value == 0 else bottom
        radius = 6 if compact else 10
        self.create_oval(rail_x - radius, knob_y - radius, rail_x + radius, knob_y + radius,
                         fill="#f3ce45", outline="#222", width=1 if compact else 2)
        if not compact:
            self.create_text(w / 2, h - 16, text="点击上/下位置切换；仅 0 Hz 时允许切换",
                             fill="#64748b", font=("TkDefaultFont", 8))


# --- Live waveform window budgets -------------------------------------------
# How long one GUI pass may spend consuming queued frames. The rest of the
# 16 ms tick is left to Tk so the window keeps painting and answering input;
# Bluetooth SPP delivers frames in 15-47 ms bursts, so an unbounded drain is
# exactly what made this window unresponsive.
WAVE_DRAIN_BUDGET_S = 0.006
WAVE_REDRAW_INTERVAL_MS = 16
# A live scope only needs the newest data: past this backlog the oldest frames
# are discarded instead of being replayed, which would keep the display seconds
# behind the machine.
WAVE_BACKLOG_LIMIT = 512
WAVE_BACKLOG_KEEP = 256
# Hard cap on retained level transitions. Bounds both memory and the per-redraw
# scan; the visible window never needs more than a couple of periods.
TRACE_POINT_CAP = 8192


class WaveformWindow(tk.Toplevel):
    """Continuously capture and reconstruct one U-V line-voltage waveform."""
    LINE_COLOR = "#c23b33"
    # Cap on how far the sweep may be advanced by host wall time while no packet
    # arrives. The MCU timestamps edges on its own clock; the wall-clock term only
    # exists to keep a constant level scrolling, and leaving it unbounded lets the
    # display window detach from the samples during a stall.
    IDLE_ADVANCE_MAX_S = 0.25

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("线电压波形与速度")
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        self.geometry(f"{min(1040, max(720, screen_w - 80))}x{min(720, max(480, screen_h - 140))}")
        self.minsize(560, 380)
        self.mode = ""
        self.continuous = False
        self.core_clock_hz = 1.0
        self.event_tick_cycles = 1
        try:
            self.capture_window_ms = min(100, max(0, int(round(float(self.app.wave_window_ms_var.get())))))
        except (AttributeError, TypeError, ValueError, tk.TclError):
            self.capture_window_ms = 10
        # Share the exact same setting with the main window's visible control.
        self.window_ms_var = self.app.wave_window_ms_var
        self._wave_stream_owned = False
        # Serial-link generation this window has already subscribed on. A new
        # generation means the firmware lost its VOFA setting; _poll_telemetry
        # re-requests it on that link.
        self._link_generation = None
        self._telemetry_retry_at = 0.0
        self._stream_mode_code = 0
        self._stream_seq = None
        self._stream_dropped_reported = None
        self._stream_abs_time = 0.0
        self._stream_origin_abs = None
        self._stream_now_rel = 0.0
        self._stream_trace = deque()
        self._stream_phase_markers = deque(maxlen=512)
        # Frozen copy of the very first display window, used as the provisional
        # initial phase until the first U-V zero crossing locks the sweep.
        self._prelock_frozen = None
        # Time of the trigger currently anchoring the sweep, with the level at
        # that instant. Normal-trigger scopes hold this while waiting for the
        # next trigger, so the phase cannot drift between acquisitions.
        self._trigger_view_start = None
        self._trigger_view_level = 0
        self._stream_export_records = deque(maxlen=100000)
        self._stream_current_level = 0
        self._stream_last_packet_wall = time.monotonic()
        self._stream_idle_start_wall = self._stream_last_packet_wall
        self._stream_last_sample_rel = 0.0
        self._stream_data_seen = False
        self._stream_redraw_after_id = None
        # 方波策略的门极波形由上位机本地重建，不再依赖 MCU 采样。模型只
        # 需要 f / m / N / pwm_mode 四个量，全部可以从遥测行与下发策略行得到。
        self._square_model = SquareWaveModel()
        self._square_plan = None            # (pulses_per_step, pwm_mode)
        self._model_traces = None           # U-V 线电压 (t, level) 列表
        self._model_key = None
        self._model_carrier_hz = 0.0
        self._stream_gap_pending = False
        # One-shot diagnostic: a rising drop counter means edges were lost, so
        # the drawn shape cannot be trusted until the link stops dropping.
        self._gap_logged = False
        # Host-side trigger synthesis remains as a backward-compatibility
        # fallback for older marker-less EVENT/DTC-COMPACT firmware. Current
        # DTC firmware emits an MCU Q32 phase marker in every electrical turn;
        # once received, that marker becomes the authoritative scope trigger.
        self._stream_mcu_marker_seen = False
        self._host_trigger_prev_level = 0
        self._host_trigger_last_t = None
        # Only configure the export button on a state CHANGE. Under DTC the
        # EVENT stream can carry thousands of frames per second; calling Tk for
        # every frame was a major part of the UI stutter.
        self._export_button_enabled = False

        content = ttk.Frame(self, padding=8)
        content.pack(fill="both", expand=True)
        content.columnconfigure(0, weight=1)
        content.rowconfigure(1, weight=1)

        toolbar = ttk.Frame(content)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        self.capture_button = ttk.Button(toolbar, text="等待串口连接…", command=self.start_capture)
        self.capture_button.pack(side="left", padx=(0, 6))
        self.export_button = ttk.Button(toolbar, text="导出 CSV", command=self.export_csv, state="disabled")
        self.export_button.pack(side="left", padx=6)
        # Shared host-side rolling-scope time window; changing it only changes
        # the visible interval and never clears the raw/export sample history.
        ttk.Label(toolbar, text="显示窗口 ms").pack(side="left", padx=(14, 3))
        self.window_length_spin = ttk.Spinbox(
            toolbar, from_=0, to=100, increment=1, width=5,
            textvariable=self.window_ms_var,
        )
        self.window_length_spin.pack(side="left", padx=(0, 4))
        self.window_length_spin.bind("<Return>", self._window_length_changed)
        self.window_length_spin.bind("<FocusOut>", self._window_length_changed)
        ttk.Button(toolbar, text="应用窗口", command=self._window_length_changed).pack(side="left", padx=2)

        self.canvas = tk.Canvas(content, background="white", highlightthickness=1,
                                highlightbackground="#b9c2ca", height=300)
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=1, pady=(0, 4))
        self.canvas.bind("<Configure>", lambda _e: self.redraw())

        # Three required operating values, arranged horizontally immediately below the trace.
        parameter_strip = ttk.Frame(content, padding=(8, 5))
        parameter_strip.grid(row=2, column=0, sticky="ew", pady=(0, 4))
        for column in range(3):
            parameter_strip.columnconfigure(column, weight=1)
        self.frequency_var = tk.StringVar(value="等待")
        self.strategy_var = tk.StringVar(value="等待遥测")
        self.ratio_var = tk.StringVar(value="--%")
        self._make_parameter_cell(parameter_strip, 0, "基波频率：", self.frequency_var)
        self._make_parameter_cell(parameter_strip, 1, "调制策略：", self.strategy_var)
        self._make_parameter_cell(parameter_strip, 2, "电压：", self.ratio_var)

        lower = ttk.Frame(content)
        lower.grid(row=3, column=0, sticky="ew", pady=(2, 0))
        lower.columnconfigure(1, weight=1)
        lower.rowconfigure(0, weight=1)

        handle_area = ttk.LabelFrame(lower, text="列车控制", padding=4)
        handle_area.grid(row=0, column=0, sticky="nsw", padx=(0, 8))
        self.traction_lever = TractionLever(
            handle_area, self.app.on_drive_notch,
            initial=getattr(self.app, "_last_drive_notch", 10), width=165, height=226)
        self.traction_lever.grid(row=0, column=0, padx=(0, 3), sticky="ns")
        self.direction_lever = DirectionLever(
            handle_area, self.app.on_direction_change,
            initial=getattr(self.app, "direction_value", 0), width=122, height=190)
        self.direction_lever.grid(row=0, column=1, padx=(3, 0), sticky="n")

        speed_frame = ttk.LabelFrame(lower, text="速度表", padding=4)
        speed_frame.grid(row=0, column=1, sticky="nsew")
        speed_frame.columnconfigure(0, weight=1)
        speed_frame.rowconfigure(0, weight=1)
        self.speedometer = RailwaySpeedometer(speed_frame, width=500, height=240)
        self.speedometer.grid(row=0, column=0, sticky="nsew")

        # Status remains available to the capture code/logging but is not displayed in this window.
        self.status_var = tk.StringVar(value="尚未捕获。请先连接串口并让变频器处于运行状态。")
        self.protocol("WM_DELETE_WINDOW", self.close_window)
        self._draw_empty()
        self.after(100, self._poll_telemetry)
        self.after(180, self._auto_start_capture)

    def _auto_start_capture(self):
        """Start streaming automatically once a serial port is available, without a modal error."""
        if not self.winfo_exists() or self.continuous:
            return
        serial_port = getattr(self.app, "ser", None)
        if serial_port is None or not getattr(serial_port, "is_open", False):
            self.capture_button.configure(text="等待串口连接…", state="normal")
            self._set_status("等待串口连接；连接后将自动开始实时波形采集。")
            self.after(500, self._auto_start_capture)
            return
        self.start_capture()

    @staticmethod
    def _make_parameter_cell(parent, column, label, variable):
        cell = ttk.Frame(parent, padding=(5, 1))
        cell.grid(row=0, column=column, sticky="ew")
        ttk.Label(cell, text=label, font=("TkDefaultFont", 10, "bold")).pack(side="left")
        ttk.Label(cell, textvariable=variable, font=("TkDefaultFont", 10)).pack(side="left", padx=(2, 0))

    def _poll_telemetry(self):
        if not self.winfo_exists():
            return
        app = self.app
        # A reconnect or a board reset clears the firmware's VOFA subscription
        # while this window stays open. More importantly, the host's UDP flag
        # is NOT proof that the MCU is still sending: detect a stale numeric
        # row directly and re-arm the stream, off the GUI thread.
        generation = getattr(app, "_wire_rx_generation", None)
        link_open = (getattr(app, "ser", None) is not None
                     and getattr(app.ser, "is_open", False))
        if link_open and getattr(app, "_protocol_confirmed", False):
            vofa_age = time.monotonic() - getattr(app, "_last_vofa_telemetry_time", 0.0)
            # 阈值不能贴住固件的重载周期：100 ms 的 VOFA 节流下，一次波形
            # 突发就能把 age 顶到 1 s 以上，2 s 的判据会让重订阅线程几乎
            # 常驻，反过来抢占 STATE,GET 的事务锁，数值面板反而更久不更新。
            # refresh_telemetry_subscription() 自己带 busy/退避，这里只负责
            # 在真正断流时把请求递过去。
            if generation != self._link_generation or vofa_age > 3.5:
                self._ensure_telemetry_stream(
                    reason="数值遥测中断" if vofa_age > 3.5 else "链路重连")
                self._link_generation = generation
        elif not link_open:
            self._link_generation = generation

        snapshot = getattr(app, "_latest_telemetry", None)
        fresh = False
        if snapshot is not None:
            values, sample_time = snapshot
            fresh = len(values) == 10 and max(0.0, time.monotonic() - sample_time) < 3.0
        if fresh:
            f_hz, ratio, mode_id, _waveform_id, _carrier_hz, _iu, _iv, _iw, _vbus, _temp_c = values
            self.frequency_var.set(f"{f_hz:.3f} Hz")
            self.strategy_var.set(app.describe_mode_id(int(round(mode_id)))
                                  if hasattr(app, "describe_mode_id")
                                  else f"模式 ID {int(round(mode_id))}")
            display_voltage_ratio = app.normalized_voltage_ratio(int(round(mode_id)), ratio, int(round(_waveform_id)))
            self.ratio_var.set(f"{display_voltage_ratio * 100.0:.1f}%")
        else:
            f_hz = app.current_speed_frequency_hz()
            self.frequency_var.set(f"{f_hz:.3f} Hz")
            self.strategy_var.set("等待实时数据")
            self.ratio_var.set("--%")
        try:
            self.speedometer.set_speed(app.estimate_speed_kmh(f_hz))
        except (ValueError, TypeError, OverflowError):
            self.speedometer.set_speed(0.0)
        self.after(100, self._poll_telemetry)

    def _window_length_changed(self, _event=None):
        try:
            value = int(round(float(self.window_ms_var.get())))
        except (ValueError, tk.TclError):
            return
        if not 0 <= value <= 100:
            return
        self.capture_window_ms = value
        self.app._save_ui_settings()
        # The frozen provisional window is defined by the old width; rebuild it.
        self._prelock_frozen = None
        self._prune_stream_trace()
        # 窗口长度是模型序列的一部分：旧的边沿列表按旧窗口生成，直接拿新
        # 宽度去映射会把波形拉伸。重建一次缓冲，画布只画一次。
        self._model_key = None
        self._refresh_square_model()
        self._set_status(f"显示时间窗已设为 {value} ms；采集和实时刷新不中断。")
        self.redraw()

    def _set_status(self, text):
        self.status_var.set(text)

    def close_window(self):
        self._stop_wave_stream(send_command=True)
        # Numeric telemetry is shared with the main window, the speed model and
        # any external VOFA+ consumer. Closing this scope must not mute it:
        # that used to leave the three-value strip dead until a restart.
        self._wave_stream_owned = False
        if getattr(self.app, "waveform_window", None) is self:
            self.app.waveform_window = None
        self.destroy()

    def start_capture(self):
        """Toggle one long-lived binary waveform stream instead of per-frame polling."""
        if self.continuous:
            self._stop_wave_stream(send_command=True)
            return
        if not self.app._require_serial():
            return
        try:
            window_ms = int(round(float(self.window_ms_var.get())))
        except (ValueError, tk.TclError):
            self._set_status("固定显示窗口必须为 0–100 ms 的整数。")
            return
        if not 0 <= window_ms <= 100:
            self._set_status("固定显示窗口必须在 0–100 ms 范围内。")
            return
        try:
            self._ensure_telemetry_stream()
            # Join the shared stream. If another window (e.g. the flux locus)
            # already started it, this only adopts its clock - it does not
            # restart the firmware stream or depend on that window's state.
            info = self.app.acquire_wave_stream(self, window_ms)
            self.mode = info["mode_name"]
            self._stream_mode_code = info["mode_code"]
            self.core_clock_hz = info["core_clock_hz"]
            self.event_tick_cycles = info["event_tick_cycles"]
            self.capture_window_ms = window_ms
            self.window_ms_var.set(str(window_ms))
            self.continuous = True
            self._stream_seq = None
            self._stream_dropped_reported = None
            self._reset_stream_view(reset_export=True)
            self.capture_button.configure(text="停止实时波形流", state="normal")
            self.export_button.configure(state="disabled")
            self._set_status(
                f"连续二进制波形流已启动（当前模式提示：{self.mode}）；"
                f"接受任意输出模式的 PWM 或 U/V 引脚事件数据，固定窗口 {window_ms} ms。"
                if self._stream_mode_code else
                "连续二进制波形流已启动；当前未检测到活动输出。启动任意调制输出后，"
                "将自动接收对应的 PWM/引脚事件波形数据。")
            self.redraw()
            # Anything still in flight from before this handshake belongs to the
            # previous acquisition; drop it so the first drawn window is this one.
            self._clear_wave_stream_queue()
            self._stream_redraw_after_id = self.after(16, self._poll_wave_stream)
        except Exception as exc:
            self.continuous = False
            self.app.release_wave_stream(self, send_command=False)
            self.capture_button.configure(text="开始实时波形流", state="normal")
            self.app.log(f"[WARN] 启动实时波形流失败：{exc}")
            self._set_status(f"无法启动实时波形流：{exc}")

    def _stop_wave_stream(self, *, send_command: bool):
        was_continuous = self.continuous
        self.continuous = False
        if self._stream_redraw_after_id is not None:
            try:
                self.after_cancel(self._stream_redraw_after_id)
            except tk.TclError:
                pass
            self._stream_redraw_after_id = None
        # Leave the shared stream. It is only stopped on the wire when the
        # LAST consumer leaves, so closing this window cannot cut off the
        # flux-locus window (and vice versa).
        self.app.release_wave_stream(self, send_command=send_command and was_continuous)
        self.capture_button.configure(text="开始实时波形流", state="normal")
        self._set_status("实时波形流已停止；停止后不再接收波形数据，已采集的 CSV 历史保留。")

    def _clear_wave_stream_queue(self):
        while True:
            try:
                self.app._wave_stream_queue.get_nowait()
            except queue.Empty:
                return

    def _reset_stream_view(self, *, reset_export: bool):
        """Reset only the displayed acquisition buffer; the canvas always has a zero baseline."""
        self._stream_abs_time = 0.0
        self._stream_origin_abs = 0.0
        self._stream_now_rel = 0.0
        self._stream_trace = deque([(0.0, 0)])
        self._stream_phase_markers.clear()
        self._prelock_frozen = None
        self._trigger_view_start = None
        self._trigger_view_level = 0
        self._stream_current_level = 0
        self._stream_last_sample_rel = 0.0
        self._stream_last_packet_wall = time.monotonic()
        self._stream_idle_start_wall = self._stream_last_packet_wall
        self._stream_data_seen = False
        # 重新开始采集时丢弃上一次的门极重建结果，避免切到别的策略后还
        # 画着旧方波。
        self._model_traces = None
        self._model_key = None
        self._stream_mcu_marker_seen = False
        self._stream_gap_pending = False
        self._gap_logged = False
        self._host_trigger_prev_level = 0
        self._host_trigger_last_t = None
        if reset_export:
            self._stream_export_records.clear()
            self._export_button_enabled = False
            try:
                self.export_button.configure(state="disabled")
            except tk.TclError:
                pass

    def _append_stream_level(self, absolute_time: float, level: float):
        if self._stream_origin_abs is None:
            self._stream_origin_abs = float(absolute_time)
        relative_time = float(absolute_time) - self._stream_origin_abs
        if relative_time < -1e-8:
            return
        relative_time = max(0.0, relative_time)
        # 归一化 U-V 线电压，取值落在 [-1, +1]：实时 EVENT 帧只有 3 位开关
        # 状态，差分后天然是 -1/0/+1；本地重建的方波还带浮空相的 ±0.5 平台，
        # 因此这里按浮点保存，不再截断成整数。
        try:
            level = float(level)
        except (TypeError, ValueError):
            return
        if not math.isfinite(level):
            return
        level = round(max(-1.0, min(1.0, level)), 3)
        if not self._stream_trace or self._stream_trace[-1][1] != level:
            self._stream_trace.append((relative_time, level))
        self._stream_current_level = level
        self._stream_data_seen = True
        self._stream_last_sample_rel = max(self._stream_last_sample_rel, relative_time)

    def _note_stream_phase_marker(self, marker_time: float, start_level: int):
        marker_time = max(0.0, float(marker_time))
        self._stream_phase_markers.append((marker_time, max(-1, min(1, int(start_level)))))

    def _process_stream_packet(self, packet):
        frame_type, seq, count, dropped, payload = packet
        if frame_type == WAVE_STREAM_TYPE_RESET:
            mode_code = payload[0]
            self._stream_mode_code = mode_code
            self.mode = {0: "NONE", 1: "EVENT", 2: "PWM", 3: "DTC-COMPACT"}.get(mode_code, "NONE")
            self._stream_seq = seq
            self._stream_dropped_reported = dropped
            # An output-off reset is a real signal state, not permission to hold the old trace.
            # Start a new rolling view at 0 V while preserving previously exported records.
            self._reset_stream_view(reset_export=False)
            if mode_code == 0:
                self._stream_current_level = 0
                self._stream_trace = deque([(0.0, 0)])
                self._set_status("当前无开关输出；波形窗口持续刷新并显示 0 电平。")
            else:
                self._set_status(
                    f"已切换到 {self.mode} 实时采集；等待相位过零点锁定初相位，"
                    f"锁定后画面保持在触发锚点上（波形如实绘制，不做平滑）。")
            return

        packet_mode_code = {
            WAVE_STREAM_TYPE_EVENT: 1,
            WAVE_STREAM_TYPE_PWM: 2,
            WAVE_STREAM_TYPE_DTC_COMPACT: 3,
        }.get(frame_type)
        if packet_mode_code is not None:
            if self._stream_mode_code not in (0, packet_mode_code) and self._stream_data_seen:
                self._reset_stream_view(reset_export=False)
            self._stream_mode_code = packet_mode_code
            self.mode = {1: "EVENT", 2: "PWM", 3: "DTC-COMPACT"}[packet_mode_code]

        discontinuity = False
        if self._stream_seq is not None and seq != ((self._stream_seq + 1) & 0xFFFF):
            discontinuity = True
        if self._stream_dropped_reported is not None and dropped != self._stream_dropped_reported:
            discontinuity = True
        self._stream_seq = seq
        self._stream_dropped_reported = dropped
        if discontinuity:
            # A rising capture-ring drop counter or a sequence gap is NOT a reason
            # to wipe the acquisition. The old reset zeroed the reconstructed
            # timeline, discarded every phase marker and forced a fresh trigger
            # search; at high EVENT rates it fired on 35.7% of all frames, so the
            # scope kept restarting from t=0 and stitched unrelated frame
            # fragments into one 10 ms window - the torn, uneven pulse train.
            # Keep both the timeline and the trace. Only remember that one
            # unreconstructable gap exists; a level change is still appended
            # verbatim, so no invented transition is drawn across it.
            self._stream_gap_pending = True
            if not self._gap_logged:
                # Say it once per acquisition: a dropped edge holds a level
                # across a missing pulse, so the SHAPE cannot be trusted any
                # more. Without this line a saturated 115200 link looks like a
                # host drawing bug.
                self._gap_logged = True
                try:
                    self.app.log(
                        f"[WARN] 波形链路丢帧（seq={seq}，dropped={dropped}）："
                        f"缺失的边沿会让波形形状失真，请降低开关频率或提高波特率。")
                except Exception:
                    pass

        if frame_type == WAVE_STREAM_TYPE_PWM:
            for index in range(count):
                # v2 layout: duty_u, duty_v, duty_w, period_lo, period_hi.
                # All three duties are firmware-captured TIM1 CCR values; the
                # line-voltage scope only needs U/V, but W is kept in the export.
                base = index * 5
                duty_u, duty_v, duty_w = payload[base], payload[base + 1], payload[base + 2]
                period_word = payload[base + 3] | (payload[base + 4] << 8)
                marker = bool(period_word & 0x8000)
                period_us = max(1, period_word & 0x7FFF)
                sample_abs = self._stream_abs_time
                if marker:
                    marker_level = 1 if duty_u > 0 else 0
                    self._note_stream_phase_marker(sample_abs - self._stream_origin_abs, marker_level)
                self._expand_pwm_stream_sample(sample_abs, duty_u, duty_v, period_us)
                self._stream_export_records.append(("PWM", sample_abs - self._stream_origin_abs,
                    duty_u, duty_v, duty_w, period_us, int(marker), 0, self._stream_mode_code))
                self._stream_abs_time += period_us / 1_000_000.0
        elif frame_type in (WAVE_STREAM_TYPE_EVENT, WAVE_STREAM_TYPE_DTC_COMPACT):
            if frame_type == WAVE_STREAM_TYPE_EVENT:
                events = []
                for index in range(count):
                    packed = payload[index * 2] | (payload[index * 2 + 1] << 8)
                    events.append(((packed >> 5) & 0x07FF,
                                   packed & 0x07,
                                   bool(packed & 0x0010),
                                   self.event_tick_cycles / self.core_clock_hz))
            else:
                # Legacy type-3 compatibility only. Current firmware sends DTC
                # as full-resolution type-2 EVENT words with MCU phase markers.
                events = [(ticks8, state, False, 8e-6)
                          for ticks8, state in _iter_dtc_compact_records(payload, count)]
            for delta_ticks, state, marker, seconds_per_tick in events:
                self._stream_abs_time += delta_ticks * seconds_per_tick
                event_abs = self._stream_abs_time
                # 单相 U-V 线电压：bit0 = U 相端电平，bit1 = V 相端电平。
                # 和其它所有策略保持同一口径——画一条 U 相对 V 相的有符号
                # 电压差，+1 表示 U 端高于 V 端，-1 表示低于，0 表示持平。
                level = (state & 1) - ((state >> 1) & 1)
                if marker:
                    self._stream_mcu_marker_seen = True
                self._append_stream_level(event_abs, level)
                # 触发锚点只认 U-V 由非正变正的那一刻，也就是正半周的第一个
                # 上升沿。固件的相位标记打在电角度 0°，对 120° 导通来说那只是
                # 扇区 0 的起点，不是 U-V 的过零点，拿它当锚点窗口就会从负半周
                # 或正半周中段切进去。用真实采样边沿定位，所有策略一致，画面上
                # 一条波形永远从正脉冲开头。
                rel_t = event_abs - (self._stream_origin_abs or 0.0)
                if level > 0 and self._host_trigger_prev_level <= 0:
                    window_s = max(0.001, self.capture_window_ms / 1000.0)
                    holdoff = self._fallback_trigger_holdoff(window_s)
                    if (self._host_trigger_last_t is None or
                            rel_t - self._host_trigger_last_t >= holdoff):
                        self._note_stream_phase_marker(rel_t, level)
                        self._host_trigger_last_t = rel_t
                self._host_trigger_prev_level = level
                self._stream_export_records.append(("EVENT", event_abs - self._stream_origin_abs,
                    0, 0, 0, 0, int(marker), state, self._stream_mode_code))

        self._stream_now_rel = max(0.0, self._stream_abs_time - self._stream_origin_abs)
        self._stream_last_sample_rel = self._stream_now_rel
        self._stream_last_packet_wall = time.monotonic()
        self._prune_stream_trace()
        if self._stream_export_records and not getattr(self, "_export_button_enabled", False):
            self._export_button_enabled = True
            try:
                self.export_button.configure(state="normal")
            except tk.TclError:
                pass

    def _expand_pwm_stream_sample(self, sample_abs: float, duty_u_x255: int, duty_v_x255: int, period_us: int):
        period_s = period_us / 1_000_000.0
        du, dv = duty_u_x255 / 255.0, duty_v_x255 / 255.0
        u, v = (1 if duty_u_x255 > 0 else 0), (1 if duty_v_x255 > 0 else 0)
        # 一相线电压 U-V：两相端电平相减，得到 +1 / 0 / -1 三档。
        self._append_stream_level(sample_abs, u - v)
        edges = []
        if 0.0 < du < 1.0:
            edges.extend(((period_s * du * 0.5, 0, 0), (period_s * (1.0 - du * 0.5), 0, 1)))
        if 0.0 < dv < 1.0:
            edges.extend(((period_s * dv * 0.5, 1, 0), (period_s * (1.0 - dv * 0.5), 1, 1)))
        edges.sort(key=lambda event: event[0])
        cursor = 0
        while cursor < len(edges):
            edge_offset = edges[cursor][0]
            while cursor < len(edges) and abs(edges[cursor][0] - edge_offset) <= 1e-12:
                _, phase, new_state = edges[cursor]
                if phase == 0:
                    u = new_state
                else:
                    v = new_state
                cursor += 1
            self._append_stream_level(sample_abs + edge_offset, u - v)

    @staticmethod
    def _marker_period(markers):
        """Median spacing of the most recent phase markers.

        The newest interval alone is unusable: it is still open, so it reads
        short. The median of the recent closed intervals is stable and immune
        to one outlier left by a stalled acquisition.
        """
        if len(markers) < 2:
            return 0.0
        first = max(1, len(markers) - 8)
        spacings = []
        for index in range(first, len(markers)):
            spacing = markers[index][0] - markers[index - 1][0]
            if spacing > 0.0:
                spacings.append(spacing)
        if not spacings:
            return 0.0
        spacings.sort()
        return spacings[len(spacings) // 2]

    def _fallback_trigger_holdoff(self, window_s):
        """Anti-jitter holdoff for host-synthesised phase markers.

        Square mode is the only strategy where the firmware disables its MCU
        phase marker (to save bandwidth at 115200 baud). The host therefore has
        to synthesise a marker from the U-V rising edge. The old holdoff was
        ``max(window_s, 0.25 * marker_period)``: because ``window_s`` defaults
        to 10 ms, any fundamental above roughly 100 Hz has an electrical period
        SHORTER than the holdoff, so only every 2nd/3rd rising edge survived.
        Which edge survived drifted from frame to frame, the trigger anchor
        bounced between different commutation points, and the trace appeared to
        stutter ("一卡一卡") even though the captured edges were correct.

        Fix: derive the holdoff from the ELECTRICAL period, never from the
        display window. 0.6*T is comfortably below one period, so exactly one
        rising edge per cycle is accepted and its phase stays locked. Using the
        observed marker spacing would be circular (spacing is itself the holdoff
        result), so the commanded/telemetry fundamental frequency is preferred;
        the measured spacing is only a secondary source.
        """
        period_s = 0.0
        try:
            frequency_hz = float(self.app.current_speed_frequency_hz())
        except (AttributeError, TypeError, ValueError, tk.TclError):
            frequency_hz = 0.0
        if math.isfinite(frequency_hz) and frequency_hz > 0.0:
            period_s = 1.0 / frequency_hz
        if period_s <= 0.0:
            measured = self._marker_period(self._stream_phase_markers)
            if measured > 0.0 and math.isfinite(measured):
                period_s = measured
        if period_s > 0.0:
            return max(0.2e-3, 0.6 * period_s)
        # Fundamental genuinely unknown: keep a conservative small floor so the
        # very first cycles still produce an anchor instead of freezing.
        return max(0.2e-3, min(window_s, 2e-3))

    def _scope_marker_period(self, window_s):
        """Use observed marker spacing, or the commanded fundamental period.

        Baseline waveform-display rule: at low fundamental frequencies a second
        phase marker can be many seconds away. Falling back to the display window
        made the first marker expire before the next cycle arrived, so the scope
        only appeared phase-locked after the frequency was raised. The expected
        electrical period keeps the existing trigger sweep armed while that first
        cycle is in flight. This is only a retention window for the trigger - the
        waveform itself is displayed verbatim from the recorded gate edges, with
        no pulse count or switching-angle count derived from the strategy.
        """
        measured = self._marker_period(self._stream_phase_markers)
        if measured > 0.0 and math.isfinite(measured):
            return measured
        try:
            frequency_hz = float(self.app.current_speed_frequency_hz())
        except (AttributeError, TypeError, ValueError, tk.TclError):
            frequency_hz = 0.0
        if math.isfinite(frequency_hz) and frequency_hz > 0.0:
            return max(float(window_s), 1.0 / frequency_hz)
        # No live/commanded frequency is available yet. Keep a conservative
        # one-second acquisition grace instead of expiring a valid first marker.
        return max(float(window_s), 1.0)

    def _prune_stream_trace(self):
        window_s = max(0.001, self.capture_window_ms / 1000.0)
        now = max(0.0, self._stream_now_rel)
        # Keep one marker period behind the trigger as well, so a sweep anchored
        # to a phase marker still has the samples that precede it.
        period_s = self._scope_marker_period(window_s)
        keep_from = max(0.0, now - window_s - 0.10 - period_s)
        # A held (stale) sweep is frozen on purpose, and the wall clock keeps
        # advancing past its samples while the pins stay still. Keep everything
        # from its anchor onwards, otherwise the picture would erode into an
        # empty grid exactly when the display is supposed to stay locked.
        locked_start = self._trigger_view_start
        if locked_start is not None:
            self._prelock_frozen = None
            if now - locked_start <= window_s + period_s * 3.0 + 0.5:
                keep_from = min(keep_from, max(0.0, locked_start - 0.002))
        else:
            # Provisional initial phase: snapshot the first display window once it
            # is fully acquired, then let normal pruning run on the rest. Until
            # then nothing may be dropped - the frozen picture is built from it.
            if (self._prelock_frozen is None and self._stream_trace and
                    self._stream_trace[-1][0] > window_s):
                self._prelock_frozen = [p for p in self._stream_trace
                                        if p[0] <= window_s + 1e-9]
            if self._prelock_frozen is None:
                keep_from = 0.0
        while len(self._stream_trace) > 2 and self._stream_trace[1][0] < keep_from:
            self._stream_trace.popleft()
        # Hard cap (performance only): no drawing can use more than this many
        # transitions, and an unbounded trace is both memory and repaint cost.
        if len(self._stream_trace) > TRACE_POINT_CAP:
            while len(self._stream_trace) > TRACE_POINT_CAP:
                self._stream_trace.popleft()
        marker_keep_s = max(2.0, window_s * 4.0)
        while (len(self._stream_phase_markers) > 2 and
               self._stream_phase_markers[1][0] < now - marker_keep_s):
            self._stream_phase_markers.popleft()

    def _live_now_rel(self):
        """Sweep position in CAPTURE time, never in host wall time.

        Bluetooth SPP hands the PC a burst of frames at once and then goes quiet
        for 15-47 ms (measured on every modulation strategy). The old code added
        that wall-clock gap to the sweep position, so ``now_rel`` jumped by up to
        five 10 ms display windows between two redraws. ``choose_scope_trigger``
        then picked a different phase marker on each redraw and the whole trace
        slid sideways - the "torn / one-jump-at-a-time" waveform. Every edge is
        already timestamped by the MCU, so wall time must not enter the sweep at
        all. It is used only for the output-off (mode 0) idle baseline, where no
        records exist to advance the timeline.
        """
        if self._stream_mode_code == 0:
            return max(0.0, time.monotonic() - self._stream_idle_start_wall)
        return max(0.0, self._stream_last_sample_rel)

    def _drain_wave_queue(self) -> bool:
        """Consume queued frames under a hard time budget.

        Bluetooth SPP hands the reader a 15-47 ms burst at once, so a single
        pass can have hundreds of frames waiting. Draining all of them before
        painting is what made this window unresponsive: the event loop had no
        chance to repaint or handle input, and the backlog kept growing. The
        budget leaves room to draw, and a deep backlog is trimmed first because
        a live scope only ever needs the newest data. Returns True when the
        picture changed.
        """
        stream_queue = self.app._wave_stream_queue
        backlog = stream_queue.qsize()
        if backlog > WAVE_BACKLOG_LIMIT:
            for _ in range(backlog - WAVE_BACKLOG_KEEP):
                try:
                    stream_queue.get_nowait()
                except queue.Empty:
                    break
        changed = False
        deadline = time.perf_counter() + WAVE_DRAIN_BUDGET_S
        while True:
            try:
                packet = stream_queue.get_nowait()
            except queue.Empty:
                break
            self._process_stream_packet(packet)
            changed = True
            if time.perf_counter() >= deadline:
                break
        return changed

    def _poll_wave_stream(self):
        self._stream_redraw_after_id = None
        if not self.winfo_exists():
            return
        try:
            # 两种波形只在这一步不同：这一帧的数据由谁产生。实时模式从串口
            # 队列里取，方波模式按换向表重建；两者都把结果写进同一个
            # _stream_trace，之后的时钟、裁剪和绘制只有一条路径。
            if self._square_view_active():
                # MCU 只生成 PWM。链路上若还有切换瞬间的残帧，先丢掉，免得
                # 它们混进下一次实时采集。
                self._clear_wave_stream_queue()
                changed = self._refresh_square_model()
            else:
                changed = self._drain_wave_queue()
                self._stream_now_rel = max(self._stream_now_rel, self._live_now_rel())
                if self._stream_mode_code == 0:
                    self._stream_current_level = 0
                if not self._stream_trace:
                    self._stream_trace.append((0.0, int(self._stream_current_level or 0)))
                self._prune_stream_trace()
            # Repaint when the data changed, and always for the output-off
            # baseline, whose sweep advances on wall time rather than frames.
            if changed or self._stream_mode_code == 0:
                self.redraw()
        except Exception as exc:
            # One bad frame must never break the after() chain. That is what
            # used to freeze this window on its last picture, with the serial
            # thread still feeding a queue nobody drained, until restart.
            self._set_status(f"波形刷新异常：{exc}")
        finally:
            if self.continuous:
                self._stream_redraw_after_id = self.after(WAVE_REDRAW_INTERVAL_MS,
                                                          self._poll_wave_stream)

    # ---------------------------------------------------------- square model
    def update_square_plan(self, pulses_per_step=None, pwm_mode=None):
        """Remember the square parameters that the downloaded strategy used.

        The telemetry row carries f and m but not N or pwm_mode, so the window
        keeps what the operator actually sent. Called from the strategy upload
        path, which already builds the ASEG/DSEG square line.
        """
        n = None if pulses_per_step is None else max(1, int(pulses_per_step))
        mode = None if pwm_mode is None else int(pwm_mode)
        self._square_plan = (n, mode)
        self._model_key = None

    def _square_view_active(self) -> bool:
        if not self.continuous:
            return False
        snapshot = getattr(self.app, "_latest_telemetry", None)
        if snapshot is None or len(snapshot[0]) != 10:
            return False
        try:
            mode_id = int(round(snapshot[0][2]))
        except (TypeError, ValueError):
            return False
        return mode_id == 3          # MOD_SQUARE as reported by UART_QueueTelemetry

    def _refresh_square_model(self) -> bool:
        """Rebuild the gate traces and hand them to the acquisition buffer.

        The model is only another producer of "the newest window of samples":
        the serial frames and the rebuilt edges write the same buffer and the
        same clock fields, so the canvas has exactly one path to draw and no
        step from an earlier frame or an earlier mode can survive in it.
        """
        if not self._square_view_active():
            return False
        snapshot = getattr(self.app, "_latest_telemetry", None)
        if snapshot is None or len(snapshot[0]) != 10:
            return False
        values = snapshot[0]
        try:
            freq = float(values[0])
            square_ratio = float(values[1])
            carrier_hz = float(values[4])
        except (TypeError, ValueError):
            return False
        # 遥测第 2 列是固件原始调制比 m，门极模型需要的是斩波占空比
        # D = m*pi/4。固件内部也是这个线性映射，不能把 m 直接当 D 用。
        duty = min(1.0, max(0.0, square_ratio * SQUARE_DUTY_SCALE))

        pulses, mode = (self._square_plan if self._square_plan else (None, None))
        if pulses is None:
            pulses = 1
        if mode is None:
            mode = 0
        if mode != 2 and freq > 0.0 and carrier_hz > 0.0:
            # ASYNC chopping decouples the carrier from N, and the telemetry row
            # already carries the real carrier, so derive N from it.
            derived = int(round(carrier_hz / (6.0 * freq)))
            if derived >= 1:
                pulses = derived
        pulses = max(1, int(pulses))

        window_s = max(0.001, self.capture_window_ms / 1000.0)
        self._square_model.configure(freq, duty, pulses, mode)
        key = (round(freq, 6), round(duty, 5), pulses, mode, round(window_s, 6))
        if key == self._model_key and self._model_traces is not None:
            # 参数没变就复用上次算好的边沿序列。缓冲的写回放在函数末尾无条件
            # 执行，所以复用的序列同样会出现在这一帧画布上。
            single = self._model_traces
        else:
            self._model_key = key
            # 与实时帧同一口径：一相 U-V 线电压。模型本身就按差分定义电平，
            # 直接取它的边沿序列即可，不再额外加工。
            #
            # 窗口左端要对齐到 U-V 由非正变正的那一刻，也就是正半周的第一个
            # 上升沿，而不是电周期起点：180° 模式下两者恰好重合，120° 同步整
            # 流时扇区 0 开头还有一段 0 电平（回流臂上管仍在导通），从那里起
            # 画，屏幕上第一段就不是正脉冲，看上去像相位偏了。
            # 不能反过来找"负→正"：120° 的正半周起点在 300°，那里之后是一整
            # 段恒定的浮空电平，10 ms 窗口里一条跳变都没有。
            period = (1.0 / freq) if freq > 0.0 else 0.0
            shift = 0.0
            for edge_t, edge_level in self._square_model.edges(0.0, period):
                if edge_level > 0.0:
                    # 边沿本身不能当起点：edges() 用 `t_start < t` 过滤，落在
                    # 起点上的边沿会被丢掉，level_at() 又可能仍返回旧电平。
                    shift = edge_t + period * 1e-9
                    break
            single = []
            previous = None
            for t, level in self._square_model.edges(shift, shift + window_s):
                value = round(level, 3)
                if previous is None or value != previous:
                    single.append((t - shift, value))
                    previous = value
            if not single:
                single = [(0.0, 0.0)]
            self._model_traces = single
            self._model_carrier_hz = 6.0 * freq * pulses
            if freq <= 0.0:
                self._set_status("方波门极重建：基波频率为 0，输出已停止。")
            else:
                topology = {0: "120° 浮空 + 二极管续流",
                            1: "120° 浮空 + 同步整流",
                            2: "180° 三桥臂同时斩波"}.get(mode, "120° 浮空")
                self._set_status(
                    f"方波门极重建（U-V 线电压）：基波 {freq:.2f} Hz，每步 {pulses} 个载波"
                    f"（载波 {self._model_carrier_hz:.0f} Hz），"
                    f"调制比 {square_ratio:.3f}（占空比 {duty * 100:.1f}%），{topology}。")

        # 每帧无条件把模型序列写成"最新采集到的数据"：缓冲的所有者永远是当前
        # 数据源，绘制时不必判断它来自串口还是换向表，也就不会留下上一帧的台
        # 阶——残留的根源是"参数没变就不刷新缓冲"，不是数据本身。
        # 模式码用一个串口帧类型之外的值（4）：真实帧一旦到来，收帧流程走的就是
        # "模式变了"那条既有分支，整缓冲就地重置，模型序列在源头被换掉，不需要
        # 额外的清理或判重。
        self._stream_mode_code = 4
        self._stream_data_seen = True
        self._stream_now_rel = window_s
        self._stream_last_packet_wall = time.monotonic()
        self._stream_trace = deque(single)
        # 模型自带时间原点（正半周第一个上升沿落在 t=0），画面不需要触发搜索：
        # 清空锚点后绘制走"首窗冻结"一支，与实时模式完全共用。
        self._prelock_frozen = None
        self._trigger_view_start = None
        self._trigger_view_level = 0
        self._stream_phase_markers.clear()
        return True

    def _ensure_telemetry_stream(self, reason=""):
        """Ask the firmware for VOFA state on a worker, never on Tk.

        The old guard ``if self.app._udp_enabled: return`` confused the local
        UDP mirror with the firmware subscription, so a muted MCU could never
        be re-armed. The two synchronous send_one calls could also freeze the
        GUI for >2 s while the waveform stream saturated the link.
        """
        self.app.refresh_telemetry_subscription(reason=reason)
        self._wave_stream_owned = True

    def _draw_empty(self):
        # A scope with no acquisition shows its zero baseline, not a placeholder message.
        self.redraw()

    def redraw(self):
        self._redraw_stream()

    def _redraw_stream(self):
        # 只有一条绘制路径：数据永远来自当前数据源写好的 _stream_trace，窗口
        # 起点永远由相位标记决定。方波没有相位标记（它自带 t=0 的上升沿），
        # 于是自然走"首窗冻结"这一支，和实时模式的初始相位是同一条逻辑。
        self.canvas.delete("all")
        w, h = max(400, self.canvas.winfo_width()), max(240, self.canvas.winfo_height())
        left, right, top, bottom = 72, w - 24, 24, h - 42
        window_s = max(0.001, self.capture_window_ms / 1000.0)
        if self.continuous:
            now_rel = max(self._stream_now_rel, self._live_now_rel())
        else:
            now_rel = max(0.0, self._stream_now_rel)
        # Two-stage presentation, no status text drawn on the plot:
        #   * before the first phase marker the very first acquisition is held
        #     frozen with the first pulse at the left edge - a provisional
        #     initial phase that does not scroll or drift;
        #   * as soon as a marker exists, the sweep locks to it and stays locked.
        #     The newest marker whose whole window has already been acquired wins,
        #     so a steady stream shows a fixed picture; when no marker is complete
        #     yet the newest one is used and the sweep fills towards the right.
        # No newer trigger simply keeps the last screen: never fall back to a
        # free-running sweep, and never jump backwards to an older marker.
        # DTC's real hysteresis waveform is NOT periodic (switching instants
        # move with the flux error), so the PC derives a rising U-V zero crossing
        # from the captured 3-phase gate states as its trigger. The displayed
        # edges are always the raw captured data - only the window anchor is
        # chosen; the waveform itself is never smoothed or re-timed.
        markers = self._stream_phase_markers
        trigger_level = None
        if self.continuous and markers:
            # Keep the sweep locked, but let every new trigger REFRESH the
            # screen with the newest real edges. Pass no max_age (a real
            # edge never "expires") and forbid going backwards; a missing
            # newer trigger simply keeps the last screen.
            chosen = choose_scope_trigger(markers, now_rel, window_s,
                                          not_before_s=self._trigger_view_start)
            if chosen is not None:
                self._trigger_view_start, self._trigger_view_level = chosen
        locked = self._trigger_view_start is not None
        if locked:
            view_start = self._trigger_view_start
            view_end = view_start + window_s
            trigger_level = self._trigger_view_level
        else:
            # No crossing captured yet: hold the very first acquisition
            # frozen, with the first pulse at the left edge as the
            # provisional initial phase.
            view_start = 0.0
            view_end = window_s

        # 纵轴是一条 U-V 线电压的三个基准：+Vdc / 0 / -Vdc。
        # 实时 EVENT 帧的差分只有这三档；本地重建的方波还会落 ±0.5（浮空相
        # 端电压被反电势抬到半母线），用线性映射如实画在半格位置。
        y_high = top + (bottom - top) * 0.12
        y_mid = top + (bottom - top) * 0.50
        y_low = top + (bottom - top) * 0.88

        for i in range(11):
            x = left + (right - left) * i / 10.0
            self.canvas.create_line(x, top, x, bottom, fill="#e1e5e9")
            self.canvas.create_text(x, bottom + 16, text=f"{window_s * 1000 * i / 10:.3g}", anchor="n",
                                    fill="#4b5563", font=("TkDefaultFont", 8))
        for y, label in ((y_high, "+1  (+Vdc)"), (y_mid, "0"), (y_low, "-1  (-Vdc)")):
            self.canvas.create_line(left, y, right, y, fill="#dfe4e8", dash=(3, 3))
            self.canvas.create_text(left - 8, y, text=label, anchor="e",
                                    fill="#555", font=("TkDefaultFont", 8))

        def x_for(t):
            return left + (right - left) * max(0.0, min(window_s, float(t) - view_start)) / window_s

        def y_for(level):
            level = max(-1.0, min(1.0, float(level)))
            return y_mid - level * (y_mid - y_high)

        # Both presentations show the same raw acquired edges; only the visible
        # interval differs (frozen first window vs. trigger-anchored sweep).
        trace = (list(self._prelock_frozen)
                 if (not locked and self._prelock_frozen is not None)
                 else list(self._stream_trace))
        if not trace:
            trace = [(0.0, 0)]
        # Find the actual level at the left edge of the display. When the sweep
        # is locked and the marker's own samples were already pruned, the marker
        # still carries the level that cycle started from, so the left edge shows
        # the true state rather than a false 0 V line.
        level_at_start = 0
        level_known = False
        for t, level in trace:
            if t <= view_start + 1e-12:
                level_at_start = level
                level_known = True
            else:
                break
        if not level_known and trigger_level is not None:
            level_at_start = trigger_level
        points = [left, y_for(level_at_start)]
        previous_level = level_at_start
        for t, level in trace:
            if t <= view_start + 1e-12:
                continue
            if t > view_end + 1e-9:
                break
            x = x_for(t)
            points.extend((x, y_for(previous_level), x, y_for(level)))
            previous_level = level
        # 已读到的末端：设备端到这里就没有更多边沿了（环形缓冲被排空、
        # 或是链路带宽不足）。用户要求"没读到的部分显示为低电平"，所以这里
        # 必须落 0 再延伸，绝不能把最后电平一路拉到底——那样缺失区间会和
        # 真实直流段完全无法区分，看上去像波形本来就该是那个电平。
        # 判据必须用"最后一次收到数据包的时刻"，不能用最后一个边沿的时刻：
        # 六步方波一步之内本来就没有跳变，用边沿时刻会把每一步的尾巴误判成
        # 缺数据而抹成 0。只要链路还在收包，事件稀疏就只是没有跳变而已。
        # 方波重建每帧都刷新这个时刻，所以它永远不会被当成断流。
        stream_stalled = (time.monotonic() - self._stream_last_packet_wall) > 0.5
        acquired_end = max(self._stream_now_rel,
                           (trace[-1][0] if trace else 0.0))
        if stream_stalled and acquired_end < view_end - 1e-9:
            x_end = x_for(acquired_end)
            points.extend((x_end, y_for(previous_level)))
            if previous_level != 0:
                points.extend((x_end, y_for(0)))
            points.extend((right, y_for(0)))
        else:
            points.extend((right, y_for(previous_level)))
        if len(points) >= 4:
            self.canvas.create_line(*points, fill=self.LINE_COLOR, width=1.4,
                                    capstyle=tk.ROUND, joinstyle=tk.ROUND)

        # Frame lines only: the plot carries no status overlays or hint text.
        self.canvas.create_line(left, top, left, bottom, fill="#0b7895", dash=(4, 3), width=1.0)
        self.canvas.create_line(left, bottom, right, bottom, fill="#475569")

    def export_csv(self):
        if not self._stream_export_records:
            messagebox.showinfo("没有数据", "尚无可导出的 U-V 波形数据。", parent=self)
            return
        filename = filedialog.asksaveasfilename(parent=self, title="导出 U-V 波形数据", defaultextension=".csv",
            filetypes=[("CSV 文件", "*.csv"), ("所有文件", "*.*")], initialfile="c8t6_uv_wave_stream.csv")
        if not filename:
            return
        try:
            import csv
            with open(filename, "w", newline="", encoding="utf-8-sig") as output:
                writer = csv.writer(output)
                writer.writerow(["mode", "time_from_capture_start_s", "duty_u_x255", "duty_v_x255",
                                 "duty_w_x255", "period_us", "phase_marker", "state_bits", "mode_code"])
                writer.writerows(self._stream_export_records)
            self.app.log(f"[INFO] 波形数据已导出：{filename}")
            messagebox.showinfo("导出完成", f"已保存到：\n{filename}", parent=self)
        except Exception as exc:
            messagebox.showerror("导出失败", str(exc), parent=self)


# ======================================================================
# Normalized alpha-beta switch-vector trajectory window
# ----------------------------------------------------------------------
# EVENT frames (DTC / switch-angle / square) provide the full three-bit
# U/V/W bridge state; PWM frames provide all three captured TIM1 duties.
# Both paths are transformed with the centred-pole Clarke transform and then
# divided by the active-vector magnitude (2/3), leaving direction and relative
# dwell/duty only. The normalized integral advances 0.02 units per 50 us when
# a full active vector is applied. It is intentionally NOT expressed in Wb and
# does not read, assume, or retain a DC-link voltage.
#
# Only the integration constant is chosen, by centring the cloud on its
# centroid - exactly the `ψ -= mean(ψ)` step of the reference. NO further
# detrending / DC removal is applied: a steady periodic gate pattern has zero
# mean voltage by construction (otherwise no steady flux could exist), and the
# reference's `v - mean(v)` merely cancels the numerical DC of a finite
# simulated array. On a live rolling window a line fit couples with the orbit
# itself and visibly distorts it (measured: a 3-cycle SPWM circle turns into a
# ~44% ellipse). The orbit is drawn EXACTLY as reconstructed: no shape
# classification, no polygon/vertex verdict, no reference circle.
# ======================================================================

# Dimensionless flux normalization shared with Core/Src/dtc.c:
# one full-scale active-vector interval of 50 us advances 0.02 normalized units.
# Thus d(psi_norm)/dt = unit_voltage_vector / 2500 us. No Vdc value is used.
NORMALIZED_FLUX_TIMEBASE_US = 2500.0

# Fixed alpha-beta frame for the flux-locus plot. NEVER adapt this to the data:
# psi=0 stays at the canvas centre and 1 n.u. always maps to the same number of
# pixels. Any real DC drift must remain VISIBLE as the orbit walking away from
# the crosshair -- it is not to be hidden by centring or auto-scaling.
FIXED_FLUX_RANGE = 2.0


def flux_voltage_vector(state):
    """Return a unit-magnitude alpha-beta active-vector direction.

    ``state`` bit0/1/2 = U/V/W upper-gate level. The centred-pole Clarke
    vector of an active two-level bridge state has magnitude 2/3; multiplying
    by 3/2 removes the unknown DC-link magnitude and leaves only direction.
    Both zero states return (0, 0).
    """
    va = 0.5 if (state & 0x01) else -0.5
    vb = 0.5 if (state & 0x02) else -0.5
    vc = 0.5 if (state & 0x04) else -0.5
    v_alpha = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc)
    v_beta = (vb - vc) / math.sqrt(3.0)
    return 1.5 * v_alpha, 1.5 * v_beta


def flux_pwm_voltage_vector(duty_u_x255, duty_v_x255, duty_w_x255):
    """Return the normalized alpha-beta average vector for one PWM carrier.

    Each duty is the captured CCR value (0..255). The same centred-pole
    Clarke transform is used as in EVENT mode, then scaled by 3/2 so a full
    active vector has magnitude one. This preserves relative dwell/duty while
    removing dependence on an assumed or measured DC-link voltage.
    """
    va = duty_u_x255 / 255.0 - 0.5
    vb = duty_v_x255 / 255.0 - 0.5
    vc = duty_w_x255 / 255.0 - 0.5
    v_alpha = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc)
    v_beta = (vb - vc) / math.sqrt(3.0)
    return 1.5 * v_alpha, 1.5 * v_beta


def flux_decimate_polyline(points, to_px, min_px=1.2):
    """Shape-preserving pixel decimation of the alpha-beta flux locus.

    A constant bridge voltage vector draws a straight segment, so the locus is
    piecewise linear and only the turning points define its shape. Samples in
    the middle of a straight run - and repeated laps over the same closed orbit
    - are dropped unless they are at least ``min_px`` away from the last kept
    pixel. Every direction change is kept, so hexagon / 十八边 corners survive
    exactly, and the last (live) point is always kept.

    This bounds the Tk ``create_line(*coords)`` argument count for DTC, whose
    hysteresis stream can produce >100k samples, without altering the drawn
    shape. Returns a flat list of pixel coordinates.
    """
    n = len(points)
    if n == 0:
        return []
    flat = []
    last_px = None
    prev_da = prev_db = None
    prev_a = prev_b = 0.0
    for index, (_t, a, b) in enumerate(points):
        if prev_da is None:
            turn = True
            prev_da = prev_db = 0.0
        else:
            da, db = a - prev_a, b - prev_b
            cross = prev_da * db - prev_db * da
            scale = (abs(prev_da) + abs(prev_db)) * (abs(da) + abs(db))
            turn = scale > 0.0 and abs(cross) > 1e-4 * scale
            prev_da, prev_db = da, db
        px, py = to_px(a, b)
        far = (last_px is None or
               abs(px - last_px[0]) >= min_px or abs(py - last_px[1]) >= min_px)
        if turn or far or index == n - 1:
            flat.extend((px, py))
            last_px = (px, py)
        prev_a, prev_b = a, b
    return flat


class FluxTrajectoryWindow(tk.Toplevel):
    """Continuously reconstruct and display a dimensionless switch-vector orbit."""

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("归一化磁链轨迹（α-β 平面）")
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        self.geometry(f"{min(820, max(560, screen_w - 120))}x{min(720, max(480, screen_h - 140))}")
        self.minsize(560, 420)

        self.continuous = False
        self._owns_stream = False
        self._mode_code = 0
        self._seq = None
        self._dropped = None
        self._abs_time = 0.0
        self._flux_alpha = 0.0
        self._flux_beta = 0.0
        self._prev_edge_t = None
        self._prev_edge_state = None
        # Set after a link discontinuity. The first gate edge that follows spans
        # a lost gap we cannot reconstruct, so its dt is ambiguous; we skip
        # integrating exactly that one segment instead of wiping the whole locus.
        self._pending_gap = False
        self._traj = deque()               # (t_s, alpha_norm, beta_norm)
        self._data_seen = False
        self._last_packet_wall = time.monotonic()
        self._redraw_after_id = None
        # Frames arrive on the serial reader thread. The sink integrates each
        # frame IN PLACE on that thread, under this lock, instead of queueing it
        # for the GUI. Flux must not depend on how fast the Canvas repaints:
        # the old design integrated inside _poll_redraw() with a 12 ms budget,
        # so any GUI stutter (window drag, dialog, slow paint) let the bounded
        # queue overflow and silently drop the oldest frames. Every dropped
        # frame is a lost slice of integration time, which bent the orbit -
        # exactly the "waveform stalls for a moment and the flux plot goes
        # wrong" complaint. Integration here is independent of the display.
        self._flux_lock = threading.RLock()
        self._accept_frames = False
        # Last PWM vector/period, used to integrate spans the firmware dropped.
        self._last_pwm_vec = None
        self._last_pwm_dt_us = 0.0
        self._pwm_gap_records = 0
        # Status text produced by the reader thread, applied by the GUI loop.
        self._pending_status = None
        self._stream_sink = self.enqueue_wave_stream_packet
        self._flux_window_ms = 1000
        # Auto-centring view state (the original behaviour). The orbit is pinned
        # to its own (time-weighted, low-pass smoothed) centroid so the locus
        # stays centred as the rolling window prunes old samples and as a real DC
        # drift walks it. The true reconstruction origin (psi = 0) is marked
        # separately, so the constant DC offset stays visible instead of hidden.
        self._auto_center = True
        self._view_cx = 0.0
        self._view_cy = 0.0
        self._view_scale = 1.0
        self._view_init = False
        self._scale_init = False
        # EVENT time base, mirrored from the firmware STREAM,START reply so
        # normalized integration time and the rolling time window are correct.
        # Defaults assume the common case core_clock_hz == event_tick_cycles·1e6
        # (1 tick = 1 µs).
        self._core_clock_hz = 1_000_000.0
        self._event_tick_cycles = 1

        content = ttk.Frame(self, padding=8)
        content.pack(fill="both", expand=True)
        content.columnconfigure(0, weight=1)
        content.rowconfigure(1, weight=1)

        toolbar = ttk.Frame(content)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        self.capture_button = ttk.Button(toolbar, text="等待串口连接…", command=self.start_capture)
        self.capture_button.pack(side="left", padx=(0, 6))
        self.export_button = ttk.Button(toolbar, text="导出 CSV", command=self.export_csv, state="disabled")
        self.export_button.pack(side="left", padx=(0, 8))

        ttk.Label(toolbar, text="时间窗 ms").pack(side="left", padx=(4, 2))
        self.window_ms_var = tk.StringVar(value=str(self._flux_window_ms))
        window_spin = ttk.Spinbox(toolbar, from_=50, to=10000, increment=50, width=7,
                                 textvariable=self.window_ms_var)
        window_spin.pack(side="left", padx=(0, 4))
        window_spin.bind("<Return>", self._window_changed)
        window_spin.bind("<FocusOut>", self._window_changed)
        ttk.Button(toolbar, text="应用", command=self._window_changed).pack(side="left", padx=(0, 10))

        self.auto_center_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(toolbar, text="自动居中", variable=self.auto_center_var,
                        command=self._auto_center_toggled).pack(side="left", padx=(4, 0))

        self.canvas = tk.Canvas(content, background="white", highlightthickness=1,
                                highlightbackground="#b9c2ca")
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=1, pady=(0, 4))
        self.canvas.bind("<Configure>", lambda _e: self.redraw())

        self.status_var = tk.StringVar(value="尚未开始。请先连接串口并启动变频器输出，再点击“开始”。")
        status_bar = ttk.Frame(content)
        status_bar.grid(row=2, column=0, sticky="ew")
        status_bar.columnconfigure(0, weight=1)
        ttk.Label(status_bar, textvariable=self.status_var, foreground="#475569").grid(
            row=0, column=0, sticky="w")

        self.protocol("WM_DELETE_WINDOW", self.close_window)
        self._auto_start_capture()

    # ---- acquisition -------------------------------------------------
    def _auto_start_capture(self):
        if not self.winfo_exists() or self.continuous:
            return
        serial_port = getattr(self.app, "ser", None)
        if serial_port is None or not getattr(serial_port, "is_open", False):
            self.capture_button.configure(text="等待串口连接…", state="normal")
            self.after(500, self._auto_start_capture)
            return
        self.start_capture()

    def start_capture(self):
        if self.continuous:
            if not getattr(self.app, "_wave_stream_active", False):
                self.continuous = False
                self._owns_stream = False
            else:
                self.stop_capture(send_command=True)
                return
        if not self.app._require_serial():
            return
        try:
            window_ms = int(round(float(self.window_ms_var.get())))
        except (ValueError, tk.TclError):
            window_ms = self._flux_window_ms
        window_ms = max(50, min(10000, window_ms))
        self._flux_window_ms = window_ms
        self.window_ms_var.set(str(window_ms))

        # Frames arrive on the serial reader thread and are integrated there
        # (see enqueue_wave_stream_packet); rendering stays on the GUI thread.
        self._accept_frames = True
        self.app.add_wave_stream_subscriber(self._stream_sink)

        # Independent acquisition: this window starts/joins the shared binary
        # stream itself and takes the time base from the firmware reply held in
        # the app. It never inspects the line-voltage window. NOTE: window_ms
        # is this window's DISPLAY window (default 1000 ms); the firmware only
        # accepts 0..100 for CAPTURE,STREAM,START, and acquire_wave_stream()
        # clamps it. Sending 1000 here used to fail with
        # ERR,CAPTURE,STREAM_WINDOW_RANGE, which is why the flux window could
        # only show data when the waveform window happened to be open.
        try:
            info = self.app.acquire_wave_stream(self, window_ms)
            self._mode_code = info["mode_code"]
            self._core_clock_hz = info["core_clock_hz"]
            self._event_tick_cycles = info["event_tick_cycles"]
            self.continuous = True
            self._owns_stream = True
            self._reset_view()
            self.capture_button.configure(text="停止", state="normal")
            self._set_status(
                f"连续二进制波形流已启动（提示模式：{info['mode_name']}）；"
                f"任意调制输出开始后即可看到磁链轨迹。固定窗口 {window_ms} ms。")
            self._schedule_redraw()
        except Exception as exc:
            self.continuous = False
            self._accept_frames = False
            self.app.release_wave_stream(self, send_command=False)
            self.app.remove_wave_stream_subscriber(self._stream_sink)
            self.capture_button.configure(text="开始", state="normal")
            self.app.log(f"[WARN] 启动磁链流失败：{exc}")
            self._set_status(f"无法启动：{exc}")

    def stop_capture(self, *, send_command: bool):
        was = self.continuous
        self.continuous = False
        # Stop accepting frames before unsubscribing so a frame already in the
        # reader thread cannot append to an orbit the user has just stopped.
        self._accept_frames = False
        if self._redraw_after_id is not None:
            try:
                self.after_cancel(self._redraw_after_id)
            except tk.TclError:
                pass
            self._redraw_after_id = None
        # Leave the shared stream. Only the last remaining consumer stops it
        # on the wire, so closing this window cannot affect the line-voltage
        # scope, and closing that scope cannot starve this window.
        self.app.release_wave_stream(self, send_command=send_command and was)
        self._owns_stream = False
        self.app.remove_wave_stream_subscriber(self._stream_sink)
        self.capture_button.configure(text="开始", state="normal")
        self._set_status("已停止；保留最后一段归一化轨迹可导出 CSV。")

    def close_window(self):
        self.stop_capture(send_command=True)
        if getattr(self.app, "flux_window", None) is self:
            self.app.flux_window = None
        self.destroy()

    def _reset_view(self):
        # The reader thread may be integrating right now; take the lock so the
        # orbit cannot be half-cleared underneath it.
        with self._flux_lock:
            self._abs_time = 0.0
            self._flux_alpha = 0.0
            self._flux_beta = 0.0
            self._prev_edge_t = None
            self._prev_edge_state = None
            self._pending_gap = False
            self._last_pwm_vec = None
            self._last_pwm_dt_us = 0.0
            self._pwm_gap_records = 0
            self._view_init = False
            self._scale_init = False
            self._traj.clear()
        self._data_seen = False
        self._last_packet_wall = time.monotonic()

    def _window_changed(self, _event=None):
        try:
            value = int(round(float(self.window_ms_var.get())))
        except (ValueError, tk.TclError):
            return
        value = max(50, min(10000, value))
        self._flux_window_ms = value
        self.window_ms_var.set(str(value))
        self.redraw()

    def _auto_center_toggled(self):
        self._auto_center = bool(self.auto_center_var.get())
        self.redraw()

    def _set_status(self, text):
        try:
            self.status_var.set(text)
        except tk.TclError:
            pass

    # ---- stream processing ------------------------------------------
    def enqueue_wave_stream_packet(self, packet):
        """Serial-reader-thread sink: integrate this frame immediately.

        The flux integral is deliberately independent of the waveform DISPLAY.
        It is computed here, on the thread that receives the bytes, so a slow
        repaint, a dragged window or any other GUI stall cannot delay it. The
        old design queued frames and integrated them in _poll_redraw() with a
        12 ms budget; whenever the GUI fell behind, the bounded queue dropped
        its oldest frames, each drop silently removing a slice of integration
        time and bending the orbit. Nothing in this method may touch Tk.
        """
        if not self._accept_frames:
            return
        with self._flux_lock:
            self._integrate_packet(packet)
            if len(self._traj) > 140000:
                # The GUI may be stalled (modal dialog, dragged window). Keep
                # memory bounded here instead of relying on the repaint loop.
                self._prune_traj()

    def _integrate_packet(self, packet):
        """Reconstruct psi from one decoded frame. No Tk calls allowed.

        Caller must hold ``self._flux_lock``.
        """
        if not self.continuous:
            return
        frame_type, seq, count, dropped, payload = packet
        if frame_type == WAVE_STREAM_TYPE_RESET:
            mode_code = payload[0] if payload else 0
            # A mode change (e.g. EVENT<->PWM) changes the data source, but the
            # locus is the same normalized switch-vector integral, so we do NOT
            # wipe the accumulated orbit; we only adopt the new mode and refresh
            # the status. Wiping here used to collapse the trace to a few points
            # whenever the link churned through resets in a "messy" state.
            #
            # The firmware keeps its frame sequence number running across a mode
            # switch, so _integrate_packet() will NOT flag a discontinuity
            # for us on the switch itself. But the data source really changed,
            # so we must treat the first post-switch segment as ambiguous: mark
            # a pending gap and drop any stale gate-edge state. This stops the
            # first event/DTC segment after the switch from being integrated
            # with the previous mode's last state (which would inject a bogus
            # flux area and make the locus lurch). The single shared _abs_time
            # timeline is simply continued, so timestamps stay monotonic across
            # the seam and the sliding-window prune keeps working.
            if mode_code != self._mode_code:
                self._pending_gap = True
                self._prev_edge_state = None
                self._prev_edge_t = None
            if mode_code == 0:
                # Reader thread: never write a Tk variable here. The GUI loop
                # applies this text on its next tick.
                self._pending_status = "当前无开关输出；等待启动调制输出。"
            self._mode_code = mode_code
            return

        # Link discontinuity (dropped frame / re-synced sequence). The old code
        # called _reset_view() here, which cleared the entire reconstructed orbit
        # and integral on EVERY such event; in a lossy / "messy" stream that
        # happens constantly, so the locus never accumulated past a few points
        # ("only 3 points drawn"). We now keep the orbit and only mark the next
        # gate edge as ambiguous (its dt spans a gap we cannot reconstruct), so a
        # discontinuity shows as a single truthful jump instead of a wiped trace.
        prev_dropped = self._dropped
        discontinuity = (self._seq is not None and seq != ((self._seq + 1) & 0xFFFF)) or \
                       (prev_dropped is not None and dropped != prev_dropped)
        self._seq = seq
        self._dropped = dropped
        if discontinuity:
            self._pending_gap = True

        if frame_type == WAVE_STREAM_TYPE_EVENT:
            self._process_event_payload(payload, count)
        elif frame_type == WAVE_STREAM_TYPE_DTC_COMPACT:
            self._process_dtc_compact_payload(payload, count)
        elif frame_type == WAVE_STREAM_TYPE_PWM:
            # The capture ring can overflow (the 115200 link is slower than the
            # carrier record rate). Every dropped record is a slice of time the
            # integral must still advance by, otherwise the orbit creeps and
            # distorts. The firmware reports how many records it dropped, so
            # integrate that span with the last known vector (zero-order hold).
            # Only a forward delta is usable: a restarted stream resets the
            # counter to 0 and must not look like a 65535-record gap.
            missing = 0
            if (self._mode_code == 2 and prev_dropped is not None
                    and dropped > prev_dropped):
                delta = dropped - prev_dropped
                if delta < 4096:
                    missing = delta
            self._process_pwm_payload(payload, count, missing)

        self._last_packet_wall = time.monotonic()
        self._data_seen = True

    def _process_event_payload(self, payload, count):
        for index in range(count):
            packed = payload[index * 2] | (payload[index * 2 + 1] << 8)
            delta_ticks = (packed >> 5) & 0x07FF
            state = packed & 0x07
            # Convert EVENT ticks to microseconds using the firmware time base
            # reported by CAPTURE,STREAM,START (core_clock_hz, event_tick_cycles).
            seconds = delta_ticks * self._event_tick_cycles / self._core_clock_hz
            dt_us = seconds * 1_000_000.0
            self._abs_time += seconds
            t = self._abs_time
            if self._pending_gap:
                # First edge after a link discontinuity: its dt spans a lost gap
                # we cannot reconstruct, so skip integrating this one segment.
                # We still advance the edge trackers so the next edge is normal.
                self._pending_gap = False
                self._prev_edge_t = t
                self._prev_edge_state = state
                continue
            if self._prev_edge_state is not None and dt_us > 0:
                # The interval between two real gate edges applies the PREVIOUS
                # three-phase state. Integrate its unit alpha-beta direction in
                # normalized units: Δψn = uαβ · dt / 2500 us.
                v_alpha, v_beta = flux_voltage_vector(self._prev_edge_state)
                self._flux_alpha += v_alpha * dt_us / NORMALIZED_FLUX_TIMEBASE_US
                self._flux_beta += v_beta * dt_us / NORMALIZED_FLUX_TIMEBASE_US
                if self._prev_edge_t is not None:
                    self._traj.append((t, self._flux_alpha, self._flux_beta))
            self._prev_edge_t = t
            self._prev_edge_state = state

    def _process_dtc_compact_payload(self, payload, count):
        for delta_ticks8, state in _iter_dtc_compact_records(payload, count):
            dt_us = delta_ticks8 * 8.0
            seconds = dt_us * 1e-6
            self._abs_time += seconds
            t = self._abs_time
            if self._pending_gap:
                # First edge after a link discontinuity: skip integrating the one
                # ambiguous segment that spans the lost gap, then resume normally.
                self._pending_gap = False
                self._prev_edge_t = t
                self._prev_edge_state = state
                continue
            if self._prev_edge_state is not None and dt_us > 0.0:
                v_alpha, v_beta = flux_voltage_vector(self._prev_edge_state)
                self._flux_alpha += v_alpha * dt_us / NORMALIZED_FLUX_TIMEBASE_US
                self._flux_beta += v_beta * dt_us / NORMALIZED_FLUX_TIMEBASE_US
                if self._prev_edge_t is not None:
                    self._traj.append((t, self._flux_alpha, self._flux_beta))
            self._prev_edge_t = t
            self._prev_edge_state = state

    def _process_pwm_payload(self, payload, count, missing=0):
        # Records the firmware dropped before this frame: advance the integral
        # by that many carrier periods using the last known vector. Without this
        # the lost time is simply gone, so the orbit shrinks and turns even
        # though every individual sample was integrated "correctly".
        if missing > 0 and self._last_pwm_vec is not None and self._last_pwm_dt_us > 0.0:
            gap_us = missing * self._last_pwm_dt_us
            self._abs_time += gap_us * 1e-6
            self._flux_alpha += self._last_pwm_vec[0] * gap_us / NORMALIZED_FLUX_TIMEBASE_US
            self._flux_beta += self._last_pwm_vec[1] * gap_us / NORMALIZED_FLUX_TIMEBASE_US
            self._pwm_gap_records += missing
            self._traj.append((self._abs_time, self._flux_alpha, self._flux_beta))
        for index in range(count):
            # v2 layout: duty_u, duty_v, duty_w, period_lo, period_hi.
            # All three duties are the firmware's captured TIM1 CCR values.
            base = index * 5
            duty_u = payload[base]
            duty_v = payload[base + 1]
            duty_w = payload[base + 2]
            period_word = payload[base + 3] | (payload[base + 4] << 8)
            period_us = max(1, period_word & 0x7FFF)
            dt_us = period_us
            # Use the single shared timeline (_abs_time) so a switch between
            # PWM and EVENT/DTC never produces a non-monotonic time axis.
            self._abs_time += dt_us * 1e-6
            t = self._abs_time
            # Per-carrier average of the same normalized centred-pole vector
            # used by EVENT mode. All three captured duties are used; W is not
            # reconstructed from U/V. The integral is independent of Vdc.
            v_alpha, v_beta = flux_pwm_voltage_vector(duty_u, duty_v, duty_w)
            self._flux_alpha += v_alpha * dt_us / NORMALIZED_FLUX_TIMEBASE_US
            self._flux_beta += v_beta * dt_us / NORMALIZED_FLUX_TIMEBASE_US
            self._last_pwm_vec = (v_alpha, v_beta)
            self._last_pwm_dt_us = dt_us
            self._traj.append((t, self._flux_alpha, self._flux_beta))

    def _prune_traj(self):
        window_s = self._flux_window_ms / 1000.0
        if self._traj:
            t_end = self._traj[-1][0]
            cutoff = t_end - window_s
            while len(self._traj) > 2 and self._traj[1][0] < cutoff:
                self._traj.popleft()
        cap = 120000
        while len(self._traj) > cap:
            self._traj.popleft()

    def _schedule_redraw(self):
        self._redraw_after_id = self.after(30, self._poll_redraw)

    def _poll_redraw(self):
        self._redraw_after_id = None
        if not self.winfo_exists():
            return
        # Flux integration happens on the serial reader thread (see
        # enqueue_wave_stream_packet), NOT here: the orbit must not depend on
        # this repaint loop. The GUI thread only applies status text produced
        # off-thread and then paints the Canvas.
        pending = self._pending_status
        if pending is not None:
            self._pending_status = None
            self._set_status(pending)
        if self._owns_stream and self.continuous and self._data_seen:
            # 不再主动 STOP+START 重建流：蓝牙/串口瞬断很常见，过去每 2 秒无包就
            # 重发 CAPTURE,STREAM,STOP+START，在糟糕链路上频繁超时，正是“断链”观感
            # 的来源，属于明确不要的自愈合。解码器已能优雅处理 seq 缺口
            # （_pending_gap），链路恢复后数据会自然续传。这里仅标记“暂歇”，不发包。
            if (time.monotonic() - self._last_packet_wall) > 8.0:
                self._set_status("数据流暂歇，等待链路恢复…")
        if self._data_seen and not getattr(self, "_export_button_enabled", False) and len(self._traj) > 0:
            self._export_button_enabled = True
            try:
                self.export_button.configure(state="normal")
            except tk.TclError:
                pass
        self.redraw()
        if self.continuous:
            self._schedule_redraw()


    # ---- drawing ----------------------------------------------------
    def redraw(self):
        canvas = self.canvas
        canvas.delete("all")
        w = max(420, canvas.winfo_width())
        h = max(320, canvas.winfo_height())
        cx, cy = w / 2.0, h / 2.0
        margin = 30.0
        # Snapshot under the integrator lock: the reader thread appends to the
        # orbit while this thread paints it. Cap the points fed to the O(n)
        # passes below - a Canvas cannot resolve more than about one point per
        # pixel, and pushing 100k points through the centroid / max-radius /
        # translate passes every 30 ms starved Tk's event loop. Sub-sample
        # uniformly and keep the newest point exact.
        with self._flux_lock:
            self._prune_traj()
            source = list(self._traj)
        total = len(source)
        if total > 4000:
            step = (total + 3999) // 4000
            points = source[::step]
            if points[-1] is not source[-1]:
                points.append(source[-1])
        else:
            points = source
        if not points:
            canvas.create_text(cx, cy, text="等待数据……（连接串口并启动任意调制输出）",
                              fill="#64748b", font=("TkDefaultFont", 11))
            return

        # Centre the orbit on its own (low-pass smoothed) centroid and smooth the
        # scale, so the locus sits at the view origin and never jumps as the
        # sliding window prunes old samples. The true reconstruction origin
        # (psi = 0) is marked separately so the constant DC offset stays visible.
        pts = points
        n = len(pts)
        # EVENT/PWM records are NOT equally spaced in time (one gate edge or one
        # carrier period produces one sample). Averaging by point count
        # over-weights short intervals and shifts the drawn orbit off-centre.
        # Use the TIME-weighted centroid of the reconstructed flux instead:
        # that is the physically meaningful integration constant, and it cannot
        # distort the shape (it is a rigid translation only).
        if self._auto_center and n > 1:
            total_dt = 0.0
            weighted_a = 0.0
            weighted_b = 0.0
            for i in range(1, n):
                dt = pts[i][0] - pts[i - 1][0]
                if dt <= 0.0:
                    continue
                weighted_a += 0.5 * (pts[i][1] + pts[i - 1][1]) * dt
                weighted_b += 0.5 * (pts[i][2] + pts[i - 1][2]) * dt
                total_dt += dt
            mx = weighted_a / total_dt if total_dt > 0.0 else 0.0
            my = weighted_b / total_dt if total_dt > 0.0 else 0.0
        else:
            mx = my = 0.0
        if not self._view_init:
            self._view_cx = mx
            self._view_cy = my
            self._view_init = True
        else:
            self._view_cx += (mx - self._view_cx) * 0.10
            self._view_cy += (my - self._view_cy) * 0.10
        centred = [(p[0], p[1] - self._view_cx, p[2] - self._view_cy) for p in pts]
        max_r = max(math.hypot(p[1], p[2]) for p in centred) or 1.0
        target = (min(w, h) / 2.0 - margin) / max_r
        if not getattr(self, "_scale_init", False):
            self._view_scale = target
            self._scale_init = True
        else:
            self._view_scale += (target - self._view_scale) * 0.10
        scale = self._view_scale

        def to_px(xx, yy):
            return cx + xx * scale, cy - yy * scale

        canvas.create_line(margin, cy, w - margin, cy, fill="#cbd5e1")
        canvas.create_line(cx, margin, cx, h - margin, fill="#cbd5e1")
        canvas.create_text(w - margin - 2, cy - 8,
                           text="视图中心（时间加权质心）" if self._auto_center else "ψ=0（真实原点）",
                           anchor="ne", fill="#94a3b8", font=("TkDefaultFont", 8))
        # True reconstruction origin (psi = 0): off-centre by the constant DC offset.
        ox = cx - self._view_cx * scale
        oy = cy + self._view_cy * scale
        canvas.create_line(ox - 4, oy, ox + 4, oy, fill="#9aa3af", width=1)
        canvas.create_line(ox, oy - 4, ox, oy + 4, fill="#9aa3af", width=1)
        canvas.create_text(ox + 5, oy - 5, text="ψ=0", anchor="nw", fill="#9aa3af", font=("TkDefaultFont", 8))

        # Keep every corner, drop straight-run / repeated-lap samples. The orbit
        # itself is unchanged; only the Tk call size is bounded.
        poly = flux_decimate_polyline(centred, to_px, min_px=1.2)
        if len(poly) >= 4:
            canvas.create_line(*poly, fill="#1d4ed8", width=1.2,
                               capstyle=tk.ROUND, joinstyle=tk.ROUND)

        # current flux point (already centred)
        ca, cb = centred[-1][1], centred[-1][2]
        px, py = to_px(ca, cb)
        canvas.create_oval(px - 3, py - 3, px + 3, py + 3, outline="", fill="#b42318")

        # Neutral, non-interpretive information only - deliberately NO shape
        # verdict, vertex count or reference circle.
        if self._mode_code == 2:
            source = "PWM 三相实测占空比 U/V/W（未反推）"
        else:
            source = "门极边沿 EVENT 三相完整状态"
        mode_label = {0: "无输出", 1: "EVENT（门极）", 2: "PWM（占空比）"}.get(self._mode_code, "?")
        ratio_note = ""
        snapshot = getattr(self.app, "_latest_telemetry", None)
        if snapshot is not None:
            values, stamp = snapshot
            if len(values) >= 3 and (time.monotonic() - stamp) < 3.0:
                try:
                    mode_id = int(round(float(values[2])))
                    modulation = float(values[1])
                    if mode_id == 5 and math.isfinite(modulation):
                        ratio_note = f"\nDTC 调制比 m={modulation:.3f}"
                except (TypeError, ValueError, OverflowError):
                    pass
        centre_note = ("自动居中=时间加权质心，仅整体平移、不改变形状；ψ=0 为真实重建原点"
                       if self._auto_center else "自动居中关闭：十字准线即真实 ψ=0 原点")
        info = ("ψn = ∫uαβ,n dt / 2500 µs（有效矢量归一化幅值=1）\n"
                f"数据源：{source}\n"
                f"数据流：{mode_label}   点数：{len(pts):,}（绘制 {len(poly) // 2:,}）\n"
                f"峰值归一化半径：{max_r:.4f} n.u.{ratio_note}\n"
                f"积分直流偏置 ψ0=({self._view_cx:.4f}, {self._view_cy:.4f}) n.u.  {centre_note}\n"
                "仅显示归一化开关矢量积分轨迹，不代表 Wb 物理磁链；不使用 Vdc、Rs 或电流采样")
        canvas.create_text(margin + 4, margin + 4, text=info, anchor="nw",
                           fill="#334155", font=("TkDefaultFont", 9))

    # ---- export -----------------------------------------------------
    def export_csv(self):
        # Snapshot so the reader thread may keep integrating during the dialog.
        with self._flux_lock:
            rows = list(self._traj)
        if not rows:
            messagebox.showinfo("没有数据", "尚无磁链轨迹数据可导出。", parent=self)
            return
        filename = filedialog.asksaveasfilename(parent=self, title="导出磁链轨迹",
            defaultextension=".csv", filetypes=[("CSV 文件", "*.csv"), ("所有文件", "*.*")],
            initialfile="c8t6_flux_locus.csv")
        if not filename:
            return
        try:
            with open(filename, "w", newline="", encoding="utf-8-sig") as output:
                writer = csv.writer(output)
                writer.writerow(["time_s", "psi_alpha_norm", "psi_beta_norm", "recon_path", "normalization_timebase_us"])
                path = "pwm_true_duty_normalized_integral" if self._mode_code == 2 else "gate_edge_normalized_integral"
                for t, a, b in rows:
                    writer.writerow([f"{t:.6f}", f"{a:.6f}", f"{b:.6f}", path,
                                     f"{NORMALIZED_FLUX_TIMEBASE_US:.1f}"])
            self.app.log(f"[INFO] 磁链轨迹已导出：{filename}")
            messagebox.showinfo("导出完成", f"已保存到：\n{filename}", parent=self)
        except OSError as exc:
            messagebox.showerror("导出失败", str(exc), parent=self)


