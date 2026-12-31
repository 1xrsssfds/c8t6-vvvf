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


# 实时波形窗口预算
# 单次 GUI 遍历消耗队列帧的时间上限，其余 16 ms 留给 Tk 保持绘制与响应；
# 蓝牙 SPP 以 15~47 ms 突发送达帧，无上限排空正是此窗口失去响应的原因。
WAVE_DRAIN_BUDGET_S = 0.006
WAVE_REDRAW_INTERVAL_MS = 16
# 实时示波器只需最新数据：积压超过此阈值时丢弃最旧帧，避免画面滞后机器数秒。
WAVE_BACKLOG_LIMIT = 512
WAVE_BACKLOG_KEEP = 256
# 保留电平跳变数上限，同时约束内存与重绘扫描；可视窗口只需数个周期。
TRACE_POINT_CAP = 8192


class WaveformWindow(tk.Toplevel):
    """Continuously capture and reconstruct one U-V line-voltage waveform."""
    LINE_COLOR = "#c23b33"
    # 无新包到达时按主机时钟推进扫描的上限。MCU 用自身时钟给边沿打时间戳，
    # 墙钟项仅用于让恒定电平继续滚动；不设上限会使显示窗口在停顿时脱离采样。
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
        # 与主窗口可视控件共用同一设置。
        self.window_ms_var = self.app.wave_window_ms_var
        self._wave_stream_owned = False
        # 本窗口已订阅的串口链路代次。代次变化意味着固件丢失 VOFA 设置，
        # _poll_telemetry 在该链路上重新请求。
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
        # 首个显示窗口的冻结副本，在首个 U-V 过零锁定扫描前作为临时初始相位。
        self._prelock_frozen = None
        # 当前锚定扫描的触发时刻及该时刻电平。普通触发示波器在等待下一次触发时
        # 保持该值，使两次采集之间相位不漂移。
        self._trigger_view_start = None
        self._trigger_view_level = 0
        self._stream_export_records = deque(maxlen=100000)
        self._stream_current_level = 0
        self._stream_last_packet_wall = time.monotonic()
        self._stream_idle_start_wall = self._stream_last_packet_wall
        self._stream_last_sample_rel = 0.0
        self._stream_data_seen = False
        self._stream_redraw_after_id = None
        # 方波策略的门极波形由上位机本地重建，不依赖 MCU 采样。模型只需
        # f / m / N / pwm_mode 四个量，均可由遥测行与下发策略行得到。
        self._square_model = SquareWaveModel()
        self._square_plan = None            # (pulses_per_step, pwm_mode)
        self._model_traces = None           # U-V 线电压 (t, level) 列表
        self._model_key = None
        self._model_carrier_hz = 0.0
        self._stream_gap_pending = False
        # 一次性诊断：丢帧计数上升表示边沿丢失，链路停止丢帧前绘制的波形不可信。
        self._gap_logged = False
        # 上位机侧触发合成用于无标记 EVENT/DTC-COMPACT 固件的回退。
        # DTC 固件每电周期发出 MCU Q32 相位标记，收到后以该标记作为权威触发。
        self._stream_mcu_marker_seen = False
        self._host_trigger_prev_level = 0
        self._host_trigger_last_t = None
        # 仅在状态变化时配置导出按钮；DTC 下 EVENT 流每秒可达数千帧，
        # 避免逐帧调用 Tk。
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
        # 上位机侧共享滚动示波器时间窗口；改变它只改变可视区间，
        # 不清空原始与导出样本历史。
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

        # 波形下方紧邻横向排列的三个必需运行值。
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

        # 状态供采集代码与日志使用，本窗口不显示。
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
        # 重连或板卡复位会清除固件 VOFA 订阅而窗口仍打开。上位机 UDP 标志
        # 不能证明 MCU 仍在发送：直接检测数值行停滞并在 GUI 线程外重新开启流。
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
            values = snapshot[0]
            sample_time = snapshot[1]
            chop_async = snapshot[2] if len(snapshot) > 2 else 0
            topology = snapshot[3] if len(snapshot) > 3 else 0
            fresh = len(values) == 10 and max(0.0, time.monotonic() - sample_time) < 3.0
        if fresh:
            f_hz, ratio, mode_id, _waveform_id, _carrier_hz, _iu, _iv, _iw, _vbus, _temp_c = values
            self.frequency_var.set(f"{f_hz:.3f} Hz")
            self.strategy_var.set(app.describe_mode_id(int(round(mode_id)),
                                  _carrier_hz, f_hz, chop_async, topology)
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
        # 冻结的临时窗口与冻结时的宽度绑定，需重建。
        self._prelock_frozen = None
        self._prune_stream_trace()
        # 窗口长度是模型序列的一部分，窗口变化后重建模型缓冲。
        self._model_key = None
        self._refresh_square_model()
        self._set_status(f"显示时间窗已设为 {value} ms；采集和实时刷新不中断。")
        self.redraw()

    def _set_status(self, text):
        self.status_var.set(text)

    def close_window(self):
        self._stop_wave_stream(send_command=True)
        # 数值遥测与主窗口、转速模型及外部 VOFA+ 共享。关闭本示波器不得静音，
        # 否则三值条在重启前一直失效。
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
            # 加入共享流。若其他窗口（如磁链轨迹）已启动，本窗口只采用其时钟，
            # 不重启固件流也不依赖该窗口状态。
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
            # 握手前仍在途的帧属于上一次采集，丢弃后第一幅显示窗口即本次采集。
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
        # 离开共享流。仅最后一个消费者离开时才在链路上停止，
        # 关闭本窗口不会切断磁链轨迹窗口（反之亦然）。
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
        # 归一化 U-V 线电压，取值落在 [-1, +1]：EVENT 帧电平为 -1/0/+1，
        # 本地重建的方波还带浮空相的 ±0.5 平台，按浮点保存。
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

    def _note_stream_phase_marker(self, marker_time: float, start_level: float):
        marker_time = max(0.0, float(marker_time))
        level = 1 if start_level > 0 else (-1 if start_level < 0 else 0)
        self._stream_phase_markers.append((marker_time, level))

    def _process_stream_packet(self, packet):
        frame_type, seq, count, dropped, payload = packet
        if frame_type == WAVE_STREAM_TYPE_RESET:
            mode_code = payload[0]
            self._stream_mode_code = mode_code
            self.mode = {0: "NONE", 1: "EVENT", 2: "PWM", 3: "DTC-COMPACT"}.get(mode_code, "NONE")
            self._stream_seq = seq
            self._stream_dropped_reported = dropped
            # 关断复位是真实信号状态，不得保持旧轨迹。从 0 V 开始新的滚动视图，
            # 保留已导出记录。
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
            # 捕获环丢帧计数上升或序号跳变不构成清空采集的理由：高 EVENT 速率下
            # 每帧都可能丢沿，若清零重建时间轴、丢弃所有相位标记并强制重新搜索触发，
            # 画面会不断从 t=0 重启，把无关帧片段拼进 10 ms 窗口形成撕裂不均的脉冲串。
            # 因此保留时间轴与轨迹，仅记录一处不可重建间隙；电平变化仍原样追加，
            # 不跨间隙虚构跳变。
            self._stream_gap_pending = True
            if not self._gap_logged:
                # 每次采集提示一次：丢沿会使电平跨越缺失脉冲保持，波形形状不可信。
                # 缺少此提示时，饱和的 115200 链路看起来像上位机绘图故障。
                self._gap_logged = True
                try:
                    self.app.log(
                        f"[WARN] 波形链路丢帧（seq={seq}，dropped={dropped}）："
                        f"缺失的边沿会让波形形状失真，请降低开关频率或提高波特率。")
                except Exception:
                    pass

        if frame_type == WAVE_STREAM_TYPE_PWM:
            for index in range(count):
                # v2 布局：duty_u, duty_v, duty_w, period_lo, period_hi。
                # 三相占空比均为固件捕获的 TIM1 CCR 值；线电压示波器只需 U/V，W 保留在导出中。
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
                                   packed & 0x0F,
                                   bool(packed & 0x0010),
                                   self.event_tick_cycles / self.core_clock_hz))
            else:
                # 兼容 type-3 协议。固件以全分辨率 type-2 EVENT 字配 MCU 相位标记发送 DTC。
                events = [(ticks8, state, False, 8e-6)
                          for ticks8, state in _iter_dtc_compact_records(payload, count)]
            for delta_ticks, state, marker, seconds_per_tick in events:
                self._stream_abs_time += delta_ticks * seconds_per_tick
                event_abs = self._stream_abs_time
                # 单相 U-V 线电压：二值状态 bit0/bit1 为上管电平，相减即
                # 有符号线电压差；方波 120° 浮空状态由 state 映射得到
                # ±1/±0.5/0 五档（浮空相端电压取母线中点）。
                level = event_state_line_level(state)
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
        # 基波确实未知时保留保守下限，使最初几个周期仍能产生锚点。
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
        # 尚无实时与指令频率可用。保留一秒采集宽限，不使首个有效标记过期。
        return max(float(window_s), 1.0)

    def _prune_stream_trace(self):
        window_s = max(0.001, self.capture_window_ms / 1000.0)
        now = max(0.0, self._stream_now_rel)
        # 同时在触发点之前保留一个标记周期，使锚定相位标记的扫描仍能显示其前置样本。
        period_s = self._scope_marker_period(window_s)
        keep_from = max(0.0, now - window_s - 0.10 - period_s)
        # 冻结（停滞）的扫描是有意保持的，墙钟继续越过其样本而引脚电平未变。
        # 保留锚点之后全部样本，否则本应锁定显示时画面会侵蚀为空白网格。
        locked_start = self._trigger_view_start
        if locked_start is not None:
            self._prelock_frozen = None
            if now - locked_start <= window_s + period_s * 3.0 + 0.5:
                keep_from = min(keep_from, max(0.0, locked_start - 0.002))
        else:
            # 临时初始相位：首个显示窗口采集完整后快照，其余按常规裁剪。
            # 在此之前不丢弃任何样本，冻结画面由它构建。
            if (self._prelock_frozen is None and self._stream_trace and
                    self._stream_trace[-1][0] > window_s):
                self._prelock_frozen = [p for p in self._stream_trace
                                        if p[0] <= window_s + 1e-9]
            if self._prelock_frozen is None:
                keep_from = 0.0
        while len(self._stream_trace) > 2 and self._stream_trace[1][0] < keep_from:
            self._stream_trace.popleft()
        # 性能上限：绘制最多使用此数量的跳变，无上限轨迹同时消耗内存与重绘开销。
        if len(self._stream_trace) > TRACE_POINT_CAP:
            while len(self._stream_trace) > TRACE_POINT_CAP:
                self._stream_trace.popleft()
        marker_keep_s = max(2.0, window_s * 4.0)
        while (len(self._stream_phase_markers) > 2 and
               self._stream_phase_markers[1][0] < now - marker_keep_s):
            self._stream_phase_markers.popleft()

    def _live_now_rel(self):
        """Sweep position in CAPTURE time, never in host wall time."""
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
            # 数据变化即重绘，关断基线始终重绘（其扫描按墙钟推进）。
            if changed or self._stream_mode_code == 0:
                self.redraw()
        except Exception as exc:
            # 单帧异常不得中断 after() 链。
            self._set_status(f"波形刷新异常：{exc}")
        finally:
            if self.continuous:
                self._stream_redraw_after_id = self.after(WAVE_REDRAW_INTERVAL_MS,
                                                          self._poll_wave_stream)

    # 方波模型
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
        # 固件已在 MOD_SQUARE 下直接流送三相桥臂 EVENT 波形流
        # （uart_wave_stream.c / main.c 前台 50 us 采样服务），
        # 本机换向表重构（SquareWaveModel）不再启用：波形与磁链
        # 一律走实时流解码路径，避免本机模型与真实捕获不一致。
        return False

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
        chop_async = snapshot[2] if len(snapshot) > 2 else 0
        topology = snapshot[3] if len(snapshot) > 3 else 0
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
            # 异步斩波以遥测斩波频率为准，折算为每步等效脉冲数；
            # 同步斩波按每步脉冲数与基波频率得到斩波频率。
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
            # 与实时帧同一口径：一相 U-V 线电压，直接取边沿序列。
            # 窗口左端对齐 U-V 由非正变正的第一个上升沿（正半周起点）：
            # 180° 模式下与电周期起点重合；120° 同步整流时扇区 0 开头
            # 有一段 0 电平，取电周期起点会使屏幕首段不是正脉冲。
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
        # 未采集的示波器显示零基线，不显示占位文字。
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
        # 两级展示，图上不绘制状态文字：
        #   首个相位标记到达前，第一次采集冻结并保持首个脉冲在左边缘，作为不滚动、
        #   不漂移的临时初始相位；
        #   标记到达后扫描锁定到该标记并保持。采用整窗已采集的最新标记，使稳定流显示
        #   固定画面；尚无完整标记时使用最新标记，扫描向右填充。
        # 无更新触发时保持上一屏：不退回自由运行扫描，也不跳回旧标记。
        # DTC 真实滞环波形非周期（开关时刻随磁链误差移动），上位机由捕获的三相门极
        # 状态推导 U-V 上升过零作为触发。显示边沿始终为原始捕获数据，仅选择窗口锚点，
        # 波形本身不做平滑或重定时。
        markers = self._stream_phase_markers
        trigger_level = None
        if self.continuous and markers:
            # 保持扫描锁定，但允许每个新触发用最新真实边沿刷新画面。
            # 不传 max_age（真实边沿不会过期），禁止回退；缺少更新的触发则保持上一屏。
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
            # 尚未捕获过零点：冻结第一次采集，首个脉冲置于左边缘作为临时初始相位。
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

        # 两种展示使用同一批原始采集边沿，仅可视区间不同（冻结首窗与触发锚定扫描）。
        trace = (list(self._prelock_frozen)
                 if (not locked and self._prelock_frozen is not None)
                 else list(self._stream_trace))
        if not trace:
            trace = [(0.0, 0)]
        # 求显示左边缘的实际电平。扫描锁定且标记自身样本已被裁剪时，
        # 标记仍保存该周期起始电平，左边缘显示真实状态。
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

        # 仅绘制帧线，图上不叠加状态或提示文字。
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


# 归一化 alpha-beta 开关矢量轨迹窗口：EVENT 帧（DTC/开关角/方波）提供完整
# U/V/W 三位桥臂状态，PWM 帧提供三相捕获 TIM1 占空比。两路均经中心极 Clarke
# 变换并按有源矢量模长（2/3）归一化，只保留方向与相对驻留/占空比。
# 施加满有源矢量时归一化积分每 50 us 推进 0.02。不以 Wb 表示，
# 也不读取、假设或保留母线电压。
#
# 仅以质心居中确定积分常数（ψ -= mean(ψ)），不做进一步去趋势或直流消除：
# 稳态周期门极模式平均电压本就为零，参考实现的 v - mean(v) 仅抵消有限仿真数组的
# 数值直流。实时滚动窗口上做直线拟合会与轨道耦合，明显扭曲形状
# （实测 3 周期 SPWM 圆变为约 44% 椭圆）。轨道严格按重建结果绘制，
# 不做形状分类、顶点判定或参考圆。

# 与 Core/Src/dtc.c 共享无量纲磁链归一化：满量程有源矢量作用 50 us 推进 0.02
# 归一化单位，即 d(psi_norm)/dt = 单位电压矢量 / 2500 us，不使用 Vdc。
NORMALIZED_FLUX_TIMEBASE_US = 2500.0

# 磁链轨迹图固定 alpha-beta 坐标系，不随数据自适应：psi=0 始终在画布中心，
# 1 归一化单位始终对应相同像素数。真实直流漂移须表现为轨道偏离十字线，
# 不得通过居中或自动缩放掩盖。
FIXED_FLUX_RANGE = 2.0


# 方波 120° 浮空 EVENT 状态扩展：state 位 bit3 置位表示 bits0..2 为六步扇区码。
# 固件按下表扇区顺序编码（Core/Src/spwm.c 的 states[6][3]）：
#   0:U+V-W浮空 1:U+W-V浮空 2:V+W-U浮空 3:V+U-W浮空 4:W+U-V浮空 5:W+V-U浮空
# 浮空相端电压取母线中点（门极全关断），归一化端电压为 +0.5 / -0.5 / 0；
# 低三位采用与同扇区二值矢量同向的编码，兼容只解析三位状态的旧接收端。
SQUARE120_STATE_FLAG = 0x08
SQUARE120_ROLES = (
    (1, -1, 0),   # 0: U+ V- W浮空
    (1, 0, -1),   # 1: U+ W- V浮空
    (0, 1, -1),   # 2: V+ W- U浮空
    (-1, 1, 0),   # 3: V+ U- W浮空
    (-1, 0, 1),   # 4: W+ U- V浮空
    (0, -1, 1),   # 5: W+ V- U浮空
)
# 低三位二值矢量码 -> 扇区；7 为续流零矢量（bit3 置位的 0x0F）。
SQUARE120_SECTOR_BY_CODE = (7, 0, 2, 1, 4, 5, 3, 7)


def event_state_line_level(state):
    """EVENT 状态对应的归一化 U-V 线电压（方波浮空相带 ±0.5 平台）。"""
    if state & SQUARE120_STATE_FLAG:
        sector = SQUARE120_SECTOR_BY_CODE[state & 0x07]
        if sector >= 6:
            return 0.0
        role_u, role_v, _role_w = SQUARE120_ROLES[sector]
        return 0.5 * (role_u - role_v)
    s = state & 0x07
    return float((s & 1) - ((s >> 1) & 1))


def flux_voltage_vector(state):
    """Return a unit-magnitude alpha-beta active-vector direction.

    ``state`` bit0/1/2 = U/V/W upper-gate level. The centred-pole Clarke
    vector of an active two-level bridge state has magnitude 2/3; multiplying
    by 3/2 removes the unknown DC-link magnitude and leaves only direction.
    Both zero states return (0, 0).

    方波 120° 浮空编码（bit3 置位）按浮空相端电压为母线中点计算：
    导通相 ±0.5、浮空相 0，六步有源矢量模长 √3/2，续流码返回 (0, 0)。
    """
    if state & SQUARE120_STATE_FLAG:
        sector = SQUARE120_SECTOR_BY_CODE[state & 0x07]
        if sector >= 6:
            return 0.0, 0.0
        role_u, role_v, role_w = SQUARE120_ROLES[sector]
        va, vb, vc = 0.5 * role_u, 0.5 * role_v, 0.5 * role_w
    else:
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
        # 链路间断后设置。随后首个门极边沿跨越无法重建的丢失间隙，其 dt 含义不明；
        # 仅跳过该段积分，不清空整条轨迹。
        self._pending_gap = False
        self._traj = deque()               # (t_s, alpha_norm, beta_norm)
        self._data_seen = False
        self._last_packet_wall = time.monotonic()
        self._redraw_after_id = None
        # 帧由串口读线程送达，在该线程持锁就地积分，不入队给 GUI，
        # 使磁链积分独立于 Canvas 重绘速度；GUI 卡顿不会造成帧丢失与积分时间缺口。
        self._flux_lock = threading.RLock()
        self._accept_frames = False
        # 最近一次 PWM 矢量与周期，用于补积分固件漏掉的区间。
        self._last_pwm_vec = None
        self._last_pwm_dt_us = 0.0
        self._pwm_gap_records = 0
        # 读线程产生的状态文字，由 GUI 循环应用。
        self._pending_status = None
        self._stream_sink = self.enqueue_wave_stream_packet
        self._flux_window_ms = 1000
        # 自动居中视图状态（原始行为）。轨道 pinned 到自身（时间加权、低通平滑）质心，
        # 使滚动窗口裁剪旧样本与真实直流漂移时轨迹保持居中；
        # 真实重建原点（psi = 0）单独标记，恒定直流偏置仍可见。
        self._auto_center = True
        self._view_cx = 0.0
        self._view_cy = 0.0
        self._view_scale = 1.0
        self._view_init = False
        self._scale_init = False
        # EVENT 时基，镜像自固件 STREAM,START 应答，使归一化积分时间与滚动时间窗准确。
        # 默认按常见情形 core_clock_hz == event_tick_cycles·1e6（1 拍 = 1 us）。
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

    # 采集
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

        # 帧由串口读线程送达并在该线程积分（见 enqueue_wave_stream_packet），
        # 渲染留在 GUI 线程。
        self._accept_frames = True
        self.app.add_wave_stream_subscriber(self._stream_sink)

        # window_ms：本地显示窗口（默认 1000 ms）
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
        # 退订前先停止接收帧，防止读线程中已在途的帧追加到用户刚停止的轨道。
        self._accept_frames = False
        if self._redraw_after_id is not None:
            try:
                self.after_cancel(self._redraw_after_id)
            except tk.TclError:
                pass
            self._redraw_after_id = None
        # 离开共享流。仅最后一个消费者在链路上停止，关闭本窗口不影响线电压示波器，
        # 关闭该示波器也不会使本窗口断流。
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
        # 读线程可能正在积分，持锁以防轨道被清到一半。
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

    # 流处理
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
                # GUI 可能卡顿（模态对话框、拖动窗口），在此约束内存。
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
            # 模式切换沿用同一归一化矢量积分轨道，不清空累积样本。
            # 帧序号连续但数据源改变：切换后首段视为间隙并清除旧门极沿状态；
            # 时间轴跨接缝保持单调。
            if mode_code != self._mode_code:
                self._pending_gap = True
                self._prev_edge_state = None
                self._prev_edge_t = None
            if mode_code == 0:
                # 读线程：此处绝不写 Tk 变量，状态文字由 GUI 循环下一拍应用。
                self._pending_status = "当前无开关输出；等待启动调制输出。"
            self._mode_code = mode_code
            return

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
            # 捕获环可能溢出（115200 链路慢于载波记录速率）。每丢一条记录都对应一段
            # 积分须推进的时间，否则轨道蠕动变形。固件上报丢帧数，用最近已知矢量以零阶
            # 保持补积分该段。仅前向增量可用：重启流会把计数清零，不应被当作 65535 条间隙。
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
            state = packed & 0x0F
            # 用 CAPTURE,STREAM,START 上报的固件时基（core_clock_hz, event_tick_cycles）
            # 将 EVENT 拍换算为微秒。
            seconds = delta_ticks * self._event_tick_cycles / self._core_clock_hz
            dt_us = seconds * 1_000_000.0
            self._abs_time += seconds
            t = self._abs_time
            if self._pending_gap:
                # 链路间断后首个边沿：其 dt 跨越无法重建的丢失间隙，跳过该段积分；
                # 仍推进边沿跟踪器使下个边沿正常。
                self._pending_gap = False
                self._prev_edge_t = t
                self._prev_edge_state = state
                continue
            if self._prev_edge_state is not None and dt_us > 0:
                # 两个真实门极边沿之间的区间应用前一三相状态，按归一化单位积分其 alpha-beta
                # 方向：Δψn = uαβ · dt / 2500 us。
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
                # 链路间断后首个边沿：跳过跨越丢失间隙的那一段歧义积分，随后恢复正常。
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
        # 本帧之前固件丢弃的记录数：用最近已知矢量按对应载波周期数推进积分。
        # 缺少此步时丢失的时间直接消失，即使每个样本积分正确，轨道仍会收缩变形。
        if missing > 0 and self._last_pwm_vec is not None and self._last_pwm_dt_us > 0.0:
            gap_us = missing * self._last_pwm_dt_us
            self._abs_time += gap_us * 1e-6
            self._flux_alpha += self._last_pwm_vec[0] * gap_us / NORMALIZED_FLUX_TIMEBASE_US
            self._flux_beta += self._last_pwm_vec[1] * gap_us / NORMALIZED_FLUX_TIMEBASE_US
            self._pwm_gap_records += missing
            self._traj.append((self._abs_time, self._flux_alpha, self._flux_beta))
        for index in range(count):
            # v2 布局：duty_u, duty_v, duty_w, period_lo, period_hi。
            # 三相占空比均为固件捕获的 TIM1 CCR 值。
            base = index * 5
            duty_u = payload[base]
            duty_v = payload[base + 1]
            duty_w = payload[base + 2]
            period_word = payload[base + 3] | (payload[base + 4] << 8)
            period_us = max(1, period_word & 0x7FFF)
            dt_us = period_us
            # 使用单一共享时间轴 _abs_time，使 PWM 与 EVENT/DTC 切换时不产生非单调时间轴。
            self._abs_time += dt_us * 1e-6
            t = self._abs_time
            # 与 EVENT 模式相同的归一化中心极矢量按载波平均。使用全部三相捕获占空比，
            # W 不由 U/V 推算；积分与 Vdc 无关。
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
        # 磁链积分在串口读线程完成（见 enqueue_wave_stream_packet），不在此处：
        # 轨道不得依赖重绘循环。GUI 线程仅应用后台产生的状态文字并绘制 Canvas。
        pending = self._pending_status
        if pending is not None:
            self._pending_status = None
            self._set_status(pending)
        if self._owns_stream and self.continuous and self._data_seen:
            # 不主动 STOP+START 重建流：解码器能处理 seq 缺口（_pending_gap），
            # 链路恢复后数据自然续传；此处仅标记“暂歇”，不发包。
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


    # 绘制
    def redraw(self):
        canvas = self.canvas
        canvas.delete("all")
        w = max(420, canvas.winfo_width())
        h = max(320, canvas.winfo_height())
        cx, cy = w / 2.0, h / 2.0
        margin = 30.0
        # 在积分锁下取快照：读线程持续向轨道追加样本而本线程绘制。限制喂给后续 O(n)
        # 遍历的点数——Canvas 每像素至多分辨约一个点，每 30 ms 将 10 万点送入质心、
        # 最大半径与平移遍历会饿死 Tk 事件循环。均匀二次采样并保留最新点精确。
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

        # 以轨道自身（低通平滑）质心居中并平滑缩放，使滑动窗口裁剪旧样本时画面不跳动；
        # 真实重建原点（psi = 0）单独标记，恒定直流偏置仍可见。
        pts = points
        n = len(pts)
        # EVENT/PWM 记录时间间隔不均（一条门极边沿或一个载波周期产生一条样本）。
        # 按点数平均会过高加权短间隔，使绘制轨道偏离中心。采用重建磁链的时间加权质心：
        # 这是物理上有意义的积分常数，且只作刚体平移，不扭曲形状。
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
        # 真实重建原点（psi = 0）：因恒定直流偏置而偏离中心。
        ox = cx - self._view_cx * scale
        oy = cy + self._view_cy * scale
        canvas.create_line(ox - 4, oy, ox + 4, oy, fill="#9aa3af", width=1)
        canvas.create_line(ox, oy - 4, ox, oy + 4, fill="#9aa3af", width=1)
        canvas.create_text(ox + 5, oy - 5, text="ψ=0", anchor="nw", fill="#9aa3af", font=("TkDefaultFont", 8))

        # 保留所有拐角，剔除直线段与重复绕行样本；轨道本身不变，仅约束 Tk 调用规模。
        poly = flux_decimate_polyline(centred, to_px, min_px=1.2)
        if len(poly) >= 4:
            canvas.create_line(*poly, fill="#1d4ed8", width=1.2,
                               capstyle=tk.ROUND, joinstyle=tk.ROUND)

        # 当前磁链点（已居中）
        ca, cb = centred[-1][1], centred[-1][2]
        px, py = to_px(ca, cb)
        canvas.create_oval(px - 3, py - 3, px + 3, py + 3, outline="", fill="#b42318")

        # 仅显示中性信息，刻意不给出形状判定、顶点数或参考圆。
        if self._mode_code == 2:
            source = "PWM 三相实测占空比 U/V/W（未反推）"
        else:
            source = "门极边沿 EVENT 三相完整状态"
        mode_label = {0: "无输出", 1: "EVENT（门极）", 2: "PWM（占空比）"}.get(self._mode_code, "?")
        ratio_note = ""
        snapshot = getattr(self.app, "_latest_telemetry", None)
        if snapshot is not None:
            values = snapshot[0]
            stamp = snapshot[1]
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

    # 导出
    def export_csv(self):
        # 取快照，使对话框期间读线程仍可继续积分。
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


