#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Three-phase current + DC-bus voltage scope window.

Data path
---------
Everything this window plots already arrives in the periodic numeric telemetry
row emitted by ``Core/Src/main.c:UART_QueueTelemetry``::

    f_Hz, m, mode, waveform, carrier, Iu, Iv, Iw, Vbus, N

``Iu/Iv/Iw`` are the ADC1 *injected* group, triggered by TIM1_CC4 at the
centre-aligned carrier peak (see ``Core/Inc/adc_measurement.h``), so these are
genuine synchronously sampled low-side shunt currents converted to amperes --
not duty cycles reconstructed on the host. ``Vbus`` is the DC-link divider.

Bandwidth, stated honestly
--------------------------
This is a telemetry-rate scope: one point per VOFA interval (1..1000 ms,
default 1 ms), so it resolves the fundamental and load/torque transients, but
not the per-carrier ripple. The binary switch stream behind ``WaveformWindow``
remains the tool for switching detail. Firmware throttles numeric telemetry to
5 Hz while that stream owns the link (``UART_STREAM_TELEMETRY_INTERVAL_MS``),
so the two windows cannot both run at full rate: this one asks the operator and
stops the switch stream before starting.

Drawing follows the same conventions as ``WaveformWindow``: plain Tk Canvas,
rolling time window, no third-party plotting dependency.
"""
from __future__ import annotations

import csv
import math
import time
import tkinter as tk
from collections import deque
from tkinter import ttk, filedialog, messagebox

# Telemetry row layout produced by _handle_received_line in upper_computer.py.
TELEMETRY_FIELD_COUNT = 10
FIELD_TIMELESS = None
FIELD_FREQ = 0
FIELD_RATIO = 1
FIELD_MODE = 2
FIELD_IU = 5
FIELD_IV = 6
FIELD_IW = 7
FIELD_VBUS = 8

# index into the telemetry row, canvas title, unit, trace colour, autoscale rule
LANE_SPECS = (
    (FIELD_IU, "U 相电流 Iu", "A", "#c2410c", "symmetric"),
    (FIELD_IV, "V 相电流 Iv", "A", "#15803d", "symmetric"),
    (FIELD_IW, "W 相电流 Iw", "A", "#1d4ed8", "symmetric"),
    (FIELD_VBUS, "母线电压 Vdc", "V", "#7c3aed", "zero_based"),
)

DEFAULT_WINDOW_MS = 2000
DEFAULT_TELEMETRY_MS = 1
DEFAULT_CURRENT_RANGE_A = 5.0
DEFAULT_BUS_RANGE_V = 50.0
WINDOW_MS_MIN, WINDOW_MS_MAX = 100, 20000
TELEMETRY_MS_MIN, TELEMETRY_MS_MAX = 1, 1000
# Extra samples kept beyond the visible span so changing the window does not
# force a refill, and so the trace entering from the left stays continuous.
KEEP_MARGIN_S = 1.0
# Hysteresis for autoranging: grow at once, shrink only when the signal has
# dropped well below the current range, and never toggle faster than this.
RANGE_HYSTERESIS = 0.5
RANGE_MIN_DWELL_S = 0.4


def _ladder(value: float) -> float:
    """Round up to the next 1/2/5 x 10^n step so the axis labels stay stable."""
    if not math.isfinite(value) or value <= 0.0:
        return 1.0
    exponent = math.floor(math.log10(value))
    for mantissa in (1.0, 2.0, 5.0):
        candidate = mantissa * (10.0 ** exponent)
        if candidate >= value:
            return candidate
    return 10.0 * (10.0 ** exponent)


class CurrentWaveformWindow(tk.Toplevel):
    """Rolling four-lane scope: Iu / Iv / Iw above, DC bus below."""

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("三相电流与母线电压")
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        self.geometry(f"{min(1000, max(680, screen_w - 80))}x{min(760, max(480, screen_h - 140))}")
        self.minsize(560, 420)

        self.acquiring = False
        self.telemetry_owned = False
        self.binary_current_owned = False
        self.applied_telemetry_ms = DEFAULT_TELEMETRY_MS
        # 默认走高速二进制电流流（type 4），由 ADC JEOC ISR 全速产生；关闭时
        # 回退到旧的 ASCII 遥测（VOFA）通道以兼容老固件。
        self.use_binary_current = bool(self.app._ui_settings.get(
            "current_use_binary_stream", True))
        # 串口代次：掉线重连后主程序会递增 _wire_rx_generation。此窗口必须在
        # 代次变化时重新申请 VOFA 遥测流，否则 telemetry_owned 仍为 True，
        # 新链路不会收到数值遥测，界面就一直停在断线前的最后一段数据。
        self._link_generation = None
        self._waiting_for_link = False
        self._wait_after_id = None

        try:
            window_ms = int(round(float(self.app._ui_settings.get("current_window_ms",
                                                                   DEFAULT_WINDOW_MS))))
        except (AttributeError, TypeError, ValueError, tk.TclError):
            window_ms = DEFAULT_WINDOW_MS
        self.window_ms = max(WINDOW_MS_MIN, min(WINDOW_MS_MAX, window_ms))
        try:
            telemetry_ms = int(round(float(self.app._ui_settings.get("current_telemetry_ms",
                                                                     DEFAULT_TELEMETRY_MS))))
        except (AttributeError, TypeError, ValueError, tk.TclError):
            telemetry_ms = DEFAULT_TELEMETRY_MS
        try:
            auto_range = bool(self.app._ui_settings.get("current_auto_range", True))
        except (AttributeError, TypeError, ValueError):
            auto_range = True
        try:
            current_range = abs(float(self.app._ui_settings.get("current_range_a",
                                                                DEFAULT_CURRENT_RANGE_A)))
        except (AttributeError, TypeError, ValueError):
            current_range = DEFAULT_CURRENT_RANGE_A
        try:
            bus_range = abs(float(self.app._ui_settings.get("bus_range_v",
                                                            DEFAULT_BUS_RANGE_V)))
        except (AttributeError, TypeError, ValueError):
            bus_range = DEFAULT_BUS_RANGE_V
        self.current_range_a = current_range if current_range > 0 else DEFAULT_CURRENT_RANGE_A
        self.bus_range_v = bus_range if bus_range > 0 else DEFAULT_BUS_RANGE_V

        self.samples = deque()          # (host_monotonic_s, iu, iv, iw, vbus)
        self.lane_ranges = [1.0] * len(LANE_SPECS)
        self.lane_range_wall = [0.0] * len(LANE_SPECS)
        self.rate_bucket_start = time.monotonic()
        self.rate_bucket_count = 0
        self.sample_rate_hz = 0.0
        self.last_sample_wall = 0.0
        self.data_seen = False
        self._redraw_after_id = None

        content = ttk.Frame(self, padding=8)
        content.pack(fill="both", expand=True)
        content.columnconfigure(0, weight=1)
        content.rowconfigure(1, weight=1)

        toolbar = ttk.Frame(content)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        self.acquire_button = ttk.Button(toolbar, text="等待串口连接…", command=self.toggle_acquire)
        self.acquire_button.pack(side="left", padx=(0, 6))
        self.export_button = ttk.Button(toolbar, text="导出 CSV", command=self.export_csv)
        self.export_button.pack(side="left", padx=(0, 10))
        self.binary_var = tk.BooleanVar(value=self.use_binary_current)
        ttk.Checkbutton(toolbar, text="高速电流流", variable=self.binary_var,
                        command=self._binary_mode_changed).pack(side="left", padx=(0, 8))

        ttk.Label(toolbar, text="遥测周期 ms").pack(side="left", padx=(4, 2))
        self.telemetry_ms_var = tk.StringVar(value=str(max(TELEMETRY_MS_MIN,
                                                           min(TELEMETRY_MS_MAX, telemetry_ms))))
        telemetry_spin = ttk.Spinbox(toolbar, from_=TELEMETRY_MS_MIN, to=TELEMETRY_MS_MAX,
                                     width=5, textvariable=self.telemetry_ms_var)
        telemetry_spin.pack(side="left", padx=(0, 2))
        telemetry_spin.bind("<Return>", self._telemetry_ms_changed)
        telemetry_spin.bind("<FocusOut>", self._telemetry_ms_changed)
        ttk.Button(toolbar, text="应用", command=self._telemetry_ms_changed).pack(side="left", padx=(0, 10))

        ttk.Label(toolbar, text="显示窗口 ms").pack(side="left", padx=(4, 2))
        self.window_ms_var = tk.StringVar(value=str(self.window_ms))
        window_spin = ttk.Spinbox(toolbar, from_=WINDOW_MS_MIN, to=WINDOW_MS_MAX, increment=100,
                                  width=7, textvariable=self.window_ms_var)
        window_spin.pack(side="left", padx=(0, 2))
        window_spin.bind("<Return>", self._window_ms_changed)
        window_spin.bind("<FocusOut>", self._window_ms_changed)
        ttk.Button(toolbar, text="应用", command=self._window_ms_changed).pack(side="left", padx=(0, 10))

        self.auto_range_var = tk.BooleanVar(value=auto_range)
        ttk.Checkbutton(toolbar, text="自动量程", variable=self.auto_range_var,
                        command=self._auto_range_toggled).pack(side="left", padx=(4, 0))
        ttk.Label(toolbar, text="电流 ±A").pack(side="left", padx=(10, 2))
        self.current_range_var = tk.StringVar(value=f"{self.current_range_a:g}")
        self.current_range_spin = ttk.Spinbox(
            toolbar, from_=0.01, to=1000, increment=0.5, width=6,
            textvariable=self.current_range_var)
        self.current_range_spin.pack(side="left", padx=(0, 2))
        self.current_range_spin.bind("<Return>", self._manual_range_changed)
        self.current_range_spin.bind("<FocusOut>", self._manual_range_changed)
        ttk.Label(toolbar, text="母线 0..V").pack(side="left", padx=(8, 2))
        self.bus_range_var = tk.StringVar(value=f"{self.bus_range_v:g}")
        self.bus_range_spin = ttk.Spinbox(
            toolbar, from_=0.01, to=2000, increment=5, width=6,
            textvariable=self.bus_range_var)
        self.bus_range_spin.pack(side="left", padx=(0, 2))
        self.bus_range_spin.bind("<Return>", self._manual_range_changed)
        self.bus_range_spin.bind("<FocusOut>", self._manual_range_changed)
        self._sync_range_spin_state()

        self.canvas = tk.Canvas(content, background="white", highlightthickness=1,
                                highlightbackground="#b9c2ca")
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=1, pady=(0, 4))
        self.canvas.bind("<Configure>", lambda _e: self.redraw())

        self.status_var = tk.StringVar(value="尚未采集。请先连接串口并启动变频器输出。")
        status_bar = ttk.Frame(content)
        status_bar.grid(row=2, column=0, sticky="ew")
        status_bar.columnconfigure(0, weight=1)
        ttk.Label(status_bar, textvariable=self.status_var, foreground="#475569").grid(
            row=0, column=0, sticky="w")
        self.rate_var = tk.StringVar(value="采样率 -- Hz")
        ttk.Label(status_bar, textvariable=self.rate_var, foreground="#475569").grid(
            row=0, column=1, sticky="e")

        self.protocol("WM_DELETE_WINDOW", self.close_window)
        self.after(120, self._auto_start_acquisition)

    # ------------------------------------------------------------------
    # Acquisition control
    # ------------------------------------------------------------------
    def _auto_start_acquisition(self):
        """Start once a port is open, without a modal error dialog."""
        self._wait_after_id = None
        if not self.winfo_exists() or self.acquiring:
            return
        serial_port = getattr(self.app, "ser", None)
        if serial_port is None or not getattr(serial_port, "is_open", False):
            try:
                self.acquire_button.configure(text="等待串口连接…", state="normal")
            except tk.TclError:
                return
            self._set_status("等待串口连接；连接后将自动开始实时采集。")
            self._waiting_for_link = True
            self._wait_after_id = self.after(500, self._auto_start_acquisition)
            return
        self._waiting_for_link = False
        self.start_acquire()

    def toggle_acquire(self):
        if self.acquiring:
            self.stop_acquire(send_stop=True)
        else:
            self.start_acquire()

    def _conflicting_switch_stream(self):
        """Return the live line-voltage window when its binary stream is active.

        Firmware drops numeric telemetry to 5 Hz while that stream owns USART2,
        which would leave this scope with a flat trace and no explanation.
        """
        window = getattr(self.app, "waveform_window", None)
        if window is None or not window.winfo_exists():
            return None
        if not getattr(window, "continuous", False):
            return None
        return window

    def _ensure_telemetry_stream(self):
        """VOFA,<0|1>[,<ms>] is the same command the line-voltage window uses.

        The firmware query and any re-arm now run on a worker with a
        non-blocking transaction lock. The old two send_one calls could hold
        Tk for >2 s whenever the binary waveform stream saturated USART2.
        """
        interval = max(TELEMETRY_MS_MIN,
                       min(TELEMETRY_MS_MAX, int(self.applied_telemetry_ms)))
        self.app.refresh_telemetry_subscription(
            reason="三相电流窗口", force=True, interval=interval)
        self.applied_telemetry_ms = interval
        self.telemetry_owned = True

    def _binary_mode_changed(self):
        """Persist the high-rate toggle. Taking effect requires a restart of
        acquisition so the stream can be requested/released cleanly."""
        self.use_binary_current = bool(self.binary_var.get())
        self.app._ui_settings["current_use_binary_stream"] = self.use_binary_current
        self._persist_settings()
        if self.acquiring:
            self._set_status("采集模式已切换；暂停后重新开始采集以生效。")
        else:
            mode = "高速二进制电流流" if self.use_binary_current else "VOFA 遥测"
            self._set_status(f"电流数据源已设为：{mode}（开始采集时生效）。")

    def _ensure_binary_current_stream(self):
        """Additively request the type-4 current stream. VOFA telemetry stays on.
        Falls back silently to the VOFA path if the firmware or the link refuses
        (older firmware, or a PWM/phase stream currently owning the capture)."""
        self.binary_current_owned = False
        self.app._current_stream_active = False
        try:
            response = self.app.send_one("CURRENT,STREAM,1", timeout=1.2)
        except Exception as exc:
            self.app.log(f"[INFO] 高速电流流不可用，继续使用 VOFA 遥测：{exc}")
            return
        if response.startswith("OK,CURRENT,STREAM,START"):
            self.binary_current_owned = True
            self.app._current_stream_active = True
            with self.app._wire_rx_lock:
                self.app._current_stream.clear()
            self.app.log("[INFO] 高速二进制电流流已开启（VOFA 遥测与 UDP 转发保持开启）。")
        else:
            self.app.log(
                f"[INFO] 固件未提供高速电流流（{response or '无应答'}），继续使用 VOFA 遥测。")

    def start_acquire(self):
        if self.acquiring:
            return
        if not self.app._require_serial():
            return
        conflict = self._conflicting_switch_stream()
        if conflict is not None:
            if not messagebox.askyesno(
                    "需要与线电压波形窗口互斥",
                    "固件在二进制线电压流占用串口时会把数值遥测节流到 5 Hz，\n"
                    "此时三相电流窗只能收到每秒 5 个点，无法成波形。\n\n"
                    "是否停止线电压实时波形流并开始电流采集？\n"
                    "（之后重新点击线电压窗口的“开始实时波形流”即可恢复）",
                    parent=self):
                self._set_status("已取消：请先停止线电压实时波形流，或稍后再试。")
                self.acquire_button.configure(text="开始实时采集", state="normal")
                return
            try:
                conflict._stop_wave_stream(send_command=True)
                self.app.log("[INFO] 已停止线电压二进制流，让位给三相电流/母线电压实时采集。")
            except Exception as exc:
                self.app.log(f"[WARN] 停止线电压二进制流失败：{exc}")
        self.use_binary_current = bool(self.binary_var.get())
        try:
            # VOFA numeric telemetry is ALWAYS requested and left intact: the
            # main numeric panels, the external VOFA+ monitor and UDP forwarding
            # all depend on it. The binary current stream is an additive high-rate
            # source for THIS scope only, never a replacement for VOFA.
            self._ensure_telemetry_stream()
            if self.use_binary_current:
                self._ensure_binary_current_stream()
            self._reset_view()
            self.app._telemetry_stream_active = True
            self.acquiring = True
            self.acquire_button.configure(text="暂停实时采集", state="normal")
            if self.binary_current_owned:
                self._set_status(
                    "高速模式：电流来自二进制电流流（ADC 全速同步采样）；"
                    "VOFA 数值遥测与 UDP 转发保持开启。")
            else:
                self._set_status(
                    f"正在以 {self.applied_telemetry_ms} ms 遥测周期实时采集；"
                    f"数据来自 ADC 注入组在载波峰值的同步采样。")
            self._link_generation = getattr(self.app, "_wire_rx_generation", None)
            self._drain_into_buffer()
            self.redraw()
            self._schedule_poll()
        except Exception as exc:
            self.acquiring = False
            self.acquire_button.configure(text="开始实时采集", state="normal")
            self.app.log(f"[WARN] 启动三相电流实时采集失败：{exc}")
            self._set_status(f"无法启动实时采集：{exc}")

    def stop_acquire(self, *, send_stop: bool):
        was_acquiring = self.acquiring
        self.acquiring = False
        if self._redraw_after_id is not None:
            try:
                self.after_cancel(self._redraw_after_id)
            except tk.TclError:
                pass
            self._redraw_after_id = None
        self.app._telemetry_stream_active = False
        if self.binary_current_owned:
            self.binary_current_owned = False
            self.app._current_stream_active = False
        if send_stop and was_acquiring:
            serial_port = getattr(self.app, "ser", None)
            if serial_port is not None and getattr(serial_port, "is_open", False):
                # Release only the additive high-rate current stream. Numeric
                # VOFA telemetry is shared with the line-voltage scope, the main
                # window and any external monitor, so stopping this window must
                # not mute it (that left every numeric panel dead until restart).
                if self.use_binary_current:
                    try:
                        self.app.send_one("CURRENT,STREAM,0", timeout=0.6, log_io=False)
                    except Exception as exc:
                        self.app.log(f"[WARN] 停止高速电流流失败：{exc}")
            self.app.log("[INFO] 三相电流实时采集已停止；已缓冲数据保留可导出。")
            self._set_status("实时采集已停止；仍显示最后一段数据，可导出 CSV。")
        try:
            self.acquire_button.configure(text="开始实时采集", state="normal")
        except tk.TclError:
            pass

    def _reset_view(self):
        self.samples.clear()
        self.data_seen = False
        self.rate_bucket_start = time.monotonic()
        self.rate_bucket_count = 0
        self.sample_rate_hz = 0.0

    def _telemetry_ms_changed(self, _event=None):
        try:
            value = int(round(float(self.telemetry_ms_var.get())))
        except (ValueError, tk.TclError):
            return
        value = max(TELEMETRY_MS_MIN, min(TELEMETRY_MS_MAX, value))
        self.telemetry_ms_var.set(str(value))
        self.app._ui_settings["current_telemetry_ms"] = value
        self._persist_settings()
        if not self.acquiring:
            self._set_status(f"遥测周期已设为 {value} ms；将在开始采集时下发。")
            return
        self.applied_telemetry_ms = value
        try:
            response = self.app.send_one(f"VOFA,1,{value}", timeout=1.5)
            if response.startswith("ERR,VOFA"):
                response = self.app.send_one("VOFA,1", timeout=1.5)
            if not response.startswith("OK,VOFA,"):
                raise RuntimeError(response or self.app._no_response_hint("VOFA,1"))
            self._set_status(f"遥测周期已改为 {value} ms。")
            self.app.log(f"[INFO] 三相电流窗遥测周期已设为 {value} ms。")
        except Exception as exc:
            self.app.log(f"[WARN] 遥测周期设置失败：{exc}")
            self._set_status(f"遥测周期设置失败：{exc}")

    def _window_ms_changed(self, _event=None):
        try:
            value = int(round(float(self.window_ms_var.get())))
        except (ValueError, tk.TclError):
            return
        value = max(WINDOW_MS_MIN, min(WINDOW_MS_MAX, value))
        self.window_ms = value
        self.window_ms_var.set(str(value))
        self.app._ui_settings["current_window_ms"] = value
        self._persist_settings()
        self._prune_samples()
        self.redraw()

    def _sync_range_spin_state(self):
        state = "disabled" if self.auto_range_var.get() else "normal"
        try:
            self.current_range_spin.configure(state=state)
            self.bus_range_spin.configure(state=state)
        except tk.TclError:
            pass

    def _manual_range_changed(self, _event=None):
        try:
            self.current_range_a = max(0.01, abs(float(self.current_range_var.get())))
        except (ValueError, tk.TclError):
            pass
        try:
            self.bus_range_v = max(0.01, abs(float(self.bus_range_var.get())))
        except (ValueError, tk.TclError):
            pass
        self.current_range_var.set(f"{self.current_range_a:g}")
        self.bus_range_var.set(f"{self.bus_range_v:g}")
        self.app._ui_settings["current_range_a"] = self.current_range_a
        self.app._ui_settings["bus_range_v"] = self.bus_range_v
        self._persist_settings()
        self._apply_manual_ranges()
        self.redraw()

    def _apply_manual_ranges(self):
        for lane_index, spec in enumerate(LANE_SPECS):
            self.lane_ranges[lane_index] = (self.bus_range_v if spec[4] == "zero_based"
                                            else self.current_range_a)

    def _auto_range_toggled(self):
        auto = bool(self.auto_range_var.get())
        self.app._ui_settings["current_auto_range"] = auto
        self._persist_settings()
        self._sync_range_spin_state()
        if not auto:
            self._apply_manual_ranges()
        self.redraw()

    def _persist_settings(self):
        try:
            self.app._save_ui_settings()
        except Exception:
            pass

    def _set_status(self, text):
        try:
            self.status_var.set(text)
        except tk.TclError:
            pass

    # ------------------------------------------------------------------
    # Sampling
    # ------------------------------------------------------------------
    def _discard_telemetry_rows(self):
        """Keep the shared ASCII telemetry deque from growing while this scope
        plots the binary stream. The rows are consumed, not disabled: VOFA, the
        numeric main panel and UDP forwarding still receive their frames on the
        wire; this only drops this window's local mirror copies."""
        stream = getattr(self.app, "_telemetry_stream", None)
        if stream is None:
            return
        while True:
            try:
                stream.popleft()
            except IndexError:
                break

    def _drain_binary_current(self):
        """Append every binary current record queued by the serial thread.
        Tuples are (host_time_s, iu_A, iv_A, iw_A, vbus_V, seq)."""
        stream = getattr(self.app, "_current_stream", None)
        if stream is None:
            return
        while True:
            try:
                sample = stream.popleft()
            except IndexError:
                break
            if len(sample) < 5:
                continue
            try:
                point = (float(sample[0]), float(sample[1]), float(sample[2]),
                         float(sample[3]), float(sample[4]))
            except (TypeError, ValueError):
                continue
            if not all(math.isfinite(value) for value in point[1:]):
                continue
            self.samples.append(point)
            self.rate_bucket_count += 1
            self.data_seen = True
        if self.samples:
            self.last_sample_wall = self.samples[-1][0]
        now = time.monotonic()
        elapsed = now - self.rate_bucket_start
        if elapsed >= 1.0:
            self.sample_rate_hz = self.rate_bucket_count / elapsed
            self.rate_bucket_start = now
            self.rate_bucket_count = 0
        self._prune_samples()

    def _drain_into_buffer(self):
        """Move every row the reader thread queued since the last UI pass.

        The serial reader runs on its own thread and refreshes
        ``app._latest_telemetry`` far faster than Tk repaints, so polling that
        snapshot would alias badly: at a 1 ms telemetry rate only every 16th row
        would survive. The queue keeps all of them.
        """
        # When the additive binary current stream is active it is the single
        # source for this scope; the ASCII telemetry mirror is still drained
        # (so it never backs up for the main panels / VOFA / UDP) but its samples
        # are deliberately not plotted here, to avoid interleaving two rates.
        binary_active = bool(getattr(self.app, "_current_stream_active", False))
        if binary_active:
            self._drain_binary_current()
            self._discard_telemetry_rows()
            return
        stream = getattr(self.app, "_telemetry_stream", None)
        if stream is None:
            return
        while True:
            try:
                values, stamp = stream.popleft()
            except IndexError:
                break
            if len(values) != TELEMETRY_FIELD_COUNT:
                continue
            try:
                sample = (float(stamp), float(values[FIELD_IU]), float(values[FIELD_IV]),
                          float(values[FIELD_IW]), float(values[FIELD_VBUS]))
            except (TypeError, ValueError):
                continue
            if not all(math.isfinite(value) for value in sample[1:]):
                continue
            self.samples.append(sample)
            self.rate_bucket_count += 1
            self.data_seen = True
        if self.samples:
            self.last_sample_wall = self.samples[-1][0]
        now = time.monotonic()
        elapsed = now - self.rate_bucket_start
        if elapsed >= 1.0:
            self.sample_rate_hz = self.rate_bucket_count / elapsed
            self.rate_bucket_start = now
            self.rate_bucket_count = 0
        self._prune_samples()

    def _prune_samples(self):
        keep_s = self.window_ms / 1000.0 + KEEP_MARGIN_S
        if not self.samples:
            return
        cutoff = self.samples[-1][0] - keep_s
        while len(self.samples) > 2 and self.samples[1][0] < cutoff:
            self.samples.popleft()

    def _schedule_poll(self):
        delay_ms = 20 if self.applied_telemetry_ms <= 2 else 40
        self._redraw_after_id = self.after(delay_ms, self._poll)

    def _poll(self):
        self._redraw_after_id = None
        if not self.winfo_exists():
            return
        try:
            if self.acquiring:
                serial_port = getattr(self.app, "ser", None)
                generation = getattr(self.app, "_wire_rx_generation", None)
                link_open = serial_port is not None and getattr(serial_port, "is_open", False)
                if not link_open or generation != self._link_generation:
                    # 新链路没有继承旧的 VOFA 订阅：释放所有权，等待自动重连后重新申请。
                    self.acquiring = False
                    self.telemetry_owned = False
                    self.binary_current_owned = False
                    self.app._current_stream_active = False
                    self.app._telemetry_stream_active = False
                    self._set_status("串口连接已变化；等待链路恢复后自动重新开始采集。")
                    try:
                        self.acquire_button.configure(text="等待串口连接…", state="normal")
                    except tk.TclError:
                        return
                    if not self._waiting_for_link:
                        self._waiting_for_link = True
                        self._wait_after_id = self.after(500, self._auto_start_acquisition)
                    return
            self._drain_into_buffer()
            self.redraw()
        except Exception as exc:
            # 一次刷新失败不能把 after 链断掉，否则界面会永久停在最后一帧。
            try:
                self._set_status(f"刷新异常：{exc}；正在继续采集")
            except tk.TclError:
                return
        if self.acquiring:
            self._schedule_poll()

    # ------------------------------------------------------------------
    # Ranging
    # ------------------------------------------------------------------
    def _lane_window_values(self, index, view_start, view_end):
        values = []
        for sample in self.samples:
            t = sample[0]
            if t < view_start:
                continue
            if t > view_end:
                break
            values.append(sample[index + 1])
        return values

    def _update_lane_range(self, lane_index, spec, values):
        mode = spec[4]
        if self.auto_range_var.get():
            if not values:
                return
            if mode == "symmetric":
                peak = max(abs(value) for value in values)
                target = max(_ladder(peak * 1.15), 1e-3)
            else:
                highest = max(values)
                lowest = min(values)
                target = max(_ladder(max(highest * 1.15, abs(lowest) * 1.15)), 1e-3)
            current = self.lane_ranges[lane_index]
            now = time.monotonic()
            grown = target > current
            shrunk = target <= current * RANGE_HYSTERESIS
            if (grown or shrunk) and (now - self.lane_range_wall[lane_index]) >= RANGE_MIN_DWELL_S:
                self.lane_ranges[lane_index] = target
                self.lane_range_wall[lane_index] = now
            return
        # Manual ranges: symmetric span for currents, top of scale for the bus.
        self.lane_ranges[lane_index] = self.bus_range_v if mode == "zero_based" else self.current_range_a

    # ------------------------------------------------------------------
    # Drawing
    # ------------------------------------------------------------------
    def redraw(self):
        canvas = self.canvas
        canvas.delete("all")
        w = max(420, canvas.winfo_width())
        h = max(320, canvas.winfo_height())
        left, right = 76, w - 22
        top, axis_h = 20, 26
        bottom = h - axis_h
        lane_gap = 10
        lanes = len(LANE_SPECS)
        lane_h = (bottom - top - lane_gap * (lanes - 1)) / float(lanes)

        window_s = self.window_ms / 1000.0
        last_t = self.samples[-1][0] if self.samples else None
        if last_t is None:
            view_end = view_start = 0.0
        else:
            view_end = last_t
            view_start = view_end - window_s

        lane_boxes = []
        for index in range(lanes):
            lane_top = top + index * (lane_h + lane_gap)
            lane_boxes.append((lane_top, lane_top + lane_h))

        for index in range(11):
            x = left + (right - left) * index / 10.0
            canvas.create_line(x, top, x, bottom, fill="#e6eaee")
            canvas.create_text(x, bottom + 14, text=f"{window_s * index / 10.0 * 1000:.4g}",
                               anchor="n", fill="#4b5563", font=("TkDefaultFont", 8))

        lane_values = []
        for index, spec in enumerate(LANE_SPECS):
            values = self._lane_window_values(index, view_start, view_end)
            lane_values.append(values)
            self._update_lane_range(index, spec, values or [0.0])

        for index, spec in enumerate(LANE_SPECS):
            y_top, y_bottom = lane_boxes[index]
            self._draw_lane(index, spec, lane_values[index],
                            left, right, y_top, y_bottom, view_start, window_s)

        canvas.create_line(left, top, left, bottom, fill="#94a3b8")
        canvas.create_line(left, bottom, right, bottom, fill="#475569")
        canvas.create_text((left + right) / 2, h - 5,
                           text=f"滚动时间窗 {self.window_ms} ms（右端为最新采样）",
                           anchor="s", fill="#374151", font=("TkDefaultFont", 8))

        if not self.data_seen:
            canvas.create_text((left + right) / 2, (top + bottom) / 2,
                               text="尚未收到遥测数据。请连接串口、让变频器处于输出状态，并确保数值遥测已启用。",
                               fill="#64748b", font=("TkDefaultFont", 10))
        elif not self.acquiring:
            canvas.create_text((left + right) / 2, top + 8, text="（采集已暂停，显示最后一段数据）",
                               anchor="n", fill="#b45309", font=("TkDefaultFont", 9, "bold"))
        rate_text = (f"采样率 {self.sample_rate_hz:.1f} Hz" if self.sample_rate_hz
                     else "采样率 -- Hz")
        try:
            self.rate_var.set(rate_text)
        except tk.TclError:
            pass

    def _draw_lane(self, lane_index, spec, values, left, right, y_top, y_bottom,
                   view_start, window_s):
        canvas = self.canvas
        title, unit, colour, mode = spec[1], spec[2], spec[3], spec[4]
        span = float(self.lane_ranges[lane_index])
        if mode == "symmetric":
            high, low = span, -span
        else:
            high, low = span, 0.0
        if high <= low:
            high = low + 1.0

        def y_for(value):
            clipped = min(high, max(low, value))
            ratio = (clipped - low) / (high - low)
            return y_bottom - (y_bottom - y_top) * ratio

        canvas.create_rectangle(left, y_top, right, y_bottom, outline="#d8dee4")
        canvas.create_text(left + 6, y_top + 3, text=f"{title} ({unit})", anchor="nw",
                           fill=colour, font=("TkDefaultFont", 9, "bold"))

        for fraction in (0.25, 0.75):
            y = y_top + (y_bottom - y_top) * fraction
            canvas.create_line(left, y, right, y, fill="#eef2f5")
        zero_y = y_for(0.0)
        canvas.create_line(left, zero_y, right, zero_y, fill="#aab3bc", dash=(3, 3))

        for label_value, anchor_y in ((high, y_top + 4), (0.0, zero_y - 2), (low, y_bottom - 4)):
            canvas.create_text(left - 6, anchor_y, text=f"{label_value:g}", anchor="e",
                               fill="#556", font=("TkDefaultFont", 8))

        latest = values[-1] if values else None
        if values:
            peak = max(abs(value) for value in values)
            readout = f"{latest:+.3f} {unit}" if latest is not None else "--"
            canvas.create_text(right - 6, y_top + 3, text=readout, anchor="ne",
                               fill=colour, font=("TkDefaultFont", 9, "bold"))
            canvas.create_text(right - 6, y_top + 18, text=f"峰 {peak:.3f}", anchor="ne",
                               fill="#64748b", font=("TkDefaultFont", 8))
        else:
            canvas.create_text(right - 6, y_top + 3, text="--", anchor="ne",
                               fill="#94a3b8", font=("TkDefaultFont", 9))

        points = self._polyline(lane_index, left, right, y_top, y_bottom,
                                view_start, window_s)
        if len(points) >= 4:
            canvas.create_line(*points, fill=colour, width=1.4,
                               capstyle=tk.ROUND, joinstyle=tk.ROUND)

    def _polyline(self, lane_index, left, right, y_top, y_bottom, view_start, window_s):
        """Min/max pixel decimation.

        A 20 s window at a 1 ms telemetry rate is 20 000 rows per lane; feeding
        that into a Tk polyline every 20 ms locks the UI. Collapsing each pixel
        column into its min/max pair keeps the envelope faithful (no missed
        spikes) while bounding the cost to roughly twice the lane width.
        """
        width_px = max(2, int(right - left))
        buckets_min = [None] * width_px
        buckets_max = [None] * width_px
        scale = width_px / window_s if window_s > 0 else 0.0
        for sample in self.samples:
            index_px = int((sample[0] - view_start) * scale)
            if index_px < 0 or index_px >= width_px:
                continue
            value = sample[lane_index + 1]
            current_min = buckets_min[index_px]
            if current_min is None:
                buckets_min[index_px] = value
                buckets_max[index_px] = value
                continue
            if value < current_min:
                buckets_min[index_px] = value
            if value > buckets_max[index_px]:
                buckets_max[index_px] = value

        spec = LANE_SPECS[lane_index]
        span = float(self.lane_ranges[lane_index])
        if spec[4] == "symmetric":
            high, low = span, -span
        else:
            high, low = span, 0.0
        if high <= low:
            high = low + 1.0

        def y_for(value):
            clipped = min(high, max(low, value))
            return y_bottom - (y_bottom - y_top) * (clipped - low) / (high - low)

        points = []
        for index_px in range(width_px):
            low_value = buckets_min[index_px]
            if low_value is None:
                continue
            high_value = buckets_max[index_px]
            x = left + index_px + 0.5
            points.extend((x, y_for(low_value), x, y_for(high_value)))
        return points

    # ------------------------------------------------------------------
    # Export / teardown
    # ------------------------------------------------------------------
    def export_csv(self):
        if not self.samples:
            messagebox.showinfo("没有数据", "尚无三相电流/母线电压数据可导出。", parent=self)
            return
        filename = filedialog.asksaveasfilename(
            parent=self, title="导出三相电流与母线电压", defaultextension=".csv",
            filetypes=[("CSV 文件", "*.csv"), ("所有文件", "*.*")],
            initialfile="c8t6_current_vbus_stream.csv")
        if not filename:
            return
        try:
            origin = self.samples[0][0]
            with open(filename, "w", newline="", encoding="utf-8-sig") as output:
                writer = csv.writer(output)
                writer.writerow(["time_s", "Iu_A", "Iv_A", "Iw_A", "Vbus_V"])
                for stamp, iu, iv, iw, vbus in self.samples:
                    writer.writerow([f"{stamp - origin:.6f}", f"{iu:.6f}", f"{iv:.6f}",
                                     f"{iw:.6f}", f"{vbus:.6f}"])
            self.app.log(f"[INFO] 三相电流/母线电压数据已导出：{filename}")
            messagebox.showinfo("导出完成", f"已保存到：\n{filename}", parent=self)
        except OSError as exc:
            messagebox.showerror("导出失败", str(exc), parent=self)

    def close_window(self):
        if self._wait_after_id is not None:
            try:
                self.after_cancel(self._wait_after_id)
            except tk.TclError:
                pass
            self._wait_after_id = None
        self._waiting_for_link = False
        self.stop_acquire(send_stop=self.telemetry_owned)
        self.app._telemetry_stream_active = False
        self._telemetry_owned_release()
        if getattr(self.app, "current_waveform_window", None) is self:
            self.app.current_waveform_window = None
        self.destroy()

    def _telemetry_owned_release(self):
        """Drop the ownership flag without muting the shared numeric stream.

        VOFA is owned collectively by the main window and both scopes; only the
        explicit "VOFA+ 停止" button on the main window may turn it off.
        """
        self.telemetry_owned = False
