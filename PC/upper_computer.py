#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STM32F103C8T6 VVVF UART parameter tool.

Protocol: ASCII CSV and binary waveform stream share USART2 (default 115200 baud, 8N1). Install pyserial with:
    python -m pip install pyserial
"""

from __future__ import annotations

class _ConnectSuperseded(Exception):
    """Raised inside a connect/reconnect handshake when a newer connect request
    supersedes the in-flight one, so the stale worker aborts cleanly without
    touching link state that the newer worker now owns."""
    pass

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import time
import socket
import threading
import queue
import re
import base64
import math
import collections
import sys
from pathlib import Path
from dtc_advanced_panel import DTCAdvancedPanel, DTC_ADV_SPECS

# Make sibling modules importable regardless of the process working directory.
# This covers direct execution (python PC\upper_computer.py), IDE launchers,
# and launchers that put the project root rather than PC/ on sys.path.
_PC_DIR = str(Path(__file__).resolve().parent)
if _PC_DIR not in sys.path:
    sys.path.insert(0, _PC_DIR)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

if __package__:
    from . import embedded_settings
else:
    # When this file is started as a script it has no package context. The
    # script directory was added above, so import the sibling module directly.
    import embedded_settings

try:
    from .protocol_utils import (
        BAUD_DEFAULT, RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, PROTOCOL_HELLO,
        COMPACT_OK, COMPACT_ERR, compact_command, expand_compact_reply,
        VESC_COMM_TERMINAL_CMD, VESC_COMM_PRINT, VESC_COMM_CUSTOM_APP_DATA,
        VescStreamParser, vesc_frame,
        MODE_LABELS, MODE_FROM_CODE, BASE_MODE_LABELS, CARRIER_LABELS,
        CARRIER_FROM_CODE, RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS,
        WAVEFORM_TO_ID, WAVEFORM_FROM_ID, BANKS, BANK_TO_ID, BANK_FROM_ID,
        ALT_BANK_AUTO, ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID,
        BANK_NAMES_BY_ID, set_firmware_bank_catalog, apply_poly_model_banks,
        computed_bank_name,
        chm_angles_per_quadrant, chm_equivalent_switching_hz,
        encode_parameter_segment_command, scaled, unscale,
        carrier_frequency_for_strategy, carrier_frequency_from_parameter,
        ntc_temperature_c, format_temperature,
        WAVE_STREAM_MAGIC, decode_wave_stream_frame, FREQ_MAX_X10,
        WAVE_STREAM_TYPE_CURRENT,
        VOFA_INTERVAL_MIN_MS, VOFA_INTERVAL_MAX_MS, VOFA_INTERVAL_DEFAULT_MS,
        BAUD_RATES, BAUD_AUTO, normalize_baud,
        DEADTIME_DEFAULT_DTG, deadtime_dtg_to_us, deadtime_us_to_dtg,
    )
    from .strategy_editor import (
        CascadeTierEditor, SegmentEditor, StrategyPlotFrame,
        _state_mode, _curve_value, apk_json_to_editor_states,
        editor_states_to_apk_json,
    )
    from .interaction_widgets import TractionLever, DirectionLever, WaveformWindow, FluxTrajectoryWindow
    from .speed_model import estimate_train_speed_kmh
    from .current_waveform_window import CurrentWaveformWindow
    from .host_bridge import HostBridge, VescTcpBridge
except ImportError:
    from protocol_utils import (
        BAUD_DEFAULT, RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, PROTOCOL_HELLO,
        COMPACT_OK, COMPACT_ERR, compact_command, expand_compact_reply,
        VESC_COMM_TERMINAL_CMD, VESC_COMM_PRINT, VESC_COMM_CUSTOM_APP_DATA,
        VescStreamParser, vesc_frame,
        MODE_LABELS, MODE_FROM_CODE, BASE_MODE_LABELS, CARRIER_LABELS,
        CARRIER_FROM_CODE, RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS,
        WAVEFORM_TO_ID, WAVEFORM_FROM_ID, BANKS, BANK_TO_ID, BANK_FROM_ID,
        ALT_BANK_AUTO, ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID,
        BANK_NAMES_BY_ID, set_firmware_bank_catalog, apply_poly_model_banks,
        computed_bank_name,
        chm_angles_per_quadrant, chm_equivalent_switching_hz,
        encode_parameter_segment_command, scaled, unscale,
        carrier_frequency_for_strategy, carrier_frequency_from_parameter,
        ntc_temperature_c, format_temperature,
        WAVE_STREAM_MAGIC, decode_wave_stream_frame, FREQ_MAX_X10,
        WAVE_STREAM_TYPE_CURRENT,
        VOFA_INTERVAL_MIN_MS, VOFA_INTERVAL_MAX_MS, VOFA_INTERVAL_DEFAULT_MS,
        BAUD_RATES, BAUD_AUTO, normalize_baud,
        DEADTIME_DEFAULT_DTG, deadtime_dtg_to_us, deadtime_us_to_dtg,
    )
    from strategy_editor import (
        CascadeTierEditor, SegmentEditor, StrategyPlotFrame,
        _state_mode, _curve_value, apk_json_to_editor_states,
        editor_states_to_apk_json,
    )
    from interaction_widgets import TractionLever, DirectionLever, WaveformWindow, FluxTrajectoryWindow
    from speed_model import estimate_train_speed_kmh
    from current_waveform_window import CurrentWaveformWindow
    from host_bridge import HostBridge, VescTcpBridge

# The link normally runs at the firmware's 115200 power-on default. This is a
# DEFAULT, NOT A CAP: the operator may explicitly select any supported rate
# (including 921600) with the 切换 button. What is forbidden is the program
# *automatically* raising the rate - especially when the real-time waveform
# display is started. See _candidate_bauds() and _switch_link_baudrate().

# ---------------------------------------------------------------------------
# Embedded defaults. Operator overrides are persisted as Python literals in
# PC/embedded_settings.py; the upper computer no longer depends on sidecar JSON.
# ---------------------------------------------------------------------------
DEFAULT_SPEED_MODEL_SETTINGS = {
    "pole_count": 4,
    "slip_percent": 3.0,
    "driving_gear_teeth": 16,
    "driven_gear_teeth": 96,
    "wheel_diameter_m": 0.86,
}

DEFAULT_NOTCH_FREQUENCY_RATES = {
    0: -100.0,
    1: -8.0, 2: -7.0, 3: -6.0, 4: -5.0, 5: -4.0, 6: -3.0, 7: -2.0, 8: -1.0,
    9: 0.0, 10: 0.0,
    11: 2.0, 12: 4.0, 13: 6.0, 14: 8.0, 15: 10.0,
}

DEFAULT_UI_SETTINGS = {
    "gain": 1.0,
    "wave_window_ms": 100,
    "deadtime_us": deadtime_dtg_to_us(DEADTIME_DEFAULT_DTG),
    "ratio_down_rate": "0.500",
    "ratio_up_rate": "0.250",
    "baud": BAUD_DEFAULT,
    "auto_retry": True,
    "retry_count": 3,
    "retry_interval_ms": 400,
    "auto_reconnect": True,
    "port_autoscan": True,
    "current_window_ms": 2000,
    "current_telemetry_ms": 1,
    "current_auto_range": True,
    "current_range_a": 5.0,
    "bus_range_v": 50.0,
    "vofa_interval_ms": VOFA_INTERVAL_DEFAULT_MS,
    "notch_frequency_rates": {str(notch): rate
                              for notch, rate in DEFAULT_NOTCH_FREQUENCY_RATES.items()},
}

class UpperComputer(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("STM32F103C8T6 VVVF 调制参数上位机")
        # The process is made DPI aware before Tk starts (see main()); these two
        # steps match the layout to that real DPI. Without them the window would
        # either stay bitmap-stretched (soft text) or shrink to 2/3 of its
        # apparent size on a 150% display.
        try:
            self.tk.call("tk", "scaling", max(1.0, _DPI_SCALE) * 96.0 / 72.0)
        except tk.TclError:
            pass
        # Fit the initial window to the actual screen so small displays open
        # with a usable size instead of an off-screen 1080x700 window.
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        init_w = int(min(1080 * _DPI_SCALE, max(720 * _DPI_SCALE, screen_w - 60)))
        init_h = int(min(760 * _DPI_SCALE, max(440 * _DPI_SCALE, screen_h - 120)))
        self.geometry(f"{init_w}x{init_h}")
        self.minsize(int(560 * _DPI_SCALE), int(360 * _DPI_SCALE))
        self.ser = None
        self._rx_queue = queue.Queue()
        self._wave_stream_queue = queue.Queue(maxsize=8192)
        # Secondary consumers (e.g. the flux-trajectory window) register a
        # thread-safe sink here and receive every decoded wave frame. Keeps the
        # long-lived binary stream shared without a second UART link; the sink
        # must not touch Tk, rendering stays on the GUI thread.
        self._wave_stream_subscribers = []
        # Reference-counted ownership of the single firmware binary stream.
        # Any window (line-voltage scope OR flux locus) may acquire it on its
        # own, without the other one being open. The stream is stopped only
        # when the LAST consumer releases it, so closing one window can never
        # kill the other's data. Time-base values live here, not in a window,
        # so the flux window never has to read the waveform window's state.
        self._wave_stream_users = []
        self._wave_stream_active = False
        self._wave_stream_clock_hz = 1_000_000.0
        self._wave_stream_tick_cycles = 1
        self._wave_stream_mode_code = 0
        self._wave_stream_mode_name = "NONE"
        self._wire_rx_buffer = bytearray()
        self._vesc_parser = VescStreamParser()
        # The GUI thread resets this buffer on auto-reconnect / baud switch while
        # the serial reader thread may be mid-parse. Every mutation goes through
        # this lock, and the parser works on an IMMUTABLE SNAPSHOT plus a
        # generation counter (see _process_serial_bytes). Without it a cached
        # `end = len(buf)` outlives a reset and `buf[cursor + 1]` raises
        # IndexError inside Thread-_serial_reader_loop, killing the link.
        self._wire_rx_lock = threading.RLock()
        self._wire_rx_generation = 0
        self._serial_transaction_lock = threading.RLock()
        # Number of control commands (frequency / direction / stop / ratio /
        # gain) currently waiting for the link. Best-effort traffic checks this
        # before taking the transaction lock: a background parameter dump or a
        # 500 ms state poll must never sit between the operator's click and the
        # command that answers it. The counter is also what the parameter reader
        # yields to between rows, so a control command never waits for a whole
        # multi-row dump to finish.
        self._control_pending = 0
        self._control_gate_lock = threading.Lock()
        # One long serial job (parameter read) at a time, off the GUI thread.
        self._serial_job_thread = None
        self._latest_telemetry = None
        self._latest_switchangle_bank_id = None
        # Encoder / protection snapshot refreshed by the low-rate status poll.
        # Kept as plain Python values (not Tk variables) so the serial reader
        # thread never touches Tk; the GUI thread copies them into StringVars.
        self._encoder_status = None      # (rpm, position, index, ppr, valid, age)
        self._fault_status = None        # (latched, bkin_active, count, discharging, last_ms, now_ms)
        self._last_fault_notice = 0.0
        self._last_fault_banner = ""
        # Every numeric telemetry row is mirrored here for the current/bus scope.
        # The serial reader runs on its own thread, so a GUI-rate poll of
        # _latest_telemetry would alias away most rows; this keeps all of them.
        # Appends are only performed while a consumer window is active.
        self._telemetry_stream = collections.deque(maxlen=65536)
        self._telemetry_stream_active = False
        # High-rate binary current stream (type 4 frames). Decoded into tuples of
        # (timestamp, Iu_A, Iv_A, Iw_A, Vbus_V) by the serial thread and drained by
        # the current window; independent of the ASCII telemetry mirror above.
        self._current_stream = collections.deque(maxlen=65536)
        self._current_stream_active = False
        self._reader_stop = threading.Event()
        self._reader_thread = None
        self._udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp_enabled = False
        # UDP forwarding and the firmware's VOFA subscription are two different
        # states. Only this timestamp records an ACTUAL numeric row received
        # from the MCU; _udp_enabled merely says the host mirrors rows to 1347.
        self._last_vofa_telemetry_time = 0.0
        self._telemetry_subscribe_busy = False
        self._telemetry_subscribe_retry_at = 0.0
        self._pending_vofa_interval = VOFA_INTERVAL_DEFAULT_MS
        self._udp_host = "127.0.0.1"
        self._udp_port = 1347
        # TCP bridge: the phone shares this COM port through the PC.
        self.host_bridge = HostBridge(self, port=1348)
        # Read-only VESC endpoint: VESC Tool connects over TCP and sees the
        # same telemetry, but its commands are discarded (never written to COM).
        self.vesc_tcp_bridge = VescTcpBridge(self, port=1349)
        self._last_echo_seen = False
        self._protocol_confirmed = False
        # 握手（HELLO + INIT）是否已跑完。它与 _protocol_confirmed 的区别是：
        # _protocol_confirmed 在 HELLO 之后就置 True，而连接线程随后还要读一遍
        # 参数，可能要好几秒。轮询门禁必须以「握手完成」为准，否则状态栏会被
        # 「正在后台建立连接」按住整个读参数时长，看上去像卡死。
        self._handshake_done = False
        # 编码器/故障查询是否已有一个后台事务在跑（同一时刻只发一条）。
        self._protection_poll_running = False
        # ---- 断连自愈（防卡死）状态 ----
        self._main_thread = threading.current_thread()
        self._last_rx_byte_time = 0.0
        self._last_tx_command_time = 0.0
        # A quiet link is NOT a dead link. Bluetooth SPP only sends data when a
        # stream or a command is active, so "no bytes for 4 s" used to fire on a
        # perfectly healthy idle connection, close the port, reconnect, re-arm
        # the dialog latch and repeat forever. Silence now only triggers a
        # ONE-BYTE BACKGROUND PROBE; only a failed probe marks the link dead.
        self.SILENT_DEAD_SECONDS = 8.0
        # Heartbeat verdict needs corroboration, not a single failed probe.
        # A quiet SPP link plus one lost/short-timed-out HELLO is normal (the
        # firmware may be busy draining a waveform burst or a parameter row).
        # Only PROBE_FAIL_THRESHOLD consecutive failures declare the link dead;
        # ANY received byte resets the streak, so a recovered link heals
        # instantly instead of waiting for the next watchdog cycle.
        self.PROBE_FAIL_THRESHOLD = 3
        self.PROBE_TIMEOUT = 1.2            # was 0.6 s; too tight under a burst
        self._probe_fail_streak = 0
        self._probe_lock = threading.Lock()  # guards streak across probe/read threads
        # Latch-free connect arbitration. There is deliberately NO boolean
        # "in progress" flag: such a latch must be cleared by whoever sets it,
        # and any path that misses its finally leaves it stuck forever - which
        # is exactly why a timed reset ("self-heal") used to be necessary.
        # Instead, "is an attempt in flight?" is answered by Thread.is_alive(),
        # an operating-system fact that becomes False by itself when the thread
        # ends, whatever the reason. _connect_gen is monotonic: it is only ever
        # incremented, never reset or rolled back by a timer.
        self._connect_gen = 0
        self._connect_thread = None       # most recent connect worker, observed via is_alive()
        self._probe_thread = None         # most recent heartbeat probe, observed via is_alive()
        self._last_drive_notch = 10
        self.direction_value = 0
        self.direction_status_var = tk.StringVar(value="当前方向：前进（U-V-W）")
        self.live_state_var = tk.StringVar(value="等待串口连接；基波、调制、电流、母线等运行参数会自动刷新。")
        self.waveform_window = None
        self.current_waveform_window = None
        self.flux_window = None
        self.accel_decel_same_var = tk.BooleanVar(value=True)
        self._syncing_strategies = False
        self._active_strategy_side = "accel"
        self._last_editor_index = {"accel": 0, "decel": 0}
        self._live_poll_after_id = None
        self._speed_model_settings = self._load_speed_model_settings()
        self._ui_settings = self._load_ui_settings()
        try:
            initial_gain = float(self._ui_settings.get("gain", 1.0))
        except (TypeError, ValueError):
            initial_gain = 1.0
        initial_gain = min(2.0, max(0.0, initial_gain))
        try:
            initial_window = int(self._ui_settings.get("wave_window_ms", 10))
        except (TypeError, ValueError):
            initial_window = 10
        initial_window = min(100, max(0, initial_window))
        self.gain_var = tk.DoubleVar(value=initial_gain)
        self.gain_entry_var = tk.StringVar(value=f"{initial_gain:.2f}")
        self.gain_status_var = tk.StringVar(value=f"当前倍率：{initial_gain:.2f}")
        # GAIN is applied live from the slider / entry; there is no apply button.
        # Programmatic display updates are guarded so they cannot re-trigger the
        # write trace and emit an unintended GAIN command.
        self._gain_ui_syncing = False
        self._gain_pending = None
        self._gain_after_id = None
        self._gain_save_after_id = None
        self.gain_entry_var.trace_add("write", self._gain_entry_changed)
        self.wave_window_ms_var = tk.StringVar(value=str(initial_window))
        try:
            initial_deadtime = float(self._ui_settings.get(
                "deadtime_us", deadtime_dtg_to_us(DEADTIME_DEFAULT_DTG)))
            initial_dtg, initial_deadtime = deadtime_us_to_dtg(initial_deadtime)
        except (TypeError, ValueError):
            initial_dtg = DEADTIME_DEFAULT_DTG
            initial_deadtime = deadtime_dtg_to_us(initial_dtg)
        self.deadtime_us_var = tk.StringVar(value=f"{initial_deadtime:.3f}")
        self.deadtime_status_var = tk.StringVar(
            value=f"HAL DTG={initial_dtg}，实际 {initial_deadtime:.3f} μs")
        self._load_offline_poly_model()
        self.ratio_down_rate_var = tk.StringVar(value=str(self._ui_settings.get("ratio_down_rate", "0.500")))
        self.ratio_up_rate_var = tk.StringVar(value=str(self._ui_settings.get("ratio_up_rate", "0.250")))
        self.notch_rate_values = {}
        self.notch_rate_vars = {}
        self.notch_accel_vars = {}
        self._syncing_notch_values = False
        ui = self._ui_settings
        # Every launch starts at the firmware default (115200), never at a rate
        # left over from an earlier session. The persisted value used to win
        # here, and because every save wrote the combo's current contents back,
        # one fallback to 9600 became permanent: from then on the program booted
        # at 9600, saved 9600, and could only be corrected by hand each time.
        # A rate the operator selects is a live choice for this session - the
        # firmware itself also powers up at 115200 and never stores a rate.
        initial_baud = normalize_baud(BAUD_DEFAULT)
        ui["baud"] = str(initial_baud)
        self.baud_var = tk.StringVar(value=str(initial_baud))
        self.auto_retry_var = tk.BooleanVar(value=bool(ui.get("auto_retry", True)))
        self.retry_count_var = tk.StringVar(value=str(ui.get("retry_count", 3)))
        self.retry_interval_var = tk.StringVar(value=str(ui.get("retry_interval_ms", 400)))
        self.auto_reconnect_var = tk.BooleanVar(value=bool(ui.get("auto_reconnect", True)))
        # Plain-bool mirror of the Tk variable so background workers can read the
        # operator's preference without calling into Tcl from a non-GUI thread.
        # This is a value mirror, not a latch: it is never "cleared" to unblock
        # anything, so it cannot get stuck.
        self._auto_reconnect_enabled = bool(self.auto_reconnect_var.get())
        self.auto_reconnect_var.trace_add("write", self._on_auto_reconnect_changed)
        # Serial-port auto-discovery: a background poll watches the port set and
        # hands a newly appeared device to the normal connect worker. The Tk
        # variable is the operator's switch; the plain bool is its worker-safe
        # mirror (workers must never touch Tcl).
        self.port_autoscan_var = tk.BooleanVar(value=bool(ui.get("port_autoscan", True)))
        self._port_autoscan_enabled = bool(self.port_autoscan_var.get())
        self.port_autoscan_var.trace_add("write", self._on_port_autoscan_changed)
        self._port_watch_after_id = None
        self._port_watch_known = set()
        self._port_watch_primed = False
        self._port_watch_busy = False
        # Link supervision state (facts and user intent only - no busy latch).
        # `_autoscan_user_block` is separate from `_user_disconnected`: a failed
        # startup scan must NOT stop a freshly plugged port from being picked up,
        # while an explicit "断开" click must.
        self._autoscan_user_block = False
        self._user_disconnected = False
        self._link_dead = False
        # A physical disconnect can produce errors in the reader, watchdog,
        # live poller and several operator controls at once.  Latch one GUI
        # notice for the whole outage; clear it only after a successful handshake.
        self._disconnect_alert_lock = threading.Lock()
        self._disconnect_alerted = False
        self._disconnect_notice_pending = False
        self._watchdog_after_id = None

        self._wrap_labels = []
        self._build_scroll_container()
        self._build_toolbar()
        self.notebook = ttk.Notebook(self._content)
        self.notebook.pack(fill="both", expand=True, padx=3, pady=2)
        self.strategy_page = ttk.Frame(self.notebook, padding=4)
        self.notebook.add(self.strategy_page, text="加减速分段策略")
        self.strategy_split = ttk.Notebook(self.strategy_page)
        self.strategy_split.pack(fill="both", expand=True)
        self.accel_page = ttk.Frame(self.strategy_split, padding=2)
        self.strategy_split.add(self.accel_page, text="加速策略")
        ttk.Label(self.accel_page, text="加速策略：基波频率上升时使用。",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w", padx=4, pady=(2, 4))
        self.accel_segment_notebook = ttk.Notebook(self.accel_page)
        self.accel_segment_notebook.pack(fill="both", expand=True)
        self.decel_page = ttk.Frame(self.strategy_split, padding=2)
        self.strategy_split.add(self.decel_page, text="减速策略")
        ttk.Label(self.decel_page, text="减速策略：基波频率下降时使用。",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w", padx=4, pady=(2, 4))
        self.decel_segment_notebook = ttk.Notebook(self.decel_page)
        self.decel_segment_notebook.pack(fill="both", expand=True)
        self.accel_segment_notebook.bind("<<NotebookTabChanged>>",
                                         lambda _event: setattr(self, "_active_strategy_side", "accel"))
        self.decel_segment_notebook.bind("<<NotebookTabChanged>>",
                                         lambda _event: setattr(self, "_active_strategy_side", "decel"))
        self.bind_all("<Button-1>", self._track_active_strategy, add="+")
        self.bind_all("<FocusIn>", self._track_active_strategy, add="+")
        # 不再用本机默认频段表占位。策略的唯一来源是单片机；未读取前显示
        # 明确提示并禁止上传，避免把本地默认值误当成设备当前配置。
        self.editors: list[SegmentEditor] = []
        self.decel_editors: list[SegmentEditor] = []
        self.strategy_unloaded_labels = {}
        for side, parent in (("accel", self.accel_page), ("decel", self.decel_page)):
            note = ttk.Label(
                parent,
                text="尚未从单片机读取调制策略。连接后会自动读取；也可点击工具栏“读取参数”。\n"
                     "在读取成功前不能上传策略。",
                foreground="#9a3412", justify="left", anchor="nw",
            )
            note.pack(anchor="nw", padx=6, pady=(4, 10))
            self.strategy_unloaded_labels[side] = note
        self.curves = StrategyPlotFrame(self.notebook, self)
        self.notebook.add(self.curves, text="策略曲线")
        try:
            self.dtc_adv_page = DTCAdvancedPanel(self.notebook, self)
            self.notebook.add(self.dtc_adv_page, text="DTC 高级参数")
        except Exception as exc:  # 面板加载失败不应拖垮主窗口
            self.log(f"DTC 高级参数面板加载失败：{exc}")
        self._build_handle_rate_tab()
        self._show_strategy_unloaded()
        self._build_log()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.refresh_ports()
        self.host_bridge.start()
        self.vesc_tcp_bridge.start()
        self.after(300, self._auto_connect_on_start)
        self._schedule_port_watch(3000)
        self._schedule_live_state_poll(350)
        self._schedule_link_watchdog(1000)

    def _on_auto_reconnect_changed(self, *_args):
        try:
            self._auto_reconnect_enabled = bool(self.auto_reconnect_var.get())
        except (tk.TclError, RuntimeError):
            pass

    def _on_port_autoscan_changed(self, *_args):
        try:
            self._port_autoscan_enabled = bool(self.port_autoscan_var.get())
        except (tk.TclError, RuntimeError):
            pass
        if self._port_autoscan_enabled:
            # Prime immediately so the ports already present are not mistaken
            # for newly plugged devices on the next tick.
            self._port_watch_known = set()
            self._port_watch_primed = False

    def _connect_busy(self):
        """Derived, not stored: an attempt is in flight only while its thread lives.

        Because ``is_alive()`` is maintained by the interpreter, no code path
        (exception before finally, thread start failure, hard kill) can leave a
        permanent "busy" state behind. There is nothing to reset.
        """
        thread = self._connect_thread
        return thread is not None and thread.is_alive()


    def _build_scroll_container(self):
        """Wrap the whole main window in a scrollable canvas.

        On small screens the stacked control blocks exceed the visible area;
        the vertical scrollbar (plus a horizontal fallback) keeps every
        control reachable instead of being silently clipped. On large screens
        the content stretches to fill the viewport exactly as before.
        """
        outer = ttk.Frame(self)
        outer.pack(fill="both", expand=True)
        self._main_canvas = tk.Canvas(outer, highlightthickness=0, borderwidth=0)
        self._main_vscroll = ttk.Scrollbar(outer, orient="vertical", command=self._main_canvas.yview)
        self._main_hscroll = ttk.Scrollbar(outer, orient="horizontal", command=self._main_canvas.xview)
        self._main_canvas.configure(yscrollcommand=self._main_vscroll.set,
                                    xscrollcommand=self._main_hscroll.set)
        self._main_vscroll.pack(side="right", fill="y")
        self._main_hscroll.pack(side="bottom", fill="x")
        self._main_canvas.pack(side="left", fill="both", expand=True)
        self._content = ttk.Frame(self._main_canvas)
        self._content_window = self._main_canvas.create_window((0, 0), window=self._content, anchor="nw")
        self._content.bind("<Configure>", self._on_content_configure)
        self._main_canvas.bind("<Configure>", self._on_canvas_configure)
        self.bind_all("<MouseWheel>", self._on_main_mousewheel, add="+")
        self.bind_all("<Button-4>", self._on_main_mousewheel, add="+")
        self.bind_all("<Button-5>", self._on_main_mousewheel, add="+")

    def _on_content_configure(self, _event=None):
        self._fit_content_to_viewport()

    def _on_canvas_configure(self, event):
        self._fit_content_to_viewport()
        for label, margin in self._wrap_labels:
            try:
                label.configure(wraplength=max(200, event.width - margin))
            except tk.TclError:
                pass

    def _fit_content_to_viewport(self):
        try:
            vw = self._main_canvas.winfo_width()
            vh = self._main_canvas.winfo_height()
        except tk.TclError:
            return
        req_w = self._content.winfo_reqwidth()
        req_h = self._content.winfo_reqheight()
        # Stretch the content to the viewport when it is smaller (large
        # screens behave as before) and let the scrollbars take over when
        # the content is larger (small screens scroll instead of clipping).
        self._main_canvas.itemconfigure(self._content_window,
                                        width=max(vw, req_w),
                                        height=max(vh, req_h))
        self._main_canvas.configure(scrollregion=self._main_canvas.bbox("all"))

    def _on_main_mousewheel(self, event):
        """Scroll the main window with the wheel unless the pointer is over a
        widget that owns scrolling itself (log Text, embedded canvases)."""
        content = getattr(self, "_content", None)
        canvas = getattr(self, "_main_canvas", None)
        widget = getattr(event, "widget", None)
        if content is None or canvas is None or widget is None:
            return None
        current = widget
        while current is not None:
            if current is content or current is canvas:
                break
            if isinstance(current, (tk.Text, tk.Canvas)):
                return None
            current = getattr(current, "master", None)
        else:
            return None
        if getattr(event, "num", None) == 4:
            canvas.yview_scroll(-3, "units")
        elif getattr(event, "num", None) == 5:
            canvas.yview_scroll(3, "units")
        else:
            delta = getattr(event, "delta", 0)
            if delta:
                canvas.yview_scroll(int(-delta / 120) * 3, "units")
        return "break"

    def _build_toolbar(self):
        frame = ttk.LabelFrame(self._content, text="串口", padding=3)
        frame.pack(fill="x", padx=4, pady=(4, 2))
        ttk.Label(frame, text="端口").grid(row=0, column=0, padx=2, pady=1, sticky="e")
        self.port_var = tk.StringVar()
        self._active_connect_port = ""
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, width=10, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=2, pady=1, sticky="w")
        ttk.Button(frame, text="刷新", command=self.refresh_ports).grid(row=0, column=2, padx=2, pady=1)
        ttk.Label(frame, text="波特率").grid(row=0, column=3, padx=(4, 1), pady=1, sticky="e")
        self.baud_combo = ttk.Combobox(frame, textvariable=self.baud_var, width=10,
                                       state="readonly",
                                       values=[BAUD_AUTO] + [str(rate) for rate in BAUD_RATES])
        self.baud_combo.grid(row=0, column=4, padx=2, pady=1, sticky="w")
        ttk.Button(frame, text="切换", command=self.apply_baudrate).grid(row=0, column=5, padx=2, pady=1)
        self.connect_button = ttk.Button(frame, text="连接", command=self.toggle_connection)
        self.connect_button.grid(row=0, column=6, padx=2, pady=1)
        ttk.Button(frame, text="连接安卓桥接",
                   command=self.connect_android_bridge).grid(row=0, column=11, padx=(6, 2), pady=1)
        ttk.Label(frame, text="手机 IP").grid(row=0, column=12, padx=(2, 1), pady=1, sticky="e")
        self.android_host_var = tk.StringVar(value=self._ui_settings.get("android_bridge_host", "192.168.1.100"))
        host_entry = ttk.Entry(frame, textvariable=self.android_host_var, width=15)
        host_entry.grid(row=0, column=13, padx=1, pady=1, sticky="w")
        host_entry.bind("<FocusOut>", lambda _e: self._save_ui_settings())
        ttk.Button(frame, text="读参数",
                   command=lambda: self._run_serial_job("读取参数", self.read_configuration)).grid(row=0, column=7, padx=2, pady=1)
        ttk.Button(frame, text="发参数", command=self.send_configuration).grid(row=0, column=8, padx=2, pady=1)
        ttk.Button(frame, text="保存 JSON", command=self.save_strategy_json).grid(row=0, column=9, padx=2, pady=1)
        ttk.Button(frame, text="导入 JSON", command=self.import_strategy_json).grid(row=0, column=10, padx=2, pady=1)
        frame.grid_columnconfigure(14, weight=1)

        ttk.Checkbutton(frame, text="失败自动重试", variable=self.auto_retry_var,
                        command=self._save_ui_settings).grid(row=1, column=0, columnspan=2, padx=2, pady=1, sticky="w")
        ttk.Label(frame, text="次数").grid(row=1, column=2, padx=(2, 1), pady=1, sticky="e")
        retry_count_spin = ttk.Spinbox(
            frame, from_=1, to=20, width=3, textvariable=self.retry_count_var,
            command=self._save_ui_settings)
        retry_count_spin.grid(row=1, column=3, padx=1, pady=1, sticky="w")
        retry_count_spin.bind("<Return>", lambda _event: self._save_ui_settings())
        retry_count_spin.bind("<FocusOut>", lambda _event: self._save_ui_settings())
        ttk.Label(frame, text="间隔 ms").grid(row=1, column=4, padx=(4, 1), pady=1, sticky="e")
        retry_interval_spin = ttk.Spinbox(
            frame, from_=50, to=5000, increment=50, width=5,
            textvariable=self.retry_interval_var, command=self._save_ui_settings)
        retry_interval_spin.grid(row=1, column=5, padx=1, pady=1, sticky="w")
        retry_interval_spin.bind("<Return>", lambda _event: self._save_ui_settings())
        retry_interval_spin.bind("<FocusOut>", lambda _event: self._save_ui_settings())
        ttk.Checkbutton(frame, text="掉线自动重连", variable=self.auto_reconnect_var,
                        command=self._save_ui_settings).grid(row=1, column=6, columnspan=2, padx=2, pady=1, sticky="w")
        self.scan_button = ttk.Button(frame, text="自动扫描连接",
                                      command=lambda: self.scan_and_connect(announce_failure=True))
        self.scan_button.grid(row=1, column=8, columnspan=2, padx=(8, 2), pady=1, sticky="w")
        ttk.Checkbutton(frame, text="插上新串口自动连接", variable=self.port_autoscan_var,
                        command=self._save_ui_settings).grid(row=1, column=10, columnspan=3,
                                                             padx=2, pady=1, sticky="w")

        run_frame = ttk.LabelFrame(self._content, text="运行", padding=3)
        run_frame.pack(fill="x", padx=4, pady=2)
        ttk.Label(run_frame, text="设定基波频率 Hz").grid(row=0, column=0, padx=2, pady=1)
        self.runtime_freq = tk.StringVar(value="0")
        ttk.Entry(run_frame, textvariable=self.runtime_freq, width=8).grid(row=0, column=1, padx=2, pady=1)
        ttk.Button(run_frame, text="设频率", command=self.set_frequency).grid(row=0, column=2, padx=2, pady=1)
        ttk.Button(run_frame, text="停止", command=self.stop_output).grid(row=0, column=3, padx=2, pady=1)
        ttk.Checkbutton(run_frame, text="加减速参数一致", variable=self.accel_decel_same_var,
                        command=self.on_same_strategy_toggle).grid(row=0, column=4, padx=(8, 2), pady=1)
        ttk.Label(run_frame, text="参数分组提交时输出会短暂停止，完成后恢复原频率.",
                  anchor="w").grid(row=0, column=5, padx=4, pady=1, sticky="ew")
        run_frame.grid_columnconfigure(5, weight=1)

        self._build_speed_model_controls()
        self._build_motor_status_panel()
        self._build_global_waveform_controls()

        state_frame = ttk.LabelFrame(self._content, text="实时状态", padding=(4, 2))
        state_frame.pack(fill="x", padx=4, pady=2)
        live_state_label = ttk.Label(state_frame, textvariable=self.live_state_var, anchor="w", justify="left",
                                     wraplength=920)
        live_state_label.pack(fill="x", padx=3, pady=1)
        self._wrap_labels.append((live_state_label, 60))

        segment_frame = ttk.LabelFrame(self._content, text="频段 / 波形", padding=3)
        segment_frame.pack(fill="x", padx=4, pady=2)
        ttk.Button(segment_frame, text="添加段", command=self.add_segment).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="删除段", command=self.delete_segment).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="刷新曲线", command=self.refresh_curves).pack(side="left", padx=2, pady=1)
        self.vofa_button = ttk.Button(segment_frame, text="VOFA+", command=self.start_vofa_stream)
        self.vofa_button.pack(side="left", padx=(8, 2), pady=1)
        ttk.Label(segment_frame, text="遥测周期ms").pack(side="left", padx=(6, 1), pady=1)
        self.vofa_interval_var = tk.IntVar(value=self._ui_settings.get(
            "vofa_interval_ms", VOFA_INTERVAL_DEFAULT_MS))
        interval_box = ttk.Spinbox(segment_frame, from_=VOFA_INTERVAL_MIN_MS, to=VOFA_INTERVAL_MAX_MS,
                                   width=5, textvariable=self.vofa_interval_var,
                                   command=self.on_vofa_interval_changed)
        interval_box.pack(side="left", padx=1, pady=1)
        # The Spinbox command only fires on the arrow buttons; typed values need
        # an explicit commit too, otherwise the rate silently stays at the old one.
        interval_box.bind("<Return>", lambda _event: self.on_vofa_interval_changed())
        interval_box.bind("<FocusOut>", lambda _event: self.on_vofa_interval_changed())
        ttk.Button(segment_frame, text="实时波形与速度", command=self.open_waveform_window).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="三相电流/母线电压", command=self.open_current_waveform_window).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="磁链轨迹", command=self.open_flux_window).pack(side="left", padx=2, pady=1)
        ttk.Label(segment_frame, text="控制命令优先", anchor="w").pack(side="left", padx=4, pady=1)

    def _load_ui_settings(self):
        """Load operator controls from the Python-embedded settings module."""
        defaults = dict(DEFAULT_UI_SETTINGS)
        defaults["notch_frequency_rates"] = dict(DEFAULT_UI_SETTINGS["notch_frequency_rates"])
        saved = getattr(embedded_settings, "UI_SETTINGS", {})
        if isinstance(saved, dict):
            defaults.update({key: saved[key] for key in defaults if key in saved})
        if not isinstance(defaults.get("notch_frequency_rates"), dict):
            defaults["notch_frequency_rates"] = {}
        return defaults

    def _save_ui_settings(self):
        """Best-effort settings save; never let storage errors affect the link."""
        try:
            return self._save_ui_settings_impl()
        except Exception as exc:
            # This outer guard also covers Tk variable access failures, not just
            # filesystem errors. Settings persistence is never a prerequisite
            # for keeping a successfully established serial connection alive.
            try:
                self.log(f"[WARN] 保存上位机设置失败（不影响串口通信）：{exc}")
            except Exception:
                pass
            return False

    def _save_ui_settings_impl(self):
        """Collect and persist visible controls and lever dynamics."""
        settings = dict(getattr(self, "_ui_settings", {}) or {})
        try:
            settings["android_bridge_host"] = self.android_host_var.get().strip()
        except (AttributeError, tk.TclError):
            pass
        try:
            settings["port_autoscan"] = bool(self.port_autoscan_var.get())
        except (AttributeError, tk.TclError):
            pass
        try:
            settings["gain"] = round(float(self.gain_entry_var.get().strip()), 2)
        except (AttributeError, ValueError, tk.TclError):
            try:
                settings["gain"] = round(float(self.gain_var.get()), 2)
            except (AttributeError, ValueError, tk.TclError):
                settings["gain"] = 1.0
        try:
            settings["wave_window_ms"] = int(round(float(self.wave_window_ms_var.get().strip())))
        except (AttributeError, ValueError, tk.TclError):
            settings["wave_window_ms"] = 10
        try:
            settings["vofa_interval_ms"] = self.vofa_interval_ms()
        except (AttributeError, TypeError, ValueError, tk.TclError):
            settings["vofa_interval_ms"] = VOFA_INTERVAL_DEFAULT_MS
        window = getattr(self, "current_waveform_window", None)
        if window is not None and window.winfo_exists():
            for key, variable in (("current_window_ms", "window_ms_var"),
                                  ("current_telemetry_ms", "telemetry_ms_var")):
                try:
                    settings[key] = int(round(float(getattr(window, variable).get().strip())))
                except (AttributeError, ValueError, tk.TclError):
                    pass
            try:
                settings["current_auto_range"] = bool(window.auto_range_var.get())
            except (AttributeError, tk.TclError):
                pass
            try:
                settings["current_range_a"] = float(window.current_range_var.get().strip())
            except (AttributeError, ValueError, tk.TclError):
                pass
            try:
                settings["bus_range_v"] = float(window.bus_range_var.get().strip())
            except (AttributeError, ValueError, tk.TclError):
                pass
        try:
            settings["deadtime_us"] = round(float(self.deadtime_us_var.get().strip()), 6)
        except (AttributeError, ValueError, tk.TclError):
            settings["deadtime_us"] = deadtime_dtg_to_us(DEADTIME_DEFAULT_DTG)
        for attr, key, default in (
            ("ratio_down_rate_var", "ratio_down_rate", "0.500"),
            ("ratio_up_rate_var", "ratio_up_rate", "0.250"),
        ):
            try:
                settings[key] = getattr(self, attr).get().strip()
            except (AttributeError, tk.TclError):
                settings[key] = default
        try:
            baud_value = normalize_baud(self.baud_var.get())
        except (AttributeError, ValueError, tk.TclError):
            baud_value = None
        if baud_value is not None:      # "自动扫描" keeps the last known rate
            settings["baud"] = str(baud_value)
        settings["auto_retry"] = bool(self.auto_retry_var.get())
        settings["auto_reconnect"] = bool(self.auto_reconnect_var.get())
        try:
            settings["retry_count"] = max(1, min(20, int(float(self.retry_count_var.get()))))
        except (AttributeError, ValueError, TypeError, tk.TclError):
            settings["retry_count"] = 3
        try:
            settings["retry_interval_ms"] = int(max(0.0, min(5000.0, float(self.retry_interval_var.get()))))
        except (AttributeError, ValueError, TypeError, tk.TclError):
            settings["retry_interval_ms"] = 400
        rates = getattr(self, "notch_rate_values", None)
        if isinstance(rates, dict) and rates:
            settings["notch_frequency_rates"] = {
                str(int(notch)): round(float(rate), 4)
                for notch, rate in rates.items()
            }
        try:
            save_settings = getattr(embedded_settings, "save_settings", None)
            if not callable(save_settings):
                raise RuntimeError("配置模块未提供 save_settings() 持久化接口")
            # The baud rate is deliberately not written to disk. The program
            # always boots at BAUD_DEFAULT, so a stored value could only
            # contradict that - and a stale one is exactly what made 9600 come
            # back on every launch. It stays in self._ui_settings as live state
            # for this session (auto-reconnect keeps using it).
            persisted = {key: value for key, value in settings.items()
                         if key != "baud"}
            save_settings(ui_settings=persisted)
            self._ui_settings = settings
            return True
        except Exception as exc:
            # Configuration persistence is best-effort. A read-only install
            # directory or a malformed local setting must never tear down an
            # already-established MCU/serial connection.
            try:
                self.log(f"[WARN] 保存上位机嵌入式设置失败（通信连接保持不变）：{exc}")
            except Exception:
                pass
            return False

    def _build_global_waveform_controls(self):
        """Expose the frequently used ratio gain and capture window on the main screen."""
        frame = ttk.LabelFrame(self._content, text="实时波形 / 全局调制比倍率", padding=(5, 3))
        frame.pack(fill="x", padx=4, pady=2)
        ttk.Label(frame, text="GAIN 倍率").grid(row=0, column=0, padx=(2, 3), pady=2, sticky="e")
        ttk.Label(frame, textvariable=self.gain_status_var, width=14).grid(
            row=0, column=1, padx=2, pady=2, sticky="w")
        gain_scale = ttk.Scale(frame, from_=0.0, to=2.0, variable=self.gain_var,
                               command=self._gain_scale_changed, length=190)
        gain_scale.grid(row=0, column=2, padx=3, pady=2, sticky="ew")
        gain_entry = ttk.Entry(frame, textvariable=self.gain_entry_var, width=7)
        gain_entry.grid(row=0, column=3, padx=3, pady=2, sticky="w")
        # No apply button: the slider and the entry take effect immediately.
        # The final value is flushed at once on release / Enter / focus loss.
        gain_scale.bind("<ButtonRelease-1>", lambda _event: self._flush_gain())
        gain_entry.bind("<Return>", lambda _event: self._flush_gain())
        gain_entry.bind("<FocusOut>", lambda _event: self._flush_gain())
        ttk.Label(frame, text="滑条 / 输入即时生效", foreground="#476887").grid(
            row=0, column=4, padx=(2, 12), pady=2, sticky="w")
        ttk.Separator(frame, orient="vertical").grid(row=0, column=5, sticky="ns", padx=5, pady=2)
        ttk.Label(frame, text="波形窗口 (ms)").grid(row=0, column=6, padx=2, pady=2, sticky="e")
        ttk.Spinbox(frame, from_=0, to=100, increment=1, width=6,
                    textvariable=self.wave_window_ms_var).grid(
            row=0, column=7, padx=3, pady=2, sticky="w")
        ttk.Button(frame, text="应用窗口长度", command=self._apply_wave_window_length_from_main).grid(
            row=0, column=8, padx=3, pady=2, sticky="w")
        ttk.Label(frame, text="TIM1 死区 (μs)").grid(
            row=1, column=0, padx=(2, 3), pady=2, sticky="e")
        deadtime_entry = ttk.Entry(frame, textvariable=self.deadtime_us_var, width=8)
        deadtime_entry.grid(row=1, column=1, padx=2, pady=2, sticky="w")
        deadtime_entry.bind("<Return>", lambda _event: self.apply_deadtime())
        ttk.Button(frame, text="应用死区", command=self.apply_deadtime).grid(
            row=1, column=2, padx=3, pady=2, sticky="w")
        ttk.Button(frame, text="读取死区", command=self.read_deadtime).grid(
            row=1, column=3, padx=3, pady=2, sticky="w")
        ttk.Label(frame, textvariable=self.deadtime_status_var).grid(
            row=1, column=4, columnspan=5, padx=(3, 2), pady=2, sticky="w")
        frame.grid_columnconfigure(2, weight=1)

    def _set_deadtime_display(self, dtg: int, actual_us: float):
        self.deadtime_us_var.set(f"{actual_us:.3f}")
        self.deadtime_status_var.set(f"HAL DTG={int(dtg)}，实际 {actual_us:.3f} μs")

    @staticmethod
    def _parse_deadtime_reply(response: str) -> tuple[int, float]:
        fields = response.split(",")
        if len(fields) < 3 or fields[0] not in ("DEADTIME", "OK"):
            raise ValueError(f"死区应答格式不正确：{response}")
        if fields[0] == "OK":
            if len(fields) != 4 or fields[1] != "DEADTIME":
                raise ValueError(f"死区应答格式不正确：{response}")
            dtg_text, ns_text = fields[2], fields[3]
        else:
            if len(fields) != 3:
                raise ValueError(f"死区应答格式不正确：{response}")
            dtg_text, ns_text = fields[1], fields[2]
        dtg = int(dtg_text)
        actual_us = int(ns_text) / 1000.0
        if not 0 <= dtg <= 255:
            raise ValueError(f"固件返回非法 DTG：{dtg}")
        return dtg, actual_us

    def apply_deadtime(self):
        """Convert operator-entered microseconds to HAL DTG and apply it."""
        if not self._require_serial():
            return
        try:
            requested_us = float(self.deadtime_us_var.get().strip())
            dtg, predicted_us = deadtime_us_to_dtg(requested_us)
            command = f"DEADTIME,SET,{dtg}"
            response = self.send_one(command, timeout=1.5)
            if not response.startswith("OK,DEADTIME,"):
                raise RuntimeError(response or self._no_response_hint(command))
            applied_dtg, actual_us = self._parse_deadtime_reply(response)
            self._set_deadtime_display(applied_dtg, actual_us)
            self._ui_settings["deadtime_us"] = actual_us
            self._save_ui_settings()
            self.log(f"[INFO] 死区请求 {requested_us:.3f} μs -> HAL DTG={dtg}；"
                     f"固件实际 {actual_us:.3f} μs（公式预期 {predicted_us:.3f} μs）。")
        except Exception as exc:
            self.log(f"[ERROR] 死区设置失败：{exc}")
            self._report_serial_error("死区设置失败", exc)

    def read_deadtime(self, *, quiet: bool = False):
        if not self._require_serial():
            return False
        try:
            response = self.send_one("DEADTIME,GET", timeout=1.0, log_io=not quiet)
            if not response.startswith("DEADTIME,"):
                raise RuntimeError(response or self._no_response_hint("DEADTIME,GET"))
            dtg, actual_us = self._parse_deadtime_reply(response)
            # May be reached from the connect worker; never write Tk from there.
            self._ui_on_main(self._set_deadtime_display, dtg, actual_us)
            self._ui_settings["deadtime_us"] = actual_us
            if not quiet:
                self.log(f"[INFO] 当前死区：HAL DTG={dtg}，实际 {actual_us:.3f} μs。")
            return True
        except Exception as exc:
            if not quiet:
                self.log(f"[ERROR] 读取死区失败：{exc}")
                self._report_serial_error("读取死区失败", exc)
            return False

    def _apply_wave_window_length_from_main(self):
        try:
            value = int(round(float(self.wave_window_ms_var.get().strip())))
            if not 0 <= value <= 100:
                raise ValueError("波形显示窗口必须在 0～100 ms 之间。")
            self.wave_window_ms_var.set(str(value))
            window = self.waveform_window
            if window is not None and window.winfo_exists():
                window._window_length_changed()
            self._save_ui_settings()
            self.log(f"[INFO] 波形显示窗口已设为 {value} ms")
        except (ValueError, tk.TclError) as exc:
            messagebox.showerror("波形窗口设置无效", str(exc), parent=self)

    def _load_speed_model_settings(self):
        """Load train-speed parameters from the Python-embedded settings module."""
        defaults = dict(DEFAULT_SPEED_MODEL_SETTINGS)
        saved = getattr(embedded_settings, "SPEED_MODEL_SETTINGS", {})
        if isinstance(saved, dict):
            defaults.update({key: saved[key] for key in defaults if key in saved})
        return defaults

    def _build_speed_model_controls(self):
        frame = ttk.LabelFrame(self._content, text="列车速度估算参数", padding=(5, 3))
        frame.pack(fill="x", padx=4, pady=2)
        settings = self._speed_model_settings
        self.speed_frequency_display_var = tk.StringVar(value="0.000 Hz")
        self.speed_estimate_display_var = tk.StringVar(value="估算速度：0.0 km/h")
        self.speed_pole_count_var = tk.StringVar(value=str(settings["pole_count"]))
        self.speed_slip_percent_var = tk.StringVar(value=str(settings["slip_percent"]))
        self.speed_drive_teeth_var = tk.StringVar(value=str(settings["driving_gear_teeth"]))
        self.speed_driven_teeth_var = tk.StringVar(value=str(settings["driven_gear_teeth"]))
        self.speed_wheel_diameter_var = tk.StringVar(value=str(settings["wheel_diameter_m"]))

        fields = [
            ("当前基波频率", self.speed_frequency_display_var, None, 12),
            ("电机极数", self.speed_pole_count_var, 5, 5),
            ("转差率 (%)", self.speed_slip_percent_var, 6, 6),
            ("主动齿轮齿数", self.speed_drive_teeth_var, 6, 6),
            ("从动齿轮齿数", self.speed_driven_teeth_var, 6, 6),
            ("车轮直径 (m)", self.speed_wheel_diameter_var, 6, 6),
        ]
        col = 0
        for label, variable, entry_width, label_width in fields:
            ttk.Label(frame, text=label).grid(row=0, column=col, padx=(3, 1), pady=2, sticky="e")
            col += 1
            if entry_width is None:
                ttk.Label(frame, textvariable=variable, width=label_width,
                          font=("TkDefaultFont", 9, "bold")).grid(
                    row=0, column=col, padx=(0, 6), pady=2, sticky="w")
            else:
                ttk.Entry(frame, textvariable=variable, width=entry_width).grid(
                    row=0, column=col, padx=(0, 6), pady=2, sticky="w")
            col += 1

        ttk.Label(frame, textvariable=self.speed_estimate_display_var,
                  font=("TkDefaultFont", 9, "bold")).grid(
            row=1, column=0, columnspan=4, sticky="w", padx=4, pady=(1, 2))
        ttk.Button(frame, text="应用 / 保存速度参数", command=self.apply_speed_model_settings).grid(
            row=1, column=col - 1, sticky="e", padx=4, pady=(1, 2))
        speed_hint_label = ttk.Label(frame,
                  text="模型：基波频率 × 电机极数、转差率、齿轮齿数比及车轮直径估算；车轮直径用于将轮转速换算为 km/h。",
                  foreground="#5b6570", wraplength=900, justify="left")
        speed_hint_label.grid(row=2, column=0, columnspan=col, sticky="w", padx=4, pady=(0, 2))
        self._wrap_labels.append((speed_hint_label, 60))
        frame.grid_columnconfigure(col, weight=1)
        self._update_speed_model_display()

    def _build_motor_status_panel(self):
        """Encoder-measured speed and hardware BKIN protection status.

        The panel is read-only apart from the acknowledge / PPR controls. All
        values come from the firmware's ENC,INFO and FAULT,INFO replies, so the
        displayed RPM is an actual encoder measurement, not the frequency-based
        train-speed estimate shown in the panel above.
        """
        frame = ttk.LabelFrame(self._content, text="电机状态与保护 (编码器 / BKIN)", padding=(5, 3))
        frame.pack(fill="x", padx=4, pady=2)

        self.motor_rpm_var = tk.StringVar(value="实测转速：-- rpm")
        self.motor_position_var = tk.StringVar(value="位置：-- count")
        self.motor_index_var = tk.StringVar(value="Z 相：--")
        self.motor_ppr_var = tk.StringVar(value=str(self._ui_settings.get("encoder_ppr", 1000)))
        self.protection_state_var = tk.StringVar(value="保护状态：未连接")
        self.protection_detail_var = tk.StringVar(value="故障计数：-- | BKIN：-- | 放电：--")

        ttk.Label(frame, textvariable=self.motor_rpm_var,
                  font=("TkDefaultFont", 11, "bold"),
                  foreground="#1d4ed8").grid(row=0, column=0, columnspan=2,
                                             sticky="w", padx=4, pady=1)
        self.protection_state_label = ttk.Label(
            frame, textvariable=self.protection_state_var,
            font=("TkDefaultFont", 10, "bold"))
        self.protection_state_label.grid(
            row=1, column=0, columnspan=2, sticky="w", padx=4, pady=1)
        ttk.Label(frame, textvariable=self.protection_detail_var).grid(
            row=2, column=0, columnspan=2, sticky="w", padx=4, pady=1)

        ttk.Label(frame, textvariable=self.motor_position_var).grid(
            row=0, column=2, sticky="w", padx=(10, 2), pady=1)
        ttk.Label(frame, textvariable=self.motor_index_var).grid(
            row=1, column=2, sticky="w", padx=(10, 2), pady=1)

        ttk.Label(frame, text="编码器 PPR").grid(row=2, column=2, sticky="e", padx=(10, 1), pady=1)
        ppr_spin = ttk.Spinbox(frame, from_=1, to=20000, width=7,
                               textvariable=self.motor_ppr_var)
        ppr_spin.grid(row=2, column=3, sticky="w", padx=(0, 4), pady=1)
        ttk.Button(frame, text="设置 PPR", command=self.apply_encoder_ppr).grid(
            row=2, column=4, padx=2, pady=1)
        ttk.Button(frame, text="清除故障", command=self.clear_fault).grid(
            row=2, column=5, padx=2, pady=1)
        self.fault_ack_button = ttk.Button(frame, text="确认 BKIN 解除", command=self.clear_fault)
        self.fault_ack_button.grid(row=2, column=6, padx=2, pady=1)

        hint = ttk.Label(frame,
            text="实测转速来自 TIM4 正交编码器；BKIN 触发后硬件在纳秒级封锁 PWM，若要严格锁存（仅手动确认才解除）可将 FAULT,DEBOUNCE 设为 0。",
            foreground="#5b6570", wraplength=900, justify="left")
        hint.grid(row=3, column=0, columnspan=7, sticky="w", padx=4, pady=(1, 2))
        self._wrap_labels.append((hint, 60))
        frame.grid_columnconfigure(0, weight=1)

    def apply_encoder_ppr(self):
        """Send the operator-configured pulses-per-revolution to the firmware."""
        if not self._require_serial():
            return
        try:
            ppr = int(self.motor_ppr_var.get().strip())
            if not 1 <= ppr <= 20000:
                raise ValueError("PPR 必须在 1～20000 范围内")
            response = self.send_one(f"ENC,PPR,{ppr}")
            if not response.startswith("OK,ENC,PPR,"):
                raise RuntimeError(response or self._no_response_hint(f"ENC,PPR,{ppr}"))
            self._ui_settings["encoder_ppr"] = str(ppr)
            self._save_ui_settings()
            self.log(f"[INFO] 编码器 PPR 已设为 {ppr}")
        except Exception as exc:
            self._report_serial_error("设置编码器 PPR 失败", exc)

    def clear_fault(self):
        """Acknowledge a latched BKIN fault, then refresh the status panel."""
        if not self._require_serial():
            return
        try:
            response = self.send_one("FAULT,CLEAR")
            if not response.startswith("OK,FAULT,CLEAR"):
                raise RuntimeError(response or self._no_response_hint("FAULT,CLEAR"))
            self.log("[INFO] 保护锁存已确认清除")
            self.after(120, self._poll_protection_status)
        except Exception as exc:
            self._report_serial_error("清除故障失败", exc)

    def current_speed_frequency_hz(self):
        snapshot = getattr(self, "_latest_telemetry", None)
        if snapshot is not None:
            values, sample_time = snapshot
            if len(values) == 10 and max(0.0, time.monotonic() - sample_time) < 3.0:
                try:
                    value = float(values[0])
                    if math.isfinite(value) and value >= 0.0:
                        return value
                except (TypeError, ValueError):
                    pass
        try:
            value = float(self.runtime_freq.get().strip())
            if math.isfinite(value) and value >= 0.0:
                return value
        except (AttributeError, tk.TclError, TypeError, ValueError):
            pass
        return 0.0

    def estimate_speed_kmh(self, fundamental_hz=None):
        frequency = self.current_speed_frequency_hz() if fundamental_hz is None else float(fundamental_hz)
        return estimate_train_speed_kmh(
            frequency,
            int(self.speed_pole_count_var.get().strip()),
            float(self.speed_slip_percent_var.get().strip()),
            int(self.speed_drive_teeth_var.get().strip()),
            int(self.speed_driven_teeth_var.get().strip()),
            float(self.speed_wheel_diameter_var.get().strip()),
        )

    def apply_speed_model_settings(self):
        try:
            # Run the complete validation path before storing user settings.
            self.estimate_speed_kmh(self.current_speed_frequency_hz())
            settings = {
                "pole_count": int(self.speed_pole_count_var.get().strip()),
                "slip_percent": float(self.speed_slip_percent_var.get().strip()),
                "driving_gear_teeth": int(self.speed_drive_teeth_var.get().strip()),
                "driven_gear_teeth": int(self.speed_driven_teeth_var.get().strip()),
                "wheel_diameter_m": float(self.speed_wheel_diameter_var.get().strip()),
            }
            save_settings = getattr(embedded_settings, "save_settings", None)
            if not callable(save_settings):
                raise RuntimeError("配置模块未提供 save_settings() 持久化接口")
            save_settings(speed_model_settings=settings)
            self._speed_model_settings = settings
            self._update_speed_model_display()
            self._refresh_all_notch_accelerations()
            self.log("[INFO] 列车速度估算参数已应用并保存到 PC/embedded_settings.py")
        except Exception as exc:
            messagebox.showerror("速度参数保存失败", str(exc), parent=self)

    def _update_speed_model_display(self):
        if not hasattr(self, "speed_frequency_display_var"):
            return
        frequency = self.current_speed_frequency_hz()
        self.speed_frequency_display_var.set(f"{frequency:.3f} Hz")
        try:
            speed = self.estimate_speed_kmh(frequency)
            self.speed_estimate_display_var.set(f"估算速度：{speed:.1f} km/h")
        except (ValueError, TypeError, OverflowError):
            self.speed_estimate_display_var.set("估算速度：检查速度参数")

    @staticmethod
    def normalized_voltage_ratio(mode_id, modulation_ratio, waveform_id=0):
        """Calculate the displayed voltage ratio locally in the Windows client.

        STM32 sends only raw modulation ratio m, mode ID and waveform ID; it
        does not calculate or transmit a voltage percentage. SPWM sine is the
        100% reference. THI_SINE (SVPWM-equivalent) uses 2/sqrt(3), square is
        127.3%, and switch-angle mode displays the actual m without clipping.
        """
        try:
            mode = int(mode_id)
            waveform = int(waveform_id)
            raw_ratio = float(modulation_ratio)
        except (TypeError, ValueError, OverflowError):
            mode, waveform, raw_ratio = -1, 0, 0.0
        if not math.isfinite(raw_ratio):
            raw_ratio = 0.0

        if mode == 3:  # SQUARE: 固件上报等效电压比 m；斩波占空比 D = m*pi/4。
            return max(0.0, raw_ratio)
        if mode in (2, 5):  # CHM and DTC expose the commanded ratio directly.
            return max(0.0, raw_ratio)

        if waveform == 6:  # THI_SINE: SVPWM-equivalent third-harmonic injection.
            return max(0.0, raw_ratio) * (2.0 / math.sqrt(3.0))
        if waveform == 7:  # THI_TRIANGLE: firmware gain 74099/65536 = 1.130661.
            return max(0.0, raw_ratio) * (74099.0 / 65536.0)
        # SPWM and the DPWM variants retain the sine fundamental amplitude.
        return max(0.0, raw_ratio)

    def _poll_protection_status(self):
        """Best-effort poll of encoder speed and BKIN protection state.

        Uses the same non-blocking transaction discipline as the live-state
        poll: if the link is busy with an operator command, skip this cycle
        rather than blocking the GUI or contending for the serial lock.
        """
        if self.ser is None or not getattr(self.ser, "is_open", False):
            self._encoder_status = None
            self._fault_status = None
            self._render_motor_status()
            return
        # 串口句柄 open 不等于握手完成：后台正在 HELLO/INIT/读参数时，
        # 协议确认标志仍为 False，此时写 ENC,INFO 会撞上握手事务并在
        # 串口驱动层写超时。以握手完成作为唯一门禁，从源头避免并发写。
        if (not self._protocol_confirmed or not self._handshake_done
                or self._link_dead or self._connect_busy() or self._control_pending):
            return
        if getattr(self, "_protection_poll_running", False):
            return
        if (self._udp_enabled or
                (self.waveform_window is not None and
                 getattr(self.waveform_window, "continuous", False))):
            # Keep the waveform stream unharmed; a later poll will catch up.
            return
        # 一次 ENC,INFO + FAULT,INFO 在链路上最长等 0.3 s。这段时间放在 Tk
        # 主线程就是可见掉帧，所以事务整体交给后台线程，结果再回主线程应用。
        # 串口事务锁由工作线程自己在同一线程内获取并释放。原来的写法是主线程
        # 拿锁、工作线程释放：threading.RLock 只允许持有它的线程释放，跨线程
        # release() 会抛 RuntimeError 且锁永不解锁——锁一旦泄漏，后台的读取参数、
        # 波特率切换、重连握手等 send_one 全部永久阻塞，同时轮询与操作命令失去
        # 互斥、互相抢应答，表现为「卡顿」和「尚未收到实时参数」。
        self._protection_poll_running = True
        try:
            threading.Thread(target=self._protection_poll_worker, daemon=True,
                             name="poll-protection").start()
        except RuntimeError:
            self._protection_poll_running = False

    def _protection_poll_worker(self):
        """后台拿锁后执行两个状态查询，结果交回主线程解析与渲染。"""
        if not self._serial_transaction_lock.acquire(blocking=False):
            self._protection_poll_running = False
            return
        replies = None
        try:
            replies = {
                "enc": self._send_one_unlocked("ENC,INFO", timeout=0.15, log_io=False),
                "fault": self._send_one_unlocked("FAULT,INFO", timeout=0.15, log_io=False),
            }
        except Exception as exc:
            self.log(f"[WARN] 编码器/故障状态查询失败：{exc}")
        finally:
            self._serial_transaction_lock.release()
            self._protection_poll_running = False
        if replies is None:
            return
        try:
            self.after(0, self._apply_protection_replies, replies)
        except (tk.TclError, RuntimeError):
            pass

    def _apply_protection_replies(self, replies):
        enc = getattr(self, "_parse_encoder_info_reply", None)
        fault = getattr(self, "_parse_fault_info_reply", None)
        enc_reply = replies.get("enc", "")
        fault_reply = replies.get("fault", "")
        if enc is not None:
            parsed = enc(enc_reply)
            if parsed is not None:
                self._encoder_status = parsed
        if fault is not None:
            parsed = fault(fault_reply)
            if parsed is not None:
                prev = self._fault_status
                self._fault_status = parsed
                latched, bkin_active, count = parsed[0], parsed[1], parsed[2]
                if latched and (prev is None or not prev[0] or prev[2] != count):
                    self._log_fault_event(
                        f"硬件 BKIN 保护动作：故障 #{count}，"
                        f"{'故障电平仍有效' if bkin_active else '故障电平已恢复'}。"
                        "输出已由硬件封锁，请排查后点击“清除故障”。")
                elif prev is not None and prev[0] and not latched:
                    self._log_fault_event("BKIN 故障锁存已解除，重新使能输出前请确认驱动状态。")
        self._render_motor_status()

    @staticmethod
    def _parse_encoder_info_reply(response: str):
        fields = (response or "").split(",")
        # ENC,INFO,position,rpm,index,ppr,valid
        if len(fields) != 7 or fields[:2] != ["ENC", "INFO"]:
            return None
        try:
            position = int(fields[2])
            rpm = int(fields[3])
            index = int(fields[4])
            ppr = int(fields[5])
            valid = int(fields[6]) != 0
        except ValueError:
            return None
        return (rpm, position, index, ppr, valid, time.monotonic())

    @staticmethod
    def _parse_fault_info_reply(response: str):
        fields = (response or "").split(",")
        # FAULT,INFO,latched,bkin_active,count,discharging,last_ms,debounce_ms,now_ms
        if len(fields) != 9 or fields[:2] != ["FAULT", "INFO"]:
            return None
        try:
            latched = int(fields[2]) != 0
            bkin_active = int(fields[3]) != 0
            count = int(fields[4])
            discharging = int(fields[5]) != 0
            last_ms = int(fields[6])
            debounce_ms = int(fields[7])
            now_ms = int(fields[8])
        except ValueError:
            return None
        return (latched, bkin_active, count, discharging, last_ms, debounce_ms, now_ms)

    def _log_fault_event(self, text: str):
        """Rate-limited fault banner so a repeating fault cannot flood the log."""
        now = time.monotonic()
        if text != self._last_fault_banner or (now - self._last_fault_notice) > 2.0:
            self.log("[FAULT] " + text)
            self._last_fault_banner = text
            self._last_fault_notice = now

    def _handle_fault_event_line(self, line: str):
        """React immediately to unsolicited FAULT,BKIN / RELEASED events."""
        if line == "FAULT,BKIN" or line.startswith("FAULT,DETAIL,"):
            self._log_fault_event("检测到 BKIN 硬件保护动作，输出已封锁。")
            self.after(80, self._poll_protection_status)
        elif line.startswith("FAULT,RELEASED,"):
            self._log_fault_event("BKIN 故障已恢复，锁存自动解除。")
            self.after(80, self._poll_protection_status)

    def _render_motor_status(self):
        """Copy the thread-safe snapshots into Tk variables on the GUI thread."""
        if not hasattr(self, "motor_rpm_var"):
            return
        enc = self._encoder_status
        if enc is None:
            self.motor_rpm_var.set("实测转速：-- rpm")
            self.motor_position_var.set("位置：-- count")
            self.motor_index_var.set("Z 相：--")
        else:
            # ENC,INFO 的最后一个字段是"收到应答的时刻"（time.monotonic 时间戳），
            # 不是已经过去的秒数。直接把它当 age 比较，等于拿开机时长去和 2 s 比，
            # 所以状态条会永远显示"延迟 11670s"——那个数字其实就是系统运行了多久。
            rpm, position, index, ppr, valid, stamp = enc
            age = max(0.0, time.monotonic() - stamp)
            direction = "正转" if rpm > 0 else ("反转" if rpm < 0 else "静止")
            suffix = "" if age < 3.0 else f" | 状态 {age:.0f}s 前"
            self.motor_rpm_var.set(
                f"实测转速：{rpm:+d} rpm（{direction}） | PPR={ppr}{suffix}"
                if valid else f"实测转速：{rpm:+d} rpm（{direction}） | PPR={ppr}（采样中）")
            self.motor_position_var.set(f"位置：{position} count")
            self.motor_index_var.set(f"Z 相计数：{index}")

        fault = self._fault_status
        if fault is None:
            self.protection_state_var.set("保护状态：未获取")
            self.protection_detail_var.set("故障计数：-- | BKIN：-- | 放电：--")
            self.protection_state_label.configure(foreground="#5b6570")
            return
        latched, bkin_active, count, discharging, last_ms, debounce_ms, now_ms = fault
        if latched:
            state = "保护状态：故障锁存（输出封锁）"
            color = "#b91c1c"
        elif bkin_active:
            state = "保护状态：BKIN 电平有效（硬件封锁中）"
            color = "#b45309"
        elif discharging:
            state = "保护状态：母线放电中（输出停止）"
            color = "#b45309"
        else:
            state = "保护状态：正常"
            color = "#15803d"
        self.protection_state_var.set(state)
        self.protection_state_label.configure(foreground=color)
        if last_ms:
            elapsed = max(0, (int(now_ms) - int(last_ms))) / 1000.0
            fault_text = f"{elapsed:.1f}s 前"
        else:
            fault_text = "无记录"
        self.protection_detail_var.set(
            f"故障计数：{count} | BKIN：{'有效(低)' if bkin_active else '正常(高)'} | "
            f"放电：{'是' if discharging else '否'} | 最近故障：{fault_text}")

    def _schedule_live_state_poll(self, delay_ms=500):
        old_id = getattr(self, "_live_poll_after_id", None)
        if old_id is not None:
            try:
                self.after_cancel(old_id)
            except tk.TclError:
                pass
        try:
            self._live_poll_after_id = self.after(delay_ms, self._poll_live_state)
        except tk.TclError:
            self._live_poll_after_id = None

    def _poll_live_state(self):
        self._live_poll_after_id = None
        try:
            if not self.winfo_exists():
                return
            if self.ser is None or not getattr(self.ser, "is_open", False):
                self.live_state_var.set("串口未连接；连接单片机后将刷新实时状态。")
            elif self._link_dead:
                self.live_state_var.set("串口链路已中断；正在后台自动重连……")
            else:
                snapshot = self._latest_telemetry
                # Stale telemetry must not park the status strip on a passive
                # "waiting" line and leave the link completely idle. Fall through
                # to the STATE,GET poll below so the panel stays live.
                # 判定阈值必须大于固件在重载流下的遥测周期（100 ms）留出
                # 抖动余量，否则每次载波突发都会闪一条"延迟"提示。这里的
                # 阈值只用于决定"还画不画这一帧"，不是故障判据。
                telemetry_fresh = (snapshot is not None and len(snapshot[0]) == 10
                                   and (time.monotonic() - snapshot[1]) < 3.0)
                if telemetry_fresh:
                    values, sample_time = snapshot
                    age = max(0.0, time.monotonic() - sample_time)
                    (f_hz, ratio, mode_id, waveform_id, carrier_hz,
                     iu, iv, iw, vbus, temp_c) = values
                    mode = self.describe_mode_id(int(round(mode_id)))
                    wf_id = int(round(waveform_id))
                    waveform = WAVEFORM_FROM_ID.get(wf_id, f"未知波形({wf_id})")
                    # 原来阈值 2.0 s 低于固件满载时的 100 ms 周期抖动余量，
                    # 加上每次重订阅的往返占用，状态条会常驻一条"遥测延迟"。
                    # 这里只在真正掉队时标注，并且用"数据为 X 秒前"而不是
                    # 故障口吻——它只是缓存陈旧，不是链路故障。
                    freshness = "" if age < 1.5 else f" | 数据为 {age:.1f} s 前"
                    display_voltage_ratio = self.normalized_voltage_ratio(int(round(mode_id)), ratio, wf_id)
                    carrier_seg = self._carrier_display_segment(
                        int(round(mode_id)), waveform, f_hz, carrier_hz)
                    self.live_state_var.set(
                        f"基波 {f_hz:.3f} Hz | 电压={display_voltage_ratio:.4f} ({display_voltage_ratio * 100.0:.1f}%) | "
                        f"策略 {mode} |{carrier_seg} "
                        f"Iu/Iv/Iw={iu:.3f}/{iv:.3f}/{iw:.3f} A | "
                        f"母线 {vbus:.3f} V | IPM 温度 {format_temperature(temp_c)}{freshness}")
                else:
                    wave_active = (self.waveform_window is not None and
                                   getattr(self.waveform_window, "continuous", False))
                    # A dead VOFA stream must not disable the passive fallback:
                    # waveform/UDP consumers need the numeric strip too, and the
                    # only way to recover it without a restart is STATE,GET.
                    if self._udp_enabled or wave_active:
                        self.live_state_var.set("串口已连接；等待数值遥测，正在后台补取状态。")
                    # 句柄 open 不等于握手完成：HELLO/INIT 期间
                    # _handshake_done 为 False。此时任何写入都会撞上后台
                    # 握手事务，所以在源头跳过，不依赖写超时兜底。
                    if not self._protocol_confirmed or not self._handshake_done:
                        self.live_state_var.set(
                            "串口已连接；正在后台重连……"
                            if self._link_dead else "串口已连接；正在后台建立连接……")
                        return
                    # 没有波形窗口时，interaction_widgets 的 VOFA 看门狗不会
                    # 运行，于是"切波特率时被 VOFA,0 关掉的流""板子复位后
                    # 丢掉的订阅"这两类断流没有任何人负责恢复，数值面板只能
                    # 靠 STATE,GET 顶着，状态条就会长期显示"数据为 X 秒前"。
                    # 主线程在数值真正断流时补一次重订阅，把这条路径补齐。
                    if time.monotonic() - getattr(self, "_last_vofa_telemetry_time", 0.0) > 3.0:
                        self.refresh_telemetry_subscription(reason="数值遥测中断")
                    # STATE,GET is matched by the existing protocol dispatcher.
                    # Never block the GUI waiting for a transaction the
                    # background connect/config worker may hold for several
                    # seconds: try the lock without waiting and simply skip
                    # this poll when the link is busy.
                    # 一次 STATE,GET 最坏要等 0.12 s，放在 Tk 主线程就是可见
                    # 掉帧；事务交给后台线程，解析与显示回到主线程执行。
                    if not self._control_pending:
                        try:
                            threading.Thread(target=self._state_get_worker, daemon=True,
                                             name="poll-state").start()
                        except RuntimeError:
                            pass
        except tk.TclError:
            return
        except Exception as exc:
            self.log(f"[WARN] 实时状态刷新失败：{exc}")
        finally:
            if self.winfo_exists():
                self._update_speed_model_display()
                # 后台握手期间 _poll_protection_status 会在入口自行跳过，
                # 不再往正在握手的串口写 ENC,INFO。
                if not getattr(self, "_motor_status_poll_count", 0):
                    self._motor_status_poll_count = 0
                self._motor_status_poll_count += 1
                if self._motor_status_poll_count >= 2:
                    self._motor_status_poll_count = 0
                    self._poll_protection_status()
                self._schedule_live_state_poll(500)

    def _state_get_worker(self):
        """后台取一次实时状态帧；结果交回主线程解析。"""
        if not self._serial_transaction_lock.acquire(blocking=False):
            return
        response = ""
        try:
            response = self._send_one_unlocked("STATE,GET", timeout=0.12, log_io=False)
        except Exception:
            response = ""
        finally:
            self._serial_transaction_lock.release()
        try:
            self.after(0, self._apply_state_get_reply, response)
        except (tk.TclError, RuntimeError):
            pass

    def _apply_state_get_reply(self, response):
        if not response.startswith("STATE,"):
            # 单次查询没拿到应答，只能说明这一次事务没拿到，不能推出「单片机
            # 不发遥测」——链路可能正被后台参数读取或手机端命令占用。只有连续
            # 多次（约 3 s）都拿不到 STATE 帧，才说明固件侧确实没有回遥测，
            # 这时才写诊断信息。原来的写法把一次空应答直接判成故障，就是
            # 「刚连上就报尚未收到实时参数」的直接来源。
            misses = getattr(self, "_state_poll_misses", 0) + 1
            self._state_poll_misses = misses
            if misses >= 6:
                self.live_state_var.set("串口已连接；尚未收到实时参数，请检查单片机遥测或启用 VOFA+。")
            return
        self._state_poll_misses = 0
        fields = response.split(",")
        if len(fields) != 12:
            self.live_state_var.set("串口已连接；状态帧格式不匹配，等待下一帧实时参数。")
            return
        try:
            freq_hz = int(fields[1]) / FREQ_SCALE
            direction = "反转 U-W-V" if int(fields[2]) else "前进 U-V-W"
            mode_id = int(fields[3])
            waveform_id = int(fields[4])
            ratio = int(fields[5]) / RATIO_SCALE
            raw_carrier_parameter = int(fields[6]) / FREQ_SCALE
            if mode_id == 2:
                self._latest_switchangle_bank_id = int(round(raw_carrier_parameter))
            else:
                self._latest_switchangle_bank_id = None
            carrier_hz = carrier_frequency_from_parameter(
                freq_hz, mode_id, raw_carrier_parameter)
            mode = self.describe_mode_id(mode_id)
            waveform = WAVEFORM_FROM_ID.get(waveform_id, "未知波形")
            currents = [int(fields[i]) / 1000.0 for i in (7, 8, 9)]
            vbus = int(fields[10]) / 1000.0
            temp_c = ntc_temperature_c(float(fields[11]))
            temperature = format_temperature(temp_c)
            # Keep the strip/speed model alive when VOFA rows stop arriving.
            # This is a display fallback only: it must NOT touch
            # _last_vofa_telemetry_time, otherwise the re-subscribe watchdog
            # would believe the numeric stream recovered.
            self._latest_telemetry = (
                (freq_hz, ratio, mode_id, waveform_id, carrier_hz,
                 currents[0], currents[1], currents[2], vbus, temp_c),
                time.monotonic(),
            )
            display_voltage_ratio = self.normalized_voltage_ratio(mode_id, ratio, waveform_id)
            carrier_seg = self._carrier_display_segment(
                mode_id, waveform, freq_hz, carrier_hz, raw_carrier_parameter)
            self.live_state_var.set(
                f"基波 {freq_hz:.3f} Hz | 电压={display_voltage_ratio:.4f} ({display_voltage_ratio * 100.0:.1f}%) | "
                f"策略 {mode} |{carrier_seg} "
                f"Iu/Iv/Iw={currents[0]:.3f}/{currents[1]:.3f}/{currents[2]:.3f} A | "
                f"母线 {vbus:.3f} V | IPM 温度 {temperature} | 方向 {direction}")
        except (ValueError, IndexError):
            self.live_state_var.set("串口已连接；状态帧无法解析，等待下一帧实时参数。")

    def set_frequency(self):
        """Set the requested fundamental frequency on the connected controller."""
        if not self._require_serial():
            return
        try:
            freq_x10 = scaled(self.runtime_freq.get(), FREQ_SCALE, "运行基波频率")
            if freq_x10 < 0 or freq_x10 > FREQ_MAX_X10:
                raise ValueError("运行频率必须在 0～20000 Hz 范围内")
            command = f"FREQ,SET,{freq_x10}"
            response = self.send_one(command)
            if not response.startswith("OK,FREQ,SET,"):
                raise RuntimeError(response or self._no_response_hint(command))
            fields = response.split(",")
            if len(fields) == 4 and fields[3].isdigit():
                self.runtime_freq.set(unscale(fields[3], FREQ_SCALE))
        except Exception as exc:
            self._report_serial_error("设置频率失败", exc)

    def stop_output(self):
        """Stop output and synchronize the displayed frequency to zero if accepted."""
        if not self._require_serial():
            return
        try:
            response = self.send_one("STOP")
            if response != "OK,STOP":
                raise RuntimeError(response or self._no_response_hint("STOP"))
            self.runtime_freq.set("0")
        except Exception as exc:
            self._report_serial_error("停止输出失败", exc)

    @staticmethod
    def _notch_label(notch):
        labels = {
            0: "紧急制动", 1: "B8", 2: "B7", 3: "B6", 4: "B5", 5: "B4",
            6: "B3", 7: "B2", 8: "B1", 9: "滑行", 10: "惰行",
            11: "P1", 12: "P2", 13: "P3", 14: "P4", 15: "P5",
        }
        return labels.get(int(notch), f"级位{notch}")

    def _speed_slope_kmh_per_hz(self):
        """Linear train-speed coefficient used to convert d(f)/dt to equivalent acceleration."""
        args = (
            int(self.speed_pole_count_var.get().strip()),
            float(self.speed_slip_percent_var.get().strip()),
            int(self.speed_drive_teeth_var.get().strip()),
            int(self.speed_driven_teeth_var.get().strip()),
            float(self.speed_wheel_diameter_var.get().strip()),
        )
        v0 = estimate_train_speed_kmh(0.0, *args)
        v1 = estimate_train_speed_kmh(1.0, *args)
        slope = v1 - v0
        if not math.isfinite(slope) or slope <= 0.0:
            raise ValueError("当前车辆参数无法得到有效的频率—速度换算系数。")
        return slope

    def _build_handle_rate_tab(self):
        """Configure the coast ratio ramp and each handle position's slew rate."""
        page = ttk.Frame(self.notebook, padding=5)
        self.notebook.add(page, text="手柄级位 / 加速度")

        # Coast affects modulation ratio only, so keep its controls just above the
        # per-notch acceleration table rather than on a separate, tall tab.
        ratio_ramp_frame = ttk.LabelFrame(page, text="滑行挡调制比升降斜坡", padding=(5, 3))
        ratio_ramp_frame.pack(fill="x", padx=2, pady=(0, 4))
        ttk.Label(ratio_ramp_frame, text="调制比下降速度 (/s)").grid(
            row=0, column=0, sticky="w", padx=3, pady=2)
        ttk.Entry(ratio_ramp_frame, textvariable=self.ratio_down_rate_var, width=8).grid(
            row=0, column=1, sticky="w", padx=3, pady=2)
        ttk.Label(ratio_ramp_frame, text="恢复速度 (/s)").grid(
            row=0, column=2, sticky="w", padx=(10, 3), pady=2)
        ttk.Entry(ratio_ramp_frame, textvariable=self.ratio_up_rate_var, width=8).grid(
            row=0, column=3, sticky="w", padx=3, pady=2)
        ttk.Button(ratio_ramp_frame, text="应用滑行斜坡速度",
                   command=self.send_ratio_ramp_rates).grid(
            row=0, column=4, padx=(8, 3), pady=2, sticky="w")
        ratio_ramp_hint = ttk.Label(ratio_ramp_frame,
                  text="滑行挡保持基波频率不变，调制比按下降速度降至 0；离开滑行挡后按恢复速度升至目标值。",
                  justify="left", wraplength=900)
        ratio_ramp_hint.grid(
            row=1, column=0, columnspan=5, sticky="w", padx=3, pady=(0, 2))
        self._wrap_labels.append((ratio_ramp_hint, 80))

        notch_hint = ttk.Label(
            page,
            text="各级位独立设置频率变化率或等效加速度；编辑任意一栏会自动换算另一栏。",
            wraplength=900, justify="left"
        )
        notch_hint.pack(anchor="w", padx=3, pady=(0, 4))
        self._wrap_labels.append((notch_hint, 80))
        # Keep every notch editable even on a short display; the table itself scrolls.
        # The table is taller than the notebook viewport, so place it in a vertical
        # scroller instead of silently clipping the lower braking/traction levels.
        scroll_area = ttk.Frame(page)
        scroll_area.pack(fill="both", expand=True, pady=(0, 2))
        # Do not let the embedded 16-row table force the scroll container to its
        # full natural height; otherwise lower action buttons can be pushed outside
        # the notebook viewport on short screens.
        scroll_area.pack_propagate(False)
        table_canvas = tk.Canvas(scroll_area, highlightthickness=0, borderwidth=0)
        table_scrollbar = ttk.Scrollbar(scroll_area, orient="vertical", command=table_canvas.yview)
        table_canvas.configure(yscrollcommand=table_scrollbar.set)
        table_scrollbar.pack(side="right", fill="y")
        table_canvas.pack(side="left", fill="both", expand=True)
        table = ttk.LabelFrame(table_canvas, text="16 个手柄位置", padding=5)
        table_canvas_window = table_canvas.create_window((0, 0), window=table, anchor="nw")
        table.bind("<Configure>", lambda _event: table_canvas.configure(
            scrollregion=table_canvas.bbox("all")))
        table_canvas.bind("<Configure>", lambda event: table_canvas.itemconfigure(
            table_canvas_window, width=event.width))
        def _scroll_notch_table(event):
            if getattr(event, "num", None) == 4:
                table_canvas.yview_scroll(-1, "units")
            elif getattr(event, "num", None) == 5:
                table_canvas.yview_scroll(1, "units")
            elif getattr(event, "delta", 0):
                table_canvas.yview_scroll(int(-event.delta / 120), "units")
            return "break"
        table_canvas.bind("<MouseWheel>", _scroll_notch_table)
        table_canvas.bind("<Button-4>", _scroll_notch_table)
        table_canvas.bind("<Button-5>", _scroll_notch_table)
        for col, weight in enumerate((1, 1, 1, 1)):
            table.grid_columnconfigure(col, weight=weight)
        for col, title in enumerate(("手柄级位", "频率变化率 (Hz/s)", "等效加速度 (m/s²)", "控制含义")):
            ttk.Label(table, text=title, font=("TkDefaultFont", 9, "bold")).grid(
                row=0, column=col, padx=5, pady=(2, 4), sticky="w")

        # Initial profile is only a starting point; every active position is
        # independently editable below. No separate P5/B1/emergency bases exist.
        # Values are persisted in the embedded Python settings module;
        # no sidecar JSON file is required.
        defaults = dict(DEFAULT_NOTCH_FREQUENCY_RATES)
        saved_rates = self._ui_settings.get("notch_frequency_rates", {})
        initial_rates = {}
        if isinstance(saved_rates, dict):
            for notch in range(16):
                try:
                    candidate = float(saved_rates.get(str(notch), defaults.get(notch, 0.0)))
                    if math.isfinite(candidate) and abs(candidate) <= 2000.0:
                        initial_rates[notch] = candidate
                    else:
                        initial_rates[notch] = defaults.get(notch, 0.0)
                except (TypeError, ValueError):
                    initial_rates[notch] = defaults.get(notch, 0.0)
        else:
            initial_rates = defaults.copy()
        # Coast controls only the modulation-ratio ramp. The fundamental frequency
        # and its equivalent acceleration are fixed at zero in that handle position.
        initial_rates[9] = 0.0

        self.notch_rate_vars = {}
        self.notch_accel_vars = {}
        self.notch_rate_entries = {}
        self.notch_accel_entries = {}
        for notch in range(16):
            rate = initial_rates.get(notch, defaults.get(notch, 0.0))
            rate_var = tk.StringVar(value=f"{rate:.3f}")
            accel_var = tk.StringVar(value="0.000")
            self.notch_rate_vars[notch] = rate_var
            self.notch_accel_vars[notch] = accel_var
            ttk.Label(table, text=f"{notch:02d}  {self._notch_label(notch)}").grid(
                row=notch + 1, column=0, padx=5, pady=1, sticky="w")
            rate_entry = ttk.Entry(table, textvariable=rate_var, width=13)
            rate_entry.grid(row=notch + 1, column=1, padx=5, pady=1, sticky="w")
            accel_entry = ttk.Entry(table, textvariable=accel_var, width=13)
            accel_entry.grid(row=notch + 1, column=2, padx=5, pady=1, sticky="w")
            self.notch_rate_entries[notch] = rate_entry
            self.notch_accel_entries[notch] = accel_entry
            if notch == 9:
                # Coast controls the ratio ramp; its fundamental frequency intentionally holds.
                rate_entry.configure(state="readonly")
                accel_entry.configure(state="readonly")
            else:
                rate_entry.bind("<KeyRelease>", lambda _event, n=notch: self._sync_accel_from_rate(n))
                rate_entry.bind("<FocusOut>", lambda _event, n=notch: self._sync_accel_from_rate(n))
                accel_entry.bind("<KeyRelease>", lambda _event, n=notch: self._sync_rate_from_accel(n))
                accel_entry.bind("<FocusOut>", lambda _event, n=notch: self._sync_rate_from_accel(n))
            if notch == 0:
                meaning = "最大制动降频"
            elif 1 <= notch <= 8:
                meaning = "制动降频"
            elif notch == 9:
                meaning = "滑行（频率保持；调制比下降）"
            elif notch == 10:
                meaning = "惰行（按本级位设置变化率）"
            else:
                meaning = "牵引升频"
            ttk.Label(table, text=meaning).grid(row=notch + 1, column=3, padx=5, pady=1, sticky="w")

        actions = ttk.Frame(page)
        actions.pack(fill="x", pady=(5, 0))
        ttk.Button(actions, text="应用并保存级位参数",
                   command=self.apply_notch_rate_settings).pack(side="left", padx=(0, 6))
        ttk.Label(actions, text="范围：±2000 Hz/s（固件分辨率 0.1 Hz/s）；滑行挡频率固定保持，调制比按独立速度下降。",
                  foreground="#5b6570").pack(side="left", padx=8)
        self._refresh_all_notch_accelerations()
        self.notch_rate_values = dict(initial_rates)

    def _sync_accel_from_rate(self, notch):
        if self._syncing_notch_values or notch not in self.notch_rate_vars:
            return
        try:
            rate = float(self.notch_rate_vars[notch].get().strip())
            if not math.isfinite(rate):
                return
            accel = rate * self._speed_slope_kmh_per_hz() / 3.6
            self._syncing_notch_values = True
            self.notch_accel_vars[notch].set(f"{accel:.4f}")
        except (ValueError, TypeError, tk.TclError, OverflowError):
            pass
        finally:
            self._syncing_notch_values = False

    def _sync_rate_from_accel(self, notch):
        if self._syncing_notch_values or notch not in self.notch_accel_vars:
            return
        try:
            accel = float(self.notch_accel_vars[notch].get().strip())
            if not math.isfinite(accel):
                return
            rate = accel * 3.6 / self._speed_slope_kmh_per_hz()
            self._syncing_notch_values = True
            self.notch_rate_vars[notch].set(f"{rate:.4f}")
        except (ValueError, TypeError, tk.TclError, OverflowError):
            pass
        finally:
            self._syncing_notch_values = False

    def _refresh_all_notch_accelerations(self):
        for notch in getattr(self, "notch_rate_vars", {}):
            self._sync_accel_from_rate(notch)

    def apply_notch_rate_settings(self):
        try:
            values = {}
            for notch in range(16):
                rate = float(self.notch_rate_vars[notch].get().strip())
                if not math.isfinite(rate) or abs(rate) > 2000.0:
                    raise ValueError(f"{self._notch_label(notch)} 的频率变化率必须在 -2000～2000 Hz/s。")
                values[notch] = rate
            # The glide position must not alter the requested fundamental frequency.
            values[9] = 0.0
            self.notch_rate_vars[9].set("0.000")
            self._sync_accel_from_rate(9)
            self.notch_rate_values = values
            self._refresh_all_notch_accelerations()
            self._save_ui_settings()
            self.log("[INFO] 已应用并保存全部手柄级位变化率/加速度参数。")
            if self.ser is not None and getattr(self.ser, "is_open", False):
                self.send_drive(self._last_drive_notch)
        except (ValueError, TypeError, tk.TclError) as exc:
            messagebox.showerror("级位参数无效", str(exc), parent=self)

    def _build_direction_tab(self):
        # Direction control is embedded beside the traction lever on the same tab.
        return

    def on_direction_change(self, reverse):
        if not self._require_serial():
            return False
        try:
            freq_reply = self.send_one("FREQ,GET")
            if not freq_reply.startswith("FREQ,"):
                raise RuntimeError(freq_reply or self._no_response_hint("FREQ,GET"))
            freq_x10 = int(freq_reply.split(",", 1)[1])
            self.runtime_freq.set(unscale(freq_x10, FREQ_SCALE))
            if freq_x10 != 0:
                raise RuntimeError(
                    f"当前基波频率为 {unscale(freq_x10, FREQ_SCALE)} Hz。方向只能在 0.0 Hz 时切换；请先停车或点击“停止输出”。")
            rate_reply = self.send_one("FREQ,RATE,0")
            if rate_reply != "OK,FREQ,RATE,0":
                raise RuntimeError(rate_reply or self._no_response_hint("FREQ,RATE,0"))
            command = f"DIR,SET,{int(bool(reverse))}"
            response = self.send_one(command)
            if response != f"OK,DIR,SET,{int(bool(reverse))}":
                raise RuntimeError(response or self._no_response_hint(command))
            self._set_direction_display(int(bool(reverse)))
            self.log(f"[INFO] 方向已切换为{'反转 U-W-V' if reverse else '前进 U-V-W'}")
            return True
        except Exception as exc:
            self.log(f"[WARN] 方向切换未执行：{exc}")
            self._report_serial_error("方向切换受限", exc, warning=True)
            return False

    def _set_direction_display(self, reverse):
        self.direction_value = 1 if int(reverse) else 0
        window = getattr(self, "waveform_window", None)
        if window is not None and window.winfo_exists() and hasattr(window, "direction_lever"):
            window.direction_lever.set_value(self.direction_value)
        if hasattr(self, "direction_status_var"):
            self.direction_status_var.set(
                "当前方向：反转（U-W-V，已交换 V/W）" if self.direction_value else "当前方向：前进（U-V-W）")

    def query_direction(self):
        if not self._require_serial():
            return
        try:
            response = self.send_one("DIR,GET")
            fields = response.split(",")
            if len(fields) != 2 or fields[0] != "DIR" or fields[1] not in ("0", "1"):
                raise RuntimeError(response or self._no_response_hint("DIR,GET"))
            self._set_direction_display(int(fields[1]))
        except Exception as exc:
            self._report_serial_error("查询方向失败", exc)

    # ---- live GAIN control (no apply button) --------------------------------
    def _set_gain_display(self, number):
        """Programmatic echo (handshake / readback / successful write)."""
        self._gain_ui_syncing = True
        try:
            self.gain_var.set(number)
            self.gain_entry_var.set(f"{number:.2f}")
            self.gain_status_var.set(f"当前倍率：{number:.2f}")
        finally:
            self._gain_ui_syncing = False

    def _gain_scale_changed(self, value):
        if self._gain_ui_syncing:
            return
        try:
            number = min(2.0, max(0.0, float(value)))
        except (TypeError, ValueError):
            return
        self._gain_ui_syncing = True
        try:
            self.gain_entry_var.set(f"{number:.2f}")
            self.gain_status_var.set(f"当前倍率：{number:.2f}")
        finally:
            self._gain_ui_syncing = False
        self._queue_gain(number)

    def _gain_entry_changed(self, *_args):
        if self._gain_ui_syncing:
            return
        try:
            number = float(self.gain_entry_var.get().strip())
        except (ValueError, AttributeError, tk.TclError):
            return
        if not 0.0 <= number <= 2.0:
            return
        # Only sync the slider and status: rewriting the entry here would fight
        # the user's cursor while they are still typing (e.g. "1." -> "1.5").
        self._gain_ui_syncing = True
        try:
            self.gain_var.set(number)
            self.gain_status_var.set(f"当前倍率：{number:.2f}")
        finally:
            self._gain_ui_syncing = False
        self._queue_gain(number, delay_ms=250)

    def _queue_gain(self, number, delay_ms=120):
        """Debounce live edits; only the newest value reaches the serial link."""
        self._gain_pending = min(2.0, max(0.0, float(number)))
        if self._gain_after_id is not None:
            try:
                self.after_cancel(self._gain_after_id)
            except tk.TclError:
                pass
        self._gain_after_id = self.after(delay_ms, self._flush_gain)

    def _flush_gain(self):
        self._gain_after_id = None
        number = self._gain_pending
        self._gain_pending = None
        if number is None:
            return
        self.send_gain(number)

    def _queue_gain_save(self):
        if getattr(self, "_gain_save_after_id", None) is not None:
            try:
                self.after_cancel(self._gain_save_after_id)
            except tk.TclError:
                pass
        self._gain_save_after_id = self.after(600, self._flush_gain_save)

    def _flush_gain_save(self):
        self._gain_save_after_id = None
        self._save_ui_settings()

    def send_gain(self, gain=None):
        """Single serial entry point for GAIN. The UI applies it live; the
        former '应用倍率' button is gone. gain=None keeps the old entry-based
        behaviour for any external caller."""
        if self.ser is None or not getattr(self.ser, "is_open", False):
            # Offline: keep the local value and persist it, without raising a
            # disconnect popup on every slider move.
            self._queue_gain_save()
            return
        try:
            if gain is None:
                gain = float(self.gain_entry_var.get().strip())
            if not 0.0 <= gain <= 2.0:
                raise ValueError("倍率必须在 0.00～2.00")
            value = int(round(gain * 100))
            response = self.send_one(f"GAIN,{value}")
            if response != f"OK,GAIN,{value}":
                raise RuntimeError(response or self._no_response_hint(f"GAIN,{value}"))
            self._set_gain_display(value / 100.0)
            self._queue_gain_save()
        except Exception as exc:
            self.log(f"[ERROR] 调制比倍率设置失败：{exc}")
            self._report_serial_error("倍率设置失败", exc)

    def _set_traction_lever_display(self, notch):
        self._last_drive_notch = max(0, min(15, int(notch)))
        window = getattr(self, "waveform_window", None)
        if window is not None and window.winfo_exists() and hasattr(window, "traction_lever"):
            window.traction_lever.set_value(self._last_drive_notch)

    def on_drive_notch(self, notch):
        self._set_traction_lever_display(notch)
        self.send_drive(self._last_drive_notch)

    def _lever_rate_x10(self, notch):
        """Return the configured signed frequency slew rate in 0.1 Hz/s units."""
        notch = max(0, min(15, int(notch)))
        if notch == 9:
            return 0  # Coast changes modulation ratio, not the fundamental-frequency target.
        rate_hz_s = float(self.notch_rate_values.get(notch, 0.0))
        if not math.isfinite(rate_hz_s) or abs(rate_hz_s) > 2000.0:
            raise ValueError(f"{self._notch_label(notch)} 的频率变化率必须在 -2000～2000 Hz/s。")
        return int(round(rate_hz_s * 10.0))

    def send_drive(self, notch):
        if not self._require_serial():
            return
        try:
            notch = max(0, min(15, int(notch)))
            rate_x10 = self._lever_rate_x10(notch)
            coast_target = 1 if notch == 9 else 0
            ratio_command = f"RATIO,COAST,{coast_target}"
            ratio_response = self.send_one(ratio_command)
            if ratio_response != f"OK,RATIO,COAST,{coast_target}":
                raise RuntimeError(ratio_response or self._no_response_hint(ratio_command))

            command = f"FREQ,RATE,{rate_x10}"
            response = self.send_one(command)
            expected = f"OK,FREQ,RATE,{rate_x10}"
            if response != expected:
                raise RuntimeError(response or self._no_response_hint(command))
            desc = "升频" if rate_x10 > 0 else "降频" if rate_x10 < 0 else "保持频率"
            self.log(f"[INFO] {desc}速率：{rate_x10 / 10.0:.1f} Hz/s；"
                     f"调制比目标={'0（滑行）' if coast_target else '恢复到当前策略目标'}")
        except Exception as exc:
            self.log(f"[ERROR] 手柄频率变化率命令失败：{exc}")
            self._report_serial_error("手柄频率控制失败", exc)

    def send_ratio_ramp_rates(self):
        """Apply coast-down and post-coast modulation-ratio recovery rates."""
        if not self._require_serial():
            return
        try:
            down = scaled(self.ratio_down_rate_var.get(), 1000, "滑行调制比下降速度")
            up = scaled(self.ratio_up_rate_var.get(), 1000, "离开滑行调制比恢复速度")
            if not (1 <= down <= 5000 and 1 <= up <= 5000):
                raise ValueError("调制比速度范围：0.001～5.000 /s")
            command = f"RATIO,RATE,{down},{up}"
            response = self.send_one(command)
            expected = f"OK,RATIO,RATE,{down},{up}"
            if response != expected:
                raise RuntimeError(response or self._no_response_hint(command))
            self.ratio_down_rate_var.set(f"{down / 1000.0:.3f}")
            self.ratio_up_rate_var.set(f"{up / 1000.0:.3f}")
            self._save_ui_settings()
            self.log(f"[INFO] 滑行调制比下降速度 {down / 1000.0:.3f}/s，恢复速度 {up / 1000.0:.3f}/s")
        except Exception as exc:
            self.log(f"[ERROR] 调制比斜坡速度设置失败：{exc}")
            self._report_serial_error("调制比速度设置失败", exc)

    def _load_offline_poly_model(self):
        """Seed the switch-angle metadata straight from poly_model.c / .h.

        Runs before a board is connected so the editors already show the right
        modulation shape. Once connected, STRATEGY,CATALOG (which the firmware
        builds from the very same tables) takes over.
        """
        try:
            from poly_model_reader import load_switchangle_banks, describe_bank
        except ImportError:
            try:
                from .poly_model_reader import load_switchangle_banks, describe_bank
            except ImportError:
                return
        try:
            banks = load_switchangle_banks()
            if banks and apply_poly_model_banks(banks):
                self.log("[INFO] 已从 Core/Src/poly_model.c 读取开关角模型：" +
                         "；".join(describe_bank(bank) for bank in banks))
        except Exception as exc:  # offline convenience only, never fatal
            self.log(f"[WARN] 未能读取 poly_model：{exc}")

    def vofa_interval_ms(self) -> int:
        """Telemetry period selected in the toolbar, clamped to the firmware range."""
        try:
            value = int(self.vofa_interval_var.get())
        except (AttributeError, TypeError, ValueError):
            return VOFA_INTERVAL_DEFAULT_MS
        return max(VOFA_INTERVAL_MIN_MS, min(VOFA_INTERVAL_MAX_MS, value))

    def _vofa_send(self, enable: bool) -> tuple:
        """Send VOFA,<0|1>[,<ms>] and return (enabled, interval_ms|None).

        The optional rate field is only understood by current firmware. If the
        reply is a VOFA format error the two-field legacy form is retried, so a
        host update can never leave telemetry dead against older firmware.
        """
        interval = self.vofa_interval_ms()
        response = self.send_one(f"VOFA,{1 if enable else 0},{interval}", timeout=1.5)
        if response.startswith("ERR,VOFA"):
            response = self.send_one(f"VOFA,{1 if enable else 0}", timeout=1.5)
        if not response.startswith("OK,VOFA,"):
            raise RuntimeError(response or self._no_response_hint("VOFA"))
        parts = response.split(",")
        try:
            state = int(float(parts[2])) != 0
        except (IndexError, ValueError):
            state = bool(enable)
        try:
            applied = int(float(parts[3]))
        except (IndexError, ValueError):
            applied = None
        return state, applied

    def _update_vofa_button(self):
        button = getattr(self, "vofa_button", None)
        if button is None:
            return
        try:
            button.configure(text="VOFA+ 停止" if self._udp_enabled else "VOFA+ 启动")
        except tk.TclError:
            pass

    def _sync_vofa_state(self):
        """Recover the telemetry state after (re)connecting: VOFA,GET."""
        self._udp_enabled = False
        interval = None
        try:
            response = self.send_one("VOFA,GET", timeout=0.8, log_io=False)
        except Exception:
            response = ""
        if response.startswith("VOFA,"):
            parts = response.split(",")
            try:
                self._udp_enabled = int(float(parts[1])) != 0
                if len(parts) > 2:
                    interval = max(VOFA_INTERVAL_MIN_MS,
                                   min(VOFA_INTERVAL_MAX_MS, int(float(parts[2]))))
            except (IndexError, ValueError, tk.TclError):
                self._udp_enabled = False
        # Widget refresh runs on the GUI thread even when this is reached from
        # the connect worker.
        self._ui_on_main(self._apply_vofa_state_ui, interval)

    def _apply_vofa_state_ui(self, interval):
        if interval is not None:
            try:
                self.vofa_interval_var.set(interval)
            except tk.TclError:
                pass
        self._update_vofa_button()

    def refresh_telemetry_subscription(self, reason="", force=False, interval=None):
        """Re-arm the firmware VOFA stream without ever blocking Tk.

        ``_udp_enabled`` only controls the local UDP mirror. It used to be
        treated as proof that the firmware was still sending, so a board reset
        or another VOFA consumer left the numeric panels blank while the
        button still read ``VOFA+ 停止``. This worker asks the firmware every
        time and re-enables the stream when needed. The serial transaction lock
        is taken non-blocking: a busy link simply schedules a retry instead of
        freezing the GUI for two timeouts.
        """
        if getattr(self, "_telemetry_subscribe_busy", False):
            return
        if self.ser is None or not getattr(self.ser, "is_open", False):
            return
        if not getattr(self, "_protocol_confirmed", False):
            return
        now = time.monotonic()
        if not force and now < getattr(self, "_telemetry_subscribe_retry_at", 0.0):
            return
        self._telemetry_subscribe_busy = True
        # Read the Tk variable before the worker exists: Tk must never be
        # touched from the serial worker thread.
        if interval is None:
            interval = self.vofa_interval_ms()

        def finish(result, error, quiet=False, retry_delay=None):
            def done():
                self._telemetry_subscribe_busy = False
                ok = result.startswith(("VOFA,1", "OK,VOFA,1"))
                if ok:
                    # 订阅成功不代表数据立刻回来，真正的证据只有 MCU 推上来的
                    # 数值行。原来 1.5 s 就复查一次，而复查本身要抢事务锁，
                    # 每抢一次就把 STATE,GET 的兜底挤掉一次，状态条于是长期
                    # 停在"遥测延迟"。5 s 足够让 100 ms 的 VOFA 流自然恢复，
                    # 也不会在链路健康时产生任何可见开销。
                    delay = 5.0
                else:
                    delay = 3.0
                if retry_delay is not None:
                    delay = retry_delay
                self._telemetry_subscribe_retry_at = time.monotonic() + delay
                if not ok and not quiet:
                    detail = error or result or "无应答"
                    self.log(f"[WARN] 数值遥测重订阅失败"
                             f"{'（' + reason + '）' if reason else ''}：{detail}")
            try:
                self.after(0, done)
            except (tk.TclError, RuntimeError):
                done()

        def worker():
            # RLock is thread-affine: acquire AND release in this worker, never
            # in the caller. Taking it non-blocking keeps Tk responsive.
            if not self._serial_transaction_lock.acquire(blocking=False):
                finish("", "", quiet=True, retry_delay=0.4)
                return
            result = ""
            error = ""
            try:
                result = self._send_one_unlocked("VOFA,GET", timeout=0.5,
                                                 log_io=False)
                if result.startswith("VOFA,0") or not result:
                    result = self._send_one_unlocked(
                        f"VOFA,1,{interval}", timeout=1.0, log_io=False)
                    if not result.startswith("OK,VOFA,"):
                        result = self._send_one_unlocked("VOFA,1", timeout=1.0,
                                                         log_io=False)
            except Exception as exc:
                error = str(exc)
            finally:
                self._serial_transaction_lock.release()
            finish(result, error)

        try:
            threading.Thread(target=worker, daemon=True,
                             name="telemetry-resubscribe").start()
        except RuntimeError:
            self._telemetry_subscribe_busy = False
            self._telemetry_subscribe_retry_at = now + 0.4

    def _sync_carrier_lock_state(self):
        """The integer-ratio carrier lock has been removed: carrier is free."""
        return

    def on_vofa_interval_changed(self):
        """Re-send the rate while the stream is running so it takes effect at once."""
        interval = self.vofa_interval_ms()
        self._pending_vofa_interval = interval
        self._ui_settings["vofa_interval_ms"] = interval
        self._save_ui_settings()
        if not getattr(self, "_udp_enabled", False):
            return          # applied the next time the stream is started
        if not self._require_serial():
            return
        try:
            _, applied = self._vofa_send(True)
            if applied is None:
                self.log(f"[WARN] 固件未回送遥测周期（旧固件仅支持默认速率），已请求 {interval} ms。")
            else:
                self.log(f"[INFO] VOFA+ 遥测周期已设为 {applied} ms。")
        except Exception as exc:
            self.log(f"[ERROR] VOFA+ 速率设置失败：{exc}")

    def start_vofa_stream(self):
        if not self._require_serial():
            return
        try:
            wave_open = self.waveform_window is not None and self.waveform_window.winfo_exists()
            current_open = (self.current_waveform_window is not None and
                            self.current_waveform_window.winfo_exists())
            if self._udp_enabled:
                # UDP forwarding is NOT the firmware subscription. Turning the
                # mirror off must not send VOFA,0 while a scope is consuming
                # the same numeric rows; that used to blank the strip even
                # though the button said telemetry was still available.
                if wave_open or current_open:
                    self._udp_enabled = False
                    if wave_open:
                        self.waveform_window._wave_stream_owned = True
                    self.log("[INFO] 已停止 UDP 转发；波形窗口仍需数值遥测，固件 VOFA 保持开启。")
                    self._update_vofa_button()
                    return
                state, _ = self._vofa_send(False)
                self._udp_enabled = bool(state)
                self.log("[INFO] VOFA+ 遥测已停止。")
                self._update_vofa_button()
                return
            state, applied = self._vofa_send(True)
            self._udp_enabled = bool(state)
            self._update_vofa_button()
            rate_note = f"，周期 {applied} ms" if applied is not None else "（固件未回送周期，使用固件默认速率）"
            messagebox.showinfo("VOFA+ UDP 转发",
                                f"遥测已启用{rate_note}。VOFA+ 请监听本机 UDP 端口 1347，并选择 FireWater 格式。")
        except Exception as exc:
            self.log(f"[ERROR] VOFA+ 控制失败：{exc}")
            self._report_serial_error("VOFA+ 控制失败", exc)

    def open_waveform_window(self):
        if self.waveform_window is not None and self.waveform_window.winfo_exists():
            self.waveform_window.lift()
            self.waveform_window.focus_force()
            return
        self.waveform_window = WaveformWindow(self)

    def open_current_waveform_window(self):
        """Open the four-lane Iu/Iv/Iw + Vdc scope (one instance at a time)."""
        if (self.current_waveform_window is not None
                and self.current_waveform_window.winfo_exists()):
            self.current_waveform_window.lift()
            self.current_waveform_window.focus_force()
            return
        self.current_waveform_window = CurrentWaveformWindow(self)

    def open_flux_window(self):
        """Open the stator flux-linkage (α-β locus) window for any modulation."""
        if self.flux_window is not None and self.flux_window.winfo_exists():
            self.flux_window.lift()
            self.flux_window.focus_force()
            return
        self.flux_window = FluxTrajectoryWindow(self)

    def add_wave_stream_subscriber(self, handler):
        if handler not in self._wave_stream_subscribers:
            self._wave_stream_subscribers.append(handler)

    def remove_wave_stream_subscriber(self, handler):
        if handler in self._wave_stream_subscribers:
            self._wave_stream_subscribers.remove(handler)

    def _wave_stream_snapshot(self, started):
        return {
            "started": started,
            "mode_code": self._wave_stream_mode_code,
            "mode_name": self._wave_stream_mode_name,
            "core_clock_hz": self._wave_stream_clock_hz,
            "event_tick_cycles": self._wave_stream_tick_cycles,
        }

    def acquire_wave_stream(self, owner, window_ms=100):
        """Join the shared binary stream, starting it if nobody else owns it.

        Independent of any other window: the flux-locus window calls this
        directly and can run with the line-voltage scope closed. ``window_ms``
        is the caller's DISPLAY window; the firmware only accepts 0..100 for
        this compatibility field, so it is clamped here. (Sending the flux
        window's default 1000 ms used to make the firmware answer
        ERR,CAPTURE,STREAM_WINDOW_RANGE, which is exactly why the flux window
        could not start on its own and appeared to need the waveform window.)
        """
        if owner not in self._wave_stream_users:
            self._wave_stream_users.append(owner)
        if self._wave_stream_active:
            return self._wave_stream_snapshot(False)

        try:
            stream_window = int(round(float(window_ms)))
        except (TypeError, ValueError):
            stream_window = 100
        stream_window = max(0, min(100, stream_window))

        # A stream left running by a previous session makes START answer
        # ALREADY_ACTIVE; stop unconditionally and ignore its reply.
        self.send_nowait("CAPTURE,STREAM,STOP")
        time.sleep(0.02)
        response = self.send_one(f"CAPTURE,STREAM,START,{stream_window}", timeout=1.2)
        fields = response.split(",") if response else []
        if len(fields) != 8 or fields[:4] != ["OK", "CAPTURE", "STREAM", "START"]:
            raise RuntimeError(response or "CAPTURE,STREAM,START 应答超时")
        mode_name = fields[4].upper()
        mode_code = {"NONE": 0, "EVENT": 1, "PWM": 2, "DTC": 3}.get(mode_name)
        if mode_code is None:
            raise RuntimeError(f"固件返回了未知连续波形模式：{mode_name}")
        self._wave_stream_mode_name = mode_name
        self._wave_stream_mode_code = mode_code
        self._wave_stream_clock_hz = max(1.0, float(fields[5]))
        self._wave_stream_tick_cycles = max(1, int(fields[6]))
        self._wave_stream_active = True
        return self._wave_stream_snapshot(True)

    def release_wave_stream(self, owner, *, send_command=True):
        """Leave the shared stream; stop it only when the last user leaves."""
        if owner in self._wave_stream_users:
            self._wave_stream_users.remove(owner)
        if self._wave_stream_users:
            return False                      # another window still needs it
        was_active = self._wave_stream_active
        self._wave_stream_active = False
        if (send_command and was_active and self.ser is not None
                and getattr(self.ser, "is_open", False)):
            try:
                self.send_one("CAPTURE,STREAM,STOP", timeout=0.6, log_io=False)
            except Exception:
                pass
        return True

    def invalidate_wave_stream(self):
        """The link dropped: a fresh connection has no active firmware stream."""
        self._wave_stream_active = False

    def refresh_curves(self):
        """合并同一轮事件里的全部重绘请求：一次输入只画一次曲线。

        十几个编辑器、缩放事件和批量回填都会调用这里；若每次都同步重画三张
        Canvas，输入一个数字就会连续掉帧。after_idle 让它们收敛成一次。
        """
        if getattr(self, "_curves_after_id", None):
            return
        try:
            self._curves_after_id = self.after_idle(self._flush_curves_refresh)
        except tk.TclError:
            self._flush_curves_refresh()

    def _flush_curves_refresh(self):
        self._curves_after_id = None
        if hasattr(self, "curves"):
            self.curves.refresh()

    def _track_active_strategy(self, event):
        widget_path = str(getattr(event, "widget", ""))
        for side, frame in (("accel", getattr(self, "accel_page", None)), ("decel", getattr(self, "decel_page", None))):
            if frame is None:
                continue
            prefix = str(frame)
            if widget_path == prefix or widget_path.startswith(prefix + "."):
                self._active_strategy_side = side
                break

    def _active_strategy(self):
        side = getattr(self, "_active_strategy_side", "accel")
        editors, tabs = self._strategy_parts(side)
        return side, editors, tabs

    def _strategy_parts(self, side):
        if side == "decel":
            return self.decel_editors, self.decel_segment_notebook
        if side == "accel":
            return self.editors, self.accel_segment_notebook
        raise ValueError(f"未知策略方向：{side}")

    def _set_editor_count(self, count, side="accel"):
        if not isinstance(count, int) or not 1 <= count <= MAX_DEVICE_SEGMENTS:
            raise ValueError(f"频段数量必须为 1～{MAX_DEVICE_SEGMENTS}，实际为 {count!r}")
        editors, tabs = self._strategy_parts(side)
        while len(editors) > count:
            editor = editors.pop()
            try:
                tabs.forget(editor)
            except tk.TclError:
                pass
            editor.destroy()
        while len(editors) < count:
            index = len(editors)
            editor = SegmentEditor(tabs, index)
            editor.on_change = lambda ed=editor, which=side: self._on_strategy_editor_change(which, ed)
            editors.append(editor)
            tabs.add(editor, text=f"频段 {index + 1}")
        self._reindex_editors(side)
        if editors:
            selected_index = min(self._last_editor_index.get(side, 0), len(editors) - 1)
            tabs.select(editors[selected_index])
            self._last_editor_index[side] = selected_index

    def _on_strategy_editor_change(self, side, editor):
        if self._syncing_strategies:
            return
        if side == "accel" and self.accel_decel_same_var.get():
            try:
                index = self.editors.index(editor)
            except ValueError:
                index = -1
            if index >= 0 and len(self.decel_editors) == len(self.editors):
                self._syncing_strategies = True
                try:
                    self.decel_editors[index].import_state(editor.export_state())
                finally:
                    self._syncing_strategies = False
            else:
                self._mirror_acceleration_to_deceleration()
        elif side == "decel" and self.accel_decel_same_var.get():
            self._mirror_acceleration_to_deceleration()
        self.refresh_curves()

    def _apply_same_strategy_state(self):
        same = self.accel_decel_same_var.get()
        for editor in self.decel_editors:
            editor.set_editable(not same)

    def _mirror_acceleration_to_deceleration(self):
        if self._syncing_strategies:
            return
        self._syncing_strategies = True
        changed = False
        try:
            self._set_editor_count(len(self.editors), side="decel")
            for src, dst in zip(self.editors, self.decel_editors):
                state = src.export_state()
                # 幂等：状态一致就什么都不做。原来无条件 import_state，写变量
                # 又会触发 30 ms 变更通知，通知再回到这里做一次镜像——形成
                # 约 80 次/秒的自激回路，主线程持续重建控件与布局，界面发顿。
                if dst.export_state() == state:
                    continue
                dst.import_state(state)
                changed = True
        finally:
            self._syncing_strategies = False
        # 控件启停必须每次都对：切换「同一个策略」开关时状态可能完全一致，
        # 但减速度侧的可编辑性仍要跟着开关走。
        self._apply_same_strategy_state()
        if changed:
            self.refresh_curves()

    def on_same_strategy_toggle(self):
        if self.accel_decel_same_var.get():
            self._mirror_acceleration_to_deceleration()
        else:
            self._apply_same_strategy_state()
        self.refresh_curves()

    def _selected_editor_index(self, side=None):
        if side is None:
            side, editors, tabs = self._active_strategy()
        else:
            editors, tabs = self._strategy_parts(side)
        if not editors:
            return 0
        selected = tabs.select()
        for i, editor in enumerate(editors):
            if str(editor) == selected:
                self._last_editor_index[side] = i
                return i
        return min(self._last_editor_index.get(side, 0), len(editors) - 1)

    def _reindex_editors(self, side="accel"):
        editors, tabs = self._strategy_parts(side)
        for i, editor in enumerate(editors):
            editor.index = i
            tabs.tab(editor, text=f"频段 {i + 1}")
            editor.on_change = lambda ed=editor, which=side: self._on_strategy_editor_change(which, ed)
            if side == "decel":
                editor.set_editable(not self.accel_decel_same_var.get())
        if editors:
            self._last_editor_index[side] = min(self._selected_editor_index(side), len(editors) - 1)
        self.refresh_curves()

    def add_segment(self):
        side, editors, tabs = self._active_strategy()
        if self.accel_decel_same_var.get() and side == "decel":
            side = "accel"
            self._active_strategy_side = side
            editors, tabs = self._strategy_parts(side)
        if len(editors) >= MAX_DEVICE_SEGMENTS:
            messagebox.showwarning("无法添加频段", f"当前策略已达到单片机支持的上限 {MAX_DEVICE_SEGMENTS} 段。")
            return
        idx = self._selected_editor_index(side)
        source = editors[idx]
        was_syncing = self._syncing_strategies
        self._syncing_strategies = True
        try:
            state = source.export_state()
            fs, fe = float(state["freq_start"]), float(state["freq_end"])
            mid = round(((fs + fe) / 2.0) * 10.0) / 10.0
            if mid <= fs or mid >= fe or mid - fs < 0.1 or fe - mid < 0.1:
                raise ValueError("该频段宽度不足 0.2 Hz，无法继续拆分。请先调整起止频率。")
            mode = _state_mode(state)
            t = (mid - fs) / (fe - fs)
            right_state = dict(state)
            source_end = fe
            state["freq_end"] = f"{mid:g}"
            right_state["freq_start"] = f"{mid:g}"
            right_state["freq_end"] = f"{source_end:g}"
            if mode == "ASYNC" and CARRIER_LABELS[str(state["carrier_mode"])] == "AUTO":
                cmid = _curve_value(float(state["carrier_start"]), float(state["carrier_end"]), float(state["carrier_exp"]), t)
                state["carrier_end"] = f"{cmid:.6g}"
                right_state["carrier_start"] = f"{cmid:.6g}"
            if RATIO_LABELS[str(state["ratio_mode"])] == "AUTO":
                rmid = _curve_value(float(state["ratio_start"]), float(state["ratio_end"]), float(state["ratio_exp"]), t)
                state["ratio_end"] = f"{rmid:.6g}"
                right_state["ratio_start"] = f"{rmid:.6g}"
            source.import_state(state)
            new_editor = SegmentEditor(tabs, idx + 1)
            new_editor.import_state(right_state)
            new_editor.on_change = lambda ed=new_editor, which=side: self._on_strategy_editor_change(which, ed)
            old_editor_count = len(editors)
            editors.insert(idx + 1, new_editor)
            if idx + 1 >= old_editor_count:
                tabs.add(new_editor, text=f"频段 {idx + 2}")
            else:
                tabs.insert(idx + 1, new_editor, text=f"频段 {idx + 2}")
        except Exception as exc:
            self._syncing_strategies = was_syncing
            messagebox.showerror("添加频段失败", str(exc))
            return
        finally:
            self._syncing_strategies = was_syncing
        self._reindex_editors(side)
        if side == "accel" and self.accel_decel_same_var.get():
            self._mirror_acceleration_to_deceleration()
        tabs.select(editors[min(idx + 1, len(editors) - 1)])
        self.refresh_curves()
        self.log(f"[INFO] 已将{('加速' if side == 'accel' else '减速')}策略频段 {idx + 1} 在 {mid:g} Hz 处分成两段。")

    def delete_segment(self):
        side, editors, tabs = self._active_strategy()
        if self.accel_decel_same_var.get() and side == "decel":
            side = "accel"
            self._active_strategy_side = side
            editors, tabs = self._strategy_parts(side)
        if len(editors) <= 1:
            messagebox.showwarning("无法删除", "至少需要保留一个频段。")
            return
        idx = self._selected_editor_index(side)
        removed = editors[idx]
        was_syncing = self._syncing_strategies
        self._syncing_strategies = True
        try:
            rem_state = removed.export_state()
            rstart, rend = float(rem_state["freq_start"]), float(rem_state["freq_end"])
            if idx > 0:
                prev = editors[idx - 1]
                ps = prev.export_state()
                ps["freq_end"] = f"{rend:g}"
                if _state_mode(ps) == "ASYNC" and _state_mode(rem_state) == "ASYNC":
                    if CARRIER_LABELS[str(ps["carrier_mode"])] == "AUTO":
                        ps["carrier_end"] = rem_state["carrier_end"]
                if RATIO_LABELS[str(ps["ratio_mode"])] == "AUTO":
                    ps["ratio_end"] = rem_state["ratio_end"]
                prev.import_state(ps)
            else:
                nxt = editors[1]
                ns = nxt.export_state()
                ns["freq_start"] = f"{rstart:g}"
                if _state_mode(ns) == "ASYNC" and _state_mode(rem_state) == "ASYNC":
                    if CARRIER_LABELS[str(ns["carrier_mode"])] == "AUTO":
                        ns["carrier_start"] = rem_state["carrier_start"]
                if RATIO_LABELS[str(ns["ratio_mode"])] == "AUTO":
                    ns["ratio_start"] = rem_state["ratio_start"]
                nxt.import_state(ns)
            tabs.forget(removed)
            removed.destroy()
            editors.pop(idx)
        except Exception as exc:
            self._syncing_strategies = was_syncing
            messagebox.showerror("删除频段失败", str(exc))
            return
        finally:
            self._syncing_strategies = was_syncing
        self._reindex_editors(side)
        if side == "accel" and self.accel_decel_same_var.get():
            self._mirror_acceleration_to_deceleration()
        tabs.select(editors[min(idx, len(editors) - 1)])
        self.refresh_curves()
        self.log(f"[INFO] 已删除{('加速' if side == 'accel' else '减速')}策略频段 {idx + 1}；相邻频段已延长以保持频率范围连续。")

    def _build_log(self):
        frame = ttk.LabelFrame(self._content, text="串口日志", padding=5)
        frame.pack(fill="x", padx=8, pady=(3, 8))
        self.log_text = tk.Text(frame, height=8, wrap="word", state="disabled")
        self.log_text.pack(side="left", fill="both", expand=True)
        scrollbar = ttk.Scrollbar(frame, command=self.log_text.yview)
        scrollbar.pack(side="right", fill="y")
        self.log_text.configure(yscrollcommand=scrollbar.set)

    def _ui_on_main(self, callback, *args):
        """Run a Tk update on the GUI thread, wherever the caller runs.

        Serial work is deliberately kept off the GUI thread, so any widget or
        Tk-variable write reached from a worker must be marshalled here;
        touching Tk from a worker thread is what makes the window hang.
        """
        if threading.current_thread() is getattr(self, "_main_thread", None):
            callback(*args)
            return
        try:
            self.after(0, callback, *args)
        except (tk.TclError, RuntimeError):
            pass

    def log(self, text: str):
        if not hasattr(self, "log_text"):
            return
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self._log_impl(text)
        else:
            # Route widget writes through Tk's main thread from worker threads.
            try:
                self.after(0, self._log_impl, text)
            except (tk.TclError, RuntimeError):
                pass

    def _log_impl(self, text: str):
        try:
            self.log_text.configure(state="normal")
            self.log_text.insert("end", text + "\n")
            # Keep the widget bounded: Text insert/reflow cost grows with the
            # line count, so an all-day session used to get progressively
            # slower until the window felt frozen.
            line_count = int(self.log_text.index("end-1c").split(".")[0])
            if line_count > 4000:
                self.log_text.delete("1.0", f"{line_count - 3000}.0")
            self.log_text.see("end")
            self.log_text.configure(state="disabled")
        except (tk.TclError, RuntimeError):
            pass

    def _set_connect_button_text(self, text: str):
        if threading.current_thread() is getattr(self, "_main_thread", None):
            try:
                self.connect_button.configure(text=text)
            except (tk.TclError, RuntimeError):
                pass
        else:
            try:
                self.after(0, lambda: self.connect_button.configure(text=text))
            except (tk.TclError, RuntimeError):
                pass

    def _show_disconnect_notice(self, detail=""):
        """Report a link outage WITHOUT any modal dialog.

        A modal messagebox runs a nested Tk event loop. The watchdog and the
        live-state poll keep firing inside that loop, and every reconnect cycle
        re-armed the one-shot latch, so a Bluetooth drop piled up several
        identical windows and pinned the GUI until each one was dismissed.
        Link outages are routine on SPP; they belong in the log and the status
        strip, never in a dialog.
        """
        self._disconnect_notice_pending = False
        try:
            if not self.winfo_exists():
                return
        except tk.TclError:
            return
        suffix = f"（{detail}）" if detail else ""
        self.log(f"[ERROR] 串口链路已中断{suffix}；后台将按自动重连设置恢复，不再弹窗。")
        try:
            self.live_state_var.set("串口链路已中断；正在后台自动重连……")
        except (tk.TclError, AttributeError, RuntimeError):
            pass

    def _mark_link_disconnected(self, detail=""):
        """Record a link failure and emit the single reconnect event.

        The event starts (at most) one self-limiting reconnect loop. It never
        clears or resets any state, so no timer is needed to unstick anything.
        """
        self._link_dead = True
        # A freshly reopened port has no firmware stream running, even though
        # open windows still hold a reference. Let them re-acquire on recovery.
        self.invalidate_wave_stream()
        if self._user_disconnected:
            return
        # Marshal to the GUI thread: _connect_gen is only ever incremented there,
        # which keeps the monotonic counter race-free by construction.
        try:
            self.after(0, self._request_reconnect)
        except (tk.TclError, RuntimeError):
            pass
        # A failed initial HELLO is reported by the connection workflow itself.
        # Suppress reader-thread alerts until a protocol session has been
        # established, otherwise one failed connect attempt can show two dialogs.
        if getattr(self, "ser", None) is not None and not getattr(self, "_protocol_confirmed", False):
            return
        with self._disconnect_alert_lock:
            if self._disconnect_alerted or self._disconnect_notice_pending:
                return
            self._disconnect_alerted = True
            self._disconnect_notice_pending = True
        try:
            self.after(0, self._show_disconnect_notice, str(detail))
        except (tk.TclError, RuntimeError):
            self._disconnect_notice_pending = False

    def _reset_disconnect_notice(self):
        """Start a new alert episode after the serial handshake succeeds."""
        with self._disconnect_alert_lock:
            self._disconnect_alerted = False
            self._disconnect_notice_pending = False
        # A fresh handshake is definitive proof of life; discard any heartbeat
        # failures accumulated on the previous (now gone) link generation.
        self._clear_probe_streak()

    @staticmethod
    def _looks_like_link_failure(exc):
        message = str(exc).casefold()
        markers = (
            "串口未连接", "串口连接", "未收到应答", "没有应答", "没有回应",
            "未收到任何协议应答", "后未收到应答", "检查连接", "通信链路", "设备没有响应",
            "port is closed", "device reports readiness", "input/output error",
            "no such file or directory", "access is denied", "permissionerror",
            "clear_comm_error", "write failed", "read failed", "disconnected",
        )
        return any(marker in message for marker in markers)

    def _report_serial_error(self, title, exc, *, warning=False):
        """Show operation errors normally, but coalesce all outage errors.

        The dialog is routed through Tk's main thread so this stays safe when
        called from a background reconnect/connect worker.
        """
        serial_open = self.ser is not None and getattr(self.ser, "is_open", False)
        if self._link_dead or not serial_open or self._looks_like_link_failure(exc):
            self._mark_link_disconnected(f"{title}：{exc}")
            self.log(f"[WARN] {title}：{exc}（串口断连提示已合并）")
            return

        def _show_dialog():
            if warning:
                messagebox.showwarning(title, str(exc), parent=self)
            else:
                messagebox.showerror(title, str(exc), parent=self)

        if threading.current_thread() is getattr(self, "_main_thread", None):
            _show_dialog()
        else:
            try:
                self.after(0, _show_dialog)
            except (tk.TclError, RuntimeError):
                pass

    def refresh_ports(self):
        """Enumerate ports on a worker.

        ``serial.tools.list_ports`` on Windows walks the SetupAPI device tree
        and, with a Bluetooth virtual COM port registered, can block for
        hundreds of milliseconds (sometimes seconds) while the BT stack answers.
        Calling it from the GUI thread - at startup, on every 2 s port-watch tick
        and on each scan - is what made the window freeze for no visible reason
        while the MCU was already streaming.
        """
        if list_ports is None:
            self.port_combo.configure(values=[])
            self.log("缺少 pyserial。请运行：python -m pip install pyserial")
            return
        threading.Thread(target=self._refresh_ports_worker, daemon=True,
                         name="port-enum").start()

    def _refresh_ports_worker(self):
        try:
            ports = [port.device for port in list_ports.comports()]
        except Exception as exc:
            self.log(f"[WARN] 枚举串口失败：{exc}")
            return
        self._ui_on_main(self._apply_port_list, ports, None)

    def _apply_port_list(self, ports, keep=None):
        """GUI half: fill the combo, keeping the current choice when possible."""
        try:
            self.port_combo.configure(values=ports)
            current = self.port_var.get()
            if keep and keep in ports:
                self.port_var.set(keep)
            elif ports and current not in ports:
                self.port_var.set(ports[0])
        except tk.TclError:
            pass

    # ---------------------------------------------------------- port autoscan
    def scan_and_connect(self, announce_failure=False):
        """Find the board among ALL existing ports and connect.

        Called from three places, all of which want the same behaviour: the
        startup scan, the toolbar button, and port auto-discovery. NOTHING here
        touches the device tree or the wire - enumeration plus the per-port
        HELLO handshake all happen in ``_scan_connect_worker``. Port enumeration
        alone can block for seconds on a machine with a Bluetooth COM port, and
        doing it here used to freeze the window on every startup.
        """
        if self.ser is not None and getattr(self.ser, "is_open", False):
            self.log("[INFO] 串口已连接，跳过自动扫描。")
            return
        if serial is None or list_ports is None:
            self.log("[WARN] 缺少 pyserial，无法自动扫描串口。请运行：python -m pip install pyserial")
            return
        if self._connect_busy():
            self.log("[INFO] 正在连接中，自动扫描稍后会自动重试。")
            return
        try:
            selected_baud = self._selected_baud()
        except ValueError as exc:
            messagebox.showerror("波特率无效", str(exc), parent=self)
            return
        probe = [int(BAUD_DEFAULT) if selected_baud is None else int(selected_baud)]
        if int(BAUD_DEFAULT) not in probe:
            probe.append(int(BAUD_DEFAULT))
        preferred = self.port_var.get().strip()
        self._user_disconnected = False
        self._autoscan_user_block = False
        self.log("[INFO] 自动扫描：枚举串口并逐个握手……")
        self._begin_connect(self._scan_connect_worker, probe, announce_failure,
                            preferred, role="scan")

    def _scan_connect_worker(self, probe, announce_failure, preferred, my_gen):
        """Enumerate ports and handshake each one; never touches Tk."""
        failures = []
        try:
            try:
                ports = [item.device for item in list_ports.comports()
                         if getattr(item, "device", "")]
            except Exception as exc:
                failures.append(f"枚举串口失败：{exc}")
                ports = []
            if preferred and preferred in ports:
                # Previously used port first, so a restart reconnects instantly.
                ports.remove(preferred)
                ports.insert(0, preferred)
            self._ui_on_main(self._apply_port_list, ports, preferred or None)
            if not ports:
                self.log("[WARN] 没有发现可用串口；插上 USB-UART 后会自动重试。")
                if self._connect_gen == my_gen:
                    self._ui_on_main(self._on_scan_failed, [], announce_failure)
                return
            self.log(f"[INFO] 扫描 {len(ports)} 个串口（{', '.join(ports)}），"
                     f"候选波特率 {probe}")
            for port in ports:
                if self._connect_gen != my_gen:
                    return
                self.log(f"[INFO] 正在尝试 {port} …")
                ok, detail = self._connect_with_retries(
                    port, bauds=probe, attempts=1, interval=0.0,
                    quick=True, connect_gen=my_gen)
                if ok:
                    self._mark_auto_connect_ok()
                    self._ui_on_main(self._on_scan_ok, port)
                    return
                failures.append(f"{port}: {detail}")
        except _ConnectSuperseded:
            return
        except Exception as exc:
            failures.append(str(exc))
            self.log(f"[WARN] 自动扫描异常：{exc}")
        if self._connect_gen == my_gen:
            self._ui_on_main(self._on_scan_failed, failures, announce_failure)

    def _on_scan_ok(self, port):
        self.log(f"[INFO] 自动扫描完成：已连接 {port}")
        self._port_watch_known = set()
        self._port_watch_primed = False

    def _on_scan_failed(self, failures, announce_failure=False):
        if self.ser is not None and getattr(self.ser, "is_open", False):
            return
        detail = "；".join(failures[:4]) if failures else "没有可用串口"
        self.log(f"[WARN] 自动扫描没有找到设备：{detail}")
        if not announce_failure:
            return
        # The operator explicitly asked (startup scan / button), so say so once
        # instead of leaving a silent log line. A disconnect alert already on
        # screen owns the message.
        if self._disconnect_alerted or self._disconnect_notice_pending:
            return
        messagebox.showerror(
            "连接失败",
            "已扫描全部串口和候选波特率，没有收到设备响应。\n"
            "请检查 USB-UART 接线、设备供电，以及固件是否为支持 BAUD 指令的版本。\n\n"
            + "\n".join(failures[:6]))

    def _schedule_port_watch(self, delay_ms=2000):
        try:
            self._port_watch_after_id = self.after(delay_ms, self._port_watch_tick)
        except tk.TclError:
            self._port_watch_after_id = None

    def _port_watch_tick(self):
        """Schedule one port enumeration on a worker, then re-arm.

        The enumeration itself must not run here: on Windows a registered
        Bluetooth COM port makes ``list_ports.comports()`` block for hundreds of
        milliseconds, and a 2 s tick doing that on the GUI thread turned into a
        window that froze for a moment every couple of seconds.
        """
        self._port_watch_after_id = None
        try:
            if not self._port_autoscan_enabled or serial is None or list_ports is None:
                return
            if self._port_watch_busy:
                return
            self._port_watch_busy = True
            threading.Thread(target=self._port_watch_worker, daemon=True,
                             name="port-watch").start()
        except Exception as exc:
            self.log(f"[WARN] 串口监听异常：{exc}")
        finally:
            self._schedule_port_watch()

    def _port_watch_worker(self):
        try:
            ports = {item.device for item in list_ports.comports()
                     if getattr(item, "device", "")}
        except Exception:
            ports = None
        self._ui_on_main(self._port_watch_result, ports)

    def _port_watch_result(self, ports):
        """GUI half: a NEWLY appeared port triggers one autoscan.

        Never fights the operator: a manual "disconnect" and an in-flight
        connect both suppress it, and only an ADDED port is an event - a port
        that stays absent is not retried in a loop.
        """
        self._port_watch_busy = False
        if ports is None:
            return
        if not self._port_watch_primed:
            # First pass only records the baseline, so devices present at
            # launch are handled by the startup scan, not re-scanned here.
            self._port_watch_known = ports
            self._port_watch_primed = True
            return
        added = ports - self._port_watch_known
        self._port_watch_known = ports
        connected = self.ser is not None and getattr(self.ser, "is_open", False)
        if added and not connected and not self._connect_busy() and not self._autoscan_user_block:
            self.log(f"[INFO] 检测到新串口 {', '.join(sorted(added))}，自动扫描连接……")
            self.scan_and_connect()

    def _start_serial_reader(self, connect_gen=None):
        """Start one reader bound to a generation, with its OWN stop signal.

        Each attempt owns a private Event. A stale worker stopping its reader
        can therefore never stop the reader of a newer attempt - the previous
        single shared Event allowed exactly that cross-talk.
        """
        stop = threading.Event()
        thread = threading.Thread(
            target=self._serial_reader_loop, args=(stop, connect_gen),
            daemon=True, name=f"serial-reader-{connect_gen}")
        self._reader_stop = stop
        self._reader_thread = thread
        thread.start()
        return (thread, stop)

    def _stop_serial_reader(self, owned=None):
        """Stop the current reader, or only ``owned`` when a worker passes its
        private handle (so it cannot tear down a newer worker's reader)."""
        if owned is not None:
            thread, stop = owned
        else:
            thread, stop = self._reader_thread, self._reader_stop
        if stop is not None:
            stop.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=0.5)
        if owned is None or self._reader_thread is thread:
            self._reader_thread = None

    def _serial_reader_loop(self, stop, connect_gen=None):
        """Single raw-byte reader that demultiplexes ASCII protocol lines and binary wave frames.

        Self-limiting: a stale generation makes this reader exit on its own, so
        no external cleanup (and no timer) is required to retire it.
        """
        while not stop.is_set():
            if connect_gen is not None and self._connect_gen != connect_gen:
                return
            ser = self.ser
            if ser is None or not getattr(ser, "is_open", False):
                time.sleep(0.02)
                continue
            try:
                waiting = int(getattr(ser, "in_waiting", 0))
                if waiting <= 0:
                    time.sleep(0.001)
                    continue
                data = ser.read(min(waiting, 4096))
            except Exception as exc:
                # A removed/disappeared USB-UART raises here. Emit one bounded
                # disconnect event; the event (not a timer) drives reconnection.
                # A stale reader stays silent so it cannot re-alert for a link
                # that a newer generation now owns.
                if (not stop.is_set()
                        and (connect_gen is None or self._connect_gen == connect_gen)):
                    self._mark_link_disconnected(f"串口读取失败：{exc}")
                    time.sleep(0.005)
                continue
            if data:
                self._process_serial_bytes(data)

    def _process_serial_bytes(self, data: bytes):
        """Decode VESC frames only.

        COMM_PRINT carries command replies / telemetry text; COMM_CUSTOM_APP_DATA
        carries the A5 5A waveform record. No raw ASCII or compact byte reaches
        this point any more, so parsing can be a single byte-wise stream decoder
        that tolerates split and coalesced serial reads.
        """
        if not data:
            return
        self._last_rx_byte_time = time.monotonic()
        # Real inbound traffic is proof of life: cancel any pending heartbeat
        # failure streak so a recovered link never gets declared dead by stale
        # probe failures.
        self._clear_probe_streak()
        frames = self._vesc_parser.feed(data)

        events = []
        for payload in frames:
            if not payload:
                continue
            command = payload[0]
            if command == VESC_COMM_PRINT:
                text = bytes(payload[1:]).decode("ascii", errors="replace")
                for raw_line in text.split("\n"):
                    line = raw_line.strip().replace("\r", "")
                    if line:
                        events.append(("line", line))
                continue
            if command == VESC_COMM_CUSTOM_APP_DATA:
                inner = bytes(payload[1:])
                size, packet = decode_wave_stream_frame(inner, offset=0)
                if size is None or size <= 0 or packet is None:
                    continue
                events.append(("binary", inner[:size]))
                events.append(("packet", packet))

        # Dispatch only after decoding, so a subscriber cannot re-enter the
        # parser while it indexes frame data.
        for kind, item in events:
            if kind == "line":
                self._handle_received_line(item)
                continue
            if kind == "binary":
                try:
                    self.host_bridge.broadcast_binary(item)
                except Exception as exc:
                    self.log(f"[WARN] 波形帧桥接转发失败：{exc}")
                continue
            packet = item
            if packet[0] == WAVE_STREAM_TYPE_CURRENT:
                try:
                    payload = packet[4]
                    now_s = time.monotonic()
                    count = packet[2]
                    for i in range(count):
                        base = i * 8
                        iu = int.from_bytes(payload[base:base + 2], "little", signed=True)
                        iv = int.from_bytes(payload[base + 2:base + 4], "little", signed=True)
                        iw = int.from_bytes(payload[base + 4:base + 6], "little", signed=True)
                        vdv = int.from_bytes(payload[base + 6:base + 8], "little", signed=False)
                        self._current_stream.append(
                            (now_s, iu / 1000.0, iv / 1000.0, iw / 1000.0,
                             vdv / 10.0, packet[1]))
                except (ValueError, IndexError, TypeError):
                    pass
            try:
                self._wave_stream_queue.put_nowait(packet)
            except queue.Full:
                try:
                    self._wave_stream_queue.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._wave_stream_queue.put_nowait(packet)
                except queue.Full:
                    pass
            for subscriber in list(self._wave_stream_subscribers):
                try:
                    subscriber(packet)
                except Exception as exc:
                    self.log(f"[WARN] 波形帧订阅者异常：{exc}")

    def describe_mode_id(self, mode_id: int) -> str:
        """Format live modulation strategy; the concrete CHM bank name is read from firmware."""
        generic_names = {
            0: "异步调制（ASYNC）",
            1: "同步调制（SYNC）",
            2: "开关角调制（CHM）",
            # 方波只显示「方波」字眼，不带英文标注。
            3: "方波",
            # CASCADE is 4 in the internal enum; 255 is the textual PARAM,CASCADE
            # marker. Accept both so a strategy row can never show "未知策略".
            4: "级联调制（CASCADE）",
            # DTC 无载波，改为显示具体磁链轨迹形状（六边形/十八边形/…）。
            5: f"DTC（{self._dtc_flux_type_label()}）",
            255: "级联调制（CASCADE）",
        }
        mode_id = int(mode_id)
        if mode_id == 2:
            bank_name = BANK_NAMES_BY_ID.get(self._latest_switchangle_bank_id)
            if bank_name:
                return f"开关角调制（{bank_name}）"
            return "开关角调制（等待固件策略名）"
        return generic_names.get(mode_id, f"未知策略（ID {mode_id}）")

    def _dtc_flux_type_label(self) -> str:
        """从当前 DTC 策略段的几何设置推导磁链轨迹形状，用于主界面显示。

        固件 DTC 实际只跑 12c+6 内折多边形族或 AUTO 自适应；圆形磁链是上位机
        预览的另一种轨迹，不进固件。因此这里只给出六边形/十八边形等具体形状，
        避免把预览用的圆形误当成设备实际磁链。
        """
        editors = list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", []))
        for editor in editors:
            try:
                mode_var = getattr(editor, "mode_var", None)
                if mode_var is None or mode_var.get() != "磁链滞环（DTC）":
                    continue
                geom = editor.dtc_geometry_mode.get()
                edges_text = (editor.dtc_edges.get() or "").strip().upper()
            except (AttributeError, tk.TclError):
                continue
            if geom == "自动(18Hz 切换 6/18 边)":
                return "自适应磁链(六/十八边)"
            if geom == "频率自适应(12c+6)":
                return "频率自适应磁链"
            # 固定边数：按边数给出具体形状。
            if edges_text in ("", "AUTO", "0"):
                return "自适应磁链"
            try:
                edges = int(edges_text)
            except ValueError:
                return "自适应磁链"
            if edges == 6:
                return "六边形磁链"
            if edges == 18:
                return "十八边形磁链"
            if edges == 30:
                return "三十边形磁链"
            if edges == 42:
                return "四十二边形磁链"
            if edges == 54:
                return "五十四边形磁链"
            if edges == 66:
                return "六十六边形磁链"
            if edges > 6 and (edges - 6) % 12 == 0:
                return f"{edges}边形磁链"
            return f"{edges}边形磁链"
        # 没有 DTC 策略段时退回到固件默认（十八边）。
        return "十八边形磁链"

    def _carrier_display_segment(self, mode_id, waveform, fundamental_hz, carrier_hz, raw_carrier_param=None):
        """构造状态栏的「参考波形 + 载波」片段。

        只有载波调制（异步/同步）才有参考波形与载波信息：
        - 异步（ASYNC）：显示载波频率（Hz）；
        - 同步（SYNC）：显示载波比（分频，如 21分频）；
        - 方波（SQUARE）：固件上报的是真实斩波频率（Hz），显示斩波频率；
        - 开关角/DTC 无载波，返回空串。
        """
        if mode_id == 3:
            # 纯六步（未斩波）时固件上报 0 或等于基波，不占状态栏宽度。
            if carrier_hz and carrier_hz > 0 and abs(carrier_hz - fundamental_hz) > 1e-3:
                return f" 斩波 {carrier_hz:.1f} Hz |"
            return ""
        if mode_id not in (0, 1):
            return ""
        if mode_id == 0:  # 异步调制：载波频率
            return f" 参考波形 {waveform} | 载波 {carrier_hz:.2f} Hz |"
        # 同步调制：载波比（分频）
        if raw_carrier_param is not None:
            ratio = float(raw_carrier_param)
        elif fundamental_hz and fundamental_hz > 0:
            ratio = carrier_hz / fundamental_hz
        else:
            ratio = 0.0
        ratio_text = f"{ratio:g}" if abs(ratio - round(ratio)) > 1e-6 else str(int(round(ratio)))
        return f" 参考波形 {waveform} | 载波比 {ratio_text}分频 |"

    def _strategy_bank_variables(self):
        """Yield all editor StringVars whose values refer to a firmware bank ID."""
        for editor in list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", [])):
            if hasattr(editor, "bank"):
                yield editor.bank
            for tier in getattr(editor, "cascade_tiers", []):
                if hasattr(tier, "bank"):
                    yield tier.bank

    def _apply_firmware_strategy_catalog(self, response: str) -> bool:
        """Populate CHM strategy names from STRATEGY,CATALOG firmware response."""
        fields = (response or "").split(",")
        if len(fields) < 3 or fields[:2] != ["STRATEGY", "CATALOG"]:
            return False
        try:
            count = int(fields[2])
            rest = fields[3:]
            if count < 1 or len(rest) % count != 0:
                return False
            per_bank = len(rest) // count
            # Current firmware reports id,a_num,seg_num.  Strategy names are
            # resolved from the local poly_model.h/.c parser, not duplicated in
            # main.c.  Accept the two older catalog layouts for compatibility.
            if per_bank not in (2, 3, 4):
                return False
            entries = []
            for i in range(count):
                base = i * per_bank
                bank_id = int(rest[base])
                if per_bank == 3:
                    # CP/EP computed banks have no local poly_model entry;
                    # resolve their names from the shared computed catalog.
                    name = (BANK_FROM_ID.get(bank_id)
                            or computed_bank_name(bank_id)
                            or f"固件策略 ID {bank_id}")
                    entries.append((bank_id, name,
                                    int(rest[base + 1]), int(rest[base + 2])))
                elif per_bank == 4:
                    entries.append((bank_id, rest[base + 1],
                                    int(rest[base + 2]), int(rest[base + 3])))
                else:
                    entries.append((bank_id, rest[base + 1]))
            bank_vars = list(self._strategy_bank_variables())
            # Preserve current selected numeric IDs while the human-readable names change.
            old_ids = [ALT_BANK_TO_ID.get(var.get(), 65535) for var in bank_vars]
            set_firmware_bank_catalog(entries)
            self._syncing_strategies = True
            try:
                for variable, bank_id in zip(bank_vars, old_ids):
                    variable.set(ALT_BANK_FROM_ID.get(bank_id, ALT_BANK_AUTO))
                for editor in list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", [])):
                    if hasattr(editor, "refresh_fields"):
                        editor.refresh_fields()
                    for tier in getattr(editor, "cascade_tiers", []):
                        if hasattr(tier, "refresh_fields"):
                            tier.refresh_fields()
            finally:
                self._syncing_strategies = False
            self.refresh_curves()
            # Report only the strategy names resolved from poly_model.h/.c.
            # No per-cycle pulse/angle count is derived: the waveform stream
            # records every real gate edge and anchors on electrical angle 0.
            detail = ", ".join(name for _bank_id, name, *_ in entries)
            self.log("[INFO] 已从固件 poly_model 策略枚举读取开关角策略：" + detail)
            return True
        except (ValueError, TypeError, IndexError):
            return False

    def _handle_received_line(self, line: str):
        # Every firmware line reaches the second host unchanged.
        self.host_bridge.broadcast(line)
        # Unsolicited protection events must refresh the panel even when no
        # command is waiting for a reply.
        if line == "FAULT,BKIN" or line.startswith(("FAULT,DETAIL,", "FAULT,RELEASED,")):
            try:
                self._handle_fault_event_line(line)
            except Exception:
                pass
        if self._is_numeric_telemetry_line(line):
            try:
                values = [float(part.strip()) for part in line.split(",")]
            except ValueError:
                return
            if len(values) != 10:
                return
            mode_id = int(round(values[2]))
            if mode_id == 2:
                self._latest_switchangle_bank_id = int(round(values[4]))
            else:
                self._latest_switchangle_bank_id = None
            values[4] = carrier_frequency_from_parameter(values[0], mode_id, values[4])
            values[9] = ntc_temperature_c(values[9])
            self._latest_telemetry = (tuple(values), time.monotonic())
            self._last_vofa_telemetry_time = self._latest_telemetry[1]
            if self._telemetry_stream_active:
                self._telemetry_stream.append(self._latest_telemetry)
            if self._udp_enabled:
                try:
                    normalized_line = ",".join(f"{value:g}" for value in values)
                    self._udp_socket.sendto((normalized_line + "\n").encode("ascii", errors="ignore"),
                                            (self._udp_host, self._udp_port))
                except OSError:
                    pass
            return
        try:
            self._rx_queue.put_nowait(line)
        except queue.Full:
            try:
                self._rx_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._rx_queue.put_nowait(line)
            except queue.Full:
                pass

    def _clear_rx_queue(self):
        while True:
            try:
                self._rx_queue.get_nowait()
            except queue.Empty:
                return

    # ------------------------------------------------------------------
    # Baud-rate selection, handshake retries and link supervision
    # ------------------------------------------------------------------
    @staticmethod
    def _normalize_baud(text):
        """Whitelist-only baud parsing (see protocol_utils.normalize_baud)."""
        return normalize_baud(text)

    def _selected_baud(self):
        """Numeric baud from the combo, or ``None`` for the auto-scan entry.

        Tk variables may only be read on the GUI thread, so worker threads use
        the last persisted rate instead. Reading ``baud_var`` from the connect
        worker is a cross-thread Tk call, which is exactly what can hang the
        window while a handshake is running.
        """
        if threading.current_thread() is not getattr(self, "_main_thread", None):
            try:
                return self._normalize_baud(self._ui_settings.get("baud", ""))
            except ValueError:
                return None
        return self._normalize_baud(self.baud_var.get())

    def _preferred_baud(self):
        """Last whitelisted rate that worked (persisted), else the default."""
        try:
            candidate = self._normalize_baud(self._ui_settings.get("baud", BAUD_DEFAULT))
        except ValueError:
            candidate = None
        if candidate is not None:
            return candidate
        default = self._normalize_baud(BAUD_DEFAULT)
        self._ui_settings["baud"] = str(default)
        return default

    def _candidate_bauds(self):
        """One rate only for every automatic path: no escalation ladder.

        Previously this returned 9600...921600; when the real-time waveform
        stream saturated the link, the reconnect watchdog walked that list and
        could silently settle on 921600. Automatic connects/reconnects now use
        exactly the rate the operator chose in the combo - which may be 921600
        if they set it by hand - or the 115200 default. The program itself
        never raises the rate; choosing a higher one is a manual action.
        """
        selected = self._selected_baud()
        if selected is None:
            return [int(BAUD_DEFAULT)]
        return [selected]

    def _retry_settings(self):
        """(attempts, interval_seconds) from the toolbar controls."""
        if threading.current_thread() is not getattr(self, "_main_thread", None):
            # Worker threads must not read Tk variables; use the snapshot the
            # GUI thread left behind (defaults on the very first connect).
            try:
                attempts = int(self._ui_settings.get("retry_attempts", 3))
            except (TypeError, ValueError):
                attempts = 3
            try:
                interval = float(self._ui_settings.get("retry_interval", 0.4))
            except (TypeError, ValueError):
                interval = 0.4
            return max(1, min(20, attempts)), max(0.0, min(5.0, interval))
        if not bool(self.auto_retry_var.get()):
            return 1, 0.0
        try:
            attempts = int(float(self.retry_count_var.get()))
        except (ValueError, TypeError, tk.TclError):
            attempts = 3
        try:
            interval = float(self.retry_interval_var.get()) / 1000.0
        except (ValueError, TypeError, tk.TclError):
            interval = 0.4
        settings = (max(1, min(20, attempts)), max(0.0, min(5.0, interval)))
        # Snapshot for worker threads, which cannot read the Tk variables.
        self._ui_settings["retry_attempts"] = settings[0]
        self._ui_settings["retry_interval"] = settings[1]
        return settings

    def _sleep_with_pump(self, seconds: float):
        """Short wait; pumps Tk only when called from the GUI thread.

        The connect/reconnect workers call this too, and Tk must never be
        pumped from a background thread - doing so froze the window during
        retry waits.
        """
        deadline = time.monotonic() + max(0.0, seconds)
        on_main = threading.current_thread() is getattr(self, "_main_thread", None)
        while time.monotonic() < deadline:
            if on_main:
                try:
                    self.update_idletasks()
                except tk.TclError:
                    return
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))

    def _remember_baud(self, baud: int):
        # Just records the rate that was actually established. It must not
        # invent a rate: automatic paths always use _candidate_bauds(), which
        # never escalates, so a value above the default can only come from an
        # explicit operator selection.
        self._ui_settings["baud"] = str(baud)
        self._save_ui_settings()
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self.baud_var.set(str(baud))
        else:
            try:
                self.after(0, self.baud_var.set, str(baud))
            except (tk.TclError, RuntimeError):
                pass

    def _connect_with_retries(self, port: str, bauds=None, attempts=None,
                              interval=None, quick=None, connect_gen=None):
        """Handshake ``port`` across candidate baud rates with N retries each.

        ``quick`` shortens the HELLO timeout so a broad scan stays responsive.
        ``connect_gen`` is the generation id of the owning worker; when a newer
        connect request supersedes it, the handshake raises _ConnectSuperseded.
        Returns (ok, failure_detail).
        """
        if bauds is None:
            bauds = self._candidate_bauds()
        ui_attempts, ui_interval = self._retry_settings()
        if attempts is None:
            attempts = ui_attempts
        if interval is None:
            interval = ui_interval

        # For Bluetooth SPP, the retry loop inside _connect_port_and_handshake
        # already waits on one open COM handle. Do not cycle through baud rates
        # or close/reopen the virtual COM port after a transient RFCOMM delay.
        if self._port_uses_bluetooth_spp(port):
            if not bauds:
                selected = self._selected_baud()
                bauds = [selected if selected is not None else self._preferred_baud()]
            else:
                bauds = [bauds[0]]
            attempts = 1
            interval = 0.0
            self.log("[INFO] 检测到蓝牙 SPP 虚拟串口：保持同一串口句柄等待握手，不进行波特率轮询/反复重开。")

        attempts = max(1, attempts)
        failures = []
        for index, baud in enumerate(bauds):
            is_scan_extra = quick is None and len(bauds) > 1 and index > 0
            fast = (True if quick else is_scan_extra)
            for attempt in range(1, attempts + 1):
                ok, detail = self._connect_port_and_handshake(
                    port, baud, quick=fast, connect_gen=connect_gen)
                if ok:
                    if baud != int(BAUD_DEFAULT):
                        self.log(f"[WARN] 本次握手成功于 {baud} baud，不是默认的 {BAUD_DEFAULT}："
                                 f"固件上电固定回到 {BAUD_DEFAULT}，蓝牙模块也须设成同一速率，"
                                 f"否则下次连接会失败")
                    self._remember_baud(baud)
                    return True, ""
                failures.append(f"{port}@{baud}（第 {attempt}/{attempts} 次）：{detail}")
                if attempt < attempts:
                    self.log(f"[INFO] {port}@{baud} 握手失败，{interval * 1000:.0f} ms 后重试"
                             f"（{attempt}/{attempts}）")
                    self._sleep_with_pump(interval)
        return False, "\n".join(failures[-8:])

    def _close_link_keep_state(self, connect_gen=None):
        """Tear down the port without touching strategy/UI state.

        A background reconnect loop passes its generation: if a newer request
        took over while this worker was between checkpoints, it must not close
        that worker's port or stop that worker's reader. GUI-thread teardown
        (baud switch, user disconnect, shutdown) passes None and owns the link.
        """
        if connect_gen is not None and self._connect_gen != connect_gen:
            return
        owned = (self._reader_thread, self._reader_stop)
        self._stop_serial_reader(owned=owned)
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.invalidate_wave_stream()
        self._protocol_confirmed = False
        self._handshake_done = False
        self._clear_rx_queue()
        with self._wire_rx_lock:
            self._wire_rx_buffer.clear()
            self._vesc_parser.reset()
            self._wire_rx_generation += 1
        self._set_connect_button_text("连接")

    def apply_baudrate(self):
        """Switch the link (MCU + PC) to the rate selected in the combo."""
        try:
            target = self._selected_baud()
        except ValueError as exc:
            messagebox.showerror("波特率无效", str(exc), parent=self)
            return
        if target is None:
            messagebox.showinfo("波特率",
                                f"“{BAUD_AUTO}”只在连接时生效；切换波特率请先选一个具体数值。",
                                parent=self)
            return
        if self.ser is None or not getattr(self.ser, "is_open", False):
            self._remember_baud(target)
            self.log(f"[INFO] 波特率设为 {target}，下次连接时生效")
            return
        # Only this button handler may change the link rate. Any other caller
        # is an automatic path and is rejected by the guard below.
        self._switch_link_baudrate(target, user_requested=True)

    def _switch_link_baudrate(self, target: int, *, user_requested: bool = False):
        # The ONLY path allowed to send BAUD,<rate> is the operator's 切换
        # button. Starting the real-time waveform display, VOFA telemetry, a
        # reconnect or a link watchdog must never change the rate on its own.
        if not user_requested:
            return
        port = getattr(self, "_active_connect_port", "") or self.port_var.get().strip()
        if str(port).upper().startswith("TCP:"):
            messagebox.showinfo("切换波特率",
                                "反向桥接模式下波特率由安卓端管理，请在那边切换。",
                                parent=self)
            return
        previous = int(getattr(self.ser, "baudrate", 0) or self._preferred_baud())
        if target == previous:
            self.log(f"[INFO] 当前已经是 {target}")
            return
        self.log(f"[INFO] 请求单片机把波特率从 {previous} 切到 {target}")
        # Stop best-effort streams first; binary frames would be torn in half.
        for stopper in ("CAPTURE,STREAM,STOP", "VOFA,0"):
            try:
                self.send_one(stopper, timeout=0.4, log_io=False)
            except Exception:
                pass
        try:
            reply = self.send_one(f"BAUD,{target}", timeout=1.5)
        except Exception as exc:
            self._report_serial_error("切换波特率失败", exc)
            self.log(f"[WARN] 发送 BAUD,{target} 失败：{exc}")
            return
        if not reply.startswith("OK,BAUD"):
            reason = reply or "单片机没有应答 BAUD 命令，需要升级到支持 BAUD 指令的固件。"
            # An empty response can coincide with the reader thread detecting
            # unplugged hardware. Route it through the same disconnect latch
            # so this command cannot create a second dialog for that outage.
            if not reply:
                self._report_serial_error("切换波特率失败", RuntimeError(reason))
            else:
                messagebox.showerror("切换波特率失败", reason, parent=self)
            return

        self._close_link_keep_state()
        self._sleep_with_pump(0.15)  # MCU applies the change once its TX is idle
        ok, detail = self._connect_port_and_handshake(port, target)
        tries = 1
        while not ok and bool(self.auto_retry_var.get()) and tries < 3:
            tries += 1
            self.log(f"[INFO] 新波特率握手失败，重试 {tries}/3")
            self._sleep_with_pump(0.4)
            ok, detail = self._connect_port_and_handshake(port, target)
        if ok:
            self._remember_baud(target)
            self.log(f"[INFO] 波特率已切换到 {target}")
            # 切换前为了不把二进制帧撕裂，上面的 stopper 关掉了 CAPTURE 与
            # VOFA。不在这里恢复的话，数值面板只能靠 STATE,GET 兜底，状态条
            # 会长时间停在"数据为 X 秒前"，波形窗也不会自己重开——这正是
            # 用户看到的"老是提示遥测延迟"。
            self.after(150, lambda: self.refresh_telemetry_subscription(
                reason="波特率切换后恢复遥测", force=True))

            def _resume_waveform():
                wave = self.waveform_window
                if wave is None or not getattr(wave, "winfo_exists", lambda: False)():
                    return
                if getattr(wave, "continuous", False):
                    try:
                        wave._auto_start_capture()
                    except Exception:
                        pass
            self.after(500, _resume_waveform)
            return

        self.log(f"[WARN] {target} 握手失败：{detail}")
        if messagebox.askyesno("切换波特率",
                               f"在 {target} 上没有收到 HELLO。是否扫描全部波特率尝试恢复连接？",
                               parent=self):
            ok, detail = self._connect_with_retries(port)
            if ok:
                self.log(f"[INFO] 已在 {self.baud_var.get()} 恢复连接")
                return
        self._report_serial_error(
            "切换波特率失败",
            RuntimeError(f"无法在 {target} 建立连接。单片机会在 3 秒内自动回退到 {previous}，"
                         f"也可重新插拔后点击“连接”重新扫描。\n\n{detail}"))

    def _schedule_link_watchdog(self, delay_ms=1000):
        old_id = getattr(self, "_watchdog_after_id", None)
        if old_id is not None:
            try:
                self.after_cancel(old_id)
            except tk.TclError:
                pass
        try:
            self._watchdog_after_id = self.after(delay_ms, self._link_watchdog)
        except tk.TclError:
            self._watchdog_after_id = None

    def _link_watchdog(self):
        """Heartbeat-only link supervision.

        This timer NEVER resets connection state and NEVER starts a reconnect.
        Its sole job is detecting a *silent* RFCOMM drop (Windows keeps the
        handle 'open'), which no other event can observe. Reconnection is driven
        by the disconnect event itself plus a self-limiting worker loop, so no
        timed self-heal is needed: there is no latch that could get stuck.
        """
        self._watchdog_after_id = None
        try:
            if not self.winfo_exists():
                return
            if self._user_disconnected or not self._auto_reconnect_enabled:
                return
            now = time.monotonic()
            if (self.ser is not None and getattr(self.ser, "is_open", False)
                    and not self._link_dead):
                # A quiet but healthy SPP link is normal. Never declare it dead
                # on silence alone; a one-byte background probe decides. The
                # probe emits a disconnect event; that event owns reconnection.
                self._detect_silent_disconnect(now)
        finally:
            self._schedule_link_watchdog(1500)

    def _detect_silent_disconnect(self, now):
        """A quiet SPP link is not a dead link; verify with a one-byte heartbeat.

        Windows keeps a Bluetooth SPP handle 'open' after RFCOMM drops, so
        ``is_open`` never reports the outage - but the inverter also sends
        nothing at all while no stream/poll is active. Judging by silence alone
        produced a false outage every 4 s, a reconnect, a re-armed dialog latch
        and another outage: the stacked "串口连接中断" windows. A real probe is
        unambiguous and costs two bytes.
        """
        if self.ser is None or not getattr(self.ser, "is_open", False):
            return
        if not self._protocol_confirmed or self._link_dead:
            return
        if now - self._last_rx_byte_time <= self.SILENT_DEAD_SECONDS:
            return
        # Latch-free: an Event that must be cleared in a finally can stay set
        # forever if the probe dies early. Thread liveness needs no cleanup.
        probe = self._probe_thread
        if probe is not None and probe.is_alive():
            return
        self._probe_thread = threading.Thread(
            target=self._link_probe_worker, daemon=True, name="link-probe")
        self._probe_thread.start()

    def _clear_probe_streak(self):
        """Any real traffic proves the link is alive; forget past failures."""
        with self._probe_lock:
            self._probe_fail_streak = 0

    def _note_probe_failure(self, detail: str):
        """Count a failed probe and only declare the link dead after a streak.

        Never treat one miss as an outage: a single HELLO can be lost to a
        waveform frame draining, a parameter dump holding the transaction, or a
        transient RFCOMM hiccup. Requiring N consecutive failures - with ANY
        inbound byte resetting the streak - removes the false disconnects that
        used to arrive while the board was healthy but silent.
        """
        with self._probe_lock:
            self._probe_fail_streak += 1
            streak = self._probe_fail_streak
        if streak < self.PROBE_FAIL_THRESHOLD:
            try:
                self.log(f"[WARN] 链路心跳第 {streak}/{self.PROBE_FAIL_THRESHOLD} 次无应答"
                         f"（{detail}），继续观察，暂不判断连")
            except (tk.TclError, RuntimeError):
                pass
            return
        self._mark_link_disconnected(f"链路心跳连续 {streak} 次失败：{detail}")

    def _link_probe_worker(self):
        try:
            reply = self.send_one("HELLO", timeout=self.PROBE_TIMEOUT, log_io=False)
            if reply == PROTOCOL_HELLO:
                # Reply already refreshed _last_rx_byte_time in the reader.
                self._last_rx_byte_time = time.monotonic()
                self._clear_probe_streak()
            else:
                self._note_probe_failure("心跳无应答")
        except Exception as exc:
            self._note_probe_failure(f"心跳失败：{exc}")

    def _request_reconnect(self):
        """GUI-thread handler for a disconnect event: start at most one loop.

        The guard is derived from thread liveness, not from a stored flag. A
        loop that has ended (for any reason) cannot block a new one, and no
        state is reset here - so this is event handling, not self-healing.
        """
        try:
            if not self.winfo_exists():
                return
        except (tk.TclError, RuntimeError):
            return
        if self._user_disconnected or not self._auto_reconnect_enabled:
            return
        # Only a *live reconnect loop* already covers this outage. If a one-shot
        # connect/scan worker is still alive (e.g. it just failed and emitted
        # this very event), supersede it with the persistent loop. Role lives on
        # the thread object, so it expires with the thread - no latch to clear.
        current = self._connect_thread
        if (current is not None and current.is_alive()
                and getattr(current, "_connect_role", None) == "reconnect"):
            return
        try:
            port = getattr(self, "_active_connect_port", "") or self.port_var.get().strip()
        except (tk.TclError, RuntimeError):
            return
        if not port:
            return
        self.log("[WARN] 串口链路中断，后台尝试自动重连……")
        self._begin_connect(self._reconnect_loop, port, role="reconnect")

    def _sleep_bounded(self, seconds, my_gen):
        """Interruptible, strictly bounded backoff.

        Sliced so a generation change (manual click) or a user disconnect is
        noticed within one slice instead of after a long sleep.
        """
        deadline = time.monotonic() + min(max(seconds, 0.0), 2.0)
        while time.monotonic() < deadline:
            if self._connect_gen != my_gen or self._user_disconnected:
                return False
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
        return self._connect_gen == my_gen

    def _reconnect_loop(self, port, my_gen):
        """Self-limiting reconnect loop - no timer is needed to retire it.

        Exit is structural, never time-based:

          * a newer request increments ``_connect_gen`` -> loop condition fails;
          * the operator disconnects or disables auto-reconnect -> exit;
          * a handshake succeeds -> publish link state and exit.

        Every blocking call is bounded (serial read/write timeouts, HELLO
        deadline, reader join timeout, bounded backoff), so the thread always
        finishes. It holds no busy latch, therefore no path can leave the app
        permanently "connecting" and no timed reset can ever be required.
        """
        backoff = 0.4
        while (self._connect_gen == my_gen
               and not self._user_disconnected
               and self._auto_reconnect_enabled):
            if self.ser is not None:
                # Pass our generation: if a newer request took over in the gap
                # between the loop check and here, leave its link untouched.
                self._close_link_keep_state(connect_gen=my_gen)
            try:
                ok, _detail = self._connect_with_retries(
                    port, bauds=[self._candidate_bauds()[0]], attempts=1,
                    interval=0.0, quick=True, connect_gen=my_gen)
                if not ok and self._connect_gen == my_gen:
                    # Firmware may return at a different baud after a reset. A
                    # full sweep mirrors what a program restart would do.
                    ok, _detail = self._connect_with_retries(
                        port, bauds=list(BAUD_RATES), quick=True,
                        connect_gen=my_gen)
            except _ConnectSuperseded:
                return
            except Exception as exc:
                self.log(f"[WARN] 自动重连异常：{exc}")
                ok = False
            if self._connect_gen != my_gen:
                return
            if ok:
                self._user_disconnected = False
                self._link_dead = False
                self._reset_disconnect_notice()
                self.log(f"[INFO] 自动重连成功：{port} @ {self._ui_settings.get('baud', '?')}")
                return
            if not self._sleep_bounded(backoff, my_gen):
                return
            backoff = min(backoff * 1.5, 2.0)

    def _connect_worker(self, port, my_gen):
        """Background runner for an explicit connect click / startup connect.

        Runs the handshake off the GUI thread so a slow or dead link can never
        freeze Tk's event loop (the original 'cannot reconnect' freeze). A first
        attempt at the selected rate is followed by a full multi-baud scan before
        giving up, so a device that returned at a non-default rate is not
        stranded (this is why a fresh program start always succeeds).
        """
        try:
            if self._connect_gen != my_gen:
                return
            try:
                ok, detail = self._connect_with_retries(port, connect_gen=my_gen)
            except ValueError as exc:
                ok, detail = False, str(exc)
            if not ok and self._connect_gen == my_gen:
                ok, detail = self._connect_with_retries(
                    port, bauds=list(BAUD_RATES), connect_gen=my_gen)
            if self._connect_gen != my_gen:
                return
            if ok:
                self._user_disconnected = False
                self._link_dead = False
                self._reset_disconnect_notice()
                try:
                    self._sync_vofa_state()
                    self.read_deadtime(quiet=True)
                except Exception as exc:  # never fail a handshake over a state query
                    self.log(f"[WARN] 未能同步 VOFA/死区状态：{exc}")
                self.log(f"[INFO] 已在 {port} @ {self._ui_settings.get('baud', '?')} 完成握手")
            else:
                # _report_serial_error raises one disconnect event, whose GUI
                # handler starts the self-limiting reconnect loop (superseding
                # this one-shot worker via the generation counter). No separate
                # retry path is needed here.
                self._report_serial_error(
                    "单片机握手失败", RuntimeError(f"端口 {port} 握手失败：\n{detail}"))
        except _ConnectSuperseded:
            return
        except Exception as exc:
            self.log(f"[WARN] 手动连接异常：{exc}")
        # No finally cleanup: this worker holds no shared busy latch. Superseded
        # work simply returns; liveness is derived from the thread object.

    def _port_uses_bluetooth_spp(self, port: str) -> bool:
        """Best-effort detection of Windows Bluetooth SPP / Linux RFCOMM ports.

        Bluetooth virtual COM ports may open before the RFCOMM link is ready.
        Keep one file handle open while the remote link is establishing rather
        than treating the first short HELLO timeout as a dead UART.
        """
        markers = ("bluetooth", "bthenum", "rfcomm", "jdy-31", "jdy31")
        if any(marker in str(port).lower() for marker in markers):
            return True
        if list_ports is None:
            return False
        # Enumerating ports costs hundreds of milliseconds when a Bluetooth COM
        # port is registered. A scan asks this question once per port, so the
        # uncached version made an N-port scan take N times as long - long
        # enough to look like "the startup scan never connects".
        now = time.monotonic()
        cached = getattr(self, "_bt_probe_cache", None)
        if cached is None or now - cached[0] > 3.0:
            table = {}
            try:
                for info in list_ports.comports():
                    metadata = " ".join(str(getattr(info, field, "") or "")
                                        for field in ("description", "hwid", "manufacturer",
                                                      "product", "interface")).lower()
                    table[str(getattr(info, "device", ""))] = any(
                        marker in metadata for marker in markers)
            except Exception:
                table = {}
            cached = (now, table)
            self._bt_probe_cache = cached
        return cached[1].get(str(port), False)

    def _connect_port_and_handshake(self, port: str, baud: int | None = None,
                                    quick: bool = False,
                                    connect_gen: int | None = None) -> tuple[bool, str]:
        """Open a port and handshake; tolerate asynchronous Bluetooth SPP startup.

        ``candidate`` and ``reader_owned`` are PRIVATE to this attempt. Cleanup
        only ever releases those private objects, and shared link state is
        touched only while this attempt still owns the current generation. A
        stale worker can therefore neither close a newer worker's port nor
        blank the link status that worker just established.
        """
        if serial is None:
            return False, "缺少 pyserial，请运行：python -m pip install pyserial"
        if baud is None:
            baud = self._preferred_baud()
        candidate = None
        reader_owned = None
        try:
            if connect_gen is not None and self._connect_gen != connect_gen:
                raise _ConnectSuperseded("连接被新的连接请求取代")
            self._protocol_confirmed = False
            self._handshake_done = False
            self._clear_rx_queue()
            with self._wire_rx_lock:
                self._wire_rx_buffer.clear()
                self._wire_rx_generation += 1
            self._vesc_parser.reset()
            # A newer connect request superseded this attempt before we even opened
            # the port; abandon immediately so the new worker owns the link.
            if connect_gen is not None and self._connect_gen != connect_gen:
                raise _ConnectSuperseded("连接被新的连接请求取代")
            while True:
                try:
                    self._wave_stream_queue.get_nowait()
                except queue.Empty:
                    break
            # Windows Bluetooth SPP often fails the FIRST CreateFile after an
            # RFCOMM drop with OSError(22, "信号灯超时时间已到") and succeeds on
            # the next attempt. Treating that as a dead port made every auto
            # reconnect fail and left the parameter buttons unusable until the
            # whole program was restarted. Retry the open itself, not just HELLO.
            candidate = None
            open_error = None
            if str(port).upper().startswith("TCP:"):
                # Reverse bridge: the phone owns the serial, PC joins over TCP.
                # Address form: TCP:host:port (e.g. TCP:192.168.1.50:1349).
                try:
                    from bridge_serial import BridgeSerial
                    _addr = str(port)[4:]
                    _host, _port_s = _addr.rsplit(":", 1)
                    candidate = BridgeSerial(_host.strip(), int(_port_s))
                    self.log(f"[INFO] 反向桥接已连接：{_host}:{_port_s}")
                except Exception as exc:
                    open_error = exc
            else:
              for _open_attempt in range(5):
                try:
                    candidate = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                              parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                              timeout=0.15, write_timeout=1.0,
                                              xonxoff=False, rtscts=False, dsrdtr=False)
                    break
                except Exception as exc:
                    open_error = exc
                    time.sleep(0.35)
            if candidate is None:
                raise RuntimeError(f"无法打开连接 {port}：{open_error}")
            candidate.reset_input_buffer()
            candidate.reset_output_buffer()
            if connect_gen is not None and self._connect_gen != connect_gen:
                candidate.close()
                raise _ConnectSuperseded("连接被新的连接请求取代")
            self.ser = candidate
            reader_owned = self._start_serial_reader(connect_gen)
            # If the MCU is already running it starts streaming telemetry (and
            # possibly wave frames) the instant the port opens. Those lines sit
            # ahead of the HELLO reply in the RX queue, so the handshake burned
            # its whole timeout scanning past them and failed - exactly the
            # "restart the PC app while the board is running and it never
            # connects" symptom. Mute the periodic streams, drain what is
            # already queued, then handshake on a quiet link.
            for stopper in ("VOFA,0", "CAPTURE,STREAM,STOP"):
                try:
                    self._write_terminal(stopper)
                except Exception:
                    pass
            time.sleep(0.05)
            try:
                candidate.reset_input_buffer()
            except Exception:
                pass
            self._clear_rx_queue()
            # The open can take ~1.75 s of retries; a newer request may have
            # arrived meanwhile. Bail before the (possibly long) HELLO wait.
            if connect_gen is not None and self._connect_gen != connect_gen:
                raise _ConnectSuperseded("连接被新的连接请求取代")

            is_bluetooth_spp = self._port_uses_bluetooth_spp(port)
            if is_bluetooth_spp:
                # JDY-31 exposes a Bluetooth Classic SPP virtual COM port. On
                # Windows the COM handle can open before RFCOMM/transparent mode
                # is ready. Re-opening it after a short timeout often restarts
                # that negotiation, so retry HELLO on this same handle.
                handshake_budget_s = 5.0 if quick else 12.0
                retry_interval_s = 0.25
                deadline = time.monotonic() + handshake_budget_s
                attempt = 0
                last_response = ""
                while time.monotonic() < deadline:
                    if connect_gen is not None and self._connect_gen != connect_gen:
                        raise _ConnectSuperseded("连接被新的连接请求取代")
                    attempt += 1
                    remaining = deadline - time.monotonic()
                    response = self.send_one(
                        "HELLO", timeout=min(0.75, max(0.10, remaining)),
                        log_io=(attempt == 1 or attempt % 4 == 0))
                    if response == PROTOCOL_HELLO:
                        break
                    if response:
                        last_response = response
                    remaining = deadline - time.monotonic()
                    if remaining > 0:
                        time.sleep(min(retry_interval_s, remaining))
                else:
                    if last_response:
                        raise RuntimeError(
                            f"JDY-31 蓝牙 SPP 已打开，但在 {handshake_budget_s:.0f} 秒内"
                            f"没有收到匹配的 HELLO；最后收到：{last_response!r}。"
                            "请确认蓝牙串口已处于连接/透传状态。")
                    raise RuntimeError(
                        f"JDY-31 蓝牙 SPP 串口已打开，但 {handshake_budget_s:.0f} 秒内"
                        "没有收到单片机 HELLO 应答。上位机已在同一次 COM 打开期间持续重试；"
                        "请检查蓝牙是否仍显示已连接，以及模块 TXD/RXD 与单片机是否交叉连接。")
            else:
                hello_timeout = 0.35 if quick else 1.0
                response = self.send_one("HELLO", timeout=hello_timeout)
                if not response:
                    response = self.send_one("HELLO", timeout=hello_timeout * 1.5)
                if response != PROTOCOL_HELLO:
                    if response:
                        raise RuntimeError(
                            f"HELLO 握手响应不匹配：期望 {PROTOCOL_HELLO!r}，实际收到 {response!r}。"
                            "请核对固件版本、串口波特率及收发接线。")
                    raise RuntimeError(
                        "发送 HELLO 后未收到任何协议应答。请检查供电、共地、TX/RX 交叉接线，"
                        "并确认 PA2=TX、PA3=RX、8-N-1。")
            self._protocol_confirmed = True
            self._link_dead = False
            self._state_poll_misses = 0
            self._reset_disconnect_notice()
            self._set_connect_button_text("断开")
            try:
                catalog_reply = self.send_one("STRATEGY,CATALOG", timeout=0.9, log_io=False)
                if not self._apply_firmware_strategy_catalog(catalog_reply):
                    self.log("[WARN] 固件未返回有效的开关角策略目录；暂时显示策略 ID，其他通信不受影响。")
            except Exception as catalog_exc:
                self.log(f"[WARN] 读取固件开关角策略目录失败：{catalog_exc}")
            # One INIT row replaces four separate GET round-trips (f, d, q, g).
            init_reply = self.send_one("INIT", timeout=0.9)
            init_fields = init_reply.split(",")
            if len(init_fields) != 7 or init_fields[0] != "I":
                raise RuntimeError(init_reply or self._no_response_hint("INIT"))
            try:
                init_freq_x10 = int(init_fields[1])
                init_direction = int(init_fields[2])
                init_down = int(init_fields[3])
                init_up = int(init_fields[4])
                init_coast = int(init_fields[5])
                init_gain = int(init_fields[6])
            except ValueError as exc:
                raise RuntimeError(f"INIT 应答格式错误：{init_reply!r}") from exc
            snapshot = (init_freq_x10, init_direction, init_down, init_up,
                        init_coast, init_gain, port)
            if threading.current_thread() is getattr(self, "_main_thread", None):
                self._apply_init_snapshot(*snapshot)
            else:
                # The handshake runs on the connect worker; Tk variables may
                # only be written from the GUI thread.
                try:
                    self.after(0, self._apply_init_snapshot, *snapshot)
                except (tk.TclError, RuntimeError):
                    pass
            # 握手到此为止：HELLO 已应答、INIT 已解析。链路从这一刻起就可以
            # 正常收发，实时轮询不必等后面的读参数流程。把门禁放在这里，
            # 状态栏能在 1 s 内进入实时数据，而不是被「正在后台建立连接」
            # 按住整个参数回读时长。
            self._handshake_done = True
            # Read the modulation strategy (cascade segments + cascade tiers)
            # directly from the firmware so the strategy editors reflect the
            # device's stored configuration instead of local PC defaults. This
            # mirrors the explicit "读参数" button but runs automatically on every
            # successful connect; a failure here must not abort the connection.
            try:
                self.read_configuration()
            except Exception as exc:
                self.log(f"[WARN] 连接后读取调制策略失败：{exc}；策略区保持未同步，不能上传")
            return True, ""
        except _ConnectSuperseded:
            self._release_attempt(candidate, reader_owned, connect_gen)
            raise
        except Exception as exc:
            self._release_attempt(candidate, reader_owned, connect_gen)
            return False, str(exc)

    def _release_attempt(self, candidate, reader_owned, connect_gen):
        """Release ONLY what this attempt created.

        Ownership rule: shared link state (self.ser, _protocol_confirmed, the
        button caption) may be cleared only by the generation that still owns
        it. A superseded worker closes its own private handle and stops its own
        private reader, then leaves the newer worker's link untouched.
        """
        if reader_owned is not None:
            self._stop_serial_reader(owned=reader_owned)
        if candidate is not None:
            try:
                candidate.close()
            except Exception:
                pass
        # Identity check is safe even when superseded: it only ever clears the
        # handle THIS attempt published. A newer worker's handle is a different
        # object, so it cannot be blanked by this stale worker.
        if candidate is not None and self.ser is candidate:
            self.ser = None
        owns = (connect_gen is None) or (self._connect_gen == connect_gen)
        if not owns:
            return
        self._protocol_confirmed = False
        self._handshake_done = False
        self._clear_rx_queue()
        self._set_connect_button_text("连接")

    def _apply_init_snapshot(self, freq_x10, direction, down, up, coast, gain, port):
        """Apply the INIT reply on the GUI thread.

        The serial handshake runs on a worker thread, so the INIT values are
        marshalled here instead of being written straight into Tk variables
        from that worker.
        """
        try:
            if not self.winfo_exists():
                return
        except tk.TclError:
            return
        self.runtime_freq.set(unscale(freq_x10, FREQ_SCALE))
        self._set_direction_display(direction)
        if 1 <= down <= 5000 and 1 <= up <= 5000:
            self.ratio_down_rate_var.set(f"{down / 1000.0:.3f}")
            self.ratio_up_rate_var.set(f"{up / 1000.0:.3f}")
        self._set_traction_lever_display(9 if coast else 10)
        if 0 <= gain <= 200:
            # Guarded echo: must not trigger the live GAIN write trace and
            # re-send a command during the connection handshake.
            self._set_gain_display(gain / 100.0)
            self._save_ui_settings()
        self.port_var.set(port)

    def _auto_connect_on_start(self):
        """Startup scan: try EVERY port that already exists, not just a new one.

        The scan itself (enumeration, per-port x per-baud HELLO handshake) runs
        entirely on a worker; nothing here touches the device tree, because
        enumerating a Bluetooth COM port on the GUI thread froze the window.

        Two attempts are made, 5 s apart. A board that is already running needs
        the first HELLO to get past its telemetry stream; when that race is lost
        the retry usually wins, and reporting "connection failed" after a single
        fast probe is what made this look like it never worked at all.
        """
        if self.ser is not None and getattr(self.ser, "is_open", False):
            return
        if serial is None or list_ports is None:
            messagebox.showerror("单片机握手失败", "无法扫描串口。请安装依赖：python -m pip install pyserial")
            return
        self._startup_scan_tries = 0
        self.log("[INFO] 启动扫描：逐个检查已有串口……")
        self._startup_scan_step()

    def _startup_scan_step(self):
        if self.ser is not None and getattr(self.ser, "is_open", False):
            return
        if self._connect_busy():
            # A scan is still running; wait for it instead of superseding it.
            try:
                self.after(1500, self._startup_scan_step)
            except tk.TclError:
                pass
            return
        self._startup_scan_tries = getattr(self, "_startup_scan_tries", 0) + 1
        last = self._startup_scan_tries >= 2
        self.scan_and_connect(announce_failure=last)
        if not last:
            try:
                self.after(5000, self._startup_scan_step)
            except tk.TclError:
                pass

    def _mark_auto_connect_ok(self):
        self._user_disconnected = False
        self._link_dead = False
        self._reset_disconnect_notice()

    def _begin_connect(self, target, *args, role="once"):
        """Publish a new generation and start its worker. Latch-free by design.

        Called only from the GUI thread (after-dispatched disconnect events,
        button handlers, startup scan), so the monotonic counter is bumped
        atomically. State written here is exactly two values: the counter and
        the thread object. Neither can be left in a "stuck" state - a thread
        that fails to start simply has is_alive() == False, which allows the
        next request through immediately. No timer or reset path exists.

        An older worker notices the counter change at its next checkpoint and
        returns without touching link state now owned by the new generation.
        """
        self._connect_gen += 1
        gen = self._connect_gen
        thread = threading.Thread(
            target=target, args=(*args, gen), daemon=True,
            name=f"connect-gen-{gen}-{role}")
        thread._connect_role = role
        self._connect_thread = thread
        try:
            thread.start()
        except Exception as exc:
            # A thread that failed to start is simply NOT alive. That is the
            # whole point of deriving "busy" from is_alive(): no catch-up logic
            # is needed; the next disconnect event or click starts a fresh
            # generation and proceeds immediately.
            self.log(f"[WARN] 连接线程启动失败（下次事件会自动重试）：{exc}")
        return gen

    def connect_android_bridge(self):
        """Connect as a TCP client to the phone's reverse bridge.

        The phone owns the MCU serial (Bluetooth/USB) and serves raw bytes on
        port 1349. Reusing the normal connect worker means the same HELLO
        handshake, parameter read-back, telemetry and wave-frame parsing apply.
        """
        host = self.android_host_var.get().strip()
        if not host:
            messagebox.showerror("连接安卓桥接", "请填写手机 IP 地址。")
            return
        self._save_ui_settings()
        # Tear down any existing link (serial or previous bridge) first.
        if self.ser is not None:
            self._close_link_keep_state()
        self._user_disconnected = False
        target = f"TCP:{host}:1349"
        self.log(f"[INFO] 正在连接安卓反向桥接 {host}:1349 …")
        self._active_connect_port = target
        self._begin_connect(self._connect_worker, target)

    def toggle_connection(self):
        # Only treat the click as "disconnect" when we are genuinely connected:
        # a confirmed handshake, not a transient reconnect/connect worker holding
        # a half-open handle. While a reconnect attempt is in flight the button
        # must mean "connect / reconnect" - otherwise the click would tear down
        # the very attempt it is supposed to trigger, which is why manual
        # reconnect appeared to do nothing.
        genuinely_connected = (
            self.ser is not None
            and getattr(self.ser, "is_open", False)
            and self._protocol_confirmed
            and not self._connect_busy()
        )
        if genuinely_connected:
            # Propagate the operator's intent through the monotonic generation
            # too: any in-flight worker must see itself superseded and stop,
            # instead of reconnecting behind the user's back. This is a state
            # transition, not a reset - the counter only ever increases.
            self._connect_gen += 1
            self._user_disconnected = True
            self._autoscan_user_block = True
            self._link_dead = False
            self._reset_disconnect_notice()
            self.invalidate_wave_stream()
            self._stop_serial_reader()
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self._udp_enabled = False
            if self.waveform_window is not None and self.waveform_window.winfo_exists():
                self.waveform_window._wave_stream_owned = False
            current_window = getattr(self, "current_waveform_window", None)
            if current_window is not None and current_window.winfo_exists():
                current_window._telemetry_owned = False
                current_window.acquiring = False
                current_window.app._telemetry_stream_active = False
                self._telemetry_stream.clear()
            self._telemetry_stream_active = False
            self._latest_telemetry = None
            self._protocol_confirmed = False
            self._handshake_done = False
            self.connect_button.configure(text="连接")
            self.log("[INFO] 串口已断开")
            return
        if serial is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial：python -m pip install pyserial")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("单片机握手失败", "没有可用串口，请连接 USB-UART 并刷新端口。")
            return
        # A reconnect/connect worker may currently hold a transient handle; tear
        # it down so the manual connect starts from a clean state. The click then
        # supersedes that worker via the generation token and proceeds.
        if self.ser is not None:
            self._close_link_keep_state()
        # Never block the GUI on a (possibly dead) link: run the handshake in a
        # background worker and let it update the UI on success/failure.
        # A click always supersedes any in-flight reconnect worker (which aborts
        # cleanly via the generation token) instead of being silently dropped,
        # so manual reconnect works even while the watchdog is retrying.
        self._user_disconnected = False
        self._autoscan_user_block = False
        self._active_connect_port = port
        self._begin_connect(self._connect_worker, port)
        self.log("[INFO] 正在后台建立连接……")

    def _require_serial(self) -> bool:
        if self.ser is None or not getattr(self.ser, "is_open", False):
            self._mark_link_disconnected("请先连接单片机串口")
            return False
        return True

    def _readline(self, timeout: float = 2.0) -> str:
        """Get a protocol line from the single background serial reader."""
        if self.ser is None or not getattr(self.ser, "is_open", True):
            return ""
        try:
            return self._rx_queue.get(timeout=max(0.0, timeout))
        except queue.Empty:
            return ""

    @staticmethod
    def _is_numeric_telemetry_line(response: str) -> bool:
        fields = [item.strip() for item in response.split(",")]
        if len(fields) < 2 or len(fields) > 20:
            return False
        try:
            for field in fields:
                if not field:
                    return False
                float(field)
        except ValueError:
            return False
        return True

    @staticmethod
    def _response_matches_command(command: str, response: str) -> bool:
        """Match a reply to its request; never consume an unrelated ERR line."""
        # The compact NAK is a valid (failed) answer to any pending command.
        if response == COMPACT_ERR:
            return True
        # INIT returns the single combined state row, not an acknowledgement.
        if command == "INIT":
            return response.startswith("I,")
        # JDY-31 V1.3 can emit connection/MAC status text on its UART (ENLOG is
        # enabled by default). The MCU may answer that unsolicited text with
        # ERR,UNKNOWN_COMMAND. Such a line is NOT a HELLO reply: keep waiting for
        # the explicit firmware identity/READY response instead of aborting the
        # Bluetooth handshake on module status output.
        if command == "HELLO":
            return response.startswith("HELLO,")
        if response.startswith("ERR,"):
            if command.startswith("CAPTURE,"):
                if command == "CAPTURE,STATUS":
                    return response in ("ERR,CAPTURE_COMMAND",)
                if command.startswith("CAPTURE,STREAM,START"):
                    return response.startswith(("ERR,CAPTURE,STREAM", "ERR,CAPTURE_ALREADY_ACTIVE"))
                if command == "CAPTURE,STREAM,STOP":
                    return response == "ERR,CAPTURE_COMMAND"
                if command.startswith("CAPTURE,START"):
                    return response in ("ERR,CAPTURE_ALREADY_ACTIVE", "ERR,CAPTURE_WINDOW_RANGE",
                                        "ERR,CAPTURE_FORMAT", "ERR,CAPTURE_COMMAND")
                if command == "CAPTURE,STOP":
                    return response == "ERR,CAPTURE_COMMAND"
                if command.startswith(("CAPTURE,READPWM", "CAPTURE,READHEX", "CAPTURE,READ,")):
                    return response.startswith(("ERR,CAPTURE_", "ERR,CAPTURE"))
                if command == "CAPTURE,CLEAR":
                    return response == "ERR,CAPTURE_BUSY"
                return False
            if command.startswith("PARAM,"):
                return response.startswith("ERR,PARAM")
            if command.startswith("FREQ,"):
                return response.startswith("ERR,FREQ")
            if command.startswith("DIR,"):
                return response.startswith("ERR,DIR")
            if command == "GAIN,GET":
                return response.startswith("ERR,GAIN") or response == "ERR,UNKNOWN_COMMAND"
            if command.startswith("BAUD"):
                return response.startswith(("ERR,BAUD", "OK,BAUD", "BAUD,"))
            if command.startswith("GAIN,"):
                return response.startswith("ERR,GAIN")
            if command.startswith("RATIO,"):
                return response.startswith("ERR,RATIO")
            if command.startswith("VOFA,"):
                return response.startswith("ERR,VOFA")
            if command.startswith("DEADTIME,"):
                return response.startswith("ERR,DEADTIME")
            if command.startswith("CARRIER,"):
                return response.startswith("ERR,CARRIER")
            if command == "STOP":
                return response == "ERR,UNKNOWN_COMMAND"
            return response.startswith("ERR,UNKNOWN_COMMAND")
        if command == "HELLO":
            return response.startswith("HELLO,")
        if command == "STATE,GET":
            return response.startswith("STATE,")
        if command == "FREQ,GET":
            return response.startswith("FREQ,")
        if command.startswith("FREQ,SET,"):
            return response.startswith("OK,FREQ,SET,")
        if command.startswith("FREQ,RATE,"):
            return response.startswith("OK,FREQ,RATE,")
        if command == "DIR,GET":
            return response.startswith("DIR,")
        if command.startswith("DIR,SET,"):
            return response.startswith("OK,DIR,SET,")
        if command == "MOD,GET":
            return response.startswith("MOD,")
        if command == "CURRENT,GET":
            return response.startswith("CURRENT,")
        if command == "GAIN,GET":
            return response.startswith("GAIN,")
        if command.startswith("GAIN,"):
            return response.startswith("OK,GAIN,")
        if command.startswith("RATIO,RATE,"):
            return response.startswith("OK,RATIO,RATE,")
        if command.startswith("RATIO,COAST,"):
            return response.startswith("OK,RATIO,COAST,")
        if command == "RATIO,GET":
            return response.startswith("RATIO,")
        if command == "STRATEGY,CATALOG":
            return response.startswith("STRATEGY,CATALOG,") or response.startswith("ERR,")
        if command == "STOP":
            return response == "OK,STOP"
        if command == "VOFA,GET":
            return response.startswith("VOFA,") or response.startswith("ERR,")
        if command.startswith("VOFA,"):
            return response.startswith("OK,VOFA,")
        if command == "DEADTIME,GET":
            return response.startswith("DEADTIME,")
        if command.startswith("DEADTIME,SET,"):
            return response.startswith("OK,DEADTIME,")
        if command.startswith("CAPTURE,STREAM,START"):
            return response.startswith("OK,CAPTURE,STREAM,START,")
        if command == "CAPTURE,STREAM,STOP":
            return response == "OK,CAPTURE,STREAM,STOP"
        if command.startswith("CAPTURE,START"):
            return response.startswith("OK,CAPTURE,START,")
        if command == "CAPTURE,STATUS":
            return response.startswith("CAPTURE,STATUS,")
        if command == "CAPTURE,STOP":
            return response.startswith("OK,CAPTURE,STOP,")
        if command == "CAPTURE,CLEAR":
            return response == "OK,CAPTURE,CLEAR"
        if command.startswith("CAPTURE,READPWM"):
            return response.startswith(("CAPTURE,PWMBLOCK64,", "CAPTURE,PWMDUTY64,", "CAPTURE,PWMDATA64,"))
        if command.startswith("CAPTURE,READHEX"):
            return response.startswith(("CAPTURE,EVENTBLOCK64,", "CAPTURE,DATA64,", "CAPTURE,DATA,"))
        if command.startswith("PARAM,BEGIN,"):
            return response.startswith("OK,PARAM,BEGIN,")
        if command.startswith("PARAM,GROUP,COMMIT,"):
            return response == f"OK,PARAM,GROUP,COMMIT,{command.rsplit(',', 1)[1]}"
        if command == "PARAM,COMMIT":
            return response == "OK,PARAM,COMMIT"
        if command == "PARAM,ABORT":
            return response == "OK,PARAM,ABORT"
        if command.startswith("PARAM,"):
            return response.startswith(("PARAM,", "OK,PARAM,"))
        return True

    # Commands the operator drives directly (slider, direction, stop). They are
    # what "the program froze" is about, so they take the link ahead of state
    # polling, parameter dumps and block captures.
    _CONTROL_COMMAND_PREFIXES = (
        "FREQ,SET,", "DIR,SET,", "RATIO,RATE,", "RATIO,COAST,",
        "STOP", "GAIN,",
    )

    @classmethod
    def _is_control_command(cls, command: str) -> bool:
        text = (command or "").strip().upper()
        return bool(text) and text.startswith(cls._CONTROL_COMMAND_PREFIXES)

    def _yield_to_control_command(self, timeout: float = 1.5):
        """Wait, briefly, while an operator control command needs the link."""
        if not self._control_pending:
            return
        deadline = time.monotonic() + max(0.0, timeout)
        while self._control_pending and time.monotonic() < deadline:
            time.sleep(0.003)

    def send_one(self, command: str, timeout: float = 2.0, *, log_io: bool = True) -> str:
        """Serialize one command/reply exchange against capture block transfers.

        Control commands are announced through ``_control_pending`` before they
        queue for the transaction lock, so best-effort senders (state poll,
        parameter rows, block reads) step aside instead of grabbing the lock
        again the instant it is released. Without this the operator's command
        could lose the lock repeatedly to a 500 ms poll and look like a freeze
        even though every individual exchange was fast.
        """
        priority = self._is_control_command(command)
        if priority:
            with self._control_gate_lock:
                self._control_pending += 1
        try:
            if not priority:
                self._yield_to_control_command()
            with self._serial_transaction_lock:
                return self._send_one_unlocked(command, timeout=timeout, log_io=log_io)
        finally:
            if priority:
                with self._control_gate_lock:
                    if self._control_pending > 0:
                        self._control_pending -= 1

    def _write_terminal(self, command: str) -> None:
        """Send one canonical command inside a VESC COMM_TERMINAL_CMD frame."""
        payload = bytes((VESC_COMM_TERMINAL_CMD,)) + command.encode("ascii")
        self.ser.write(vesc_frame(payload))
        self.ser.flush()

    def _send_one_unlocked(self, command: str, timeout: float = 2.0, *,
                           log_io: bool = True) -> str:
        """Send one command and return its matching protocol response."""
        if self.ser is None or not getattr(self.ser, "is_open", True):
            raise RuntimeError("串口未连接")
        # A stale dead-link flag must never lock out operator commands for the
        # rest of the session. Give every command one real attempt with a short
        # bounded timeout: a truly dead port fails on write immediately, while
        # a recovered port succeeds and clears the flag through the watchdog.
        # The old hard fast-fail is exactly why "发参数" stopped working after
        # one Bluetooth drop.
        if self._link_dead:
            timeout = min(timeout, 0.4)
        command = command.strip("\r\n")
        if not command or "\n" in command or "\r" in command:
            raise ValueError("串口命令不能为空或包含换行符")
        self._last_echo_seen = False
        wire = compact_command(command)
        if log_io:
            self.log(f">> {wire}")
        # Mirror the canonical name: the phone speaks the verbose dialect and
        # would otherwise log the PC's compressed wire form.
        self.host_bridge.broadcast_pc_command(command)
        try:
            self._write_terminal(command)
            self._last_tx_command_time = time.monotonic()
        except Exception as exc:
            self._mark_link_disconnected(f"串口发送失败：{exc}")
            raise
        deadline = time.monotonic() + max(0.05, timeout)
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            raw = self._readline(timeout=min(0.25, max(0.01, remaining)))
            if not raw:
                continue
            if raw == command or raw == wire:
                self._last_echo_seen = True
                if log_io:
                    self.log(f"<< [ECHO] {raw}（命令回显，不是执行应答）")
                continue
            if self._is_numeric_telemetry_line(raw):
                if log_io:
                    self.log(f"<< [VOFA样本] {raw}（连续数据行，不是命令应答，继续等待）")
                continue
            response = expand_compact_reply(command, raw)
            if not self._response_matches_command(command, response):
                if log_io:
                    self.log(f"<< [忽略迟到/不匹配应答] {response}（当前命令：{command}）")
                continue
            if log_io:
                self.log(f"<< {response}")
            return response
        return ""

    def send_nowait(self, command: str, *, log_io: bool = True) -> None:
        """Write one command and return immediately, without waiting for its reply.

        Used where the reply carries nothing the caller needs - a stream stop
        issued purely to be sure the board is idle before starting again. The
        caller keeps receiving frames asynchronously instead of blocking on a
        handshake, and any late reply is discarded by the next match instead of
        being mistaken for an answer.
        """
        if self.ser is None or not getattr(self.ser, "is_open", True):
            return
        command = command.strip("\r\n")
        if not command or "\n" in command or "\r" in command:
            return
        with self._serial_transaction_lock:
            wire = compact_command(command)
            if log_io:
                self.log(f">> {wire}")
            self.host_bridge.broadcast_pc_command(command)
            try:
                self._write_terminal(command)
            except Exception as exc:
                self._mark_link_disconnected(f"串口发送失败：{exc}")
                raise

    def _no_response_hint(self, command: str) -> str:
        if self._last_echo_seen:
            return (f"只收到命令 {command} 的原样回显，没有收到协议应答。"
                    "串口收发链路可用，但当前单片机固件尚未处理该命令；需要启用固件端命令解析。")
        return f"发送 {command} 后未收到应答，请检查连接和设备状态。"

    def _read_parameter_group(self, group: str, expected_count: int, expected_tier_count: int):
        # A group dump holds the link for its whole (short) duration. If the
        # operator is already waiting with a control command, let it through
        # first rather than making the click wait behind the dump.
        self._yield_to_control_command()
        with self._serial_transaction_lock:
            return self._read_parameter_group_unlocked(group, expected_count, expected_tier_count)

    def _read_parameter_group_unlocked(self, group: str, expected_count: int, expected_tier_count: int):
        """Read parent rows and cascade child rows in a single, ordered group dump.

        The budget is derived from the real link rate and the group is retried
        once. A fixed 3.2 s deadline used to declare a healthy dump dead on a
        9600-baud Bluetooth SPP module, where eight rows plus the module's own
        latency need several seconds, and a firmware that aborted its dump on a
        busy TX ring produced the same "0/8 rows" report with no error line.
        """
        command = f"PARAM,GET,{group}"
        try:
            baud = int(getattr(self.ser, "baudrate", 0) or 0)
        except Exception:
            baud = 0
        rows = max(1, expected_count + expected_tier_count)
        # ~150 bytes per row at 10 bits per byte, times three for the module
        # latency and the firmware's one-row-per-pass pacing.
        per_row = (150.0 * 10.0 / baud) if baud > 0 else 0.12
        budget = min(15.0, max(3.0, rows * per_row * 3.0 + 1.5))

        for attempt in (1, 2):
            records = {}
            tier_records = {}
            ignored = []
            self.log(f">> {command}" if attempt == 1 else f">> {command}（重发 {attempt}/2）")
            # 这条读表命令不走 send_one，单独镜像给桥接客户端，安卓日志里能看到
            # “PC 正在读哪一组”，随后整组 PARAM,SEG 行也会同步过去。
            self.host_bridge.broadcast_pc_command(command)
            self._write_terminal(command)
            self._last_tx_command_time = time.monotonic()
            deadline = time.monotonic() + budget
            while time.monotonic() < deadline:
                response = self._readline(timeout=min(0.25, max(0.01, deadline - time.monotonic())))
                if not response:
                    continue
                if response == command or self._is_numeric_telemetry_line(response):
                    continue
                if response.startswith("ERR,"):
                    raise RuntimeError(response)
                fields = response.split(",")
                if len(fields) >= 6 and fields[:3] == ["PARAM", "SEG", group]:
                    try:
                        idx = int(fields[3])
                    except ValueError:
                        raise RuntimeError(f"参数段编号无效：{response}")
                    if not 0 <= idx < expected_count or idx in records:
                        raise RuntimeError(f"参数段重复或越界：{response}")
                    tag = "ASEG" if group == "A" else "DSEG"
                    records[idx] = ",".join([tag] + fields[3:])
                elif len(fields) in (19, 25) and fields[:3] == ["PARAM", "CASCADE", group]:
                    try:
                        group_index, parent, local = int(fields[3]), int(fields[4]), int(fields[5])
                    except ValueError:
                        raise RuntimeError(f"级联序号无效：{response}")
                    if (not 0 <= group_index < expected_tier_count or group_index in tier_records
                            or not 0 <= parent < expected_count):
                        raise RuntimeError(f"级联记录重复或越界：{response}")
                    tier_records[group_index] = (parent, local, fields)
                elif len(fields) == 5 and fields[:3] == ["PARAM", "END", group]:
                    try:
                        row_count, tier_count = int(fields[3]), int(fields[4])
                    except ValueError:
                        raise RuntimeError(f"参数组结束标记格式错误：{response}")
                    if (row_count != expected_count or tier_count != expected_tier_count
                            or set(records) != set(range(expected_count))
                            or set(tier_records) != set(range(expected_tier_count))):
                        raise RuntimeError(
                            f"参数组 {group} 不完整：频段 {len(records)}/{expected_count}，级联策略 {len(tier_records)}/{expected_tier_count}")
                    grouped = {i: [] for i in range(expected_count)}
                    for _index, (parent, local, record_fields) in tier_records.items():
                        grouped[parent].append((local, record_fields))
                    for parent, items in grouped.items():
                        items.sort(key=lambda item: item[0])
                        if [item[0] for item in items] != list(range(len(items))):
                            raise RuntimeError(f"频段 {parent + 1} 的级联策略序号不连续")
                    return records, grouped
                else:
                    self.log(f"<< [忽略非本事务响应] {response}")
                    ignored.append(response)

            link_alive = (self.ser is not None
                          and getattr(self.ser, "is_open", False)
                          and not self._link_dead)
            if attempt == 1 and link_alive:
                self.log(f"[WARN] 参数组 {group} 未收全（{len(records)}/{expected_count} 段），重发一次")
                continue
            note = ""
            if not link_alive:
                note = "；串口链路已断开"
            elif ignored:
                note = f"；最后一条无关响应：{ignored[-1][:60]}"
            raise TimeoutError(
                f"读取参数组 {group} 超时：频段 {len(records)}/{expected_count}，"
                f"级联策略 {len(tier_records)}/{expected_tier_count}"
                f"（预算 {budget:.1f} s @ {baud or '未知'} baud{note}）")

    def _run_serial_job(self, label, worker):
        """Run a multi-row serial exchange without blocking the window.

        The exchange itself is already GUI-free (only ``after``-marshalled
        widget updates), so the only thing missing was to stop running it on the
        event loop: twenty-odd request/response pairs on a slow link froze the
        window for seconds even though the link was healthy.
        """
        running = self._serial_job_thread
        if running is not None and running.is_alive():
            self.log(f"[INFO] {label}仍在进行中，请稍候")
            return

        def runner():
            try:
                worker()
            except Exception as exc:
                self.log(f"[ERROR] {label}失败：{exc}")
            finally:
                self._serial_job_thread = None

        self._serial_job_thread = threading.Thread(
            target=runner, daemon=True, name=f"serial-{label}")
        self._serial_job_thread.start()

    def read_configuration(self):
        """Read the stored strategy and reflect it in the strategy editors.

        The UART transaction runs on the calling thread (which may be the
        background connect worker), but every Tk widget update is marshalled
        onto the GUI thread. Building and destroying ttk editors from the
        connect worker is exactly what used to freeze the window right after a
        successful handshake: Tk is not thread-safe.
        """
        if not self._require_serial():
            return
        try:
            # No outer transaction lock: each exchange locks on its own, so a
            # control command can slip in between the metadata row and the two
            # group dumps instead of waiting for the whole read to finish. The
            # firmware keeps control commands enabled during a PARAM
            # transaction and only pauses its row dump while RX bytes are
            # pending, so interleaving is safe in both directions.
            payload = self._read_configuration_records()
        except Exception as exc:
            self.log(f"[ERROR] 读取参数失败：{exc}")
            self._report_serial_error("读取参数失败", exc)
            try:
                if threading.current_thread() is getattr(self, "_main_thread", None):
                    self._show_strategy_unloaded()
                else:
                    self.after(0, self._show_strategy_unloaded)
            except Exception:
                pass
            return
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self._apply_configuration_records(payload)
        else:
            try:
                self.after(0, self._apply_configuration_records, payload)
            except (tk.TclError, RuntimeError):
                pass

    def _read_configuration_records(self):
        """Pure-UART half of read_configuration: never touches a Tk widget."""
        meta = self.send_one("PARAM,GET,META", timeout=2.0)
        fields = meta.split(",")
        if len(fields) != 7 or fields[:2] != ["PARAM", "META"]:
            raise RuntimeError(f"参数元数据格式不匹配：{meta}；需要 PARAM,META,same,A_count,D_count,A_tiers,D_tiers")
        if fields[2] not in ("0", "1"):
            raise RuntimeError(f"加减速一致标志无效：{meta}")
        same = fields[2] == "1"
        ac, dc, atc, dtc = map(int, fields[3:7])
        if not (1 <= ac <= MAX_DEVICE_SEGMENTS and 1 <= dc <= MAX_DEVICE_SEGMENTS
                and 0 <= atc <= MAX_DEVICE_CASCADE_TIERS and 0 <= dtc <= MAX_DEVICE_CASCADE_TIERS):
            raise RuntimeError(f"固件参数数量超出配置容量：A={ac}/{atc}，D={dc}/{dtc}")
        if same and (ac != dc or atc != dtc):
            raise RuntimeError("加减速一致标志与频段/级联数量不一致")
        ar, atr = self._read_parameter_group("A", ac, atc)
        dr, dtr = self._read_parameter_group("D", dc, dtc)
        # DTC 全局高级参数与调制策略一并读回，避免单独点面板的读取按钮。
        # 旧固件可能不识别 DTCADV，读失败只丢这一组、不中断整次读参数。
        dtc_adv = None
        try:
            resp = self.send_one("DTCADV,GET", timeout=2.0)
            if resp and resp.startswith("DTCADV,"):
                parts = resp.split(",")[1:]
                if len(parts) >= len(DTC_ADV_SPECS):
                    dtc_adv = [int(v) for v in parts[:len(DTC_ADV_SPECS)]]
        except Exception as exc:
            self.log(f"[WARN] 读取 DTC 高级参数失败：{exc}")
        return (same, ac, dc, atc, dtc, ar, dr, atr, dtr, dtc_adv)

    def _apply_configuration_records(self, payload):
        """GUI-thread half of read_configuration: rebuild the strategy editors."""
        try:
            if not self.winfo_exists():
                return
        except tk.TclError:
            return
        same, ac, dc, atc, dtc, ar, dr, atr, dtr, dtc_adv = payload
        self._hide_strategy_unloaded()
        try:
            self._syncing_strategies = True
            try:
                self._set_editor_count(ac, "accel")
                self._set_editor_count(dc, "decel")
                for i in range(ac):
                    self.editors[i].load_protocol_line(ar[i])
                    # 读回来的方波行同样要交给波形窗：先"读参数"再开波形窗
                    # 是最常见的顺序，缺了这一步窗口会按默认 N=1 重建，画出
                    # 的斩波密度和实际下发的 N 不一致。
                    self._capture_square_plan(ar[i])
                for i in range(dc):
                    self.decel_editors[i].load_protocol_line(dr[i])
                for editors, grouped in ((self.editors, atr), (self.decel_editors, dtr)):
                    for parent, items in grouped.items():
                        editor = editors[parent]
                        states = []
                        for local, tier_fields in items:
                            child = CascadeTierEditor(editor.detail, local, editor._notify_change)
                            child.load_protocol_fields(tier_fields)
                            states.append(child.export_state())
                            child.destroy()
                        for child in editor.cascade_tiers:
                            try:
                                child.destroy()
                            except tk.TclError:
                                pass
                        editor.cascade_tiers = []
                        editor._cascade_state_cache = []
                        editor._pending_cascade_states = states
                        editor.refresh_fields()
                self.accel_decel_same_var.set(same)
            finally:
                self._syncing_strategies = False
            if same:
                self._mirror_acceleration_to_deceleration()
            else:
                self._apply_same_strategy_state()
            self.refresh_curves()
            if dtc_adv is not None:
                dtc_page = getattr(self, "dtc_adv_page", None)
                if dtc_page is not None:
                    try:
                        dtc_page.apply_values(dtc_adv)
                    except Exception as exc:
                        self.log(f"[WARN] 回填 DTC 高级参数失败：{exc}")
            else:
                self.log("[INFO] 固件未返回 DTCADV 参数，DTC 高级参数保持未读取状态，本次不会下发")
            self.log(f"[INFO] 已读取参数：A {ac} 段/{atc} 条级联策略，D {dc} 段/{dtc} 条级联策略；一致={same}")
        except Exception as exc:
            self.log(f"[ERROR] 读取参数失败：{exc}")
            self._report_serial_error("读取参数失败", exc)

    def _capture_square_plan(self, line):
        """Remember N and pwm_mode of a square strategy row.

        The telemetry row carries the fundamental and the modulation ratio, but
        not the pulses-per-step nor the topology. The waveform window rebuilds
        the gate pattern locally, so it needs exactly those two numbers from the
        row the operator is downloading.
        """
        fields = [part.strip() for part in (line or "").split(",")]
        try:
            start = fields.index("SQUARE")
        except ValueError:
            return
        pwm_mode = 0
        pulses = 1
        # Row layout: <tag>,<index>,SQUARE,<f_start>,<f_end>,<pwm_mode>,<carrier>...
        # so the topology field sits three slots after the mode name.
        pos = start + 3
        if pos < len(fields) and fields[pos].lstrip("+-").isdigit():
            pwm_mode = int(fields[pos])
            pos += 1
        if pos < len(fields) and fields[pos] == "SYNC" and pos + 1 < len(fields):
            try:
                pulses = max(1, int(fields[pos + 1]))
            except ValueError:
                pulses = 1
        window = getattr(self, "waveform_window", None)
        if window is not None and hasattr(window, "update_square_plan"):
            try:
                window.update_square_plan(pulses, pwm_mode)
            except Exception:
                pass

    def _validate_ranges(self, editors, label):
        if not isinstance(editors, (list, tuple)) or not 1 <= len(editors) <= MAX_DEVICE_SEGMENTS:
            raise ValueError(f"{label}频段数量必须在 1～{MAX_DEVICE_SEGMENTS}（当前固件 SRAM 预算上限）")
        starts, ends = [], []
        cascade_total = 0
        tag = "ASEG" if label == "加速" else "DSEG"
        for i, editor in enumerate(editors):
            a = scaled(editor.freq_start.get(), FREQ_SCALE, f"{label}频段{i + 1}起点")
            b = scaled(editor.freq_end.get(), FREQ_SCALE, f"{label}频段{i + 1}终点")
            if a < 0 or b <= a:
                raise ValueError(f"{label}频段{i + 1}必须满足 0 ≤ 起点 < 终点")
            starts.append(a)
            ends.append(b)
            self._capture_square_plan(editor.to_protocol_line(tag))
            if MODE_LABELS.get(editor.mode_var.get()) == "CASCADE":
                if not editor.cascade_tiers:
                    raise ValueError(f"{label}频段{i + 1}为级联模式，但没有级联策略")
                if len(editor.cascade_tiers) > MAX_DEVICE_CASCADE_TIERS:
                    raise ValueError(f"{label}级联策略超过固件 SRAM 预算上限 {MAX_DEVICE_CASCADE_TIERS}")
                last = -1
                for local, tier in enumerate(editor.cascade_tiers):
                    fields = tier.to_protocol_fields("A", 0, i, local).split(",")
                    lo, hi = int(fields[6]), int(fields[7])
                    if lo < last:
                        raise ValueError(f"{label}频段{i + 1}的级联调制比范围重叠或顺序错误")
                    last = hi
                cascade_total += len(editor.cascade_tiers)
        if starts[0] != 0:
            raise ValueError(f"{label}第一段必须从 0.0 Hz 开始")
        for i in range(1, len(editors)):
            if starts[i] != ends[i - 1]:
                raise ValueError(f"{label}频段{i}与{i + 1}必须首尾连续，不能重叠或留空档")
        if cascade_total > MAX_DEVICE_CASCADE_TIERS:
            raise ValueError(f"{label}级联策略总数不能超过 {MAX_DEVICE_CASCADE_TIERS}（固件 SRAM 预算）")
        return cascade_total

    def send_configuration(self):
        """Upload the strategy table.

        The transaction lock is taken per row by ``send_one`` instead of for the
        whole upload: a full table is 20-30 exchanges, and holding the link for
        all of them made a STOP or a frequency change wait seconds behind the
        upload. The firmware keeps control commands enabled during a PARAM
        transaction and pauses its row dump while RX bytes are pending, so
        letting one slip in between rows is safe in both directions.
        """
        return self._send_configuration_transaction()

    def _send_configuration_transaction(self):
        if not self._require_serial():
            return
        if not self._strategy_loaded():
            messagebox.showwarning(
                "策略未从固件读取",
                "当前没有可用的调制策略：请先连接单片机并读取参数。\n"
                "本机不再提供默认策略，避免误把默认值写入设备。",
                parent=self,
            )
            return
        transaction_open = False
        committed = False
        try:
            if self.accel_decel_same_var.get():
                self._mirror_acceleration_to_deceleration()
            atc = self._validate_ranges(self.editors, "加速")
            dtc = self._validate_ranges(self.decel_editors, "减速")
            if scaled(self.editors[-1].freq_end.get(), FREQ_SCALE, "加速总频率终点") != scaled(
                    self.decel_editors[-1].freq_end.get(), FREQ_SCALE, "减速总频率终点"):
                raise ValueError("加速与减速策略必须覆盖相同的总频率范围")
            al = [editor.to_protocol_line("ASEG") for editor in self.editors]
            dl = [editor.to_protocol_line("DSEG") for editor in self.decel_editors]
            same = 1 if self.accel_decel_same_var.get() else 0
            acascade, dcascade = [], []
            for group, editors, output in (("A", self.editors, acascade), ("D", self.decel_editors, dcascade)):
                for parent, editor in enumerate(editors):
                    if MODE_LABELS.get(editor.mode_var.get()) != "CASCADE":
                        continue
                    for local, tier in enumerate(editor.cascade_tiers):
                        output.append(tier.to_protocol_fields(group, len(output), parent, local))
            begin = f"PARAM,BEGIN,{len(al)},{len(dl)},{same},{len(acascade)},{len(dcascade)}"
            expected = f"OK,PARAM,BEGIN,{len(al)},{len(dl)},{same},{len(acascade)},{len(dcascade)}"
            # Drop protocol lines left over from an earlier exchange. A late
            # ERR,PARAM,* (for example the firmware transaction-timeout notice)
            # would otherwise be accepted as this upload's reply and fail it.
            # Done under the lock so an in-flight control exchange cannot lose
            # its reply to this flush.
            with self._serial_transaction_lock:
                self._clear_rx_queue()
            transaction_open = True
            response = self.send_one(begin, timeout=2.0)
            if response == "ERR,PARAM,TRANSACTION_ACTIVE":
                # A previous upload was left open on the firmware side - a row
                # timed out, the ABORT reply was lost, or the board was mid
                # transaction when this session connected. Board firmware older
                # than the transaction watchdog stays locked until reset, so
                # clear it here and start over instead of failing every later
                # upload until the user reconnects.
                self.log("[WARN] 固件仍有未结束的参数事务，先发送 PARAM,ABORT 后重试")
                self.send_one("PARAM,ABORT", timeout=2.0)
                response = self.send_one(begin, timeout=2.0)
            if response != expected:
                raise RuntimeError(response or self._no_response_hint(begin))
            group_rows = {"A": al, "D": dl}
            group_tiers = {"A": acascade, "D": dcascade}
            upload_groups = ("A",) if same else ("A", "D")
            for group in upload_groups:
                for idx, line in enumerate(group_rows[group]):
                    command = encode_parameter_segment_command(line, group)
                    response = self.send_one(command, timeout=2.0)
                    expected = f"OK,PARAM,SEG,{group},{idx}"
                    if response != expected:
                        raise RuntimeError(response or self._no_response_hint(command))
                for global_idx, command in enumerate(group_tiers[group]):
                    response = self.send_one(command, timeout=2.0)
                    expected = f"OK,PARAM,CASCADE,{group},{global_idx}"
                    if response != expected:
                        raise RuntimeError(response or self._no_response_hint(command))
                group_commit = f"PARAM,GROUP,COMMIT,{group}"
                response = self.send_one(group_commit, timeout=3.0)
                expected = f"OK,PARAM,GROUP,COMMIT,{group}"
                if response != expected:
                    raise RuntimeError(response or self._no_response_hint(group_commit))
            response = self.send_one("PARAM,COMMIT", timeout=4.0)
            if response != "OK,PARAM,COMMIT":
                raise RuntimeError(response or self._no_response_hint("PARAM,COMMIT"))
            committed = True
            transaction_open = False
            # 调制策略提交成功后，把 DTC 全局高级参数一并下发（DTCADV,SET）。
            # best-effort：DTC 参数下发失败只告警，不推翻已成功的策略提交。
            dtc_page = getattr(self, "dtc_adv_page", None)
            dtc_values = dtc_page.collect_values() if dtc_page is not None else None
            dtc_sent = 0
            if dtc_values is None and dtc_page is not None:
                self.log("[INFO] DTC 高级参数尚未从固件读取（面板为空），本次跳过 DTCADV 下发")
            if dtc_values:
                for idx, val in enumerate(dtc_values):
                    try:
                        resp = self.send_one(f"DTCADV,SET,{idx},{val}", timeout=2.0)
                        if resp and resp.startswith(f"OK,DTCADV,{idx}"):
                            dtc_sent += 1
                        else:
                            self.log(f"[WARN] DTC 高级参数 #{idx} 被拒：{resp!r}")
                    except Exception as exc:
                        self.log(f"[WARN] DTC 高级参数 #{idx} 下发失败：{exc}")
                self.log(f"[INFO] DTC 高级参数已下发 {dtc_sent}/{len(dtc_values)} 项")
            self.log(f"[INFO] 参数提交成功：A {len(al)} 段/{len(acascade)} 条级联，D {len(dl)} 段/{len(dcascade)} 条级联；加减速一致={bool(same)}")
            dtc_note = f"；DTC 高级参数 {dtc_sent}/{len(dtc_values)} 项" if dtc_values else ""
            messagebox.showinfo("提交成功", f"加速 {len(al)} 段、{len(acascade)} 条级联策略；减速 {len(dl)} 段、{len(dcascade)} 条级联策略{dtc_note}。")
        except Exception as exc:
            if transaction_open and not committed and self.ser is not None and getattr(self.ser, "is_open", False):
                try:
                    self.send_one("PARAM,ABORT", timeout=1.5)
                except Exception:
                    pass
            self.log(f"[ERROR] {exc}")
            self._report_serial_error("发送失败", exc)
        finally:
            self._schedule_live_state_poll(250)

    def save_strategy_json(self):
        """按 APK 调度 JSON 格式保存（唯一格式，不存在第二套 schema）。

        文件结构与 APK 的 accelSchedule/decelSchedule 完全一致：频段以 startHz
        锚定，下一段起点即本段终点；DTC 段携带 useDTCLoopWidthPow/Y1/Y2/A。
        每个 band 额外带一个 c8t6Ext 对象，保存 APK schema 无法表达的字段
        （CP/EP 型号与 EDGE、DTC 高级参数、HFI 频率幅度、补偿、原始波形编码等）。
        APK 会忽略未知键，C8T6 回读时再原样取回，因此往返无损。
        """
        import json
        meta = getattr(self, "_apk_schedule_meta", None) or {}
        payload = editor_states_to_apk_json(
            [ed.export_state() for ed in self.editors],
            [ed.export_state() for ed in self.decel_editors],
            name=meta.get("name") or "C8T6 调制策略",
            schedule_id=meta.get("id"),
        )
        path = filedialog.asksaveasfilename(
            title="保存调制策略为 APK JSON",
            defaultextension=".json",
            initialfile="apk_schedule.json",
            filetypes=[("JSON 文件", "*.json"), ("所有文件", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            self.log(f"[INFO] 调制策略已按 APK 格式保存到 {path}")
            messagebox.showinfo("保存成功", f"调制策略已保存到：\n{path}")
        except Exception as exc:
            self.log(f"[ERROR] 保存调制策略失败：{exc}")
            self._report_serial_error("保存失败", exc)

    def import_strategy_json(self):
        """从 APK 调度 JSON 恢复加速/减速策略与 DTC 段参数。"""
        import json
        path = filedialog.askopenfilename(
            title="导入 APK 调度 JSON",
            filetypes=[("JSON 文件", "*.json"), ("所有文件", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            accel, decel, same = apk_json_to_editor_states(payload)
            if not 1 <= len(accel) <= MAX_DEVICE_SEGMENTS:
                raise ValueError(f"加速频段数量 {len(accel)} 超出 1～{MAX_DEVICE_SEGMENTS}")
            if not 1 <= len(decel) <= MAX_DEVICE_SEGMENTS:
                raise ValueError(f"减速频段数量 {len(decel)} 超出 1～{MAX_DEVICE_SEGMENTS}")
            self._apply_editor_states(accel, decel, same)
            # APK JSON 不含 DTC 高级块：回到与 APK 一致的出厂值，保证结果只由 JSON 决定。
            dtc_page = getattr(self, "dtc_adv_page", None)
            if dtc_page is not None:
                dtc_page.reset_to_defaults()
            name = payload.get("name") or Path(path).stem
            # 保留 APK profile 的 id/name，保存时原地更新而不是新建一条。
            self._apk_schedule_meta = {"id": payload.get("id"), "name": name}
            self.log(f"[INFO] 已导入 APK 调制策略：{name}"
                     f"（加速 {len(accel)} 段 / 减速 {len(decel)} 段）")
            messagebox.showinfo(
                "导入成功",
                f"已导入：{name}\n加速 {len(accel)} 段 / 减速 {len(decel)} 段\n"
                f"{'加速/减速共用' if same else '加速与减速独立'}\n\n"
                "注：APK 格式不含最后一段终点，已按 200 Hz 处理。\n"
                "DTC 高级参数已回到 APK 默认值；请检查后点击「发参数」下发。",
            )
        except Exception as exc:
            self.log(f"[ERROR] 导入调制策略失败：{exc}")
            messagebox.showerror("导入失败", str(exc))

    def _apply_editor_states(self, accel_states, decel_states, same):
        was_syncing = self._syncing_strategies
        self._syncing_strategies = True
        try:
            self.accel_decel_same_var.set(bool(same))
            self._set_editor_count(len(accel_states), side="accel")
            for editor, state in zip(self.editors, accel_states):
                editor.import_state(state)
            self._set_editor_count(len(decel_states), side="decel")
            if same:
                for dst, src in zip(self.decel_editors, self.editors):
                    dst.import_state(src.export_state())
            else:
                for editor, state in zip(self.decel_editors, decel_states):
                    editor.import_state(state)
        finally:
            self._syncing_strategies = was_syncing
        self._apply_same_strategy_state()
        self.refresh_curves()

    def _show_strategy_unloaded(self):
        """策略表只能来自固件：清空本地编辑区并显示未同步提示。"""
        self._syncing_strategies = True
        try:
            for editors, tabs in (("accel", self.accel_segment_notebook),
                                  ("decel", self.decel_segment_notebook)):
                for editor in getattr(self, "editors" if editors == "accel" else "decel_editors"):
                    try:
                        tabs.forget(editor)
                        editor.destroy()
                    except tk.TclError:
                        pass
            self.editors = []
            self.decel_editors = []
            self._last_editor_index = {"accel": 0, "decel": 0}
            for label in getattr(self, "strategy_unloaded_labels", {}).values():
                try:
                    label.pack(anchor="nw", padx=6, pady=(4, 10))
                except tk.TclError:
                    pass
        finally:
            self._syncing_strategies = False
        try:
            self.refresh_curves()
        except Exception:
            pass

    def _hide_strategy_unloaded(self):
        for label in getattr(self, "strategy_unloaded_labels", {}).values():
            try:
                label.pack_forget()
            except tk.TclError:
                pass

    def _strategy_loaded(self) -> bool:
        return bool(self.editors and self.decel_editors)

    def on_close(self):
        try:
            self._save_ui_settings()
        except Exception:
            pass
        poll_id = getattr(self, "_live_poll_after_id", None)
        if poll_id is not None:
            try:
                self.after_cancel(poll_id)
            except tk.TclError:
                pass
            self._live_poll_after_id = None
        window = getattr(self, "waveform_window", None)
        if window is not None:
            try:
                window.close_window()
            except Exception:
                window.destroy()
        self._stop_serial_reader()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        try:
            self.host_bridge.stop()
        except Exception:
            pass
        try:
            self.vesc_tcp_bridge.stop()
        except Exception:
            pass
        try:
            self._udp_socket.close()
        except Exception:
            pass
        self.destroy()


# Windows bitmap-stretches a DPI-unaware process, which is why a Tk window looks
# soft on a 125-150% display: every glyph is drawn at 96 DPI and then scaled by
# the compositor. Declaring the process DPI aware makes Windows ask Tk for a
# native-resolution window instead, and ``tk scaling`` below then turns the font
# sizes (given in points) into the right number of physical pixels.
_DPI_SCALE = 1.0


def _enable_windows_dpi_awareness() -> float:
    """Make the process DPI aware and return its scale factor (1.0 on failure).

    Must run before ``tk.Tk()`` is created: Tk reads the display DPI once, when
    the interpreter is initialised.
    """
    if sys.platform != "win32":
        return 1.0
    try:
        import ctypes

        try:
            # 1 = system DPI aware. Tk handles one system DPI consistently;
            # per-monitor v2 would need Tk to re-layout on a monitor change.
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            ctypes.windll.user32.SetProcessDPIAware()
        try:
            dpi = int(ctypes.windll.user32.GetDpiForSystem())
        except Exception:
            hdc = ctypes.windll.user32.GetDC(0)
            dpi = int(ctypes.windll.gdi32.GetDeviceCaps(hdc, 88))  # LOGPIXELSX
            ctypes.windll.user32.ReleaseDC(0, hdc)
    except Exception:
        return 1.0
    if dpi < 72 or dpi > 480:
        return 1.0
    return dpi / 96.0


def main():
    """Create the application window and start Tk's event loop."""
    global _DPI_SCALE
    _DPI_SCALE = _enable_windows_dpi_awareness()
    app = UpperComputer()
    app.mainloop()


if __name__ == "__main__":
    main()
