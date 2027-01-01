#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STM32F103C8T6 VVVF 串口参数工具；ASCII CSV 与二进制波形流，兼容 VESC。"""

from __future__ import annotations

class _ConnectSuperseded(Exception):
    """更新的连接请求取代当前握手时抛出。"""
    pass

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import time
import socket
import threading
import queue
import re
import struct
import base64
import math
import collections
import sys
from pathlib import Path

# 使同级模块可导入，与进程工作目录无关；覆盖脚本直启、IDE 与工程根目录入 sys.path 的启动方式。
_PC_DIR = str(Path(__file__).resolve().parent)
if _PC_DIR not in sys.path:
    sys.path.insert(0, _PC_DIR)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

# 手机侧反向桥接应用的默认 TCP 端口；PC 作为客户端加入。
ANDROID_BRIDGE_PORT = 1349

# FLASH,LAYOUT 应答头部字段数：标签、命令与 7 个汇总量。
FLASH_LAYOUT_HEADER_FIELDS = 9


def parse_flash_layout_reply(reply):
    """解析 FLASH,LAYOUT 应答，返回 (layout, tables, error)。"""
    fields = (reply or "").split(",")
    if len(fields) < FLASH_LAYOUT_HEADER_FIELDS \
            or fields[:2] != ["FLASH", "LAYOUT"]:
        return None, [], "读取 Flash 实测占用失败"
    try:
        layout = {
            "fw": int(fields[2]),
            "strategy": int(fields[3]),
            "dyn": int(fields[4]),
            "table_bytes": int(fields[5]),
            "table_low": int(fields[6]),
            "table_limit": int(fields[7]),
            # 固件上报的是分区末端地址（完整 Flash 空间上界），不是容量寄存器值。
            "flash_end": int(fields[8]),
        }
    except ValueError:
        return None, [], "Flash 实测占用应答格式错误"
    # 表项紧跟头部：每张表三个字段（名称、地址、字节数）。
    tables = []
    rest = fields[FLASH_LAYOUT_HEADER_FIELDS:]
    for i in range(0, len(rest) - 2, 3):
        name, addr_s, size_s = rest[i], rest[i + 1], rest[i + 2]
        try:
            tables.append((name, int(addr_s), int(size_s)))
        except ValueError:
            pass
    return layout, tables, None

if __package__:
    from . import embedded_settings
else:
    # 脚本直启无包上下文；脚本目录已加入 sys.path，直接导入同级模块。
    import embedded_settings

try:
    from .protocol_utils import (
        BAUD_DEFAULT, RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, PROTOCOL_HELLO,
        BOOTLOADER_HELLO,
        VESC_COMM_SET_RPM, VESC_COMM_SET_CURRENT_BRAKE,
        VESC_COMM_TERMINAL_CMD, VESC_COMM_PRINT, VESC_COMM_CUSTOM_APP_DATA,
        VescStreamParser, vesc_frame,
        MODE_LABELS, MODE_FROM_CODE, BASE_MODE_LABELS, CARRIER_LABELS,
        CARRIER_FROM_CODE, RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS,
        SQUARE_PWM_FROM_CODE,
        WAVEFORM_TO_ID, WAVEFORM_FROM_ID, WAVEFORM_FROM_WIRE, bank_id_for_wire_name,
        BANKS, BANK_TO_ID, BANK_FROM_ID,
        ALT_BANK_AUTO, ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID,
        BANK_NAMES_BY_ID, set_firmware_bank_catalog, apply_poly_model_banks,
        computed_bank_name, DYNAMIC_BANK_BASE, CSV_DISPLAY_TO_NAME,
        COMPUTED_BANK_NAMES, COMPUTED_BANK_BASE,
        csv_name_from_pseudo_id, is_csv_pseudo_id, set_csv_bank_catalog,
        set_flash_table_catalog, set_dynamic_bank_base, strip_pending_tag,
        swa_angles_per_quadrant, swa_equivalent_switching_hz,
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
    from .flash_manager import FlashManagerTab
    from .device_config import DeviceConfigTab
    from .flash_manager import SwaFlashManager, CMD_JUMP, CMD_STATUS, FW_UPDATE_ID
except ImportError:
    from protocol_utils import (
        BAUD_DEFAULT, RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, PROTOCOL_HELLO,
        BOOTLOADER_HELLO,
        VESC_COMM_SET_RPM, VESC_COMM_SET_CURRENT_BRAKE,
        VESC_COMM_TERMINAL_CMD, VESC_COMM_PRINT, VESC_COMM_CUSTOM_APP_DATA,
        VescStreamParser, vesc_frame,
        MODE_LABELS, MODE_FROM_CODE, BASE_MODE_LABELS, CARRIER_LABELS,
        CARRIER_FROM_CODE, RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS,
        SQUARE_PWM_FROM_CODE,
        WAVEFORM_TO_ID, WAVEFORM_FROM_ID, WAVEFORM_FROM_WIRE, bank_id_for_wire_name,
        BANKS, BANK_TO_ID, BANK_FROM_ID,
        ALT_BANK_AUTO, ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID,
        BANK_NAMES_BY_ID, set_firmware_bank_catalog, apply_poly_model_banks,
        computed_bank_name, DYNAMIC_BANK_BASE, CSV_DISPLAY_TO_NAME,
        COMPUTED_BANK_NAMES, COMPUTED_BANK_BASE,
        csv_name_from_pseudo_id, is_csv_pseudo_id, set_csv_bank_catalog,
        set_flash_table_catalog, set_dynamic_bank_base, strip_pending_tag,
        swa_angles_per_quadrant, swa_equivalent_switching_hz,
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
    from flash_manager import FlashManagerTab
    from device_config import DeviceConfigTab
    from flash_manager import SwaFlashManager, CMD_JUMP, CMD_STATUS, FW_UPDATE_ID

# 链路默认使用固件上电波特率 115200，操作员可用
# 切换按钮显式选择任意支持速率（含 921600）。禁止程序自动提速，尤其在实时
# 波形显示启动后；参见 _candidate_bauds() 与 _switch_link_baudrate()。

# 内嵌默认值；操作员覆盖项以 Python 字面量保存到 PC/embedded_settings.py。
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
    "port": "",
    "auto_retry": True,
    "retry_count": 3,
    "retry_interval_ms": 400,
    "auto_reconnect": True,
    "port_autoscan": True,
    "enter_bootloader_on_connect": False,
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
        # 进程在 Tk 启动前已设为 DPI 感知；以下两步使布局匹配真实 DPI，否则窗口位图拉伸（字体发虚）或在 150% 屏上缩到 2/3。
        try:
            self.tk.call("tk", "scaling", max(1.0, _DPI_SCALE) * 96.0 / 72.0)
        except tk.TclError:
            pass
        # 初始窗口适配实际屏幕，小屏也能以可用尺寸打开，不出现屏幕外的 1080x700 窗口。
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        init_w = int(min(1080 * _DPI_SCALE, max(720 * _DPI_SCALE, screen_w - 60)))
        init_h = int(min(760 * _DPI_SCALE, max(440 * _DPI_SCALE, screen_h - 120)))
        self.geometry(f"{init_w}x{init_h}")
        self.minsize(int(560 * _DPI_SCALE), int(360 * _DPI_SCALE))
        self.ser = None
        self._rx_queue = queue.Queue()
        # 工作线程/串口读线程到 GUI 线程的异步投递队列：非 GUI 线程绝不直接调用
        # Tk（after/Tk 变量）。tkinter 的跨线程调用要等主线程回到 Tcl 事件循环，
        # 若主线程正阻塞在等串口应答，投递方会被一起卡住；串口读线程一旦停在这
        # 里，后续应答和波形帧都取不出来，表现为指令超时、波形断流与"数据为
        # X 秒前"。这里只入队，由主线程定时排空。
        self._ui_queue = collections.deque()
        self._reply_pending = collections.deque(maxlen=64)
        self._wave_stream_queue = queue.Queue(maxsize=8192)
        # 次级消费者（如磁链轨迹窗口）在此注册线程安全接收端，接收每帧解码波形；长连接共享同一路二进制流，不另开 UART；接收端不得触碰 Tk，渲染留在 GUI 线程。
        self._wave_stream_subscribers = []
        # 单路固件二进制流的引用计数所有权；仅最后一个消费者释放时才停流。时基值保存在此处。
        self._wave_stream_users = []
        self._wave_stream_active = False
        self._wave_stream_clock_hz = 1_000_000.0
        self._wave_stream_tick_cycles = 1
        self._wave_stream_mode_code = 0
        self._wave_stream_mode_name = "NONE"
        self._wire_rx_buffer = bytearray()
        self._vesc_parser = VescStreamParser()
        # 自动重连/波特率切换时 GUI 线程会重置本缓冲，而串口读线程可能正在解析；所有改动经此锁，解析器基于不可变快照与代次计数。
        self._wire_rx_lock = threading.RLock()
        self._wire_rx_generation = 0
        self._serial_transaction_lock = threading.RLock()
        self._port_open_lock = threading.RLock()
        self._param_transaction_active = False
        # 当前等待链路的控制命令数（频率/方向/停止/调制比/倍率）；尽力型流量在取事务锁前先检查，参数读取器也在行间让位该计数。
        self._control_pending = 0
        self._control_gate_lock = threading.Lock()
        # 同一时刻仅一个长串口任务（参数读取），在 GUI 线程外执行。
        self._serial_job_thread = None
        self._latest_telemetry = None
        self._last_flash_layout_refresh = 0.0
        self._latest_switchangle_bank_id = None
        # 编码器/保护快照由低频状态轮询刷新；保留为普通 Python 值，使串口读线程不触碰 Tk。
        self._encoder_status = None      # (rpm, position, index, ppr, valid, age)
        self._fault_status = None        # (latched, bkin_active, count, discharging, last_ms, now_ms)
        self._last_fault_notice = 0.0
        self._last_fault_banner = ""
        # 每个数值遥测行在此镜像供电流/母线示波器使用；仅在有消费者窗口时追加。
        self._telemetry_stream = collections.deque(maxlen=65536)
        self._telemetry_stream_active = False
        # 高速二进制电流流（type 4 帧），由串口线程解码、电流窗口消费，与 ASCII 遥测镜像相互独立。
        self._current_stream = collections.deque(maxlen=65536)
        self._current_stream_active = False
        self._reader_stop = threading.Event()
        self._reader_thread = None
        self._udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp_enabled = False
        # UDP 转发与固件 VOFA 订阅是两种状态；仅本时间戳记录 MCU 实际上报的数值行。
        self._last_vofa_telemetry_time = 0.0
        self._telemetry_subscribe_busy = False
        self._telemetry_subscribe_retry_at = 0.0
        self._pending_vofa_interval = VOFA_INTERVAL_DEFAULT_MS
        self._udp_host = "127.0.0.1"
        self._udp_port = 1347
        # TCP 桥接：手机通过该 COM 口与 PC 共享串口。
        self.host_bridge = HostBridge(self, port=1348)
        # 只读 VESC 端点：VESC Tool 经 TCP 连接看到相同遥测，但其命令被丢弃。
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
        # 断连自愈（防卡死）状态
        self._main_thread = threading.current_thread()
        self._last_rx_byte_time = 0.0
        self._last_tx_command_time = 0.0
        # 静默不等于断链；静默只触发单字节后台探测，仅探测失败才判定断链。
        self.SILENT_DEAD_SECONDS = 12.0
        # 心跳判定需旁证；仅连续 PROBE_FAIL_THRESHOLD 次失败才判定断链，任一收到字节清零计数。
        # DTC/波形满负荷时协议应答可能排队，阈值与超时需留出足够余量避免误判断连。
        self.PROBE_FAIL_THRESHOLD = 4
        self.PROBE_TIMEOUT = 1.8
        # 卡死链路上的驱动写调用可被无限期停放（write_timeout 只约束写后缓冲
        # 排空，不约束 WriteFile 本身）；探测线程存活超过该上限即视为一次失败，
        # 否则"探测线程存活则跳过"的门禁会把链路卡死变成永久状态。
        self.PROBE_HARD_CAP_SECONDS = 6.0
        self._probe_fail_streak = 0
        self._probe_lock = threading.Lock()  # 保护探测线程与读线程共享的连续失败计数
        self._probe_thread_started_at = 0.0  # 当前探测线程的启动时刻，用于硬上限判定
        self._probe_epoch = 0                # 探测换代计数；其他代次的迟到结果不计入
        # 无闩锁连接仲裁；由 Thread.is_alive() 回答尝试是否在进行，_connect_gen 单调递增。
        self._connect_gen = 0
        self._connect_thread = None       # 最近的连接工作线程，用 is_alive() 判断存活
        self._probe_thread = None         # 最近的心跳探测线程，用 is_alive() 判断存活
        self._last_drive_notch = 10
        # 手柄级位由后台线程合并下发；拖动时只保留最新目标，主线程不做串口往返。
        self._pending_drive_notch = None
        self._drive_send_running = False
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
        # GAIN 由滑条/输入框即时生效，无应用按钮；程序化刷新显示需加保护，避免误发 GAIN 命令。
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
        # 每次启动都从固件默认值(115200)开始，不沿用上次会话速率；操作员选择仅本次会话有效。
        initial_baud = normalize_baud(BAUD_DEFAULT)
        ui["baud"] = str(initial_baud)
        self.baud_var = tk.StringVar(value=str(initial_baud))
        self.auto_retry_var = tk.BooleanVar(value=bool(ui.get("auto_retry", True)))
        self.retry_count_var = tk.StringVar(value=str(ui.get("retry_count", 3)))
        self.retry_interval_var = tk.StringVar(value=str(ui.get("retry_interval_ms", 400)))
        self.auto_reconnect_var = tk.BooleanVar(value=bool(ui.get("auto_reconnect", True)))
        # Tk 变量的普通布尔镜像，供后台线程读取操作员偏好。
        self._auto_reconnect_enabled = bool(self.auto_reconnect_var.get())
        self.auto_reconnect_var.trace_add("write", self._on_auto_reconnect_changed)
        # 串口自动发现：后台轮询监视端口集合，把新出现设备交给正常连接工作线程。
        self.port_autoscan_var = tk.BooleanVar(value=bool(ui.get("port_autoscan", True)))
        self._port_autoscan_enabled = bool(self.port_autoscan_var.get())
        self.port_autoscan_var.trace_add("write", self._on_port_autoscan_changed)
        # 连接即进入 bootloader：连接前勾选后，上位机持续发送进入请求，
        # 即使固件处于死循环或关闭串口/中断也能在复位窗口被 bootloader 捕获。
        self.enter_bootloader_var = tk.BooleanVar(
            value=bool(ui.get("enter_bootloader_on_connect", False)))
        self._enter_bootloader_requested = bool(self.enter_bootloader_var.get())
        self.enter_bootloader_var.trace_add("write", self._on_enter_bootloader_changed)
        self._bootloader_entry_waiting = False
        self._skip_bootloader_entry = False
        self._port_watch_after_id = None
        self._port_watch_known = set()
        self._port_watch_primed = False
        self._port_watch_busy = False
        # 端口枚举在极端系统状态下可能停放；超时后强制解除忙旗，
        # 否则监听链虽仍每拍运行，扫描却永远不会再被触发。
        self._port_watch_started_at = 0.0
        self._port_watch_worker_id = 0
        self.PORT_WATCH_HARD_CAP_SECONDS = 10.0
        # 链路监管状态：仅记录事实与操作员意图，不使用忙碌闩锁。
        # _autoscan_user_block 与 _user_disconnected 分开：启动扫描失败不应
        # 阻止新插入的端口被选中，而显式点击"断开"必须阻止。
        self._autoscan_user_block = False
        self._user_disconnected = False
        self._link_dead = False
        # 启动/后台扫描的可见状态：未连接且仍在找设备时，状态栏要如实说明
        # "正在扫描重试"，否则实体机首次启动失败看起来像程序卡死。
        self._scan_pending = False
        # 物理断连会让多个模块同时报错；整次中断只闩锁一条 GUI 提示，成功握手后才清除。
        self._disconnect_alert_lock = threading.Lock()
        self._disconnect_alerted = False
        self._disconnect_notice_pending = False
        self._bootloader_busy = False
        # 串口对端仅运行 bootloader 时置位：保留连接、跳过 App 心跳与 INIT 流程，
        # 由烧录面板直接通过 0x51 协议写入固件。
        self._bootloader_detected = False
        self._watchdog_after_id = None

        self._wrap_labels = []
        self._build_scroll_container()
        self._build_toolbar()
        self.notebook = ttk.Notebook(self._content)
        self.notebook.pack(fill="both", expand=True, padx=3, pady=2)
        # 切到请求高度更大的标签（如「固件与开关角表」）时重新计算画布尺寸，
        # 否则表格与进度条沿用上一个标签的高度，表现为该区域一大片空白。
        self.notebook.bind("<<NotebookTabChanged>>", self._on_main_tab_changed)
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
        # 策略的唯一来源是单片机；未读取前显示明确提示并禁止上传。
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
            self.flash_tab = FlashManagerTab(self.notebook, self)
            self.notebook.add(self.flash_tab, text="固件与开关角表")
        except Exception as exc:
            self.log(f"固件与开关角表面板加载失败：{exc}")
            self.flash_tab = None
        try:
            self.device_cfg_tab = DeviceConfigTab(self.notebook, self)
            self.notebook.add(self.device_cfg_tab, text="元件参数")
        except Exception as exc:
            self.log(f"元件参数面板加载失败：{exc}")
            self.device_cfg_tab = None
        self._build_handle_rate_tab()
        self._show_strategy_unloaded()
        self._build_log()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.refresh_ports()
        self.host_bridge.start()
        self.vesc_tcp_bridge.start()
        self.after(300, self._auto_connect_on_start)
        self.after(20, self._drain_ui_queue)
        self._schedule_port_watch(3000)
        self._schedule_live_state_poll(350)
        self._schedule_link_watchdog(1000)

    def _on_auto_reconnect_changed(self, *_args):
        try:
            self._auto_reconnect_enabled = bool(self.auto_reconnect_var.get())
        except (tk.TclError, RuntimeError):
            pass
        if not self._auto_reconnect_enabled:
            return
        # 重新启用自动重连时立即补发一次重连请求：关闭期间链路可能已断开，
        # 而重连循环与 watchdog 都会因开关关闭而停摆，无人再发起恢复。
        # 守卫齐备（烧录/手动断开/存活循环/端口为空时直接返回），重复触发无副作用。
        if self._link_dead or (self.ser is None or not getattr(self.ser, "is_open", False)):
            self._request_reconnect()

    def _on_enter_bootloader_changed(self, *_args):
        try:
            self._enter_bootloader_requested = bool(self.enter_bootloader_var.get())
        except (tk.TclError, RuntimeError):
            pass

    def _on_port_autoscan_changed(self, *_args):
        try:
            self._port_autoscan_enabled = bool(self.port_autoscan_var.get())
        except (tk.TclError, RuntimeError):
            pass
        if self._port_autoscan_enabled:
            # 立即预热，使当前已存在的端口不被下一拍误判为新插入设备。
            self._port_watch_known = set()
            self._port_watch_primed = False

    def _connect_busy(self):
        """由线程存活状态派生，不单独存储尝试中标志。"""
        thread = self._connect_thread
        return thread is not None and thread.is_alive()


    def _build_scroll_container(self):
        """用可滚动画布包裹主窗口。"""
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
        # 内容请求高度只反映当前可见标签；必须把所有标签页的最大请求高度
        # 计入画布，否则切到更高的标签时表格/进度条被压扁为空白。
        nb = getattr(self, "notebook", None)
        if nb is not None:
            try:
                nb_h = nb.winfo_reqheight()
                max_tab_h = max((self.nametowidget(tab).winfo_reqheight()
                                 for tab in nb.tabs()), default=0)
                req_h = max(req_h, req_h - nb_h + max_tab_h)
            except (tk.TclError, ValueError):
                pass
        # 内容小于视口时拉伸填满，大于视口时交给滚动条。
        self._main_canvas.itemconfigure(self._content_window,
                                        width=max(vw, req_w),
                                        height=max(vh, req_h))
        self._main_canvas.configure(scrollregion=self._main_canvas.bbox("all"))

    def _on_main_tab_changed(self, _event):
        """切到「固件与开关角表」页时刷新开关角表目录的占用列。"""
        self._fit_content_to_viewport()
        tab = getattr(self, "flash_tab", None)
        if tab is None or not hasattr(tab, "_refresh_usage_column"):
            return
        try:
            if str(self.notebook.select()) != str(tab):
                return
        except tk.TclError:
            return
        try:
            tab._refresh_usage_column()
        except Exception:
            pass

    def _on_main_mousewheel(self, event):
        """滚轮滚动主窗口；指针在自带滚动/选择的控件上时不联动主界面。"""
        content = getattr(self, "_content", None)
        canvas = getattr(self, "_main_canvas", None)
        widget = getattr(event, "widget", None)
        if content is None or canvas is None or widget is None:
            return None
        # combobox 下拉列表等由 Tcl 创建的内部窗口路径可能保持为字符串。
        if isinstance(widget, str):
            try:
                widget = self.nametowidget(widget)
            except (tk.TclError, KeyError, ValueError):
                return None
        try:
            # Combobox 下拉弹窗、添加表对话框等独立顶层窗口不滚动主界面。
            if widget.winfo_toplevel() is not self:
                return None
        except tk.TclError:
            return None
        # Treeview / Combobox / Listbox / Spinbox 等自带滚轮语义，
        # 它们与外层的 bind_all 同时触发会造成“选择和主界面一起滚”。
        scroll_owners = frozenset((
            "Text", "Canvas", "Listbox", "Treeview", "TCombobox",
            "Combobox", "Spinbox", "TSpinbox",
        ))
        current = widget
        while current is not None:
            if current is content or current is canvas:
                break
            try:
                if current.winfo_class() in scroll_owners:
                    return None
            except tk.TclError:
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
        self.port_var = tk.StringVar(value=str(self._ui_settings.get("port", "") or ""))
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
        ttk.Button(frame, text="固化调制策略",
                   command=lambda: self.send_configuration(persist=True)).grid(row=0, column=14, padx=2, pady=1)
        ttk.Button(frame, text="保存 JSON", command=self.save_strategy_json).grid(row=0, column=9, padx=2, pady=1)
        ttk.Button(frame, text="导入 JSON", command=self.import_strategy_json).grid(row=0, column=10, padx=2, pady=1)
        frame.grid_columnconfigure(15, weight=1)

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
        ttk.Checkbutton(frame, text="连接即进入 bootloader（固件无响应时请复位设备）",
                        variable=self.enter_bootloader_var,
                        command=self._save_ui_settings).grid(row=1, column=13, columnspan=3,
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
        ttk.Button(segment_frame, text="刷新开关角表目录",
                   command=self._async_refresh_strategy_catalog).pack(side="left", padx=2, pady=1)
        self.vofa_button = ttk.Button(segment_frame, text="VOFA+", command=self.start_vofa_stream)
        self.vofa_button.pack(side="left", padx=(8, 2), pady=1)
        ttk.Label(segment_frame, text="遥测周期ms").pack(side="left", padx=(6, 1), pady=1)
        self.vofa_interval_var = tk.IntVar(value=self._ui_settings.get(
            "vofa_interval_ms", VOFA_INTERVAL_DEFAULT_MS))
        interval_box = ttk.Spinbox(segment_frame, from_=VOFA_INTERVAL_MIN_MS, to=VOFA_INTERVAL_MAX_MS,
                                   width=5, textvariable=self.vofa_interval_var,
                                   command=self.on_vofa_interval_changed)
        interval_box.pack(side="left", padx=1, pady=1)
        # Spinbox 命令仅在箭头按钮触发；键入值需显式提交，否则速率保持键入前的数值。
        interval_box.bind("<Return>", lambda _event: self.on_vofa_interval_changed())
        interval_box.bind("<FocusOut>", lambda _event: self.on_vofa_interval_changed())
        ttk.Button(segment_frame, text="实时波形与速度", command=self.open_waveform_window).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="三相电流/母线电压", command=self.open_current_waveform_window).pack(side="left", padx=2, pady=1)
        ttk.Button(segment_frame, text="磁链轨迹", command=self.open_flux_window).pack(side="left", padx=2, pady=1)
        ttk.Label(segment_frame, text="控制命令优先", anchor="w").pack(side="left", padx=4, pady=1)

    def _load_ui_settings(self):
        """载入 Python 内嵌设置模块的 operator 控件。"""
        defaults = dict(DEFAULT_UI_SETTINGS)
        defaults["notch_frequency_rates"] = dict(DEFAULT_UI_SETTINGS["notch_frequency_rates"])
        saved = getattr(embedded_settings, "UI_SETTINGS", {})
        if isinstance(saved, dict):
            defaults.update({key: saved[key] for key in defaults if key in saved})
        if not isinstance(defaults.get("notch_frequency_rates"), dict):
            defaults["notch_frequency_rates"] = {}
        return defaults

    def _save_ui_settings(self):
        """尽力保存设置；存储异常不影响串口链路。"""
        try:
            return self._save_ui_settings_impl()
        except Exception as exc:
            # 外层保护同时覆盖 Tk 变量访问失败；设置持久化不是保持串口连接的前提。
            try:
                self.log(f"[WARN] 保存上位机设置失败（不影响串口通信）：{exc}")
            except Exception:
                pass
            return False

    def _save_ui_settings_impl(self):
        """收集并持久化可见控件与手柄动态参数。"""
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
        if baud_value is not None:      # 自动扫描沿用上次的已知速率
            settings["baud"] = str(baud_value)
        settings["auto_retry"] = bool(self.auto_retry_var.get())
        settings["auto_reconnect"] = bool(self.auto_reconnect_var.get())
        try:
            settings["enter_bootloader_on_connect"] = bool(self.enter_bootloader_var.get())
        except (AttributeError, tk.TclError):
            settings["enter_bootloader_on_connect"] = False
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
            # 波特率刻意不写盘：程序总是从 BAUD_DEFAULT 启动，存储值只会与之矛盾。
            persisted = {key: value for key, value in settings.items()
                         if key != "baud"}
            save_settings(ui_settings=persisted)
            self._ui_settings = settings
            return True
        except Exception as exc:
            # 配置持久化是尽力型：只读目录或畸形本地设置都不得拆除已建立的串口连接。
            try:
                self.log(f"[WARN] 保存上位机嵌入式设置失败（通信连接保持不变）：{exc}")
            except Exception:
                pass
            return False

    def _build_global_waveform_controls(self):
        """在主界面暴露常用调制比倍率与捕获窗口。"""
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
        # 无应用按钮：滑条与输入框即时生效，释放/回车/失焦时立即冲刷最终值。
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
        """把操作员输入的微秒换算为 HAL DTG 并下发。"""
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
            # 可能由连接工作线程调用；绝不在那里写 Tk。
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
        """载入 Python 内嵌设置模块的车速参数。"""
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
        """编码器测速与硬件 BKIN 保护状态；只读面板。"""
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
        """下发操作员配置的每转脉冲数。"""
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
        """确认锁存的 BKIN 故障并刷新状态面板。"""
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
            values = snapshot[0]
            sample_time = snapshot[1]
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
            # 保存用户设置前先走完整校验路径。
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
        """在 Windows 客户端本地计算显示用电压比。"""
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
        if mode in (2, 5):  # SWAngle 与 DTC 直接上报指令电压比
            return max(0.0, raw_ratio)

        if waveform == 6:  # THI_SINE：等效 SVPWM 三次谐波注入
            return max(0.0, raw_ratio) * (2.0 / math.sqrt(3.0))
        if waveform == 7:  # THI_TRIANGLE：固件增益 74099/65536 = 1.130661
            return max(0.0, raw_ratio) * (74099.0 / 65536.0)
        # SPWM 与各 DPWM 变体保留正弦基波幅值。
        return max(0.0, raw_ratio)

    def _poll_protection_status(self):
        """尽力轮询编码转速与 BKIN 保护状态；非阻塞。"""
        if self.ser is None or not getattr(self.ser, "is_open", False):
            self._encoder_status = None
            self._fault_status = None
            self._render_motor_status()
            return
        # 串口句柄 open 不等于握手完成：后台正在 HELLO/INIT/读参数时，
        # 协议确认标志仍为 False，此时写 ENC,INFO 会撞上握手事务并在
        # 串口驱动层写超时。以握手完成作为唯一门禁，从源头避免并发写。
        if (not self._protocol_confirmed or not self._handshake_done
                or self._link_dead or self._connect_busy() or self._control_pending
                or self._serial_transaction_active()):
            return
        # 在途标志带时间戳上限：worker 异常退出时不得让面板永久停摆。
        started = getattr(self, "_protection_poll_started", 0.0)
        if started and (time.monotonic() - started) > 5.0:
            self._protection_poll_started = 0.0
        elif getattr(self, "_protection_poll_running", False):
            return
        if (self._udp_enabled or
                (self.waveform_window is not None and
                 getattr(self.waveform_window, "continuous", False))):
            # 保持波形流不受影响，后续轮询会补上。
            return
        # 串口事务在后台线程内自持自放，结果回主线程应用；避免阻塞 Tk 主线程。
        self._protection_poll_running = True
        self._protection_poll_started = time.monotonic()
        try:
            threading.Thread(target=self._protection_poll_worker, daemon=True,
                             name="poll-protection").start()
        except RuntimeError:
            self._protection_poll_running = False
            self._protection_poll_started = 0.0

    def _protection_poll_worker(self):
        """后台拿锁后执行两个状态查询，结果交回主线程解析与渲染。"""
        if not self._serial_transaction_lock.acquire(blocking=False):
            self._protection_poll_running = False
            return
        replies = None
        try:
            replies = {
                "enc": self._send_one_unlocked("ENC,INFO", timeout=0.30, log_io=False),
                "fault": self._send_one_unlocked("FAULT,INFO", timeout=0.30, log_io=False),
            }
            # 命令通道静默（设备无应答）时，ENC 与 FAULT 查询同时失败：
            # 面板中的故障信息可能过时。以单命令补查 FAULT,INFO 做兜底，
            # 只要设备在任一时隙应答就能刷新保护状态。
            if not replies.get("fault") and not replies.get("enc"):
                replies["fault"] = self._send_one_unlocked(
                    "FAULT,INFO", timeout=0.30, log_io=False)
        except Exception as exc:
            self.log(f"[WARN] 编码器/故障状态查询失败：{exc}")
        finally:
            self._serial_transaction_lock.release()
            self._protection_poll_running = False
        if replies is None:
            return
        self._ui_on_main(self._apply_protection_replies, replies)

    def _sync_all_device_parameters(self):
        """连接完成后从固件全量读回设备参数，不沿用本地默认值/源码解析值。

        顺序与依赖：先读设备身份/状态类（VOFA、死区、编码器 PPR），再读调制
        策略参数表与元件参数；所有写入界面的动作都经主线程执行。
        """
        if not self._protocol_confirmed:
            return
        try:
            self._sync_vofa_state()
        except Exception as exc:
            self.log(f"[WARN] 读取 VOFA 状态失败：{exc}")
        try:
            self.read_deadtime(quiet=True)
        except Exception as exc:
            self.log(f"[WARN] 读取死区状态失败：{exc}")
        try:
            self._sync_encoder_from_device()
        except Exception as exc:
            self.log(f"[WARN] 读取编码器信息失败：{exc}")
        try:
            self.read_configuration(quiet=True)
        except Exception as exc:
            self.log(f"[WARN] 连接后读取调制策略失败：{exc}；策略区保持未同步，不能上传")
        try:
            cfg_tab = getattr(self, "device_cfg_tab", None)
            if cfg_tab is not None:
                cfg_tab.auto_read()
        except Exception as exc:
            self.log(f"[WARN] 连接后读取元件参数失败：{exc}")

    def _sync_encoder_from_device(self):
        """读取 ENC,INFO 中的设备 PPR 并回填界面。"""
        try:
            reply = self.send_one("ENC,INFO", timeout=0.8, log_io=False)
        except Exception:
            return
        parsed = self._parse_encoder_info_reply(reply)
        if parsed is None:
            return
        self._encoder_status = parsed
        ppr = int(parsed[3])
        if ppr <= 0:
            return

        def _apply():
            try:
                self.motor_ppr_var.set(str(ppr))
            except (tk.TclError, AttributeError, RuntimeError):
                pass
            self._ui_settings["encoder_ppr"] = str(ppr)
            try:
                self._render_motor_status()
            except Exception:
                pass
        try:
            self._ui_call_sync(_apply)
        except Exception:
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
                # 设备上报的 PPR 是唯一真值：运行中回填，避免界面显示过时数值。
                try:
                    ppr = int(parsed[3])
                    if ppr > 0:
                        self.motor_ppr_var.set(str(ppr))
                        self._ui_settings["encoder_ppr"] = str(ppr)
                except (tk.TclError, AttributeError, RuntimeError, TypeError, ValueError):
                    pass
        if fault is not None:
            parsed = fault(fault_reply)
            if parsed is not None:
                prev = self._fault_status
                # 事件行可能携带更新计数（轮询应答在途时故障已发生），
                # 计数回退的过期快照不得覆盖较新快照。
                if prev is None or parsed[2] >= prev[2]:
                    self._fault_status = parsed
                    self._fault_status_elapsed_ms = None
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
        """故障横幅限频，避免重复故障刷屏。"""
        now = time.monotonic()
        if text != self._last_fault_banner or (now - self._last_fault_notice) > 2.0:
            self.log("[FAULT] " + text)
            self._last_fault_banner = text
            self._last_fault_notice = now

    def _handle_fault_event_line(self, line: str):
        """立即响应主动上报的 FAULT,BKIN / RELEASED 事件。

        事件行自带计数/电平/最近故障 tick，直接刷新面板快照，不依赖
        轮询往返；随后排一次轮询补全完整快照。事件行与轮询应答在
        _apply_protection_replies 中以计数新旧裁决，避免过期快照覆盖较新状态。
        """
        if line == "FAULT,BKIN" or line.startswith("FAULT,DETAIL,"):
            fields = (line or "").split(",")
            if len(fields) >= 4:
                try:
                    count = int(fields[2])
                    last_ms = int(fields[3])
                    prev = self._fault_status
                    prev_count = prev[2] if prev else -1
                    if count >= prev_count:
                        self._fault_status = (
                            True, True, count, False, last_ms, 0, last_ms)
                        self._fault_status_elapsed_ms = 0.0
                        self._render_motor_status()
                except (ValueError, tk.TclError, IndexError):
                    pass
            self._log_fault_event("检测到 BKIN 硬件保护动作，输出已封锁。")
        elif line.startswith("FAULT,RELEASED,"):
            fields = (line or "").split(",")
            count = None
            if len(fields) >= 3:
                try:
                    count = int(fields[2])
                except ValueError:
                    count = None
            if count is not None:
                prev = self._fault_status
                prev_count = prev[2] if prev else -1
                if count >= prev_count:
                    self._fault_status = (
                        False, False, count, False, 0, 0, 0)
                    self._fault_status_elapsed_ms = 0.0
                    self._render_motor_status()
            self._log_fault_event("BKIN 故障已恢复，锁存自动解除。")
        self._ui_on_main(lambda: self.after(80, self._poll_protection_status))

    def _render_motor_status(self):
        """在 GUI 线程把线程安全快照写入 Tk 变量。"""
        if not hasattr(self, "motor_rpm_var"):
            return
        enc = self._encoder_status
        if enc is None:
            self.motor_rpm_var.set("实测转速：-- rpm")
            self.motor_position_var.set("位置：-- count")
            self.motor_index_var.set("Z 相：--")
        else:
            # ENC,INFO 最后一个字段是收到应答时刻的 monotonic 时间戳，
            # age 由当前时间与之求差。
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
        elapsed_ms = getattr(self, "_fault_status_elapsed_ms", None)
        if elapsed_ms is None:
            elapsed = max(0, (int(now_ms) - int(last_ms))) / 1000.0
            fault_text = f"{elapsed:.1f}s 前"
        elif last_ms:
            fault_text = f"{elapsed_ms:.1f}s 前"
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
            if self._bootloader_busy:
                # 进入 bootloader / 烧录期间串口会按预期关闭重开，这不是链路故障。
                self.live_state_var.set("正在 bootloader 中烧录，串口短暂重连属预期流程……")
                self._schedule_live_state_poll(350)
                return
            if self.ser is None or not getattr(self.ser, "is_open", False):
                if self._scan_pending and not self._user_disconnected:
                    # 实体机首次启动时设备可能尚未上电/蓝牙尚未就绪；
                    # 状态栏如实反映"后台持续重试"，避免被误认为程序停摆。
                    self.live_state_var.set("未发现设备；正在后台持续扫描重试……")
                else:
                    self.live_state_var.set("串口未连接；连接单片机后将刷新实时状态。")
            elif self._link_dead:
                if self._scan_pending and not self._user_disconnected:
                    self.live_state_var.set("未发现设备；正在后台持续扫描重试……")
                else:
                    self.live_state_var.set("串口链路已中断；正在后台自动重连……")
            else:
                snapshot = self._latest_telemetry
                # 过期遥测不能让状态栏停在被动"等待"态并使链路完全空闲；
                # 继续落到下面的 STATE,GET 轮询，保持面板实时刷新。
                # 判定阈值必须大于固件在重载流下的遥测周期（100 ms）留出
                # 抖动余量，否则每次载波突发都会闪一条"延迟"提示。这里的
                # 阈值只用于决定"还画不画这一帧"，不是故障判据。
                telemetry_fresh = (snapshot is not None and len(snapshot[0]) == 10
                                   and (time.monotonic() - snapshot[1]) < 3.0)
                if telemetry_fresh:
                    values = snapshot[0]
                    sample_time = snapshot[1]
                    chop_async = snapshot[2] if len(snapshot) > 2 else 0
                    topology = snapshot[3] if len(snapshot) > 3 else 0
                    age = max(0.0, time.monotonic() - sample_time)
                    (f_hz, ratio, mode_id, waveform_id, carrier_hz,
                     iu, iv, iw, vbus, temp_c) = values
                    mode = self.describe_mode_id(int(round(mode_id)),
                                                  carrier_hz, f_hz,
                                                  chop_async, topology)
                    wf_id = int(round(waveform_id))
                    waveform = WAVEFORM_FROM_ID.get(wf_id, f"未知波形({wf_id})")
                    freshness = "" if age < 1.5 else f" | 数据为 {age:.1f} s 前"
                    display_voltage_ratio = self.normalized_voltage_ratio(int(round(mode_id)), ratio, wf_id)
                    carrier_seg = self._carrier_display_segment(
                        int(round(mode_id)), waveform, f_hz, carrier_hz,
                        chop_async=chop_async, topology=topology)
                    self.live_state_var.set(
                        f"基波 {f_hz:.3f} Hz | 电压={display_voltage_ratio:.4f} ({display_voltage_ratio * 100.0:.1f}%) | "
                        f"策略 {mode} |{carrier_seg} "
                        f"Iu/Iv/Iw={iu:.3f}/{iv:.3f}/{iw:.3f} A | "
                        f"母线 {vbus:.3f} V | IPM 温度 {format_temperature(temp_c)}{freshness}")
                else:
                    wave_active = (self.waveform_window is not None and
                                   getattr(self.waveform_window, "continuous", False))
                    # 失效的 VOFA 流不得禁用被动兜底；无需重启恢复它的唯一途径是 STATE,GET。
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
                    if (not self._serial_transaction_active() and
                            time.monotonic() - getattr(self, "_last_vofa_telemetry_time", 0.0) > 3.0):
                        self.refresh_telemetry_subscription(reason="数值遥测中断")
                    # STATE,GET 由现有协议分发器匹配。不能为等待后台连接/配置
                    # 工作线程可能持有数秒的事务而阻塞 GUI：非阻塞取锁，链路忙时
                    # 直接跳过本次轮询。
                    # 一次 STATE,GET 最坏要等 0.12 s，放在 Tk 主线程就是可见
                    # 掉帧；事务交给后台线程，解析与显示回到主线程执行。
                    if not self._control_pending and not self._serial_transaction_active():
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
                # 后台握手期间 _poll_protection_status 在入口自行跳过，
                # 不往正在握手的串口写数据。
                if not getattr(self, "_motor_status_poll_count", 0):
                    self._motor_status_poll_count = 0
                self._motor_status_poll_count += 1
                if self._motor_status_poll_count >= 2:
                    self._motor_status_poll_count = 0
                    self._poll_protection_status()
                # VOFA 活跃时用 33 ms（30 Hz），无遥测时退到 200 ms 避免空轮询。
                snapshot = self._latest_telemetry
                vofa_active = (snapshot is not None and
                               (time.monotonic() - snapshot[1]) < 1.0)
                self._schedule_live_state_poll(33 if vofa_active else 200)

    def _state_get_worker(self):
        """后台取一次实时状态帧；结果交回主线程解析。"""
        if not self._serial_transaction_lock.acquire(blocking=False):
            return
        response = ""
        try:
            response = self._send_one_unlocked("STATE,GET", timeout=0.25, log_io=False)
        except Exception:
            response = ""
        finally:
            self._serial_transaction_lock.release()
        self._ui_on_main(self._apply_state_get_reply, response)

    def _apply_state_get_reply(self, response):
        if not response.startswith("STATE,"):
            misses = getattr(self, "_state_poll_misses", 0) + 1
            self._state_poll_misses = misses
            if misses >= 6:
                self.live_state_var.set("串口已连接；尚未收到实时参数，请检查单片机遥测或启用 VOFA+。")
            return
        self._state_poll_misses = 0
        fields = response.split(",")
        if len(fields) < 12:
            self.live_state_var.set("串口已连接；状态帧格式不匹配，等待下一帧实时参数。")
            return
        try:
            freq_hz = int(fields[1]) / FREQ_SCALE
            direction = "反转 U-W-V" if int(fields[2]) else "前进 U-V-W"
            mode_id = int(fields[3])
            waveform = WAVEFORM_FROM_WIRE.get(fields[4], "未知波形")
            waveform_id = WAVEFORM_TO_ID.get(waveform, 0)
            ratio = int(fields[5]) / RATIO_SCALE
            carrier_field = fields[6]
            chop_async = int(fields[12]) if len(fields) >= 14 else 0
            topology = int(fields[13]) if len(fields) >= 14 else 0
            if mode_id == 2:
                bank = bank_id_for_wire_name(carrier_field)
                self._latest_switchangle_bank_id = None if bank == 65535 else bank
            else:
                self._latest_switchangle_bank_id = None
            carrier_hz = carrier_frequency_from_parameter(
                freq_hz, mode_id, carrier_field)
            mode = self.describe_mode_id(mode_id, carrier_hz, freq_hz,
                                          chop_async, topology)
            currents = [int(fields[i]) / 1000.0 for i in (7, 8, 9)]
            vbus = int(fields[10]) / 1000.0
            temp_c = ntc_temperature_c(float(fields[11]))
            temperature = format_temperature(temp_c)
            self._latest_telemetry = (
                (freq_hz, ratio, mode_id, waveform_id, carrier_hz,
                 currents[0], currents[1], currents[2], vbus, temp_c),
                time.monotonic(), chop_async, topology,
            )
            display_voltage_ratio = self.normalized_voltage_ratio(mode_id, ratio, waveform_id)
            # SYNC 的载波字段是 0.1 Hz 缩放的载波比；其余模式不展示原始字段。
            sync_ratio_param = None
            if mode_id == 1:
                try:
                    sync_ratio_param = int(carrier_field) / FREQ_SCALE
                except ValueError:
                    sync_ratio_param = None
            carrier_seg = self._carrier_display_segment(
                mode_id, waveform, freq_hz, carrier_hz, sync_ratio_param,
                chop_async=chop_async, topology=topology)
            self.live_state_var.set(
                f"基波 {freq_hz:.3f} Hz | 电压={display_voltage_ratio:.4f} ({display_voltage_ratio * 100.0:.1f}%) | "
                f"策略 {mode} |{carrier_seg} "
                f"Iu/Iv/Iw={currents[0]:.3f}/{currents[1]:.3f}/{currents[2]:.3f} A | "
                f"母线 {vbus:.3f} V | IPM 温度 {temperature} | 方向 {direction}")
        except (ValueError, IndexError):
            self.live_state_var.set("串口已连接；状态帧无法解析，等待下一帧实时参数。")

    def _send_vesc_control(self, comm_id: int, value: int, *, log_io: bool = True) -> None:
        """发送一条 VESC 标准控制包（SET_RPM/SET_CURRENT_BRAKE）。

        控制包无 ASCII 应答；执行结果经 FREQ,GET 读回确认。
        """
        if not self._require_serial():
            return
        payload = bytes((comm_id,)) + struct.pack(">i", value)
        if not self._serial_transaction_lock.acquire(timeout=max(4.0, 5.0)):
            raise RuntimeError("串口事务等待超时：链路可能已卡死")
        try:
            ser = self.ser
            if ser is None or not getattr(ser, "is_open", False):
                raise RuntimeError("串口未连接")
            frame = vesc_frame(payload)
            if log_io:
                self.log(f">> [VESC] comm={comm_id} value={value}")
            self._last_tx_command_time = time.monotonic()
            ser.write(frame)
        finally:
            self._serial_transaction_lock.release()

    def _readback_frequency_x10(self, timeout: float = 2.0) -> int:
        """经 FREQ,GET 读回设备当前目标频率（0.1 Hz）。"""
        reply = self.send_one("FREQ,GET", timeout=timeout)
        fields = reply.split(",")
        if len(fields) != 2 or fields[0] != "FREQ" or not fields[1].isdigit():
            raise RuntimeError(reply or self._no_response_hint("FREQ,GET"))
        return int(fields[1])

    def set_frequency(self):
        """设置连接控制器的基波频率（VESC SET_RPM 包，方向由符号承载）。"""
        if not self._require_serial():
            return
        try:
            freq_x10 = scaled(self.runtime_freq.get(), FREQ_SCALE, "运行基波频率")
            if freq_x10 < 0 or freq_x10 > FREQ_MAX_X10:
                raise ValueError("运行频率必须在 0～20000 Hz 范围内")
            # ERPM = 60 × f = freq_x10 × 6；符号承载方向，与 DIR 状态一致。
            erpm = freq_x10 * 6
            if self.direction_value:
                erpm = -erpm
            self._send_vesc_control(VESC_COMM_SET_RPM, erpm)
            actual = self._readback_frequency_x10()
            if actual != freq_x10:
                raise RuntimeError(
                    f"频率设定未生效：目标 {unscale(freq_x10, FREQ_SCALE)} Hz，"
                    f"设备读回 {unscale(actual, FREQ_SCALE)} Hz。"
                    "频率可能超出当前策略表范围，或链路丢帧。")
            self.runtime_freq.set(unscale(actual, FREQ_SCALE))
        except Exception as exc:
            self._report_serial_error("设置频率失败", exc)

    def stop_output(self):
        """停止输出（VESC SET_CURRENT_BRAKE 包），并经 FREQ,GET 确认。"""
        if not self._require_serial():
            return
        try:
            # 固件以制动电流字段非零触发停机；量值无物理意义，取 1 A。
            self._send_vesc_control(VESC_COMM_SET_CURRENT_BRAKE, 1000)
            actual = self._readback_frequency_x10()
            if actual != 0:
                raise RuntimeError(
                    f"停止命令未生效：设备读回频率 {unscale(actual, FREQ_SCALE)} Hz。")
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
        """把 d(f)/dt 换算为等效加速度的线性车速系数。"""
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
        """配置惰行调制比斜坡与各手柄位变化率。"""
        page = ttk.Frame(self.notebook, padding=5)
        self.notebook.add(page, text="手柄级位 / 加速度")

        # 惰行只影响调制比，故其控件放在逐挡加速度表上方。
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
        # 短屏也保持每个挡位可编辑，表格放入垂直滚动容器。
        scroll_area = ttk.Frame(page)
        scroll_area.pack(fill="both", expand=True, pady=(0, 2))
        # 不让内嵌 16 行表把滚动容器撑到完整自然高度，否则短屏上底部按钮会被挤出视口。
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

        # 初始配置仅是起点；每个有效挡位独立可编辑，数值保存在内嵌设置模块。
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
        # 惰行只控制调制比斜坡；该手柄位的基波频率固定为零。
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
                # 惰行只控制调制比斜坡；其基波频率有意保持。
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
            # 滑行位不得改变请求的基波频率。
            values[9] = 0.0
            self.notch_rate_vars[9].set("0.000")
            self._sync_accel_from_rate(9)
            self.notch_rate_values = values
            self._refresh_all_notch_accelerations()
            self._save_ui_settings()
            self.log("[INFO] 已应用并保存全部手柄级位变化率/加速度参数。")
            if self.ser is not None and getattr(self.ser, "is_open", False):
                self._queue_drive_send(self._last_drive_notch)
        except (ValueError, TypeError, tk.TclError) as exc:
            messagebox.showerror("级位参数无效", str(exc), parent=self)

    def _build_direction_tab(self):
        # 方向控件嵌入牵引手柄同标签页。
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

    # 实时 GAIN 控制（无应用按钮）
    def _set_gain_display(self, number):
        """程序化回显（握手/回读/写成功）。"""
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
        # 仅同步滑条与状态：此处改写输入框会与用户光标冲突。
        self._gain_ui_syncing = True
        try:
            self.gain_var.set(number)
            self.gain_status_var.set(f"当前倍率：{number:.2f}")
        finally:
            self._gain_ui_syncing = False
        self._queue_gain(number, delay_ms=250)

    def _queue_gain(self, number, delay_ms=120):
        """实时编辑防抖；仅最新值下发串口。"""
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
        """GAIN 的唯一串口入口，界面实时生效；gain=None 时读取输入框的值。"""
        if self.ser is None or not getattr(self.ser, "is_open", False):
            # 离线时保留本地值并持久化，不在每次滑条移动时弹断连提示。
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
        self._queue_drive_send(notch)

    def _queue_drive_send(self, notch):
        # 拖动手柄会在主线程连续触发；只记录最新级位并交由后台线程发送，
        # 避免每个移动事件都在 GUI 线程阻塞等待串口应答。
        self._pending_drive_notch = max(0, min(15, int(notch)))
        if self._drive_send_running:
            return
        self._drive_send_running = True
        try:
            threading.Thread(target=self._drive_send_worker, daemon=True,
                             name="drive-send").start()
        except RuntimeError:
            self._drive_send_running = False

    def _drive_send_worker(self):
        # 循环取出最新级位逐条下发；send_drive 自行捕获异常，工作线程不退出。
        try:
            while True:
                notch = self._pending_drive_notch
                self._pending_drive_notch = None
                if notch is None:
                    break
                self.send_drive(notch)
        finally:
            self._drive_send_running = False
            # 退出瞬间若又收到新级位，补派一次，避免遗漏最后一条。
            if self._pending_drive_notch is not None:
                self._queue_drive_send(self._pending_drive_notch)

    def _lever_rate_x10(self, notch):
        """返回配置的有符号频率变化率，单位 0.1 Hz/s。"""
        notch = max(0, min(15, int(notch)))
        if notch == 9:
            return 0  # 滑行只改变调制比，不改变基频目标值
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
            # 高负荷模式下固件应答可能迟到，单次短窗超时后补发，降低误报。
            ratio_response = self.send_one(ratio_command, timeout=3.0)
            if not ratio_response.startswith("OK,") and not self._is_retryable_command(ratio_command):
                ratio_response = self.send_one(ratio_command, timeout=3.0)
            if ratio_response != f"OK,RATIO,COAST,{coast_target}":
                raise RuntimeError(ratio_response or self._no_response_hint(ratio_command))

            command = f"FREQ,RATE,{rate_x10}"
            expected = f"OK,FREQ,RATE,{rate_x10}"
            response = self.send_one(command, timeout=3.0)
            if response != expected:
                response = self.send_one(command, timeout=3.0)
            if response != expected:
                raise RuntimeError(response or self._no_response_hint(command))
            desc = "升频" if rate_x10 > 0 else "降频" if rate_x10 < 0 else "保持频率"
            self.log(f"[INFO] {desc}速率：{rate_x10 / 10.0:.1f} Hz/s；"
                     f"调制比目标={'0（滑行）' if coast_target else '恢复到当前策略目标'}")
        except Exception as exc:
            self.log(f"[ERROR] 手柄频率变化率命令失败：{exc}")
            # 高负荷模式下单次命令超时属瞬态；只写日志，不弹模态框挂起主线程，
            # 操作员再次拖动即可恢复。
            self.log("[INFO] 链路繁忙，命令未确认；再次操作即可重试。")

    def send_ratio_ramp_rates(self):
        """应用惰行与惰行后调制比恢复速率。"""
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
        """从 poly_model.c/.h 载入开关角元数据。"""
        try:
            from poly_model_generator import load_switchangle_banks, describe_bank
        except ImportError:
            try:
                from .poly_model_generator import load_switchangle_banks, describe_bank
            except ImportError:
                return
        try:
            banks = load_switchangle_banks()
            if banks and apply_poly_model_banks(banks):
                self.log("[INFO] 已从 Core/Src/poly_model.c 读取开关角模型：" +
                         "；".join(describe_bank(bank) for bank in banks))
        except Exception as exc:  # 仅用于离线显示，失败不致命
            self.log(f"[WARN] 未能读取 poly_model：{exc}")

    def vofa_interval_ms(self) -> int:
        """工具栏选择的遥测周期，钳制到固件范围。"""
        try:
            value = int(self.vofa_interval_var.get())
        except (AttributeError, TypeError, ValueError):
            return VOFA_INTERVAL_DEFAULT_MS
        return max(VOFA_INTERVAL_MIN_MS, min(VOFA_INTERVAL_MAX_MS, value))

    def _vofa_send(self, enable: bool) -> tuple:
        """发送 VOFA,<0|1>[,<ms>]，返回使能与间隔。"""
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
        """重连后恢复遥测状态：VOFA,GET。"""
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
        # 控件刷新在 GUI 线程执行，即使由连接工作线程触发。
        self._ui_on_main(self._apply_vofa_state_ui, interval)

    def _apply_vofa_state_ui(self, interval):
        if interval is not None:
            try:
                self.vofa_interval_var.set(interval)
            except tk.TclError:
                pass
        self._update_vofa_button()

    def refresh_telemetry_subscription(self, reason="", force=False, interval=None):
        """后台重订阅固件 VOFA 流，不阻塞 Tk 主线程；事务锁非阻塞获取，链路忙时排重试。"""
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
        # 在创建工作线程前读取 Tk 变量：串口工作线程绝不可触碰 Tk。
        if interval is None:
            interval = self.vofa_interval_ms()

        def finish(result, error, quiet=False, retry_delay=None):
            def done():
                self._telemetry_subscribe_busy = False
                ok = result.startswith(("VOFA,1", "OK,VOFA,1"))
                if ok:
                    # 复查间隔需与 VOFA 流自然恢复周期匹配，避免抢占事务锁。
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
            self._ui_on_main(done)

        def worker():
            # RLock 线程相关：获取与释放必须都在本工作线程，不能放到调用方；
            # 非阻塞取锁使 Tk 保持响应。
            if not self._serial_transaction_lock.acquire(blocking=False):
                finish("", "", quiet=True, retry_delay=0.4)
                return
            result = ""
            error = ""
            try:
                result = self._send_one_unlocked("VOFA,GET", timeout=0.5,
                                                 log_io=False)
                # 已开启但周期与本次请求不同（例如电流窗要求自己的采样周期）
                # 时也要重设；只看开关状态会让窗口状态栏宣称的周期与实际不符。
                need_set = result.startswith("VOFA,0") or not result
                if not need_set:
                    parts = result.split(",")
                    try:
                        actual = int(float(parts[2])) if len(parts) > 2 else None
                    except (IndexError, ValueError):
                        actual = None
                    need_set = actual != interval
                if need_set:
                    result = self._send_one_unlocked(
                        f"VOFA,1,{interval}", timeout=1.0, log_io=False)
                    if not result.startswith(("OK,VOFA,", "VOFA,1")):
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
        """整数载波比锁定已移除，载波自由运行。"""
        return

    def on_vofa_interval_changed(self):
        """流运行中重发速率，立即生效。"""
        interval = self.vofa_interval_ms()
        self._pending_vofa_interval = interval
        self._ui_settings["vofa_interval_ms"] = interval
        self._save_ui_settings()
        if not getattr(self, "_udp_enabled", False):
            return          # 下次启动流时生效
        if not self._require_serial():
            return
        try:
            _, applied = self._vofa_send(True)
            if applied is None:
                self.log(f"[WARN] 固件未回送遥测周期（仅支持默认速率的固件），已请求 {interval} ms。")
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
                # UDP 转发不是固件订阅；关闭镜像时不得发送 VOFA,0 而清空数值条。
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
        """打开 Iu/Iv/Iw + Vdc 四通道示波器（单实例）。"""
        if (self.current_waveform_window is not None
                and self.current_waveform_window.winfo_exists()):
            self.current_waveform_window.lift()
            self.current_waveform_window.focus_force()
            return
        self.current_waveform_window = CurrentWaveformWindow(self)

    def open_flux_window(self):
        """打开任意调制方式的定子磁链（α-β 轨迹）窗口。"""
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
        """加入共享二进制流，无人占用时启动它。

        与其他窗口无关，可独立运行。window_ms 是调用方的显示窗口；
        固件只接受 0..100，在此钳位。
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

        # 上一会话遗留的流会使 START 应答 ALREADY_ACTIVE；先停止并取走它的
        # 应答，再发 START。若用不等应答的发送，STOP 的 OK 会在 START 等待
        # 期间抵达并被当作不匹配应答，既污染日志也把迟到行留在队列里。
        try:
            self.send_one("CAPTURE,STREAM,STOP", timeout=0.5, log_io=False)
        except Exception:
            pass
        response = self.send_one(f"CAPTURE,STREAM,START,{stream_window}", timeout=1.2)
        fields = response.split(",") if response else []
        if len(fields) != 8 or fields[:4] != ["OK", "CAPTURE", "STREAM", "START"]:
            raise RuntimeError(response or "CAPTURE,STREAM,START 应答超时")
        mode_name = fields[4].upper()
        # CAPTURE,STREAM,START 应答只上报 NONE/EVENT/PWM 三种模式名。
        mode_code = {"NONE": 0, "EVENT": 1, "PWM": 2}.get(mode_name)
        if mode_code is None:
            raise RuntimeError(f"固件返回了未知连续波形模式：{mode_name}")
        self._wave_stream_mode_name = mode_name
        self._wave_stream_mode_code = mode_code
        self._wave_stream_clock_hz = max(1.0, float(fields[5]))
        self._wave_stream_tick_cycles = max(1, int(fields[6]))
        self._wave_stream_active = True
        return self._wave_stream_snapshot(True)

    def release_wave_stream(self, owner, *, send_command=True):
        """退出共享流；仅最后使用者离开时停止。"""
        if owner in self._wave_stream_users:
            self._wave_stream_users.remove(owner)
        if self._wave_stream_users:
            return False                      # 仍有其他窗口占用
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
        """链路断开：新连接没有活动的固件流。"""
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
        # 镜像全程是程序性写入：两侧编辑器都屏蔽编辑事件，避免 import /
        # 重建控件 / 启停控件过程中再排一次 _emit_change 回到本函数形成自激。
        guarded = []
        try:
            for ed in list(self.editors) + list(self.decel_editors):
                guarded.append((ed, getattr(ed, "_importing_state", False)))
                ed._importing_state = True
            self._set_editor_count(len(self.editors), side="decel")
            for src, dst in zip(self.editors, self.decel_editors):
                state = src.export_state()
                # 镜像须幂等：状态一致时不触发 import_state，避免通知自激。
                if dst.export_state() == state:
                    continue
                dst.import_state(state)
                changed = True
            # 级联子策略在 import_state 里只登记为待刷新状态，由 after_idle 重建；
            # 镜像后若立刻校验/串行化（发送参数、回读比对），减速侧会看到
            # 「CASCADE 但没有级联策略」。这里同步物化，保证镜像结果立即可用。
            for dst in self.decel_editors:
                if getattr(dst, "_pending_cascade_states", None) is not None:
                    dst.refresh_fields()
        finally:
            for ed, prev in guarded:
                ed._importing_state = prev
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
        """在 GUI 线程执行 Tk 更新，与调用线程无关；跨线程只入队不碰 Tk。"""
        if threading.current_thread() is getattr(self, "_main_thread", None):
            callback(*args)
            return
        self._ui_queue.append((callback, args))

    def _ui_call_sync(self, callback, *args, timeout: float = 2.0):
        """在工作线程调用时把回调交 GUI 线程并等待结果。

        连接/握手在后台线程执行，回填需要写 Tk 变量和 Treeview；
        统一经主线程队列同步执行。
        """
        if threading.current_thread() is getattr(self, "_main_thread", None):
            return callback(*args)
        done = threading.Event()
        box = {}

        def _runner():
            try:
                box["value"] = callback(*args)
            except Exception as exc:  # 回传异常给调用线程，由调用线程按既有流程处理
                box["error"] = exc
            finally:
                done.set()

        self._ui_queue.append((_runner, ()))
        if not done.wait(max(0.05, float(timeout))):
            raise RuntimeError("等主线程处理界面回调超时")
        if "error" in box:
            raise box["error"]
        return box.get("value")

    def _drain_ui_queue(self):
        """主线程定时排空跨线程投递（日志与 UI 回调），保持界面与串口互不阻塞。"""
        queue_ = getattr(self, "_ui_queue", None)
        if queue_ is not None:
            for _ in range(240):
                try:
                    callback, args = queue_.popleft()
                except IndexError:
                    break
                try:
                    callback(*args)
                except Exception:
                    pass
        try:
            self.after(20, self._drain_ui_queue)
        except (tk.TclError, RuntimeError):
            pass

    def log(self, text: str):
        if not hasattr(self, "log_text"):
            return
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self._log_impl(text)
        else:
            # 控件写入从工作线程经队列回到 Tk 主线程；绝不在此等待 Tk。
            queue_ = getattr(self, "_ui_queue", None)
            if queue_ is not None and len(queue_) < 16000:
                queue_.append((self._log_impl, (text,)))

    def _log_impl(self, text: str):
        try:
            self.log_text.configure(state="normal")
            self.log_text.insert("end", text + "\n")
            # 保持控件有界：Text 插入/重排成本随行数增长，全天会话会越来越慢。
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
            self._ui_on_main(lambda: self.connect_button.configure(text=text))

    def _show_disconnect_notice(self, detail=""):
        """报告链路中断，不使用弹窗。"""
        self._disconnect_notice_pending = False
        try:
            if not self.winfo_exists():
                return
        except tk.TclError:
            return
        # 烧录期间烧录状态优先于链路断连提示。
        if self._bootloader_busy:
            return
        suffix = f"（{detail}）" if detail else ""
        self.log(f"[ERROR] 串口链路已中断{suffix}；后台将按自动重连设置恢复，不再弹窗。")
        try:
            self.live_state_var.set("串口链路已中断；正在后台自动重连……")
        except (tk.TclError, AttributeError, RuntimeError):
            pass

    def _mark_link_disconnected(self, detail=""):
        """记录链路失败并发出唯一重连事件。"""
        # 烧录/开关角表同步时发 BOOT,UPDATE 会主动复位 MCU、关闭并重建串口，
        # 这段断开是预期流程：不置 _link_dead、不弹断连提示、不触发重连扫描。
        if self._bootloader_busy:
            return
        self._link_dead = True
        # 重新打开的端口上没有固件流；让已开窗口在恢复时重新获取。
        self.invalidate_wave_stream()
        if self._user_disconnected:
            return
        # 转发到 GUI 线程：_connect_gen 只在此递增，使单调计数天然无竞态。
        self._ui_on_main(self._request_reconnect)
        # 初次 HELLO 失败由连接流程自身报告；协议会话建立前抑制读线程告警。
        if getattr(self, "ser", None) is not None and not getattr(self, "_protocol_confirmed", False):
            return
        with self._disconnect_alert_lock:
            if self._disconnect_alerted or self._disconnect_notice_pending:
                return
            self._disconnect_alerted = True
            self._disconnect_notice_pending = True
        self._ui_on_main(self._show_disconnect_notice, str(detail))

    def _reset_disconnect_notice(self):
        """串口握手成功后开启新一轮告警。"""
        with self._disconnect_alert_lock:
            self._disconnect_alerted = False
            self._disconnect_notice_pending = False
        # 新握手是明确的存活证据；丢弃上一代链路累积的心跳失败。
        self._clear_probe_streak()

    @staticmethod
    def _looks_like_link_failure(exc):
        """仅识别明确的物理/端口层故障。

        单条命令超时在 DTC 或波形满负荷时并不少见，不能据此立刻关闭串口重连；
        协议层是否真的失联由心跳探测统一裁决，避免把忙当成断连。
        """
        message = str(exc).casefold()
        markers = (
            "串口未连接", "串口连接", "port is closed", "device reports readiness",
            "input/output error", "no such file or directory", "access is denied",
            "permissionerror", "clear_comm_error", "write failed", "read failed",
            "disconnected", "semaphore timeout", "信号灯超时",
        )
        return any(marker in message for marker in markers)

    def _report_serial_error(self, title, exc, *, warning=False):
        """常规错误正常显示，链路类错误合并。"""
        serial_open = self.ser is not None and getattr(self.ser, "is_open", False)
        if self._link_dead or not serial_open or self._looks_like_link_failure(exc):
            self._mark_link_disconnected(f"{title}：{exc}")
            self.log(f"[WARN] {title}：{exc}（串口断连提示已合并）")
            return
        # 链路降级期间抑制模态弹窗：模态对话框会挂起 GUI 排空链，排队中的
        # 自动重连回调随之滞留，断连恢复永远无法启动；弹窗又可能被主窗遮挡
        # 而无人知晓，表现为链路彻底卡死。降级期间异常仅记录日志，
        # 链路通知由断连提示与后台重连流程负责。
        # 健康链路不会误伤：静默超过静默门限即进入心跳探测，探测应答会刷新
        # 最后收字时间，12 s 静默与失败计数均无法同时成立。
        with self._probe_lock:
            degraded = self._probe_fail_streak > 0
        if not degraded and self._protocol_confirmed and \
                time.monotonic() - self._last_rx_byte_time > self.SILENT_DEAD_SECONDS:
            degraded = True
        if degraded:
            self.log(f"[WARN] {title}：{exc}（链路降级，弹窗已抑制）")
            return

        def _show_dialog():
            if warning:
                messagebox.showwarning(title, str(exc), parent=self)
            else:
                messagebox.showerror(title, str(exc), parent=self)

        if threading.current_thread() is getattr(self, "_main_thread", None):
            _show_dialog()
        else:
            self._ui_on_main(_show_dialog)

    def refresh_ports(self):
        """在工作线程枚举串口。"""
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
        """GUI 侧：填充下拉框，尽量保留当前选择。"""
        try:
            self.port_combo.configure(values=ports)
            current = self.port_var.get()
            if keep and keep in ports:
                self.port_var.set(keep)
            elif ports and current not in ports:
                self.port_var.set(ports[0])
        except tk.TclError:
            pass

    # 端口自动扫描
    def scan_and_connect(self, announce_failure=False):
        """在所有现有端口中查找板卡并连接。"""
        if self._bootloader_busy:
            return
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

    def _reachable_android_bridge(self):
        """探测上次配置的安卓反向桥接地址；可达时返回 ``TCP:host:port``。

        仅在后台扫描线程调用。回环地址指向本机（PC 的 VESC 只读桥占用 1349），
        不当作安卓反向桥接，避免误连到二进制协议端口。
        """
        host = str(self._ui_settings.get("android_bridge_host", "") or "").strip()
        if not host or host.lower() in ("localhost", "127.0.0.1", "::1"):
            return None
        now = time.monotonic()
        if now < getattr(self, "_android_bridge_probe_after", 0.0):
            return None
        # 探测会建立并立即关闭 TCP 连接，安卓端会记一次接入/断开日志；
        # 限制为最多每 3 s 探测一次，避免扫描重试刷屏。
        self._android_bridge_probe_after = now + 3.0
        try:
            probe = socket.create_connection((host, ANDROID_BRIDGE_PORT), timeout=0.35)
            probe.close()
        except OSError:
            return None
        return f"TCP:{host}:{ANDROID_BRIDGE_PORT}"

    def _scan_connect_worker(self, probe, announce_failure, preferred, my_gen):
        """枚举端口并逐个握手，不触碰 Tk。"""
        failures = []
        try:
            try:
                ports = [item.device for item in list_ports.comports()
                         if getattr(item, "device", "")]
            except Exception as exc:
                failures.append(f"枚举串口失败：{exc}")
                ports = []
            if preferred and preferred in ports:
                # 优先上次用过的端口，使重启即时重连。
                ports.remove(preferred)
                ports.insert(0, preferred)
            self._ui_on_main(self._apply_port_list, ports, preferred or None)
            if not ports:
                self.log("[WARN] 没有发现可用串口；插上 USB-UART 后会自动重试。")
            else:
                self.log(f"[INFO] 扫描 {len(ports)} 个串口（{', '.join(ports)}），"
                         f"候选波特率 {probe}")
                if self._enter_bootloader_requested:
                    # 进入 bootloader 模式需保持端口持续发送；只守首选端口，避免在
                    # 其它串口上反复超时导致复位窗口被错过。
                    chosen = preferred if preferred in ports else ports[0]
                    ports = [chosen]
                for port in ports:
                    if self._connect_gen != my_gen:
                        return
                    self.log(f"[INFO] 正在尝试 {port} …")
                    ok, detail = self._connect_with_retries(
                        port, bauds=probe, attempts=1, interval=0.0,
                        quick=True, connect_gen=my_gen,
                        spp_attempts=1, spp_budget=2.0)
                    if ok:
                        self._mark_auto_connect_ok()
                        self._ui_on_main(self._on_scan_ok, port)
                        return
                    failures.append(f"{port}: {detail}")
            # 手机持有串口时 PC 侧可能没有可用串口：探测已保存的安卓反向桥接，
            # 使 PC 后启动也能自动接入正在运行的安卓上位机。
            if not self._enter_bootloader_requested and self._connect_gen == my_gen:
                bridge_target = self._reachable_android_bridge()
                if bridge_target:
                    self.log(f"[INFO] 检测到安卓反向桥接，尝试接入 {bridge_target} …")
                    ok, detail = self._connect_with_retries(
                        bridge_target, bauds=probe, attempts=1, interval=0.0,
                        quick=True, connect_gen=my_gen)
                    if ok:
                        self._mark_auto_connect_ok()
                        self._ui_on_main(self._on_scan_ok, bridge_target)
                        return
                    failures.append(f"{bridge_target}: {detail}")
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
        # 区分"被其他程序占用"与"设备无响应"：前者打开串口即报权限/占用错误，
        # 后者是打开成功但收不到 HELLO。提示文案分别给出，便于操作员定位。
        joined = " ".join(failures).casefold()
        occupied = any(marker in joined for marker in (
            "access is denied", "permissionerror", "拒绝访问", "占用"))
        if occupied:
            self.log(f"[WARN] 自动扫描没有找到设备：{detail}；串口可能被其他程序"
                     "（另一个上位机实例、串口监视器等）占用。")
        else:
            self.log(f"[WARN] 自动扫描没有找到设备：{detail}")
        # 扫描失败也进入断连状态机：置 _link_dead 让 watchdog 兜底通道接管，
        # 状态栏显示"持续扫描重试"。设备可能尚未上电或蓝牙尚未就绪，
        # 端口监听每拍都会重扫，重连链不能因"从未连上"而停摆。
        self._scan_pending = True
        self._mark_link_disconnected(f"自动扫描未发现设备：{detail}")
        if not announce_failure:
            return
        # 操作员显式请求，提示一次。
        if self._disconnect_alerted or self._disconnect_notice_pending:
            return
        hint = ("串口可能被其他程序占用（另一个上位机实例、串口监视器等），"
                "请关闭占用程序后重试。\n" if occupied else "")
        messagebox.showerror(
            "连接失败",
            "已扫描全部串口和候选波特率，没有收到设备响应。\n"
            + hint
            + "请检查 USB-UART 接线、设备供电，以及固件是否为支持 BAUD 指令的版本。\n\n"
            + "\n".join(failures[:6]))

    def _schedule_port_watch(self, delay_ms=2000):
        try:
            self._port_watch_after_id = self.after(delay_ms, self._port_watch_tick)
        except tk.TclError:
            self._port_watch_after_id = None

    def _port_watch_tick(self):
        """安排一次端口枚举，之后重新布防。"""
        self._port_watch_after_id = None
        if self._bootloader_busy:
            self._schedule_port_watch()
            return
        try:
            if not self._port_autoscan_enabled or serial is None or list_ports is None:
                return
            if self._port_watch_busy:
                # 枚举线程停放超过硬上限即强制解除忙旗：监听链必须永远
                # 保持"下一拍还能触发"，否则一次异常枚举就让自动发现永久停摆。
                if (time.monotonic() - self._port_watch_started_at
                        > self.PORT_WATCH_HARD_CAP_SECONDS):
                    self._port_watch_worker_id += 1  # 作废停放线程的迟到结果
                    self._port_watch_busy = False
                    self.log("[WARN] 端口枚举超时未返回，已重置监听状态。")
                else:
                    return
            self._port_watch_busy = True
            self._port_watch_started_at = time.monotonic()
            self._port_watch_worker_id += 1
            worker_id = self._port_watch_worker_id
            threading.Thread(target=self._port_watch_worker, args=(worker_id,),
                             daemon=True, name="port-watch").start()
        except Exception as exc:
            self.log(f"[WARN] 串口监听异常：{exc}")
        finally:
            self._schedule_port_watch()

    def _port_watch_worker(self, worker_id):
        try:
            ports = {item.device for item in list_ports.comports()
                     if getattr(item, "device", "")}
        except Exception:
            ports = None
        self._ui_on_main(self._port_watch_result, worker_id, ports)

    def _port_watch_result(self, worker_id, ports):
        """GUI 侧：新出现的端口触发自动扫描；未连接时周期性重扫。

        单片机可能比上位机晚上电、蓝牙模块可能比串口映射晚上线；
        未连接状态下每拍都重扫一次，使后上电的设备也能被自动发现；
        显式点击"断开"后（_user_disconnected）不自动扫描。
        """
        # 忙旗已被硬上限重置时，停放线程的迟到结果直接丢弃，
        # 避免用过期端口集合覆盖新一轮监听。
        if worker_id != self._port_watch_worker_id:
            return
        self._port_watch_busy = False
        if ports is None:
            return
        if not self._port_watch_primed:
            # 首轮仅记录基线，启动即存在的设备由启动扫描处理。
            self._port_watch_known = ports
            self._port_watch_primed = True
            return
        added = ports - self._port_watch_known
        self._port_watch_known = ports
        connected = self.ser is not None and getattr(self.ser, "is_open", False)
        if connected or self._connect_busy() or self._autoscan_user_block:
            return
        if added:
            self.log(f"[INFO] 检测到新串口 {', '.join(sorted(added))}，自动扫描连接……")
            self.scan_and_connect()
        elif not self._user_disconnected:
            # 无新端口也持续重扫：覆盖单片机后上电、串口先已存在的场景。
            self.scan_and_connect()

    def _start_serial_reader(self, connect_gen=None):
        """启动绑定到代次、自带停止信号的读线程。"""
        stop = threading.Event()
        thread = threading.Thread(
            target=self._serial_reader_loop, args=(stop, connect_gen),
            daemon=True, name=f"serial-reader-{connect_gen}")
        self._reader_stop = stop
        self._reader_thread = thread
        thread.start()
        return (thread, stop)

    def _stop_serial_reader(self, owned=None):
        """停止当前读线程，或仅停止工作线程传入的句柄。"""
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
        """单一接收线程：直接阻塞读取已到达的字节流并分离协议行/二进制波形帧。

        不使用 in_waiting 作为“有没有数据”的门槛：该值来自驱动上报的
        COMSTAT.cbInQue，部分蓝牙 SPP 虚拟串口在异常后会 stale/报 0，
        此时再调用 read() 仍能取到数据；以它为门槛会让读线程永远空转，
        所有命令等不到应答，直到写超时被误判为断连。
        """
        while not stop.is_set():
            if connect_gen is not None and self._connect_gen != connect_gen:
                return
            ser = self.ser
            if ser is None or not getattr(ser, "is_open", False):
                time.sleep(0.01)
                continue
            try:
                data = ser.read(4096)
            except Exception as exc:
                # 连接建立阶段由 _connect_port_and_handshake 判定失败：
                # 打开后还会 reset_input_buffer()（PurgeComm RXABORT）打断挂起
                # 的读，此时把瞬态读错误当成断链会反向取代正在进行的连接。
                if (not stop.is_set()
                        and getattr(self, "_protocol_confirmed", False)
                        and (connect_gen is None or self._connect_gen == connect_gen)):
                    self._mark_link_disconnected(f"串口读取失败：{exc}")
                    time.sleep(0.005)
                else:
                    time.sleep(0.01)
                continue
            if not data:
                continue
            if data:
                try:
                    self._process_serial_bytes(data)
                except Exception as exc:
                    # 单批数据的解码/分发异常绝不能终止读线程：线程一旦退出，
                    # 端口仍显示打开却再无人读取，所有指令会超时直至 Write timeout，
                    # 表现为“串口已连接但突然断连、重连前一直无响应”。
                    count = getattr(self, "_reader_decode_error_count", 0) + 1
                    self._reader_decode_error_count = count
                    if count <= 5:
                        self.log(f"[WARN] 串口数据解析异常（第 {count} 次，已丢弃该批并继续读取）：{exc!r}")
                    try:
                        self._vesc_parser.reset()
                    except Exception:
                        pass

    def _process_serial_bytes(self, data: bytes):
        """仅解码 VESC 帧。"""
        if not data:
            return
        self._last_rx_byte_time = time.monotonic()
        # 真实入站流量即存活证据：清零待处理心跳失败计数。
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

        # 解码后再分发，防止订阅者在解析器索引帧数据时重入。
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

    def describe_mode_id(self, mode_id: int, carrier_hz: float = 0.0,
                          fundamental_hz: float = 0.0,
                          chop_async: int = 0, topology: int = 0) -> str:
        """格式化实时调制策略；SWAngle bank 名从固件读取。"""
        mode_id = int(mode_id)
        if mode_id == 0:
            return f"异步调制；载波频率{carrier_hz:.1f}Hz"
        if mode_id == 1:
            if fundamental_hz and fundamental_hz > 0:
                ratio = carrier_hz / fundamental_hz
            else:
                ratio = 0.0
            ratio_text = f"{ratio:g}" if abs(ratio - round(ratio)) > 1e-6 else str(int(round(ratio)))
            return f"同步调制；载波比{ratio_text}"
        if mode_id == 2:
            bank_name = BANK_NAMES_BY_ID.get(self._latest_switchangle_bank_id)
            if bank_name:
                return f"开关角调制（{bank_name}）"
            return "开关角调制（等待固件策略名）"
        if mode_id == 3:
            # topology：1=二极管续流 2=同步整流 3=三相同步斩波，
            # 映射到线协议续流名后复用标签表。
            pwm_wire = {1: "DIODE", 2: "SYNC_RECT", 3: "THREE_PHASE"}.get(topology)
            topo_text = (f"；{SQUARE_PWM_FROM_CODE[pwm_wire]}"
                         if pwm_wire is not None else "")
            if chop_async:
                # 独立斩波频率：载波与基波无关，显示斩波频率。
                if carrier_hz and carrier_hz > 0:
                    return f"独立斩波频率；频率{carrier_hz:.1f}Hz{topo_text}"
                return f"独立斩波频率{topo_text}"
            # 同步倍频载波：载波=基波×斩波比，显示斩波比而非频率。
            if (fundamental_hz and fundamental_hz > 0
                    and carrier_hz and carrier_hz > 0):
                ratio = carrier_hz / fundamental_hz
                ratio_text = (f"{ratio:g}"
                              if abs(ratio - round(ratio)) > 1e-6
                              else str(int(round(ratio))))
                return f"同步倍频载波；斩波比{ratio_text}{topo_text}"
            return f"同步倍频载波{topo_text}"
        generic_names = {
            4: "级联调制",
            5: f"DTC（{self._dtc_flux_type_label()}）",
            255: "级联调制",
        }
        return generic_names.get(mode_id, f"未知策略（ID {mode_id}）")

    def _dtc_flux_type_label(self) -> str:
        """从当前 DTC 策略段的磁链状态数推导轨迹形状，用于主界面显示。"""
        editors = list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", []))
        for editor in editors:
            try:
                mode_var = getattr(editor, "mode_var", None)
                if mode_var is None or mode_var.get() != "磁链滞环（DTC）":
                    continue
                edges_text = (editor.dtc_edges.get() or "").strip().upper()
            except (AttributeError, tk.TclError):
                continue
            if edges_text == "6":
                return "6 态磁链"
            # 18 态（内折十八边形）为默认值，其余无效值也按 18 态显示。
            return "18 态磁链"
        return "18 态磁链"

    def _carrier_display_segment(self, mode_id, waveform, fundamental_hz, carrier_hz,
                                  raw_carrier_param=None, chop_async=0, topology=0):
        """构造状态栏的参考波形片段。"""
        if mode_id == 3:
            # 方波信息（载波来源、斩波比/频率、续流方式）由 describe_mode_id 呈现。
            return ""
        if mode_id not in (0, 1):
            return ""
        if mode_id == 0:
            return f" 参考波形 {waveform} |"
        if raw_carrier_param is not None:
            ratio = float(raw_carrier_param)
        elif fundamental_hz and fundamental_hz > 0:
            ratio = carrier_hz / fundamental_hz
        else:
            ratio = 0.0
        ratio_text = f"{ratio:g}" if abs(ratio - round(ratio)) > 1e-6 else str(int(round(ratio)))
        return f" 参考波形 {waveform} | 载波比 {ratio_text} |"

    def _strategy_bank_variables(self):
        """产出引用固件 bank ID 的编辑器 StringVar。"""
        for editor in list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", [])):
            if hasattr(editor, "bank"):
                yield editor.bank
            for tier in getattr(editor, "cascade_tiers", []):
                if hasattr(tier, "bank"):
                    yield tier.bank

    def _table_usage_map(self):
        """统计各开关角表被调制策略引用的情况：{表名: [引用标签, ...]}。

        扫描加速/减速各段及其级联子策略的 bank 选择，跳过 AUTO 与空值；表名经
        strip_pending_tag 还原为基础名。仅供开关角表目录"策略引用"列与删除前
        占用校验做信息展示，不读写也不改动任何策略状态。
        """
        usage = {}

        def record(raw, label):
            base = strip_pending_tag(raw).strip()
            if not base or base == ALT_BANK_AUTO:
                return
            usage.setdefault(base, []).append(label)

        for side, editors in ((0, self.editors), (1, self.decel_editors)):
            side_name = "加速" if side == 0 else "减速"
            for i, editor in enumerate(editors):
                bank = getattr(editor, "bank", None)
                if bank is not None:
                    try:
                        record(bank.get(), f"{side_name}{i + 1}段")
                    except (tk.TclError, AttributeError):
                        pass
                for local, tier in enumerate(getattr(editor, "cascade_tiers", [])):
                    tier_bank = getattr(tier, "bank", None)
                    if tier_bank is not None:
                        try:
                            record(tier_bank.get(),
                                   f"{side_name}{i + 1}段·子策略{local + 1}")
                        except (tk.TclError, AttributeError):
                            pass
        return usage

    def _sync_csv_bank_catalog(self):
        tab = getattr(self, "flash_tab", None)
        if tab is not None:
            set_flash_table_catalog(getattr(tab, "flash_names", []))

    def _refresh_bank_choices(self):
        if getattr(self, "_syncing_strategies", False):
            return
        self._syncing_strategies = True
        try:
            for editor in list(getattr(self, "editors", [])) + list(getattr(self, "decel_editors", [])):
                if hasattr(editor, "refresh_fields"):
                    editor.refresh_fields()
                for tier in getattr(editor, "cascade_tiers", []):
                    if hasattr(tier, "refresh_fields"):
                        tier.refresh_fields()
        finally:
            self._syncing_strategies = False
        self.refresh_curves()

    def _apply_dynamic_strategy_catalog(self, response: str) -> bool:
        """从 STRATEGY,DYNAMIC 回填 Flash 中额外烧录的动态表名。"""
        fields = (response or "").split(",")
        if len(fields) < 3 or fields[:2] != ["STRATEGY", "DYNAMIC"]:
            return False
        count = int(fields[2])
        names = [name.strip() for name in fields[3:3 + count] if name.strip()]
        tab = getattr(self, "flash_tab", None)
        if tab is not None:
            tab.set_flash_names(names)
        self._sync_csv_bank_catalog()
        # 动态表名变化后立即刷新策略编辑器候选：不能依赖后续 CATALOG 解析
        # 或用户点选下拉项触发 refresh_fields()，否则下拉框会停留在旧目录。
        self._refresh_bank_choices()
        return True

    def _fetch_catalog_pages(self, kind: str):
        """分页读取 STRATEGY,<kind>,<total>,<start>,<sent>,...；不支持分页的固件回退单帧格式。"""
        width = 3 if kind == "CATALOG" else 1
        total = None
        collected = []
        start = 0
        for _ in range(64):
            reply = self.send_one(f"STRATEGY,START,{kind},{start},20", timeout=0.9)
            fields = (reply or "").split(",")
            if len(fields) < 5 or fields[:2] != ["STRATEGY", kind]:
                break
            try:
                page_total = int(fields[2])
                page_start = int(fields[3])
                sent = int(fields[4])
            except ValueError:
                break
            if sent > 20:
                break
            if kind == "CATALOG" and sent > 0:
                # 每条目的字段数由应答实际长度推得，固件增删目录字段无需改动此处。
                width = max(1, (len(fields) - 5) // sent)
            items = fields[5:5 + sent * width]
            if page_start != start or len(items) != sent * width:
                break
            if sent == 0:
                return (page_total, []) if page_total == 0 else (None, None)
            if total is None:
                total = page_total
            elif total != page_total:
                break
            collected.extend(items)
            start += sent
            if len(collected) >= total * width:
                return total, collected[:total * width]
        # 单帧兼容路径：不支持 START 分页的固件返回完整目录。
        reply = self.send_one(f"STRATEGY,{kind}", timeout=0.9)
        fields = (reply or "").split(",")
        if len(fields) < 3 or fields[:2] != ["STRATEGY", kind]:
            return None, None
        try:
            total = int(fields[2])
        except ValueError:
            return None, None
        items = fields[3:]
        if total < 0 or len(items) != total * width:
            return None, None
        return total, items

    def _refresh_strategy_catalog(self) -> bool:
        """实时读取固件开关角策略目录：策略选择与 Flash 面板共用同一入口。"""
        dyn_total, dyn_items = self._fetch_catalog_pages("DYNAMIC")
        cat_total, cat_items = self._fetch_catalog_pages("CATALOG")
        if dyn_total is None or cat_total is None or cat_total < 1:
            return False
        dynamic_reply = ",".join(["STRATEGY", "DYNAMIC", str(dyn_total)] + list(dyn_items))
        catalog_reply = ",".join(["STRATEGY", "CATALOG", str(cat_total)] + list(cat_items))
        self._ui_call_sync(self._apply_dynamic_strategy_catalog, dynamic_reply)
        return bool(self._ui_call_sync(self._apply_firmware_strategy_catalog,
                                       catalog_reply))

    def _refresh_flash_layout(self):
        """读取固件实测 Flash 占用：一条 LAYOUT 应答带回固件、策略、表区与每张表。"""
        tab = getattr(self, "flash_tab", None)
        if tab is None:
            return
        reply = self.send_one("FLASH,LAYOUT", timeout=1.2)
        layout, tables, error = parse_flash_layout_reply(reply)
        if error:
            self.log(f"[WARN] {error}")
            return
        self._ui_call_sync(tab.refresh_runtime_layout, layout, tables)

    def _schedule_catalog_refresh_retry(self, delay_ms=1500):
        """重连初期目录读取失败时延后重试，避免策略下拉框停留在旧表列表。"""
        try:
            self.after(delay_ms, self._async_refresh_strategy_catalog)
        except tk.TclError:
            pass

    def _async_refresh_strategy_catalog(self):
        """在后台线程实时刷新开关角表目录，不阻塞界面。"""
        if not self._require_serial():
            return
        if self._bootloader_detected:
            self.log("[WARN] 设备处于 bootloader，无法读取开关角表目录")
            return

        def _worker():
            try:
                ok = self._refresh_strategy_catalog()
                if ok:
                    # 目录变化后同步刷新占用面板（表项地址与逐表分段）。
                    try:
                        self._refresh_flash_layout()
                    except Exception:
                        pass
                self._ui_on_main(lambda: self.log(
                    "[INFO] 已实时读取固件开关角表目录" if ok
                    else "[WARN] 实时读取开关角表目录失败"))
            except Exception as exc:
                self._ui_on_main(lambda e=exc: self.log(f"[WARN] 读取开关角表目录失败：{e}"))

        threading.Thread(target=_worker, daemon=True, name="strategy-catalog-refresh").start()

    def _run_bootloader_session(self, worker, *args, on_done=None, on_error=None, wait=False):
        if self._bootloader_busy:
            self.log("[WARN] 已有 bootloader 会话正在进行")
            return None
        port = getattr(getattr(self, "ser", None), "port", None) or self.port_var.get().strip()
        baud = getattr(getattr(self, "ser", None), "baudrate", None) or 115200
        self._bootloader_busy = True
        self._user_disconnected = True
        self._autoscan_user_block = True
        try:
            with self._serial_transaction_lock:
                if (self.ser is not None and getattr(self.ser, "is_open", False)
                        and not self._bootloader_detected):
                    try:
                        # App 收到 BOOT,UPDATE 会立即复位，不回任何应答；
                        # 按 fire-and-forget 写出，避免空等超时并把迟到帧留在接收队列。
                        # 不调用 flush()：它会等待驱动发送缓冲排空，链路即将被
                        # 复位或已异常时可能把写者连同事务锁一起卡住。
                        self.ser.write(vesc_frame(bytes([VESC_COMM_TERMINAL_CMD]) +
                                                  b"BOOT,UPDATE"))
                    except Exception as exc:
                        self.log(f"[WARN] BOOT,UPDATE 发送失败：{exc}")
                with self._port_open_lock:
                    if self.ser is not None:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
        except Exception:
            # 准备阶段任何异常都必须复位会话标志：_bootloader_busy 滞留会永久
            # 抑制看门狗与自动重连，链路异常将再无人察觉。
            self._bootloader_busy = False
            self._user_disconnected = False
            self._autoscan_user_block = False
            raise
        if not port:
            self._bootloader_busy = False
            self._user_disconnected = False
            self._autoscan_user_block = False
            self.log("[ERROR] 未指定串口，无法进入 bootloader")
            return None

        done = threading.Event()
        # App 复位前会把当前波特率写入 BKP->DR2，bootloader 沿用该速率；
        # 无记录或直接进入 bootloader 时回退 115200，再扫其它常用速率。
        candidates = []
        for rate in (baud, 115200, 921600, 460800, 230400, 57600, 38400, 19200, 9600):
            try:
                rate = int(rate)
            except (TypeError, ValueError):
                continue
            if rate > 0 and rate not in candidates:
                candidates.append(rate)

        def _task():
            manager = None
            entered = False
            spp = False
            try:
                # 端口探测要枚举系统串口，可能因枚举失败抛异常；必须位于保护
                # 范围内，让标志复位与错误上报走统一的 except/finally 路径。
                spp = self._port_uses_bluetooth_spp(port)
                self.log("[FLASH] 进入 bootloader：MCU 将复位，串口断开属预期流程，随后自动重建连接")
                self._ui_on_main(lambda: self.live_state_var.set(
                    "正在进入 bootloader，串口短暂重连属预期流程……"))
                boot_frame = bytes([VESC_COMM_TERMINAL_CMD]) + b"BOOT,UPDATE"
                # 先以 HELLO 识别 Bootloader，再发 0x51 STATUS 确认可服务：
                # 蓝牙 SPP 在 MCU 复位后会出现“句柄仍开、字节到不到模块”的静默掉线，
                # 因此周期性关闭重开串口重建 RFCOMM；同时遍历候选波特率，
                # 确保上位机无需人工干预即可独立完成进入 bootloader 与烧录。
                for cand in candidates:
                    manager = SwaFlashManager(port, cand)
                    try:
                        manager.open()
                    except (RuntimeError, OSError):
                        manager.close()
                        manager = None
                        continue
                    rounds = 2 if spp else 1
                    for round_idx in range(rounds):
                        if round_idx:
                            manager.close()
                            time.sleep(0.5)
                            try:
                                manager.open()
                            except (RuntimeError, OSError):
                                continue
                        attempts = 12 if spp else 5
                        for attempt in range(attempts):
                            try:
                                if spp and attempt > 0 and attempt % 3 == 0:
                                    manager.close()
                                    time.sleep(0.20)
                                    manager.open()
                                if attempt in (0, 3, 6):
                                    manager.send_raw(boot_frame)
                                hello_reply = manager.probe_hello(timeout=0.35)
                                if hello_reply and "BOOTLOADER" in hello_reply:
                                    entered = True
                                    break
                            except (TimeoutError, RuntimeError, OSError):
                                pass
                            time.sleep(0.15)
                        if entered:
                            break
                    if entered:
                        self.log(f"[FLASH] bootloader 握手成功：{port} @ {cand} baud")
                        break
                    manager.close()
                    manager = None
                if not entered:
                    raise RuntimeError("未收到 bootloader STATUS 应答")
                self._ui_on_main(lambda: self.live_state_var.set(
                    "已连接 bootloader，正在写入 Flash……"))
                manager.command(bytes([FW_UPDATE_ID, CMD_STATUS]),
                                timeout=0.6, retries=1)
                self.log("[FLASH] 已连接 bootloader，开始烧录/同步")
                result = worker(manager, *args)
                # 快照须在 CMD_JUMP 前采集：JUMP 后 bootloader 失联。
                snapshot = None
                try:
                    snapshot = {
                        "info": manager.info(),
                        "entries": manager.catalog_entries(),
                        "at": time.time(),
                    }
                except Exception as snap_exc:
                    self.log(f"[WARN] 烧录后 Flash 占用快照采集失败：{snap_exc}")
                manager.command(bytes([FW_UPDATE_ID, CMD_JUMP]), timeout=2.0)
                self.log("[FLASH] 烧录完成，已跳转 App，正在自动重连")
                self._ui_on_main(
                    lambda: on_done(result, snapshot) if on_done else None)
            except Exception as exc:
                if entered:
                    # 失败但已处于 bootloader：尽量跳回 App，避免设备停留在引导模式。
                    try:
                        manager.command(bytes([FW_UPDATE_ID, CMD_JUMP]),
                                        timeout=1.0, retries=1)
                    except Exception:
                        pass
                def _report(err=exc):
                    self.log(f"[ERROR] bootloader 会话失败：{err}")
                    if on_error is not None:
                        try:
                            on_error(err)
                        except Exception:
                            pass
                self._ui_on_main(_report)
            finally:
                if manager is not None:
                    manager.close()
                time.sleep(0.5)

                def _finish():
                    self._bootloader_busy = False
                    self._user_disconnected = False
                    self._autoscan_user_block = False
                    self._link_dead = False
                    self._bootloader_detected = False
                    self._reset_disconnect_notice()
                    try:
                        self.port_var.set(port)
                    except (tk.TclError, AttributeError, RuntimeError):
                        pass
                    self._active_connect_port = port
                    self.live_state_var.set("烧录会话结束，正在重新连接设备……")
                    # 烧录结束后自动重连应回到 App，不再触发「连接即进入 bootloader」。
                    self._skip_bootloader_entry = True
                    # CMD_JUMP 后 App 启动需要几十至数百毫秒，留出余量再重连同一端口。
                    try:
                        self.after(300, lambda: self.scan_and_connect(announce_failure=False))
                    except tk.TclError:
                        self.scan_and_connect(announce_failure=False)
                    done.set()
                self._ui_on_main(_finish)

        try:
            threading.Thread(target=_task, daemon=True, name="bootloader-session").start()
        except RuntimeError:
            # 会话线程无法启动时同样必须复位标志，否则看门狗与自动重连被永久抑制。
            self._bootloader_busy = False
            self._user_disconnected = False
            self._autoscan_user_block = False
            raise
        return done

    def _ensure_flash_tables_for_upload(self, al, dl):
        # 开关角表由“固件与开关角表”面板从设备目录增删并一键烧录；
        # 策略编辑只引用设备当前 Flash 目录中的动态表 ID，不按 CSV 伪 ID 自动烧录。
        self._csv_bank_remap = {}
        return al, dl

    @staticmethod
    def _remap_cascade_command(command, remap):
        fields = command.split(",")
        if len(fields) > 15 and fields[:2] == ["PARAM", "CASCADE"]:
            try:
                bank = int(fields[15])
            except ValueError:
                return command
            if is_csv_pseudo_id(bank):
                name = csv_name_from_pseudo_id(bank)
                if name in remap:
                    fields[15] = str(remap[name])
                    return ",".join(fields)
        return command

    @staticmethod
    def _remap_strategy_banks(rows, remap):
        out = []
        for line in rows:
            fields = line.split(",")
            if fields[0] in ("ASEG", "DSEG") and len(fields) > 5:
                try:
                    bank = int(fields[5])
                except ValueError:
                    bank = -1
                if is_csv_pseudo_id(bank):
                    name = csv_name_from_pseudo_id(bank)
                    if name in remap:
                        fields[5] = str(remap[name])
                        line = ",".join(fields)
            out.append(line)
        return out

    def _apply_firmware_strategy_catalog(self, response: str) -> bool:
        """从 STRATEGY,CATALOG 应答填充 SWAngle 策略名。"""
        fields = (response or "").split(",")
        if len(fields) < 3 or fields[:2] != ["STRATEGY", "CATALOG"]:
            return False
        try:
            count = int(fields[2])
            rest = fields[3:]
            if count < 1 or len(rest) % count != 0:
                return False
            per_bank = len(rest) // count
            # 当前固件上报 id,a_num,seg_num,addr；带名称的目录布局按字段类型区分。
            if per_bank not in (2, 3, 4):
                return False
            entries = []
            tab = getattr(self, "flash_tab", None)
            dynamic_names = list(getattr(tab, "flash_names", []) or [])
            dyn_base = count - len(dynamic_names)
            if dyn_base >= 0:
                try:
                    set_dynamic_bank_base(dyn_base)
                except Exception:
                    pass

            def resolve_name(bank_id):
                dyn_idx = bank_id - dyn_base
                dyn_name = (dynamic_names[dyn_idx]
                            if 0 <= dyn_idx < len(dynamic_names) else None)
                if dyn_name:
                    return dyn_name
                return (BANK_FROM_ID.get(bank_id)
                        or computed_bank_name(bank_id)
                        or f"固件策略 ID {bank_id}")

            for i in range(count):
                base = i * per_bank
                first = rest[base].strip()
                if per_bank == 4 and first.lstrip("-").isdigit():
                    # 不含名称的目录项：id,a_num,seg_num,addr，名称由本地目录解析。
                    bank_id = int(first)
                    entries.append((bank_id, resolve_name(bank_id),
                                    int(rest[base + 1]), int(rest[base + 2]),
                                    int(rest[base + 3])))
                elif per_bank == 4:
                    # 新固件：name,a_num,seg_num,addr，名称直接来自固件。
                    name = first
                    bank_id = ALT_BANK_TO_ID.get(name)
                    if bank_id is None:
                        for idx, comp_name in enumerate(COMPUTED_BANK_NAMES):
                            if comp_name.upper() == name.upper():
                                bank_id = COMPUTED_BANK_BASE + idx
                                break
                    if bank_id is None:
                        bank_id = dyn_base + (len(entries) if entries else 0)
                    entries.append((bank_id, name,
                                    int(rest[base + 1]), int(rest[base + 2]),
                                    int(rest[base + 3])))
                elif per_bank == 3:
                    bank_id = int(first)
                    entries.append((bank_id, resolve_name(bank_id),
                                    int(rest[base + 1]), int(rest[base + 2]), 0))
                else:
                    bank_id = int(first)
                    entries.append((bank_id, rest[base + 1], 0, 0, 0))
            bank_vars = list(self._strategy_bank_variables())
            # 名称变化时保留当前选中的数字 ID。
            old_ids = [ALT_BANK_TO_ID.get(var.get(), 65535) for var in bank_vars]
            set_firmware_bank_catalog(entries)
            self._sync_csv_bank_catalog()
            # Flash 面板直接复用策略选择读回的同一份目录生成待烧录清单：
            # 仅 STRATEGY,DYNAMIC 登记的动态表进入清单，计算型策略不占 Flash 表。
            if tab is not None:
                tab.set_catalog_entries(entries)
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
            # 上报固件目录解析出的全部策略名；波形流记录每个真实门极边沿。
            detail = ", ".join(name for _bank_id, name, *_ in entries)
            self.log("[INFO] 已从固件策略目录读取开关角策略：" + detail)
            return True
        except (ValueError, TypeError, IndexError) as exc:
            self.log(f"[WARN] 固件策略目录解析失败：{exc}")
            return False

    def _consume_numeric_telemetry(self, line: str):
        """解析一行数值遥测（10～12 字段，波形/bank 为名字字符串）；异常由调用方拦截，读线程不退出。"""
        fields = [part.strip() for part in line.split(",")]
        if len(fields) not in (10, 11, 12):
            return
        try:
            chop_async = int(fields[10]) if len(fields) >= 11 else 0
            topology = int(fields[11]) if len(fields) >= 12 else 0
            f_hz = float(fields[0])
            ratio = float(fields[1])
            mode_id = int(round(float(fields[2])))
            waveform = WAVEFORM_FROM_WIRE.get(fields[3])
            if waveform is None:
                return
            waveform_id = WAVEFORM_TO_ID[waveform]
            carrier_hz = carrier_frequency_from_parameter(f_hz, mode_id, fields[4])
            iu = float(fields[5])
            iv = float(fields[6])
            iw = float(fields[7])
            vbus = float(fields[8])
            temp_c = ntc_temperature_c(float(fields[9]))
        except (ValueError, IndexError):
            return
        if mode_id == 2:
            bank = bank_id_for_wire_name(fields[4])
            self._latest_switchangle_bank_id = None if bank == 65535 else bank
        else:
            self._latest_switchangle_bank_id = None
        values = (f_hz, ratio, mode_id, waveform_id, carrier_hz,
                  iu, iv, iw, vbus, temp_c)
        self._latest_telemetry = (values, time.monotonic(), chop_async, topology)
        self._last_vofa_telemetry_time = self._latest_telemetry[1]
        if self._telemetry_stream_active:
            self._telemetry_stream.append((self._latest_telemetry[0],
                                           self._latest_telemetry[1]))
        if self._udp_enabled:
            try:
                normalized_line = ",".join(f"{value:g}" for value in values)
                self._udp_socket.sendto((normalized_line + "\n").encode("ascii", errors="ignore"),
                                        (self._udp_host, self._udp_port))
            except OSError:
                pass

    def _handle_received_line(self, line: str):
        # 每行固件数据原样送达第二上位机（桥接异常不得影响本机链路）。
        try:
            self.host_bridge.broadcast(line)
        except Exception as exc:
            self.log(f"[WARN] 第二上位机桥接转发失败：{exc!r}")
        # 主动上报的保护事件必须刷新面板，即使没有命令在等应答。
        if line == "FAULT,BKIN" or line.startswith(("FAULT,DETAIL,", "FAULT,RELEASED,")):
            try:
                self._handle_fault_event_line(line)
            except Exception:
                pass
        if self._is_numeric_telemetry_line(line):
            try:
                self._consume_numeric_telemetry(line)
            except Exception as exc:
                self.log(f"[WARN] 数值遥测行解析异常，已忽略：{exc!r}")
            return
        try:
            # 时间戳用于区分“本次命令之前残留的迟到应答”和“本次请求的新应答”。
            self._rx_queue.put_nowait((line, time.monotonic()))
        except queue.Full:
            try:
                self._rx_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._rx_queue.put_nowait((line, time.monotonic()))
            except queue.Full:
                pass

    def _clear_rx_queue(self):
        self._reply_pending.clear()
        while True:
            try:
                self._rx_queue.get_nowait()
            except queue.Empty:
                return

    # 波特率选择、握手重试与链路监视
    @staticmethod
    def _normalize_baud(text):
        """仅允许白名单波特率解析。"""
        return normalize_baud(text)

    def _selected_baud(self):
        """下拉框数值波特率，自动扫描项为 None。"""
        if threading.current_thread() is not getattr(self, "_main_thread", None):
            try:
                return self._normalize_baud(self._ui_settings.get("baud", ""))
            except ValueError:
                return None
        return self._normalize_baud(self.baud_var.get())

    def _preferred_baud(self):
        """上次成功的白名单速率，否则默认值。"""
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
        """所有自动路径只用一个速率，不逐级升档。"""
        selected = self._selected_baud()
        if selected is None:
            return [int(BAUD_DEFAULT)]
        return [selected]

    def _retry_settings(self):
        """从工具栏控件读取（次数、间隔秒）。"""
        if threading.current_thread() is not getattr(self, "_main_thread", None):
            # 工作线程不得读 Tk 变量；使用 GUI 线程留下的快照。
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
        # 供工作线程使用的快照，它们无法读取 Tk 变量。
        self._ui_settings["retry_attempts"] = settings[0]
        self._ui_settings["retry_interval"] = settings[1]
        return settings

    def _sleep_with_pump(self, seconds: float):
        """短暂等待；仅 GUI 线程调用时泵 Tk。"""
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
        # 仅记录实际建立的速率，不得臆造；高于默认的值只能来自显式选择。
        self._ui_settings["baud"] = str(baud)
        self._save_ui_settings()
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self.baud_var.set(str(baud))
        else:
            self._ui_on_main(self.baud_var.set, str(baud))

    def _connect_with_retries(self, port: str, bauds=None, attempts=None,
                              interval=None, quick=None, connect_gen=None,
                              force_baud_sweep: bool = False,
                              spp_attempts: int | None = None,
                              spp_budget: float | None = None):
        """在各候选波特率上与 port 握手，每个 N 次重试。"""
        if bauds is None:
            bauds = self._candidate_bauds()
        ui_attempts, ui_interval = self._retry_settings()
        if attempts is None:
            attempts = ui_attempts
        if interval is None:
            interval = ui_interval

        # 蓝牙 SPP 下先在同一 COM 句柄上等待握手（短暂 RFCOMM 启动延迟不必重开）。
        # 但 RFCOMM 静默掉线后，虚拟 COM 口仍能打开、写出的字节却到不了模块，
        # 只在同一句柄上等到底永远等不到 HELLO；关闭并重开才会让 Windows 重建
        # RFCOMM 承载。因此同一速率最多做两次尝试：先守住句柄，仍无应答再重开一次。
        # 显式全速率扫掠（force_baud_sweep）保留全部候选速率，避免只试 BAUD_RATES 首项 9600。
        is_spp = self._port_uses_bluetooth_spp(port)
        if is_spp and not force_baud_sweep:
            if not bauds:
                selected = self._selected_baud()
                bauds = [selected if selected is not None else self._preferred_baud()]
            else:
                bauds = [bauds[0]]
            if spp_attempts is None:
                attempts = 2
                interval = 0.4
                self.log("[INFO] 检测到蓝牙 SPP 虚拟串口：先在同一句柄等待握手，仍无应答则关闭并重开一次以重建 RFCOMM。")
            else:
                attempts = max(1, int(spp_attempts))
                interval = 0.0
        elif is_spp:
            # 全速率扫掠只用于"端口能打开但对不上速率"；每次失败都重开 RFCOMM 代价过高。
            attempts = 1
            interval = 0.0

        attempts = max(1, attempts)
        failures = []
        for index, baud in enumerate(bauds):
            is_scan_extra = quick is None and len(bauds) > 1 and index > 0
            fast = (True if quick else is_scan_extra)
            for attempt in range(1, attempts + 1):
                # SPP 的第一次尝试沿用快速预算（启动扫描时不死等），重开后的
                # 第二次给足完整握手预算：此时 RFCOMM 正在重建，5 秒常常不够。
                attempt_quick = fast and not (is_spp and attempt > 1)
                attempt_budget = spp_budget if (is_spp and attempt == 1) else None
                ok, detail = self._connect_port_and_handshake(
                    port, baud, quick=attempt_quick, connect_gen=connect_gen,
                    handshake_budget=attempt_budget)
                if ok:
                    if not self._bootloader_detected and baud != int(BAUD_DEFAULT):
                        self.log(f"[WARN] 本次握手成功于 {baud} baud，不是默认的 {BAUD_DEFAULT}："
                                 f"固件上电固定回到 {BAUD_DEFAULT}，蓝牙模块也须设成同一速率，"
                                 f"否则下次连接会失败")
                    self._remember_baud(baud)
                    return True, ""
                failures.append(f"{port}@{baud}（第 {attempt}/{attempts} 次）：{detail}")
                # 串口本身打不开时换速率毫无意义：Windows 蓝牙 SPP 的 CreateFile
                # 失败一次就要等 5 s 信号灯超时，逐个速率重开会把一次重连拖成几分钟。
                if "无法打开连接" in detail:
                    return False, "\n".join(failures[-8:])
                if attempt < attempts:
                    self.log(f"[INFO] {port}@{baud} 握手失败，{interval * 1000:.0f} ms 后重试"
                             f"（{attempt}/{attempts}）")
                    self._sleep_with_pump(interval)
        return False, "\n".join(failures[-8:])

    def _close_link_keep_state(self, connect_gen=None):
        """释放端口，不触碰策略/UI 状态。"""
        if connect_gen is not None and self._connect_gen != connect_gen:
            return
        owned = (self._reader_thread, self._reader_stop)
        self._stop_serial_reader(owned=owned)
        # 该锁可能正被连接线程的阻塞式串口打开持有（蓝牙 SPP 掉线后 CreateFile
        # 约 5 s 信号灯超时）。本方法会在 GUI 线程（手动重连/改波特率）被调用，
        # 无界等锁会冻结整个界面；拿锁超时即放弃本次关闭，交由持有句柄的线程
        # 在被取代时自行释放（_release_attempt 路径已覆盖），避免泄漏与冻结。
        acquired = self._port_open_lock.acquire(timeout=0.5)
        if not acquired:
            self.log("[WARN] 端口句柄正被连接线程重新打开，本次关闭交由其完成。")
            return
        try:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        finally:
            self._port_open_lock.release()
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
        """把 MCU 与 PC 链路切换到下拉框选定速率。"""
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
        # 仅本按钮处理器可改变链路速率；其他调用者属自动路径，被守卫拒绝。
        self._switch_link_baudrate(target, user_requested=True)

    def _switch_link_baudrate(self, target: int, *, user_requested: bool = False):
        # 唯一允许发送 BAUD,<rate> 的路径是操作员点击"切换"按钮；启动实时
        # 波形显示、VOFA 遥测、重连或链路看门狗都不得自行改变波特率。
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
        is_spp = self._port_uses_bluetooth_spp(port)
        # 蓝牙 SPP 链路上 JDY-31 模块的 UART 只支持到 115200（AT+BAUD4..8），
        # 且连接透传后不再解析 AT 指令；切到 115200 以上只会让模块与 MCU 失配断链。
        if is_spp and target > 115200:
            self.log(f"[INFO] 蓝牙 SPP 链路不支持切到 {target}（JDY-31 模块 UART 上限 115200），已保持 {previous}")
            messagebox.showinfo(
                "切换波特率",
                f"当前是蓝牙 SPP 链路（JDY-31 透传）：模块 UART 最高只支持 115200 baud，"
                f"无法切到 {target}。\n\n请改用 USB-TTL 直连后切换（USB 链路支持到 921600）。",
                parent=self)
            if threading.current_thread() is getattr(self, "_main_thread", None):
                try:
                    self.baud_var.set(str(previous))
                except tk.TclError:
                    pass
            return
        self.log(f"[INFO] 请求单片机把波特率从 {previous} 切到 {target}")
        # 先停止尽力型流，否则二进制帧会被拦腰截断。蓝牙 SPP 往返延迟大，
        # 停流应答超时放宽，减少迟到应答落入下一条命令匹配窗口的机会。
        for stopper in ("CAPTURE,STREAM,STOP", "VOFA,0"):
            try:
                self.send_one(stopper, timeout=0.8 if is_spp else 0.4, log_io=False)
            except Exception:
                pass
        try:
            reply = self.send_one(f"BAUD,{target}", timeout=4.0 if is_spp else 2.0)
        except Exception as exc:
            self._report_serial_error("切换波特率失败", exc)
            self.log(f"[WARN] 发送 BAUD,{target} 失败：{exc}")
            return
        if reply and not reply.startswith("OK,BAUD"):
            # 固件明确拒绝（如 ERR,BAUD_RANGE），链路保持原速率。
            messagebox.showerror("切换波特率失败", reply, parent=self)
            return
        if not reply:
            # 应答可能因蓝牙延迟或丢帧未返回，但固件可能已按目标速率切换；
            # 不据此判定失败，统一用"重开端口 + 目标速率握手"验证，失败再恢复。
            self.log(f"[WARN] 未收到 BAUD,{target} 应答，按固件可能已切换处理：以 {target} 握手确认")
        else:
            self.log(f"[INFO] 固件已确认切到 {target}，重新打开端口握手")

        self._close_link_keep_state()
        self._sleep_with_pump(0.15)  # MCU 在发送空闲后应用该变更
        ok, detail = self._connect_port_and_handshake(
            port, target, handshake_budget=6.0 if is_spp else None)
        tries = 1
        while not ok and bool(self.auto_retry_var.get()) and tries < 3:
            tries += 1
            self.log(f"[INFO] 新波特率握手失败，重试 {tries}/3")
            self._sleep_with_pump(0.4)
            ok, detail = self._connect_port_and_handshake(
                port, target, handshake_budget=6.0 if is_spp else None)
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
        # 目标速率握手失败：固件在 3 秒试运行窗口内未收到 HELLO 会自动回退到
        # 原速率；等过该窗口后按原速率恢复链路，避免连接停在死速率上。
        self._sleep_with_pump(3.2)
        restored, restore_detail = self._connect_port_and_handshake(port, previous)
        if restored:
            self._remember_baud(previous)
            self.log(f"[WARN] {target} 握手失败，链路已恢复在 {previous}")
            hint = ("蓝牙 SPP 链路上请确认 JDY-31 模块的 UART 波特率与目标一致"
                    "（模块需在未连接状态下用 AT+BAUD 配置，或改用 USB-TTL 直连切换）。"
                    if is_spp else f"请确认 {target} 下接线与固件正常后重试。")
            messagebox.showwarning(
                "切换波特率",
                f"在 {target} 上没有收到握手应答，已恢复到 {previous} baud。\n{hint}",
                parent=self)
            return
        if messagebox.askyesno("切换波特率",
                               f"在 {target} 上握手失败，且未能在 {previous} 恢复连接。"
                               f"是否扫描全部波特率尝试恢复连接？",
                               parent=self):
            ok, detail = self._connect_with_retries(
                port, force_baud_sweep=is_spp)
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
        """仅心跳的链路监视。"""
        self._watchdog_after_id = None
        try:
            if not self.winfo_exists():
                return
            if self._user_disconnected or self._bootloader_busy or not self._auto_reconnect_enabled:
                return
            now = time.monotonic()
            if (self.ser is not None and getattr(self.ser, "is_open", False)
                    and not self._link_dead):
                # 静默但健康的 SPP 链路属正常；单字节后台探测决定，探测发出断连事件。
                self._detect_silent_disconnect(now)
            elif self._link_dead:
                # 重连请求的兜底通道：_request_reconnect 正常经 UI 排空链执行，
                # 而排空链会被模态弹窗挂起；watchdog 的 after 定时回调在弹窗的
                # 嵌套事件循环里仍会派发，故在此直接从主线程补发请求。
                # _request_reconnect 自带守卫（烧录/手动断开/已有存活重连循环
                # 时直接返回），重复触发无副作用。
                current = self._connect_thread
                if current is None or not current.is_alive():
                    self._request_reconnect()
        finally:
            self._schedule_link_watchdog(1500)

    def _detect_silent_disconnect(self, now):
        """安静的 SPP 链路不等于断链，用一个字节的心跳探测确认。

        Windows 在 RFCOMM 掉线后仍把 Bluetooth SPP 句柄保持为"打开"，
        is_open 无法反映中断；而逆变器在没有流或轮询时也不发任何数据。
        仅凭静默判断会每 4 s 误判一次断链，触发重连、重置对话框闩锁，
        再造成一次断链，形成堆叠的"串口连接中断"窗口。
        实际探测结果明确，且只需两个字节。
        """
        if self.ser is None or not getattr(self.ser, "is_open", False):
            return
        if not self._protocol_confirmed or self._link_dead or self._bootloader_detected:
            return
        if now - self._last_rx_byte_time <= self.SILENT_DEAD_SECONDS:
            return
        # 无闩锁：必须在 finally 清除的 Event 若探测提前退出会永久置位；线程存活状态无需清理。
        # 探测硬上限必须先于事务门禁判定：卡死链路上停放的探测始终持有事务锁，
        # 若事务门禁在前，这条检测通道会被永久挡住，硬上限永远无法生效。
        # 停放期间每个监视周期都计一次失败，让断连判定在有限时间内收敛。
        probe = self._probe_thread
        if probe is not None and probe.is_alive():
            if now - self._probe_thread_started_at < self.PROBE_HARD_CAP_SECONDS:
                return
            self._note_probe_failure("心跳探测超时未返回")
            if self._link_dead:
                return
        # 指令事务期间静默是正常现象，心跳必须让位，避免与业务应答争抢队列。
        if self._serial_transaction_active():
            return
        self._probe_epoch += 1
        self._probe_thread_started_at = now
        self._probe_thread = threading.Thread(
            target=self._link_probe_worker, args=(self._probe_epoch,),
            daemon=True, name="link-probe")
        self._probe_thread.start()

    def _clear_probe_streak(self):
        """任何真实流量证明链路存活，清零失败计数。"""
        with self._probe_lock:
            self._probe_fail_streak = 0

    def _note_probe_failure(self, detail: str):
        """统计探测失败，连续多次才判定链路断开。"""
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

    def _link_probe_worker(self, epoch: int):
        # 探测可能因链路卡死被换代重建；过期代次的迟到结果（含异常）一律丢弃，
        # 避免在链路已恢复或重建后污染新一轮的失败计数。
        try:
            if self._serial_transaction_active():
                return
            reply = self.send_one("HELLO", timeout=self.PROBE_TIMEOUT, log_io=False)
            if self._probe_epoch != epoch:
                return
            if reply == PROTOCOL_HELLO:
                # 读线程中应答已刷新 _last_rx_byte_time。
                self._last_rx_byte_time = time.monotonic()
                self._clear_probe_streak()
            else:
                self._note_probe_failure("心跳无应答")
        except Exception as exc:
            if self._probe_epoch == epoch:
                self._note_probe_failure(f"心跳失败：{exc}")

    def _request_reconnect(self):
        """GUI 线程处理断开事件：最多启动一个循环。"""
        try:
            if not self.winfo_exists():
                return
        except (tk.TclError, RuntimeError):
            return
        if self._bootloader_busy or self._user_disconnected or not self._auto_reconnect_enabled:
            return
        # 只有存活的重连循环才覆盖本次中断；一次性工作线程由持久循环取代。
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
        """可中断、严格限时的退避。"""
        deadline = time.monotonic() + min(max(seconds, 0.0), 2.0)
        while time.monotonic() < deadline:
            if self._connect_gen != my_gen or self._user_disconnected:
                return False
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
        return self._connect_gen == my_gen

    def _reconnect_loop(self, port, my_gen):
        """自限制重连循环，无需定时器回收。"""
        backoff = 0.4
        while (self._connect_gen == my_gen
               and not self._user_disconnected
               and self._auto_reconnect_enabled):
            if self.ser is not None:
                # 传入本代次：若检查之后有新请求接管，则不触碰其链路。
                self._close_link_keep_state(connect_gen=my_gen)
            try:
                ok, _detail = self._connect_with_retries(
                    port, bauds=[self._candidate_bauds()[0]], attempts=1,
                    interval=0.0, quick=True, connect_gen=my_gen)
                if (not ok and self._connect_gen == my_gen
                        and not self._port_uses_bluetooth_spp(port)
                        and not str(port).upper().startswith("TCP:")):
                    # 复位后固件可能以不同波特率返回；完整扫掠等价于程序重启。
                    # 蓝牙 SPP 的 RFCOMM 承载与波特率无关，扫掠只会把重连拖成十几秒
                    # 并误记为 9600；SPP 继续在同一速率上做下一轮握手即可。
                    # TCP 桥接同理：波特率对套接字无意义，逐速率重连只是重复 5 s 超时。
                    ok, _detail = self._connect_with_retries(
                        port, bauds=list(BAUD_RATES), quick=True,
                        connect_gen=my_gen, force_baud_sweep=True)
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
                if self._bootloader_detected:
                    self.log(f"[INFO] 自动重连成功：{port} 处于 bootloader，等待固件烧录")
                else:
                    self.log(f"[INFO] 自动重连成功：{port} @ {self._ui_settings.get('baud', '?')}")
                return
            if not self._sleep_bounded(backoff, my_gen):
                return
            backoff = min(backoff * 1.5, 2.0)

    def _connect_worker(self, port, my_gen):
        """显式连接点击/启动连接的后台执行体。"""
        try:
            if self._connect_gen != my_gen:
                return
            try:
                ok, detail = self._connect_with_retries(port, connect_gen=my_gen)
            except ValueError as exc:
                ok, detail = False, str(exc)
            if (not ok and self._connect_gen == my_gen
                    and not self._port_uses_bluetooth_spp(port)
                    and not str(port).upper().startswith("TCP:")):
                ok, detail = self._connect_with_retries(
                    port, bauds=list(BAUD_RATES), connect_gen=my_gen,
                    force_baud_sweep=True)
            if self._connect_gen != my_gen:
                return
            if ok:
                self._user_disconnected = False
                self._link_dead = False
                self._reset_disconnect_notice()
                if self._bootloader_detected:
                    return
                self.log(f"[INFO] 已在 {port} @ {self._ui_settings.get('baud', '?')} 完成握手")
            else:
                # 显式标记断连；握手失败启动自动重连。
                self._mark_link_disconnected(f"端口 {port} 握手失败：{detail}")
                self._report_serial_error(
                    "单片机握手失败", RuntimeError(f"端口 {port} 握手失败：\n{detail}"))
        except _ConnectSuperseded:
            return
        except Exception as exc:
            self.log(f"[WARN] 手动连接异常：{exc}")
        # 无 finally 清理：本工作线程不持有共享忙碌闩锁；被取代的工作直接返回。

    def _port_uses_bluetooth_spp(self, port: str) -> bool:
        """尽力检测 Windows SPP / Linux RFCOMM 端口。"""
        markers = ("bluetooth", "bthenum", "rfcomm", "jdy-31", "jdy31")
        if any(marker in str(port).lower() for marker in markers):
            return True
        if list_ports is None:
            return False
        # 注册蓝牙 COM 口时枚举端口耗时数百毫秒；未缓存版本使 N 端口扫描慢 N 倍。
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

    @staticmethod
    def _bt_spp_mapping_ready(port: str) -> bool:
        """蓝牙 SPP 口当前是否仍映射着 RFCOMM 通道。

        成熟工程惯例：打开蓝牙虚拟串口前先查 HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM
        （其值数据即当前已映射的 COM 口号）。蓝牙掉线/解除配对后映射会消失，
        此时 CreateFile 会一路干等到信号灯超时（约 20 s）才报错；先查注册表即可
        快速失败，把重试交给退避循环，也避免频繁开关打断驱动的服务绑定。注册表
        不可读时按“就绪”处理，不阻断连接。
        """
        try:
            import winreg
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                                r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
                mapped = set()
                index = 0
                while True:
                    try:
                        _name, value, _type = winreg.EnumValue(key, index)
                    except OSError:
                        break
                    mapped.add(str(value).strip().upper())
                    index += 1
            return str(port).strip().upper() in mapped
        except OSError:
            return True

    def _bootloader_entry_handshake(self, port, baud, connect_gen):
        """连接即进入 bootloader：持续发送进入请求并等待引导 HELLO。

        固件死循环或关闭串口/中断时无法响应串口命令，本流程保持端口打开并
        持续发送 BOOT,UPDATE；设备复位或重新上电后 bootloader 启动窗口会捕获
        请求并停留。返回 None 表示用户取消该模式、应继续常规握手；否则返回
        (ok, detail)。
        """
        boot_payload = vesc_frame(bytes((VESC_COMM_TERMINAL_CMD,)) + b"BOOT,UPDATE")
        is_spp = self._port_uses_bluetooth_spp(port)
        original_baud = baud
        self._bootloader_entry_waiting = True
        try:
            self._set_connect_button_text("取消进入 bootloader")
            self._ui_on_main(lambda: self.live_state_var.set(
                "正在请求进入 bootloader：持续发送进入指令；若固件无响应，请复位或重新上电设备……"))
            self.log("[FLASH] 已启用「连接即进入 bootloader」：持续发送 BOOT,UPDATE 等待引导应答")
            phase2 = False
            phase1_deadline = time.monotonic() + 2.5
            next_boot_tx = 0.0
            next_hello = 0.0
            last_note = 0.0
            while True:
                if connect_gen is not None and self._connect_gen != connect_gen:
                    raise _ConnectSuperseded("连接被新的连接请求取代")
                if not self._enter_bootloader_requested:
                    # 取消勾选：恢复原速率并交回常规握手流程。
                    if phase2 and not is_spp and self.ser is not None:
                        try:
                            self.ser.baudrate = int(original_baud)
                        except Exception:
                            pass
                    return None
                now = time.monotonic()
                if not is_spp and not phase2 and now >= phase1_deadline:
                    # 运行固件可能已切换到其它速率；bootloader 启动窗口固定监听
                    # 115200，切到该速率持续发送才能在复位/上电时被捕获。
                    phase2 = True
                    try:
                        self.ser.baudrate = int(BAUD_DEFAULT)
                    except Exception:
                        pass
                    self.log(f"[FLASH] {baud} baud 下未进入 bootloader，切到 {BAUD_DEFAULT} baud 持续等待复位窗口")
                if now >= next_boot_tx:
                    next_boot_tx = now + 0.12
                    try:
                        with self._serial_transaction_lock:
                            ser = self.ser
                            if ser is None or not getattr(ser, "is_open", False):
                                raise RuntimeError("串口已关闭")
                            ser.write(boot_payload)
                    except Exception as exc:
                        raise RuntimeError(f"发送进入 bootloader 请求失败：{exc}") from exc
                if now >= next_hello:
                    next_hello = now + 0.4
                    try:
                        reply = self.send_one("HELLO", timeout=0.25, log_io=False)
                    except _ConnectSuperseded:
                        raise
                    except Exception:
                        reply = ""
                    if reply == BOOTLOADER_HELLO:
                        ok, detail = self._finish_bootloader_link(port, baud)
                        return ok, detail
                if now - last_note >= 3.0:
                    last_note = now
                    self.log("[FLASH] 等待 bootloader 应答中（固件无响应时请复位或重新上电设备）")
                    self._ui_on_main(lambda: self.live_state_var.set(
                        "等待 bootloader 应答：请复位/重新上电设备，上位机保持发送进入指令……"))
                time.sleep(0.02)
        finally:
            self._bootloader_entry_waiting = False
            if not self._bootloader_detected:
                self._set_connect_button_text("连接")

    def _finish_bootloader_link(self, port: str, baud: int):
        """对端只有 bootloader：保持基础串口连接，交由烧录面板直接写固件。"""
        self._bootloader_detected = True
        self._protocol_confirmed = True
        self._handshake_done = True
        self._link_dead = False
        self._state_poll_misses = 0
        self._reset_disconnect_notice()
        self._set_connect_button_text("断开")
        self.log("[INFO] 设备当前处于 bootloader，已建立基础串口连接；"
                 "请切换到「固件与开关角表」面板直接烧录固件或跳转运行。")
        try:
            self.live_state_var.set("设备处于 bootloader；可在「固件与开关角表」面板烧录固件")
        except (tk.TclError, AttributeError, RuntimeError):
            pass
        return True, "bootloader"

    def _connect_port_and_handshake(self, port: str, baud: int | None = None,
                                    quick: bool = False,
                                    connect_gen: int | None = None,
                                    handshake_budget: float | None = None) -> tuple[bool, str]:
        """打开端口并握手，容忍蓝牙 SPP 异步启动。"""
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
            # 打开端口前已被更新连接请求取代；立即放弃，让新工作线程接管。
            if connect_gen is not None and self._connect_gen != connect_gen:
                raise _ConnectSuperseded("连接被新的连接请求取代")
            while True:
                try:
                    self._wave_stream_queue.get_nowait()
                except queue.Empty:
                    break
            # Windows Bluetooth SPP 在 RFCOMM 掉线后首次 CreateFile 常以
            # OSError(22, "信号灯超时时间已到")失败，下一次即成功。若据此判为
            # 死端口，会导致所有自动重连失败，参数按钮直至重启程序才恢复。
            # 应重试打开动作本身，而不只是重试 HELLO。
            candidate = None
            open_error = None
            if str(port).upper().startswith("TCP:"):
                # 反向桥接：手机持有串口，PC 经 TCP 加入。地址格式 TCP:host:port。
                try:
                    from bridge_serial import BridgeSerial
                    _addr = str(port)[4:]
                    _host, _port_s = _addr.rsplit(":", 1)
                    candidate = BridgeSerial(_host.strip(), int(_port_s))
                    self.log(f"[INFO] 反向桥接已连接：{_host}:{_port_s}")
                except Exception as exc:
                    open_error = exc
            else:
              # 蓝牙 SPP 掉线时 CreateFile 一次会阻塞到系统信号灯超时（约 5 s）；
              # 只做两次立即重试，长期恢复交给外层重连循环的退避，不在这里堆叠阻塞。
              # 成熟工程惯例：打开前先确认蓝牙口映射仍在；映射已消失（掉线/解除
              # 配对）时快速失败交给退避循环，避免对不存在的承载干等约 20 s。
              if self._port_uses_bluetooth_spp(port) and not self._bt_spp_mapping_ready(port):
                raise RuntimeError(f"蓝牙串口 {port} 当前未映射到 RFCOMM 通道，稍后自动重试。")
              for _open_attempt in range(2):
                with self._port_open_lock:
                  try:
                    candidate = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                              parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                              timeout=0.02, write_timeout=0.35,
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
            # MCU 若已在运行，端口一打开就推遥测，排在 HELLO 应答之前导致握手超时；先静默周期流、排空已排队内容再握手。
            # 经安卓反向桥接（TCP:）连接时，安卓端可能正在显示遥测，不能停流，
            # 否则另一台上位机会失去监控数据。
            if not str(port).upper().startswith("TCP:"):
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
            # 打开可能耗时约 1.75 s 重试；执行长 HELLO 等待前先检查是否被取代。
            if connect_gen is not None and self._connect_gen != connect_gen:
                raise _ConnectSuperseded("连接被新的连接请求取代")

            is_bluetooth_spp = self._port_uses_bluetooth_spp(port)
            skip_entry = getattr(self, "_skip_bootloader_entry", False)
            self._skip_bootloader_entry = False
            if (self._enter_bootloader_requested
                    and connect_gen is not None
                    and not str(port).upper().startswith("TCP:")
                    and not skip_entry):
                entry_result = self._bootloader_entry_handshake(port, baud, connect_gen)
                if entry_result is not None:
                    return entry_result
            if is_bluetooth_spp:
                # JDY-31 暴露蓝牙经典 SPP 虚拟 COM 口；RFCOMM 就绪前 COM 句柄可能已打开，在同一句柄上重试 HELLO。
                if handshake_budget is not None and float(handshake_budget) > 0.0:
                    handshake_budget_s = float(handshake_budget)
                else:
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
                    if response == BOOTLOADER_HELLO:
                        return self._finish_bootloader_link(port, baud)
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
                # 复位后 bootloader 启动窗口会吞掉窗口内到达的字节：快速扫描时
                # 多试一次，确保窗口结束后 App 已就绪可应答。
                response = ""
                for timeout in (hello_timeout, hello_timeout * 1.5,
                                hello_timeout * 2.0 if quick else 0.0):
                    if timeout <= 0.0:
                        break
                    response = self.send_one("HELLO", timeout=timeout)
                    if response:
                        break
                if response == BOOTLOADER_HELLO:
                    return self._finish_bootloader_link(port, baud)
                if response != PROTOCOL_HELLO:
                    if response:
                        raise RuntimeError(
                            f"HELLO 握手响应不匹配：期望 {PROTOCOL_HELLO!r}，实际收到 {response!r}。"
                            "请核对固件版本、串口波特率及收发接线。")
                    raise RuntimeError(
                        "发送 HELLO 后未收到任何协议应答。请检查供电、共地、TX/RX 交叉接线，"
                        "并确认 PA2=TX、PA3=RX、8-N-1。")
            self._protocol_confirmed = True
            self._bootloader_detected = False
            self._link_dead = False
            self._scan_pending = False
            self._state_poll_misses = 0
            self._reset_disconnect_notice()
            self._set_connect_button_text("断开")
            try:
                if not self._refresh_strategy_catalog():
                    self.log("[WARN] 固件未返回有效的开关角策略目录；暂时显示策略 ID，其他通信不受影响。")
                    # 复位/重连初期蓝牙 SPP 或固件可能尚未就绪：延后重试一次，
                    # 避免目录停留在旧表列表直到用户手动点选下拉项。
                    self._ui_on_main(self._schedule_catalog_refresh_retry)
            except Exception as catalog_exc:
                self.log(f"[WARN] 读取固件开关角策略目录失败：{catalog_exc}")
                self._ui_on_main(self._schedule_catalog_refresh_retry)
            try:
                self._refresh_flash_layout()
            except Exception as layout_exc:
                self.log(f"[WARN] 读取 Flash 实测占用失败：{layout_exc}")
            try:
                info = self.send_one("MOD,FLASH,INFO", timeout=0.8)
                parts = (info or "").split(",")
                if len(parts) >= 5 and parts[:2] == ["MOD", "FLASH"] and parts[2] == "1":
                    self.log(f"[INFO] 设备已固化调制策略：seq={parts[3]}，{parts[4]} B")
            except Exception:
                pass
            # 一行 INIT 取代四次独立 GET 往返（f, d, q, g）。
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
            self._ui_call_sync(self._apply_init_snapshot, *snapshot)
            # 握手到此为止：HELLO 已应答、INIT 已解析。链路从这一刻起就可以
            # 正常收发，实时轮询不必等参数回读流程。
            self._handshake_done = True
            # 上电/重连统一全量读取设备状态：INIT、死区、VOFA、编码器 PPR、
            # 全部调制策略参数与元件参数 CFG；
            # 固件开关角策略目录已在上方由 STRATEGY,CATALOG/DYNAMIC 读回。
            # 任何一项失败只记警告，不阻断链路；界面显示以设备读回值为准。
            self._sync_all_device_parameters()
            return True, ""
        except _ConnectSuperseded:
            self._release_attempt(candidate, reader_owned, connect_gen)
            raise
        except Exception as exc:
            self._release_attempt(candidate, reader_owned, connect_gen)
            return False, str(exc)

    def _release_attempt(self, candidate, reader_owned, connect_gen):
        """仅释放本次尝试创建的资源。"""
        if reader_owned is not None:
            self._stop_serial_reader(owned=reader_owned)
        if candidate is not None:
            try:
                candidate.close()
            except Exception:
                pass
        # 身份检查即使被取代也安全：只清除本次尝试发布的句柄。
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
        """在 GUI 线程应用 INIT 应答。"""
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
            # 带保护的回显：不得触发实时 GAIN 写跟踪而在握手期间重发命令。
            self._set_gain_display(gain / 100.0)
            self._save_ui_settings()
        self.port_var.set(port)
        if not str(port).upper().startswith("TCP:"):
            self._active_connect_port = port
            self._ui_settings["port"] = port
            self._save_ui_settings()

    def _auto_connect_on_start(self):
        """启动扫描：尝试所有已存在端口。"""
        if self._bootloader_busy:
            return
        if self.ser is not None and getattr(self.ser, "is_open", False):
            return
        if serial is None or list_ports is None:
            messagebox.showerror("单片机握手失败", "无法扫描串口。请安装依赖：python -m pip install pyserial")
            return
        # 同步界面里已填写的安卓桥接地址（后台扫描线程不能直接读 Tk 变量）。
        try:
            self._ui_settings["android_bridge_host"] = self.android_host_var.get().strip()
        except tk.TclError:
            pass
        self._startup_scan_tries = 0
        self.log("[INFO] 启动扫描：逐个检查已有串口……")
        self._startup_scan_step()

    def _startup_scan_step(self):
        """启动期发现循环：未连接就持续重试，直到连上或用户手动断开。

        启动扫描若只尝试有限次数便停止，单片机后上电、蓝牙模块后就绪的
        场景将永远无法被发现。启动路径绝不弹模态框：模态会挂起 GUI 排空链，
        把自动重试一并冻结；失败信息写日志与状态栏即可。
        """
        if self.ser is not None and getattr(self.ser, "is_open", False):
            return
        if self._user_disconnected:
            # 显式点击"断开"表达停止意图；恢复由"连接"按钮或端口监听负责。
            return
        if self._connect_busy():
            # 扫描仍在运行；等待它。
            try:
                self.after(1500, self._startup_scan_step)
            except tk.TclError:
                pass
            return
        self._startup_scan_tries = getattr(self, "_startup_scan_tries", 0) + 1
        self._scan_pending = True
        self.scan_and_connect(announce_failure=False)
        # 退避节奏与重连循环一致（上限 2 s）：设备未就绪时不过度占用串口。
        try:
            delay = min(0.5 * self._startup_scan_tries, 2.0)
            self.after(int(delay * 1000), self._startup_scan_step)
        except tk.TclError:
            pass

    def _mark_auto_connect_ok(self):
        self._user_disconnected = False
        self._link_dead = False
        self._scan_pending = False
        self._reset_disconnect_notice()

    def _begin_connect(self, target, *args, role="once"):
        """发布新代次并启动工作线程，无锁存设计。"""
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
            # 启动失败的线程就是"不存活"；忙碌状态由 is_alive() 派生，无需补偿逻辑。
            self.log(f"[WARN] 连接线程启动失败（下次事件会自动重试）：{exc}")
        return gen

    def connect_android_bridge(self):
        """作为 TCP 客户端连接手机反向桥接。"""
        host = self.android_host_var.get().strip()
        if not host:
            messagebox.showerror("连接安卓桥接", "请填写手机 IP 地址。")
            return
        self._save_ui_settings()
        if self._connect_busy():
            self.log("[INFO] 正在建立连接，请待其完成后再试安卓桥接。")
            return
        # 先在后台探测桥接可达性：不可达时保留现有串口链路并提示，
        # 避免先拆除可用链路、再发现桥不存在而彻底断连。
        def _probe():
            try:
                probe = socket.create_connection((host, ANDROID_BRIDGE_PORT), timeout=2.0)
                probe.close()
            except OSError as exc:
                self._ui_on_main(lambda: self.log(
                    f"[ERROR] 安卓反向桥接 {host}:{ANDROID_BRIDGE_PORT} 不可达（{exc}）；"
                    "请确认手机端桥接应用正在运行，当前链路保持不变。"))
                return
            self._ui_on_main(self._start_android_bridge_connect, host)
        threading.Thread(target=_probe, daemon=True, name="bridge-probe").start()

    def _start_android_bridge_connect(self, host):
        """桥接探测通过后拆除当前链路并发起连接。"""
        if self.ser is not None:
            self._close_link_keep_state()
        self._user_disconnected = False
        target = f"TCP:{host}:{ANDROID_BRIDGE_PORT}"
        self.log(f"[INFO] 正在连接安卓反向桥接 {host}:{ANDROID_BRIDGE_PORT} …")
        self._active_connect_port = target
        self._begin_connect(self._connect_worker, target)

    def toggle_connection(self):
        if getattr(self, "_bootloader_entry_waiting", False):
            # 正在等待进入 bootloader：按钮充当取消，停止发送并释放串口。
            self._connect_gen += 1
            self._user_disconnected = True
            self._autoscan_user_block = True
            self._scan_pending = False
            self._reset_disconnect_notice()
            self._close_link_keep_state()
            self._set_connect_button_text("连接")
            self.log("[INFO] 已取消等待进入 bootloader")
            return
        # 仅在真正连接（握手已确认）时才把点击视为"断开"；重连进行中时按钮必须是"连接/重连"。
        genuinely_connected = (
            self.ser is not None
            and getattr(self.ser, "is_open", False)
            and self._protocol_confirmed
            and not self._connect_busy()
        )
        if genuinely_connected:
            # 操作员意图经单调代次传播：进行中的工作线程须看到自己被取代而停止。
            self._connect_gen += 1
            self._user_disconnected = True
            self._autoscan_user_block = True
            self._link_dead = False
            self._scan_pending = False
            self._reset_disconnect_notice()
            self.invalidate_wave_stream()
            self._stop_serial_reader()
            # 端口句柄可能正被连接线程的阻塞式打开占用（蓝牙 SPP 掉线后
            # CreateFile 要等约 5 s 信号灯超时）；GUI 不能无限等这把锁，
            # 否则所有点击停止响应。拿锁超时即放弃本次关闭：连接线程
            # 发现被取代时会自行关闭它创建的句柄。
            acquired = self._port_open_lock.acquire(timeout=0.5)
            try:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
            finally:
                if acquired:
                    self._port_open_lock.release()
                else:
                    self.log("[WARN] 端口句柄正被连接线程重新打开，本次断开交由其关闭。")
            self._reply_pending.clear()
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
        # 重连工作线程可能持有临时句柄；先拆除使手动连接从干净状态开始。
        if self.ser is not None:
            self._close_link_keep_state()
        # 绝不让 GUI 阻塞在链路上：握手放到后台工作线程，点击总是取代进行中的重连。
        self._user_disconnected = False
        self._autoscan_user_block = False
        self._skip_bootloader_entry = False
        self._active_connect_port = port
        self._begin_connect(self._connect_worker, port)
        self.log("[INFO] 正在后台建立连接……")

    def _require_serial(self) -> bool:
        if self.ser is None or not getattr(self.ser, "is_open", False):
            self._mark_link_disconnected("请先连接单片机串口")
            return False
        return True

    def _readline(self, timeout: float = 2.0, not_before: float | None = None) -> str:
        """从唯一后台读线程取一条协议行；先消费未匹配的暂存行。

        ``not_before`` 用于丢弃本条命令发出之前就已到达的迟到应答：
        设备模式下应答不带序号，上一次超时命令的迟到行若被下一条同型命令
        误认，会造成应答错位并让后续等待全部超时。
        """
        if self.ser is None or not getattr(self.ser, "is_open", True):
            return ""
        deadline = time.monotonic() + max(0.0, float(timeout))

        def _fresh(item):
            if isinstance(item, tuple) and len(item) == 2:
                line, stamp = item
            else:
                line, stamp = item, None
            if not_before is not None and stamp is not None and stamp < not_before:
                return None
            return line

        while True:
            try:
                item = self._reply_pending.popleft()
            except IndexError:
                item = None
            if item is not None:
                line = _fresh(item)
                if line is not None:
                    return line
                continue
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return ""
            try:
                item = self._rx_queue.get(timeout=remaining)
            except queue.Empty:
                return ""
            line = _fresh(item)
            if line is not None:
                return line

    def _serial_transaction_active(self) -> bool:
        """指令事务是否正在占用串口；数据发送与心跳必须让位。"""
        if self._param_transaction_active:
            return True
        job = getattr(self, "_serial_job_thread", None)
        if job is not None and job.is_alive():
            return True
        if self._serial_transaction_lock.acquire(blocking=False):
            self._serial_transaction_lock.release()
            return False
        return True

    @staticmethod
    def _is_numeric_telemetry_line(response: str) -> bool:
        """遥测行判别：波形字段为名字；SWAngle 模式载波字段为 bank 名。"""
        fields = [item.strip() for item in response.split(",")]
        if len(fields) not in (10, 11, 12):
            return False
        if any(not field for field in fields):
            return False
        if fields[3] not in WAVEFORM_FROM_WIRE:
            return False
        numeric = [fields[0], fields[1], fields[2]] + fields[5:]
        if fields[2] != "2":
            numeric.insert(3, fields[4])
        try:
            for field in numeric:
                float(field)
        except ValueError:
            return False
        return True

    @staticmethod
    def _is_retryable_command(command: str) -> bool:
        """只读/幂等命令允许在同一超时窗口内补发一次。

        严禁包含 PARAM,SEG/CASCADE/COMMIT、CFG,DATA/FINISH 等
        有副作用或事务型命令：重复执行会破坏参数事务或重复写 Flash。
        """
        text = (command or "").strip().upper()
        if text.startswith(("CFG,GET,", "MOD,FLASH,GET,", "STRATEGY,START,")):
            return True
        return text in (
            "HELLO", "INIT", "STATE,GET", "FREQ,GET", "DIR,GET", "MOD,GET",
            "RATIO,GET", "GAIN,GET", "VOFA,GET", "DEADTIME,GET", "ENC,INFO",
            "FAULT,INFO", "CURRENT,GET", "CSENSE,GET",
            "STRATEGY,CATALOG", "STRATEGY,DYNAMIC", "CAPTURE,STATUS",
        )

    @staticmethod
    def _response_matches_command(command: str, response: str) -> bool:
        """把应答与请求配对，不消费无关的 ERR 行。"""
        # INIT 返回单行组合状态。
        if command == "INIT":
            return response.startswith("I,")
        # JDY-31 V1.3 会在 UART 上输出状态文本，MCU 可能以 ERR,UNKNOWN_COMMAND 应答；该行不是 HELLO 应答，继续等待 READY。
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
            if command.startswith("MOD,FLASH,"):
                return response.startswith("ERR,MOD,FLASH") or response == "ERR,UNKNOWN_COMMAND"
            if command.startswith("STRATEGY,"):
                return response.startswith(("ERR,STRATEGY", "ERR,UNKNOWN_COMMAND"))
            if command.startswith("CFG,"):
                return response.startswith("ERR,CFG")
            if command.startswith("FLASH,"):
                return response.startswith("ERR,FLASH")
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
            if command == "CARRIER,":
                return response.startswith("ERR,CARRIER")
            if command.startswith(("CURRENT,STREAM", "CSENSE,",
                                   "ENC,INFO", "FAULT,")):
                return True
            return response.startswith("ERR,UNKNOWN_COMMAND")
        if command == "HELLO":
            return response.startswith("HELLO,")
        if command.startswith("BAUD"):
            # BAUD,<rate> 的成功应答是 OK,BAUD,<rate>；BAUD,GET 的应答是 BAUD,<rate>。
            # 缺此分支会落到函数末尾的 return True，把迟到的其它应答误判为 BAUD 应答。
            return response.startswith(("OK,BAUD,", "BAUD,"))
        if command == "MOD,FLASH,INFO":
            return response.startswith("MOD,FLASH,")
        if command.startswith("MOD,FLASH,GET,"):
            return response.startswith("MOD,FLASH,DATA,")
        if command == "MOD,FLASH,SAVE":
            return response.startswith("OK,MOD,FLASH,SAVE")
        if command == "MOD,FLASH,ERASE":
            return response.startswith("OK,MOD,FLASH,ERASE")
        if command.startswith("STRATEGY,START,"):
            kind = command.split(",")[2] if len(command.split(",")) > 2 else ""
            return (response.startswith("STRATEGY," + kind + ",")
                    or response.startswith("ERR,"))
        if command.startswith("CFG,GET,INFO"):
            return response.startswith("CFG,INFO,")
        if command == "CFG,GET,ADC":
            return response.startswith("CFG,ADC,")
        if command == "CFG,GET,CUR":
            return response.startswith("CFG,CUR,")
        if command == "CFG,GET,NTC":
            return response.startswith("CFG,NTC,")
        if command == "CFG,GET,PINS":
            return response.startswith("CFG,PINS,")
        if command.startswith("CFG,GET,PIN,"):
            return response.startswith("CFG,PIN,")
        if command.startswith("CFG,"):
            return response.startswith(("OK,CFG,", "CFG,"))
        if command == "STATE,GET":
            return response.startswith("STATE,")
        if command == "FREQ,GET":
            return response.startswith("FREQ,")
        if command.startswith("FREQ,RATE,"):
            return response.startswith("OK,FREQ,RATE,")
        if command == "DIR,GET":
            return response.startswith("DIR,")
        if command.startswith("DIR,SET,"):
            return response.startswith("OK,DIR,SET,")
        if command == "MOD,GET":
            return response.startswith("MOD,")
        if command == "CURRENT,GET":
            return response.startswith("CURRENT,") and not response.startswith("CURRENT,STREAM")
        if command == "CURRENT,STREAM":
            return response.startswith("CURRENT,STREAM,")
        if command.startswith("CURRENT,STREAM,"):
            return response.startswith("OK,CURRENT,STREAM")
        if command == "CSENSE,GET":
            return response.startswith("CSENSE,")
        if command.startswith("CSENSE,"):
            return response.startswith(("OK,CSENSE,", "CSENSE,"))
        if command == "ENC,INFO":
            return response.startswith("ENC,INFO,")
        if command == "FAULT,INFO":
            return response.startswith("FAULT,INFO,")
        if command == "FAULT,CLEAR":
            return response.startswith("OK,FAULT,CLEAR")
        if command == "FAULT,GET":
            return response.startswith("FAULT,") and not response.startswith("FAULT,INFO")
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
        if command == "STRATEGY,DYNAMIC":
            return response.startswith("STRATEGY,DYNAMIC,") or response.startswith("ERR,")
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
        if command == "FLASH,LAYOUT":
            return response.startswith("FLASH,LAYOUT,") or response.startswith("ERR,FLASH,")
        if command.startswith("FLASH,TABLE,"):
            return response.startswith("FLASH,TABLE,") or response.startswith("ERR,FLASH,")
        return True

    # 操作员直接驱动的指令（方向、斜坡、增益、波特率切换）先于状态轮询、参数导出和块捕获获取链路。
    _CONTROL_COMMAND_PREFIXES = (
        "DIR,SET,", "RATIO,RATE,", "RATIO,COAST,", "GAIN,", "BAUD,",
    )

    @classmethod
    def _is_control_command(cls, command: str) -> bool:
        text = (command or "").strip().upper()
        return bool(text) and text.startswith(cls._CONTROL_COMMAND_PREFIXES)

    def _yield_to_control_command(self, timeout: float = 1.5):
        """操作员控制命令需要链路时短暂等待。"""
        if not self._control_pending:
            return
        deadline = time.monotonic() + max(0.0, timeout)
        while self._control_pending and time.monotonic() < deadline:
            time.sleep(0.003)

    def send_one(self, command: str, timeout: float = 2.0, *, log_io: bool = True,
                 data: bool = False) -> str:
        """命令/应答交换与捕获块传输串行化；data=True 时链路忙即丢弃。"""
        priority = self._is_control_command(command)
        if priority:
            with self._control_gate_lock:
                self._control_pending += 1
        try:
            if not priority:
                self._yield_to_control_command()
            if data:
                if not self._serial_transaction_lock.acquire(blocking=False):
                    return ""
                try:
                    return self._send_one_unlocked(command, timeout=timeout,
                                                   log_io=log_io, data=True)
                finally:
                    self._serial_transaction_lock.release()
            # 事务锁限时获取：卡死链路上停放的写调用会长期持有本锁，无界等待
            # 会把每个后续调用者一起拖入卡死；超时按链路故障处理，交由心跳
            # 与自动重连收敛。预算须高于命令自身的应答窗口，避免误伤忙时排队。
            if not self._serial_transaction_lock.acquire(timeout=max(4.0, timeout + 3.0)):
                raise RuntimeError("串口事务等待超时：链路可能已卡死")
            try:
                return self._send_one_unlocked(command, timeout=timeout,
                                               log_io=log_io, data=False)
            finally:
                self._serial_transaction_lock.release()
        finally:
            if priority:
                with self._control_gate_lock:
                    if self._control_pending > 0:
                        self._control_pending -= 1

    def _write_terminal(self, command: str, *, data: bool = False) -> bool:
        """在 VESC COMM_TERMINAL_CMD 帧内发送一条规范命令。

        data=True 按最低优先级发送：事务忙即丢弃。
        写入超时与打开端口时设置的写超时保持一致，不在运行期改 pyserial
        属性：修改 write_timeout 会触发 _reconfigure_port()→SetCommState，
        在蓝牙 SPP 虚拟串口上反复重配 DCB 会打断正在进行的接收；
        也不调用 flush()：它会轮询 out_waiting 忙等，链路异常时把写者
        连同事务锁一起卡住。
        """
        frame = vesc_frame(bytes((VESC_COMM_TERMINAL_CMD,)) + command.encode("ascii"))
        if data:
            if not self._serial_transaction_lock.acquire(blocking=False):
                return False
            try:
                ser = self.ser
                if ser is None or not getattr(ser, "is_open", False):
                    return False
                ser.write(frame)
                return True
            except Exception:
                return False
            finally:
                self._serial_transaction_lock.release()
        # 独立调用方（如握手前的静默停流）限时取锁：停流属尽力而为，
        # 不得让连接线程在停放的锁上无限等待；事务内调用为可重入，立即得锁。
        if not self._serial_transaction_lock.acquire(timeout=2.0):
            raise RuntimeError("串口事务等待超时：链路可能已卡死")
        try:
            self.ser.write(frame)
        finally:
            self._serial_transaction_lock.release()
        return True

    def _send_one_unlocked(self, command: str, timeout: float = 2.0, *,
                           log_io: bool = True, data: bool = False) -> str:
        """发送一条命令并返回匹配的协议应答。"""
        if self.ser is None or not getattr(self.ser, "is_open", True):
            raise RuntimeError("串口未连接")
        command = command.strip("\r\n")
        if not command or "\n" in command or "\r" in command:
            raise ValueError("串口命令不能为空或包含换行符")
        self._last_echo_seen = False
        if log_io:
            self.log(f">> {command}")
        # 镜像规范名称：手机使用冗长方言，否则会把 PC 压缩形式记入日志。
        self.host_bridge.broadcast_pc_command(command)
        tx_time = time.monotonic()
        try:
            if self._write_terminal(command, data=data) is False:
                # 数据通道忙时丢弃写入：不能假装已发出而白等一个不会来的应答。
                return ""
            self._last_tx_command_time = tx_time
        except Exception as exc:
            if not data:
                # 仅把明确的物理/驱动级故障判为断链；写超时可能只是发送缓冲
                # 短暂拥塞，交给心跳探针统一裁决，避免忙时误触发重连。
                if self._looks_like_link_failure(exc):
                    self._mark_link_disconnected(f"串口发送失败：{exc}")
            raise
        deadline = tx_time + max(0.05, timeout)
        # 只读/幂等命令在同一个总超时窗口内补发一次，用于丢帧或解析器重新同步。
        resend_at = None
        resent = False
        if not data and self._is_retryable_command(command):
            resend_at = tx_time + max(0.05, timeout) * 0.5
        while time.monotonic() < deadline:
            now = time.monotonic()
            if not resent and resend_at is not None and now >= resend_at:
                resent = True
                try:
                    self._write_terminal(command, data=False)
                except Exception:
                    pass
            remaining = deadline - now
            wait = min(0.25, max(0.01, remaining))
            if not resent and resend_at is not None:
                wait = min(wait, max(0.01, resend_at - now))
            raw = self._readline(timeout=wait, not_before=tx_time - 0.001)
            if not raw:
                continue
            if raw == command:
                self._last_echo_seen = True
                if log_io:
                    self.log(f"<< [ECHO] {raw}（命令回显，不是执行应答）")
                continue
            if self._is_numeric_telemetry_line(raw):
                if log_io:
                    self.log(f"<< [VOFA样本] {raw}（连续数据行，不是命令应答，继续等待）")
                continue
            response = raw
            if not self._response_matches_command(command, response):
                # 迟到应答属于已结束的先前命令（如关闭窗口时补发的 STOP），
                # 只丢弃不保留：回存队列会让它在后续每条命令前反复出现，
                # 甚至被同动词的新命令误认作本次应答。
                # 主动保护事件行除外：它不是任何命令的应答，吞掉会让
                # 主界面错过故障提示，必须交还事件处理并回存队列。
                if (response == "FAULT,BKIN"
                        or response.startswith(("FAULT,DETAIL,", "FAULT,RELEASED,"))):
                    try:
                        self._handle_fault_event_line(response)
                    except Exception:
                        pass
                    continue
                if log_io:
                    self.log(f"<< [忽略迟到/不匹配应答] {response}（当前命令：{command}）")
                continue
            if log_io:
                self.log(f"<< {response}")
            return response
        return ""

    def send_nowait(self, command: str, *, log_io: bool = True,
                    data: bool = False) -> None:
        """写一条命令并立即返回，不等待应答；data=True 时忙即丢弃且不算断链。"""
        if self.ser is None or not getattr(self.ser, "is_open", True):
            return
        command = command.strip("\r\n")
        if not command or "\n" in command or "\r" in command:
            return
        if data:
            if not self._serial_transaction_lock.acquire(blocking=False):
                return
            try:
                self._write_terminal(command, data=True)
                if log_io:
                    self.log(f">> {command}")
                self.host_bridge.broadcast_pc_command(command)
            except Exception:
                pass
            finally:
                self._serial_transaction_lock.release()
            return
        # send_nowait 面向尽力而为的旁路命令：锁等待超时不向调用方抛异常，
        # 只标记断连并丢弃本条，避免停放锁把界面线程或后台任务拖住。
        if not self._serial_transaction_lock.acquire(timeout=4.0):
            self._mark_link_disconnected("串口事务等待超时：链路可能已卡死")
            return
        try:
            if log_io:
                self.log(f">> {command}")
            self.host_bridge.broadcast_pc_command(command)
            try:
                self._write_terminal(command)
            except Exception as exc:
                self._mark_link_disconnected(f"串口发送失败：{exc}")
                raise
        finally:
            self._serial_transaction_lock.release()

    def _no_response_hint(self, command: str) -> str:
        if self._last_echo_seen:
            return (f"只收到命令 {command} 的原样回显，没有收到协议应答。"
                    "串口收发链路可用，但当前单片机固件尚未处理该命令；需要启用固件端命令解析。")
        return f"发送 {command} 后未收到应答，请检查连接和设备状态。"

    def _read_parameter_group(self, group: str, expected_count: int, expected_tier_count: int):
        # 组导出短暂占用链路；若操作员已有控制命令在等，先放行它。
        self._yield_to_control_command()
        # 组读取自身最长占用约 30 s（两次尝试 × 15 s 预算）；锁等待上限必须
        # 高于合法占用以免误伤，同时给"锁被卡死链路长期停放"一个确定终点。
        if not self._serial_transaction_lock.acquire(timeout=40.0):
            raise RuntimeError("串口事务等待超时：链路可能已卡死")
        try:
            return self._read_parameter_group_unlocked(group, expected_count, expected_tier_count)
        finally:
            self._serial_transaction_lock.release()

    def _read_parameter_group_unlocked(self, group: str, expected_count: int, expected_tier_count: int):
        """一次有序组读取父行与级联子行。"""
        command = f"PARAM,GET,{group}"
        try:
            baud = int(getattr(self.ser, "baudrate", 0) or 0)
        except Exception:
            baud = 0
        rows = max(1, expected_count + expected_tier_count)
        # 每行约 150 字节、每字节 10 位，再乘三倍计入模块延迟与固件节奏。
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

    def _read_lost_table_entries(self):
        """查询本次上电因开关角表被删除而降级的策略段清单。

        固件回包：首行 MOD,FLASH,LOST,<n>，随后 n 行
        MOD,FLASH,LOST,<加减速0/1>,<段类型0/1>,<序号>,<被删表名>。
        查询失败或超时返回空列表，不阻断策略读取。
        """
        command = "MOD,FLASH,LOST"
        try:
            if not self._serial_transaction_lock.acquire(timeout=10.0):
                return []
            try:
                self._write_terminal(command)
                self._last_tx_command_time = time.monotonic()
                count = None
                entries = []
                deadline = time.monotonic() + 2.5
                while time.monotonic() < deadline:
                    if count is not None and len(entries) >= count:
                        break
                    response = self._readline(
                        timeout=min(0.25, max(0.01, deadline - time.monotonic())))
                    if not response or response == command:
                        continue
                    if not response.startswith("MOD,FLASH,LOST,"):
                        continue
                    fields = response.split(",")
                    if count is None:
                        # 固件首行 MOD,FLASH,LOST,<n> 共 4 个字段。
                        if len(fields) != 4:
                            continue
                        try:
                            count = int(fields[3])
                        except ValueError:
                            return []
                        continue
                    if len(fields) != 7:
                        continue
                    try:
                        entries.append((int(fields[3]) & 1, int(fields[4]) & 1,
                                        int(fields[5]), fields[6]))
                    except ValueError:
                        continue
                if count is None:
                    return []
                return entries[:count]
            finally:
                self._serial_transaction_lock.release()
        except Exception:
            return []

    def _index_lost_table_entries(self, lost, atr, dtr):
        """把表丢失降级清单整理为参数段索引与级联子策略位置索引。"""
        param = {}
        cascade = {}
        tier_lookup = {}
        for side, grouped in ((0, atr), (1, dtr)):
            for parent, items in grouped.items():
                for local, tier_fields in items:
                    if len(tier_fields) > 3:
                        try:
                            tier_lookup[(side, int(tier_fields[3]))] = (parent, local)
                        except ValueError:
                            pass
        for dec, tier, index, name in lost:
            if tier == 0:
                param[(dec, index)] = name
            else:
                pos = tier_lookup.get((dec, index))
                if pos is not None:
                    cascade[(dec, pos[0], pos[1])] = name
        return param, cascade

    def _run_serial_job(self, label, worker):
        """执行多行串口交换，不阻塞窗口。"""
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

    def read_configuration(self, quiet=False):
        """读取已存策略并反映到策略编辑器。

        quiet=True 供连接后的自动同步使用：后台自动路径的模态弹窗会挂起
        GUI 排空链，把断连恢复回调一起冻结，失败只写日志不打断链路。
        """
        if not self._require_serial():
            return
        try:
            # 无外层事务锁：每次交换各自加锁，控制命令可插在元数据行与组导出之间；固件双向交错均安全。
            payload = self._read_configuration_records()
        except Exception as exc:
            self.log(f"[ERROR] 读取参数失败：{exc}")
            if not quiet:
                self._report_serial_error("读取参数失败", exc)
            try:
                if threading.current_thread() is getattr(self, "_main_thread", None):
                    self._show_strategy_unloaded()
                else:
                    self._ui_on_main(self._show_strategy_unloaded)
            except Exception:
                pass
            return
        if threading.current_thread() is getattr(self, "_main_thread", None):
            self._apply_configuration_records(payload)
        else:
            try:
                self._ui_call_sync(self._apply_configuration_records, payload)
            except (tk.TclError, RuntimeError):
                pass

    def _read_configuration_records(self):
        """read_configuration 的纯串口部分，不触碰 Tk 控件。"""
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
        lost = self._read_lost_table_entries()
        return (same, ac, dc, atc, dtc, ar, dr, atr, dtr, lost)

    def _apply_configuration_records(self, payload):
        """read_configuration 的 GUI 线程部分，重建策略编辑器。"""
        try:
            if not self.winfo_exists():
                return
        except tk.TclError:
            return
        same, ac, dc, atc, dtc, ar, dr, atr, dtr, lost = payload
        self._hide_strategy_unloaded()
        try:
            self._syncing_strategies = True
            try:
                lost_param, lost_cascade = self._index_lost_table_entries(lost, atr, dtr)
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
                for side, editors, grouped in ((0, self.editors, atr),
                                               (1, self.decel_editors, dtr)):
                    for parent, items in grouped.items():
                        editor = editors[parent]
                        states = []
                        for local, tier_fields in items:
                            child = CascadeTierEditor(editor.detail, local, editor._notify_change)
                            child.load_protocol_fields(tier_fields)
                            state = child.export_state()
                            lost_name = lost_cascade.get((side, parent, local))
                            if lost_name:
                                # 引用的开关角表已被删除：提示随状态进入重建，
                                # 在子策略面板顶部红色显示。
                                state["lost_table"] = lost_name
                            states.append(state)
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
                for (side, index), name in lost_param.items():
                    editors = self.decel_editors if side else self.editors
                    if 0 <= index < len(editors):
                        editors[index].set_lost_table_warning(name)
                self.accel_decel_same_var.set(same)
            finally:
                self._syncing_strategies = False
            if same:
                self._mirror_acceleration_to_deceleration()
            else:
                self._apply_same_strategy_state()
            self.refresh_curves()
            self.log(f"[INFO] 已读取参数：A {ac} 段/{atc} 条级联策略，D {dc} 段/{dtc} 条级联策略；一致={same}")
        except Exception as exc:
            self.log(f"[ERROR] 读取参数失败：{exc}")
            self._report_serial_error("读取参数失败", exc)

    def _capture_square_plan(self, line):
        """记录方波策略行的 N 与 pwm_mode。"""
        fields = [part.strip() for part in (line or "").split(",")]
        try:
            start = fields.index("SQUARE")
        except ValueError:
            return
        pwm_mode = 0
        pulses = 1
        # 行布局：<tag>,<index>,SQUARE,<f_start>,<f_end>,<pwm_mode>,<carrier>...；拓扑字段在模式名之后三个槽位。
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

    def send_configuration(self, persist: bool = False):
        """上传策略表；persist 为真时同步固化到 Flash。"""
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
        if self._param_transaction_active:
            self.log("[WARN] 策略上传正在进行，忽略重复提交")
            return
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
        except Exception as exc:
            self.log(f"[ERROR] {exc}")
            self._report_serial_error("发送失败", exc)
            return
        payload = (al, dl, same, acascade, dcascade, bool(persist))
        try:
            threading.Thread(target=self._send_configuration_transaction, args=(payload,),
                             daemon=True, name="param-upload").start()
        except RuntimeError:
            pass

    def _send_configuration_transaction(self, payload):
        self._param_transaction_active = True
        al, dl, same, acascade, dcascade, persist = payload
        transaction_open = False
        committed = False
        try:
            al, dl = self._ensure_flash_tables_for_upload(al, dl)
            begin = f"PARAM,BEGIN,{len(al)},{len(dl)},{same},{len(acascade)},{len(dcascade)}"
            expected = f"OK,PARAM,BEGIN,{len(al)},{len(dl)},{same},{len(acascade)},{len(dcascade)}"
            # 丢弃早前交换残留的协议行；迟到的 ERR,PARAM,* 否则会被误判为本 Upload 应答。
            with self._serial_transaction_lock:
                self._clear_rx_queue()
            transaction_open = True
            response = self.send_one(begin, timeout=2.0)
            if response == "ERR,PARAM,TRANSACTION_ACTIVE":
                # 上一次上传在固件侧未闭合时，未启用看门狗的固件会一直保持该事务；在此中止并重试。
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
                    command = self._remap_cascade_command(
                        command, getattr(self, "_csv_bank_remap", {}))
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
            flash_saved = False
            if persist:
                resp = self.send_one("MOD,FLASH,SAVE", timeout=6.0)
                if not (resp or "").startswith("OK,MOD,FLASH,SAVE"):
                    if resp == "ERR,MOD,FLASH,OUTPUT_ACTIVE":
                        raise RuntimeError("调制策略已提交到设备，但输出仍在运行；请先停止输出后再点击「固化调制策略」")
                    if (resp or "").startswith("ERR,MOD,FLASH,FULL"):
                        parts = resp.split(",")
                        needed = parts[2] if len(parts) > 2 else "?"
                        slot = parts[3] if len(parts) > 3 else "?"
                        raise RuntimeError(
                            f"策略固化空间不足：当前策略需要 {needed} 字节，"
                            f"单槽容量 {slot} 字节；请减少参数段数或级联档位后重试")
                    raise RuntimeError(resp or self._no_response_hint("MOD,FLASH,SAVE"))
                flash_saved = True
                self.log("[INFO] 调制策略已固化到 Flash")
            self.log(f"[INFO] 参数提交成功：A {len(al)} 段/{len(acascade)} 条级联，D {len(dl)} 段/{len(dcascade)} 条级联；加减速一致={bool(same)}")
            flash_note = "；已固化到 Flash" if flash_saved else ""
            msg = f"加速 {len(al)} 段、{len(acascade)} 条级联策略；减速 {len(dl)} 段、{len(dcascade)} 条级联策略{flash_note}。"
            try:
                self._ui_on_main(lambda: messagebox.showinfo("提交成功", msg))
            except (tk.TclError, RuntimeError):
                pass
        except Exception as exc:
            if transaction_open and not committed and self.ser is not None and getattr(self.ser, "is_open", False):
                try:
                    self.send_one("PARAM,ABORT", timeout=1.5)
                except Exception:
                    pass
            self.log(f"[ERROR] {exc}")
            self._report_serial_error("发送失败", exc)
        finally:
            self._param_transaction_active = False
            try:
                self._ui_on_main(self._schedule_live_state_poll, 250)
            except (tk.TclError, RuntimeError):
                pass

    def save_strategy_json(self):
        """按 APK 调度 JSON 格式保存（唯一格式，不存在第二套 schema）。

        文件结构与 APK 的 accelSchedule/decelSchedule 完全一致：频段以 startHz
        锚定，下一段起点即本段终点；DTC 段的 4 列 DTCFG 参数存入 c8t6Ext。
        每个 band 额外带一个 c8t6Ext 对象，保存 APK schema 无法表达的字段
        （CP/EP 型号与 EDGE、DTC 参数、HFI 频率幅度、补偿、原始波形编码等）。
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
            name = payload.get("name") or Path(path).stem
            # 保留 APK profile 的 id/name，保存时原地更新。
            self._apk_schedule_meta = {"id": payload.get("id"), "name": name}
            self.log(f"[INFO] 已导入 APK 调制策略：{name}"
                     f"（加速 {len(accel)} 段 / 减速 {len(decel)} 段）")
            messagebox.showinfo(
                "导入成功",
                f"已导入：{name}\n加速 {len(accel)} 段 / 减速 {len(decel)} 段\n"
                f"{'加速/减速共用' if same else '加速与减速独立'}\n\n"
                "注：APK 格式不含最后一段终点，已按 200 Hz 处理。\n"
                "请检查参数后点击「发参数」下发。",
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


# Windows 对 DPI 未感知进程做位图拉伸使 Tk 窗口发虚；声明 DPI 感知后由 tk scaling 把磅值换算为物理像素。
_DPI_SCALE = 1.0


def _enable_windows_dpi_awareness() -> float:
    """设置进程 DPI 感知并返回缩放系数，失败返回 1.0。"""
    if sys.platform != "win32":
        return 1.0
    try:
        import ctypes

        try:
            # 1 = 系统 DPI 感知；Tk 能一致处理单一系统 DPI。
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
    """创建应用窗口并启动 Tk 事件循环。"""
    global _DPI_SCALE
    _DPI_SCALE = _enable_windows_dpi_awareness()
    app = UpperComputer()
    app.mainloop()


if __name__ == "__main__":
    main()
