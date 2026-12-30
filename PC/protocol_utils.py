#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Protocol constants, telemetry conversions, and waveform frame helpers."""
from __future__ import annotations

import math

BAUD_DEFAULT = "115200"
# 固件（36 MHz APB1 USART2）与常见 USB 转串口芯片（CH340/CP210x/FT232）
# 均支持的波特率列表。上位机仅请求列表中的值，与 MCU 白名单一致。
# 上限 921600，为所有常见桥接芯片支持的最高标准速率；
# 1 Mbps 与 2 Mbps 虽可整除但非标准速率，CP2102 不支持 1 Mbps，
# 2 Mbps 的 RXNE 中断间隔仅 5 us。列表须与 Core/Src/usart2_io.c 的
# s_supported_baud[] 一致。
BAUD_RATES = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]
BAUD_AUTO = "自动扫描"


TIM1_DEADTIME_CLOCK_HZ = 72_000_000
DEADTIME_DEFAULT_DTG = 48


def deadtime_dtg_to_us(dtg: int, timer_hz: int = TIM1_DEADTIME_CLOCK_HZ) -> float:
    """Decode STM32F1 TIMx_BDTR.DTG to the generated dead time in microseconds."""
    code = int(dtg)
    clock = int(timer_hz)
    if not 0 <= code <= 0xFF:
        raise ValueError("HAL 死区配置值 DTG 必须在 0～255 之间")
    if clock <= 0:
        raise ValueError("TIM1 时钟必须大于 0")
    if (code & 0x80) == 0:
        ticks = code & 0x7F
    elif (code & 0xC0) == 0x80:
        ticks = (64 + (code & 0x3F)) * 2
    elif (code & 0xE0) == 0xC0:
        ticks = (32 + (code & 0x1F)) * 8
    else:
        ticks = (32 + (code & 0x1F)) * 16
    return ticks * 1_000_000.0 / clock


def deadtime_us_to_dtg(microseconds: float,
                       timer_hz: int = TIM1_DEADTIME_CLOCK_HZ) -> tuple[int, float]:
    """Encode a requested dead time, rounding upward to never under-shoot it.

    Returns ``(HAL_DTG, actual_microseconds)``. STM32F1's four nonlinear DTG
    ranges have gaps in resolution; ceiling quantisation is used, with a
    half-nanosecond tolerance because firmware reports the actual value rounded
    to integer nanoseconds.
    """
    value = float(microseconds)
    clock = int(timer_hz)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError("死区时间必须是非负有限数值")
    if clock <= 0:
        raise ValueError("TIM1 时钟必须大于 0")
    # 固件以整数纳秒上报实际时间，向上取整前先减去半个纳秒，
    # 使 DTG=48 读回 667 ns 再换算仍为 48。
    exact_ticks = value * clock / 1_000_000.0
    half_reported_ns_ticks = clock / 2_000_000_000.0
    ticks = int(math.ceil(exact_ticks - half_reported_ns_ticks - 1e-12))
    if ticks <= 127:
        code = max(0, ticks)
    elif ticks <= 254:
        units = max(64, min(127, (ticks + 1) // 2))
        code = 0x80 | (units - 64)
    elif ticks <= 504:
        units = max(32, min(63, (ticks + 7) // 8))
        code = 0xC0 | (units - 32)
    elif ticks <= 1008:
        units = max(32, min(63, (ticks + 15) // 16))
        code = 0xE0 | (units - 32)
    else:
        maximum = deadtime_dtg_to_us(0xFF, clock)
        raise ValueError(f"死区时间超过硬件上限 {maximum:.3f} μs")
    return code, deadtime_dtg_to_us(code, clock)
def normalize_baud(text):
    """Return the selected rate, ``None`` for auto-scan, or raise ValueError.

    Only the whitelist is accepted: the MCU keeps the identical list, so any
    other number would produce ERR,BAUD_RANGE or an unusable link.
    """
    value = str(text or "").strip()
    if not value or value == BAUD_AUTO:
        return None
    try:
        number = int(float(value))
    except (ValueError, TypeError):
        raise ValueError(f"波特率“{value}”不是数值；请选择“{BAUD_AUTO}”或下列常用值之一："
                         f"{', '.join(str(rate) for rate in BAUD_RATES)}")
    if number not in BAUD_RATES:
        raise ValueError(f"波特率 {number} 不是常用值，单片机不支持。请从下列值中选择："
                         f"{', '.join(str(rate) for rate in BAUD_RATES)}")
    return number
RATIO_SCALE = 1_000_000
EXP_SCALE = 1_000
FREQ_SCALE = 10
# 按固件 SRAM 预算（20 KiB）设定，每段在加速度表、减速表与串口暂存区
# 各占一份，须与 Core/Inc/modifiy.h 的容量宏一致。
MAX_DEVICE_SEGMENTS = 16
MAX_DEVICE_CASCADE_TIERS = 8
DEFAULT_SEGMENT_COUNT = 8

# 频率上限与固件 MODIFIY_* 宏同步；频率字段单位 0.1 Hz，
# 随机载波间隔单位微秒。
FUNDAMENTAL_MAX_HZ = 20_000.0
CARRIER_MAX_HZ = 100_000.0
RANDOM_AMPLITUDE_MAX_HZ = 19_999.9
RANDOM_INTERVAL_MIN_MS = 0.05
RANDOM_INTERVAL_MAX_MS = 65_535.0
FREQ_MAX_X10 = int(round(FUNDAMENTAL_MAX_HZ * FREQ_SCALE))
CARRIER_MAX_X10 = int(round(CARRIER_MAX_HZ * FREQ_SCALE))
RANDOM_AMPLITUDE_MAX_X10 = int(round(RANDOM_AMPLITUDE_MAX_HZ * FREQ_SCALE))
INTERVAL_SCALE = 1_000  # 界面毫秒换算为线路微秒
RANDOM_INTERVAL_MIN_US = int(round(RANDOM_INTERVAL_MIN_MS * INTERVAL_SCALE))
RANDOM_INTERVAL_MAX_US = int(round(RANDOM_INTERVAL_MAX_MS * INTERVAL_SCALE))
PROTOCOL_HELLO = "HELLO,VESC_VVVF,READY"
BOOTLOADER_HELLO = "HELLO,VESC_VVVF,BOOTLOADER"

# VESC 标准帧格式：控制与配置文本走 COMM_TERMINAL_CMD (20)，
# 应答走 COMM_PRINT (21)，波形批次走 COMM_CUSTOM_APP_DATA (36)。
VESC_START_SHORT = 0x02
VESC_START_MEDIUM = 0x03
VESC_END = 0x03
VESC_COMM_FW_VERSION = 0
VESC_COMM_SET_CURRENT_BRAKE = 7
VESC_COMM_SET_RPM = 8
VESC_COMM_TERMINAL_CMD = 20
VESC_COMM_PRINT = 21
VESC_COMM_CUSTOM_APP_DATA = 36


def vesc_crc16(data: bytes | bytearray) -> int:
    """VESC CRC-16/XMODEM: poly 0x1021, init 0, no reflection, no final XOR."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def vesc_frame(payload: bytes | bytearray) -> bytes:
    payload = bytes(payload)
    if not payload or len(payload) > 4096:
        raise ValueError("VESC payload length out of range")
    crc = vesc_crc16(payload)
    if len(payload) <= 255:
        header = bytes((VESC_START_SHORT, len(payload)))
    else:
        header = bytes((VESC_START_MEDIUM, len(payload) >> 8, len(payload) & 0xFF))
    return header + payload + bytes((crc >> 8, crc & 0xFF, VESC_END))


class VescStreamParser:
    """Byte-stream VESC frame decoder with sliding resynchronisation.

    Tolerates split and coalesced reads. A candidate header that fails the
    CRC/end-byte check only discards its first byte instead of trusting its
    length field, so a stray / lost byte can never trap the decoder on a
    fabricated length while many valid frames keep arriving behind it.

    设备链路只使用短帧（载荷 ≤255），因此解析器仅认 0x02 为帧起始；
    0x03 一律按帧结束字节或杂散处理。若把 0x03 当候选中帧头，杂散字
    节可伪造出恰落在合法区间的长度（1..15 高字节），与真实中帧无法
    区分，等待不到后续字节时会让整条流停顿、吞掉后面的有效帧。
    """

    _MAX_PAYLOAD = 4096

    def __init__(self) -> None:
        self._buffer = bytearray()

    def reset(self) -> None:
        self._buffer.clear()

    def feed(self, data: bytes | bytearray) -> list[bytes]:
        frames: list[bytes] = []
        if not data:
            return frames
        buf = self._buffer
        buf.extend(data)
        n = len(buf)
        pos = 0
        while True:
            while pos < n and buf[pos] != VESC_START_SHORT:
                pos += 1
            if pos >= n:
                break
            header = 2
            if pos + header > n:
                break
            length = buf[pos + 1]
            if length == 0 or length > self._MAX_PAYLOAD:
                pos += 1
                continue
            total = header + length + 3
            if pos + total > n:
                break
            payload_start = pos + header
            payload = bytes(buf[payload_start:payload_start + length])
            crc_rx = (buf[payload_start + length] << 8) | buf[payload_start + length + 1]
            if (buf[payload_start + length + 2] == VESC_END
                    and crc_rx == vesc_crc16(payload)):
                frames.append(payload)
                pos += total
            else:
                # 假起始字节：只前移一个字节，在已收到的数据里重新找真帧。
                pos += 1
        if pos:
            del buf[:pos]
        return frames


WAVE_STREAM_MAGIC = b"\xA5\x5A"
WAVE_STREAM_TYPE_PWM = 1
WAVE_STREAM_TYPE_EVENT = 2
WAVE_STREAM_TYPE_DTC_COMPACT = 3
WAVE_STREAM_TYPE_CURRENT = 4
WAVE_STREAM_TYPE_RESET = 0x7F


def wave_stream_crc16(data: bytes | bytearray) -> int:
    """CRC-16/CCITT-FALSE used by the binary waveform stream."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def decode_wave_stream_frame(buffer: bytes | bytearray, offset: int = 0):
    """Decode one frame beginning at ``offset`` without requiring front deletion.

    Return (size, packet), (None, None) if incomplete, or (-1, None) if malformed/
    CRC-invalid. Packet tuple: type, seq, count, dropped, payload. The returned size
    is the frame length, not the absolute end offset.
    """
    if offset < 0 or offset > len(buffer):
        return -1, None
    available = len(buffer) - offset
    if available < 2 or buffer[offset] != WAVE_STREAM_MAGIC[0] or buffer[offset + 1] != WAVE_STREAM_MAGIC[1]:
        return -1, None
    if available < 8:
        return None, None
    frame_type = buffer[offset + 2]
    count = buffer[offset + 5]
    if frame_type == WAVE_STREAM_TYPE_PWM and 1 <= count <= 32:
        # v2：每个 PWM 样本含三相真实占空比（TIM1 CCR1/CCR2/CCR3）
        # 与小端周期字，上位机不推算任何一相。
        payload_length = count * 5
    elif frame_type == WAVE_STREAM_TYPE_EVENT and 1 <= count <= 64:
        payload_length = count * 2
    elif frame_type == WAVE_STREAM_TYPE_DTC_COMPACT and 1 <= count <= 64:
        # DTC 紧凑记录：通常为 1 字节，5 位增量字段中的 31 转义为
        # 后续 uint16 增量；时间单位 8 us。
        cursor = offset + 8
        for _ in range(count):
            if cursor >= len(buffer):
                return None, None
            delta_code = (buffer[cursor] >> 3) & 0x1F
            record_length = 3 if delta_code == 31 else 1
            if cursor + record_length > len(buffer):
                return None, None
            cursor += record_length
        payload_length = cursor - (offset + 8)
    elif frame_type == WAVE_STREAM_TYPE_CURRENT and 1 <= count <= 16:
        # 二进制电流记录每条 8 字节：Iu/Iv/Iw（int16 小端，mA）与母线电压
        # （uint16 小端，0.1 V）；工程值由 MCU 换算，上位机仅做 mA→A 与
        # 0.1 V→V 缩放。
        payload_length = count * 8
    elif frame_type == WAVE_STREAM_TYPE_RESET and count == 1:
        payload_length = 1
    else:
        return -1, None
    total = 8 + payload_length + 2
    if available < total:
        return None, None
    crc_start = offset + 2
    crc_end = offset + 8 + payload_length
    expected = buffer[crc_end] | (buffer[crc_end + 1] << 8)
    actual = wave_stream_crc16(buffer[crc_start:crc_end])
    if expected != actual:
        return -1, None
    seq = buffer[offset + 3] | (buffer[offset + 4] << 8)
    dropped = buffer[offset + 6] | (buffer[offset + 7] << 8)
    payload = bytes(buffer[offset + 8:offset + 8 + payload_length])
    return total, (frame_type, seq, count, dropped, payload)


def choose_scope_trigger(markers, now_s: float, window_s: float,
                         max_age_s: float = None, not_before_s: float = None):
    """Newest U-V zero crossing that may anchor a phase-locked sweep.

    The sweep is always locked: the scope has no free-running pre-trigger frame.
    A marker whose whole display window has already been acquired is preferred,
    so a steady stream shows a fixed picture that does not grow frame by frame.
    When no marker is complete yet - the link has just started, or the display
    window is longer than one electrical period - the newest marker is returned
    anyway, and the sweep fills towards the right. ``None`` means there is no
    usable crossing at all, and the caller must draw nothing rather than an
    untriggered window (it may still hold a previously locked anchor).

    ``not_before_s`` is the currently held anchor. When supplied, an OLDER
    marker is never returned, so a stream with no markers cannot jump backwards
    and repaint an earlier screen.
    This is what keeps a locked scope REFRESHING with the newest real edges
    instead of freezing on one fixed switching pattern.
    """
    if window_s <= 0.0 or not markers:
        return None
    eps = 1e-9
    now_s = float(now_s)
    complete_end = now_s - float(window_s)
    floor_s = -1e18 if not_before_s is None else float(not_before_s) - eps
    if max_age_s is not None:
        floor_s = max(floor_s, now_s - float(max_age_s) - eps)

    for marker in reversed(markers):
        trigger_time = float(marker[0])
        if trigger_time < floor_s or trigger_time > now_s + eps:
            continue
        if trigger_time <= complete_end + eps:
            return marker
    if not_before_s is None:
        # 首次采集尚无完整标记，锚定到最新标记使扫描向右填充。
        for marker in reversed(markers):
            trigger_time = float(marker[0])
            if floor_s <= trigger_time <= now_s + eps:
                return marker
    return None


MODE_LABELS = {
    "异步调制": "ASYNC", "同步调制": "SYNC", "开关角调制": "SWAngle",
    "中间60°调制": "MID60", "折角调制": "FOLD", "方波调制": "SQUARE",
    "磁链滞环（DTC）": "DTC", "级联": "CASCADE",
}
MODE_FROM_CODE = {value: key for key, value in MODE_LABELS.items()}
# 中间60°/折角调制是 UI 分组令牌：下发时映射为开关角调制并锁定 CP/EP 族。
GROUPED_MODE_TOKENS = ("MID60", "FOLD")


def normalize_mode_token(token: str) -> str:
    """线协议模式令牌归一化，CHM 映射到 SWAngle。"""
    return "SWAngle" if token == "CHM" else token
BASE_MODE_LABELS = {key: value for key, value in MODE_LABELS.items() if value != "CASCADE"}
# 级联子策略固件只认 ASYNC/SYNC/SWAngle/SQUARE；中间60°/折角是主界面的
# UI 分组令牌，不下发给级联子段。
CASCADE_CHILD_MODE_LABELS = {key: value for key, value in MODE_LABELS.items()
                             if value not in ("CASCADE", "DTC", "MID60", "FOLD")}
CARRIER_LABELS = {"固定载波": "FIXED", "自动载波": "AUTO"}
CARRIER_FROM_CODE = {value: key for key, value in CARRIER_LABELS.items()}
# 方波只有一种导通拓扑：120° 浮空（一桥臂斩波、一桥臂常通/斩波、第三相
# 浮空），所以拓扑没有令牌。剩下两个自由度各一个独立开关。
#
# 方波（六步换向）的调制比 m 是等效电压比，斩波占空比 D = m/1.273
# （约等于 m*pi/4，即所有脉冲宽度之和 / 一步方波长度）：m = 0 -> D = 0，
# m = 1.273（≈4/pi）-> D = 1 满占空比。与固件 Q16 换算保持同一口径。
SQUARE_FULL_MODULATION_RATIO = 1.273
SQUARE_DUTY_SCALE = 1.0 / SQUARE_FULL_MODULATION_RATIO

# 开关一：载波来源（下面的 SQUARE_CHOP_LABELS）。
#   SYNC  - 同步倍频载波：每一步（60° 电角度）固定 N 个脉冲，载波频率 =
#           6N*f；N = 1 且 m = 1.273 即六步方波，报文为 SYNC,1。
#   ASYNC - 独立斩波频率：取自载波字段，恒定（FIXED）或随基波按斜率变化
#           （AUTO），并可叠加随机偏移。
SQUARE_CHOP_LABELS = {
    "同步倍频载波": "SYNC",
    "独立斩波频率": "ASYNC",
}
SQUARE_CHOP_FROM_CODE = {value: key for key, value in SQUARE_CHOP_LABELS.items()}
# 开关二：续流方式（与载波来源正交，所以方波共 2x2 种组合）。值为线协议
# 名字字符串：DIODE（二极管续流）/ SYNC_RECT（同步整流）/ THREE_PHASE（三相同时斩波）。
SQUARE_PWM_LABELS = {
    "二极管续流": "DIODE",
    "同步整流": "SYNC_RECT",
    "三相同时斩波": "THREE_PHASE",
}
SQUARE_PWM_FROM_CODE = {code: label for label, code in SQUARE_PWM_LABELS.items()}
SQUARE_PWM_DEFAULT = "DIODE"
# 六步方波 = 同步斩波每步 1 个脉冲、满占空比（调制比 m = 1.273）。
SQUARE_SIXSTEP_PULSES_PER_STEP = 1
# 与固件 MODIFIY_SQUARE_MAX_PULSES_PER_STEP 同值：sync_n = 6N 必须落在 uint16 内。
SQUARE_MAX_PULSES_PER_STEP = 10922
RATIO_LABELS = {"固定调制比": "FIXED", "自动调制比": "AUTO"}
RATIO_FROM_CODE = {value: key for key, value in RATIO_LABELS.items()}
WAVEFORMS = [
    "SPWM 正弦参考（三角载波）", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
    "THI_SINE 正弦三次谐波注入", "THI_TRIANGLE 三角三次谐波注入", "DPWM3",
]
WAVEFORM_TO_ID = {name: index for index, name in enumerate(WAVEFORMS)}
WAVEFORM_FROM_ID = {index: name for index, name in enumerate(WAVEFORMS)}
# 线协议波形名（与固件 s_waveform_names 一致），索引与 WAVEFORMS 对齐。
WAVEFORM_WIRE_NAMES = [
    "SPWM", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
    "THI_SIN", "THI_TRI", "DPWM3",
]
WAVEFORM_TO_WIRE = {name: WAVEFORM_WIRE_NAMES[i] for i, name in enumerate(WAVEFORMS)}
WAVEFORM_FROM_WIRE = {wire: name for name, wire in WAVEFORM_TO_WIRE.items()}
# Bank ID 为固件 poly_model.h 枚举中的协议索引；连接固件上报目录前
# 显示中性占位，不在 PC 端写死策略名。列表与字典就地修改，
# 供 strategy_editor 直接引用。
ALT_BANK_AUTO = "自动选择（AUTO）"
# 启动时从本地 poly_model.c/.h 填充，再由 STRATEGY,CATALOG 应答确认。
BANKS: list[str] = []
BANK_TO_ID = {name: index for index, name in enumerate(BANKS)}
BANK_FROM_ID = {index: name for index, name in enumerate(BANKS)}
ALT_BANKS = list(BANKS)
ALT_BANK_TO_ID = dict(BANK_TO_ID)
ALT_BANK_FROM_ID = dict(BANK_FROM_ID)
# 运行时由 STRATEGY,CATALOG 填充。
# 每象限开关角数（0..90 度），取自 poly_model 的 a_num。
SWA_PULSES: dict[int, int] = {}
SWA_MODEL: dict[int, dict] = {}
BANK_NAMES_BY_ID: dict[int, str] = {}

# 计算型开关角策略（CP / EP）与查表策略数量均从当前固件源码解析，
# 不写死查表策略个数。固件 poly_model.h 定义查表枚举，app_switchangle.h
# 定义 CP/EP 计算型枚举；无法解析时保持空目录，由固件 STRATEGY,CATALOG 补齐。
try:
    from poly_model_generator import load_switchangle_layout as _load_switchangle_layout
    _LAYOUT = _load_switchangle_layout()
except Exception:
    _LAYOUT = {"lookup_count": 0, "computed_names": []}
COMPUTED_BANK_BASE = int(_LAYOUT.get("lookup_count", 0) or 0)
COMPUTED_BANK_NAMES = tuple(_LAYOUT.get("computed_names") or ())
BANK_FAMILY_LOOKUP = "查表策略"
BANK_FAMILY_CP = "CP"
BANK_FAMILY_EP = "EP"
BANK_FAMILY_CSV = "开关角表"
BANK_FAMILIES = (BANK_FAMILY_LOOKUP, BANK_FAMILY_CP, BANK_FAMILY_EP, BANK_FAMILY_CSV)

DYNAMIC_BANK_BASE = COMPUTED_BANK_BASE + len(COMPUTED_BANK_NAMES)
CSV_PSEUDO_BASE = DYNAMIC_BANK_BASE + 1000
CSV_BANK_NAMES: list[str] = []
FLASH_TABLE_NAMES: set[str] = set()
CSV_DISPLAY_TO_NAME: dict[str, str] = {}
CSV_NAME_TO_DISPLAY: dict[str, str] = {}
CSV_FLASH_TAG = ""
CSV_PENDING_TAG = " [未写入]"


def computed_bank_name(bank_id: int) -> str | None:
    """计算型策略的显示名；非 CP/EP bank 返回 None。"""
    idx = int(bank_id) - COMPUTED_BANK_BASE
    return COMPUTED_BANK_NAMES[idx] if 0 <= idx < len(COMPUTED_BANK_NAMES) else None


def bank_family(bank_id: int) -> str:
    idx = int(bank_id) - COMPUTED_BANK_BASE
    if idx < 0:
        return BANK_FAMILY_LOOKUP
    if idx >= len(COMPUTED_BANK_NAMES):
        return BANK_FAMILY_CSV
    return BANK_FAMILY_CP if idx < 7 else BANK_FAMILY_EP


_LOCAL_CSV_DISPLAY_CACHE: list[str] | None = None


def _local_csv_display_names() -> list[str]:
    """扫描本地 switchangle 目录，返回未烧录表的显示名（带 [未写入] 标注）。"""
    global _LOCAL_CSV_DISPLAY_CACHE
    if _LOCAL_CSV_DISPLAY_CACHE is not None:
        return _LOCAL_CSV_DISPLAY_CACHE
    try:
        from poly_model_generator import list_csv_banks
        banks = list_csv_banks()
        device_set = set(CSV_BANK_NAMES)
        result = []
        for bank in banks:
            name = bank["name"]
            if name not in device_set:
                result.append(name + CSV_PENDING_TAG)
        _LOCAL_CSV_DISPLAY_CACHE = result
        return result
    except Exception:
        _LOCAL_CSV_DISPLAY_CACHE = []
        return []


def is_pending_display(display) -> bool:
    """显示名是否为尚未烧录到设备的本地开关角表。"""
    text = str(display or "")
    return bool(CSV_PENDING_TAG) and text.endswith(CSV_PENDING_TAG)


def strip_pending_tag(display) -> str:
    """去掉显示名尾部的 [未写入] 标注，返回原始表名。"""
    text = str(display or "")
    if CSV_PENDING_TAG and text.endswith(CSV_PENDING_TAG):
        return text[:-len(CSV_PENDING_TAG)].strip()
    return text.strip()


def bank_names_for_family(family: str) -> list[str]:
    """两级选择：先选族，再选具体型号。"""
    if family == BANK_FAMILY_CP:
        return list(COMPUTED_BANK_NAMES[:7])
    if family == BANK_FAMILY_EP:
        return list(COMPUTED_BANK_NAMES[7:])
    if family == BANK_FAMILY_CSV:
        # 开关角表族＝已登记查表策略（现为空）＋设备动态表。
        builtin = [BANK_FROM_ID[i] for i in sorted(BANK_FROM_ID)
                   if i < COMPUTED_BANK_BASE]
        merged = list(builtin)
        seen = set(builtin)
        for name in CSV_BANK_NAMES:
            display = CSV_NAME_TO_DISPLAY.get(name, name)
            if display not in seen:
                merged.append(display)
                seen.add(display)
        return merged
    return [BANK_FROM_ID[i] for i in sorted(BANK_FROM_ID) if i < COMPUTED_BANK_BASE]


def dynamic_table_names() -> list[str]:
    """设备已烧录的动态开关角表显示名（开关角调制「具体策略」候选）。"""
    names = []
    for name in CSV_BANK_NAMES:
        display = CSV_NAME_TO_DISPLAY.get(name, name)
        if display not in names:
            names.append(display)
    return names


def cp_family_names() -> list[str]:
    """中间60°调制（CP 计算型族）候选名单。"""
    return list(COMPUTED_BANK_NAMES[:7])


def ep_family_names() -> list[str]:
    """折角调制（EP 计算型族）候选名单。"""
    return list(COMPUTED_BANK_NAMES[7:])


def is_cp_bank_id(bank_id: int) -> bool:
    idx = int(bank_id) - COMPUTED_BANK_BASE
    return 0 <= idx < 7


def is_ep_bank_id(bank_id: int) -> bool:
    idx = int(bank_id) - COMPUTED_BANK_BASE
    return 7 <= idx < len(COMPUTED_BANK_NAMES)


def is_ep_bank_name(name: str) -> bool:
    """按名称判断是否 EP 计算型策略（目录未回读时 ALT_BANK_TO_ID 为空也能用）。"""
    text = str(name or "").strip().upper()
    return text in {n.upper() for n in COMPUTED_BANK_NAMES[7:]}


def set_dynamic_bank_base(base: int) -> None:
    """按固件目录实际长度设置动态表起始 ID（不假设固定查表数量）。"""
    global COMPUTED_BANK_BASE, DYNAMIC_BANK_BASE
    base = int(base)
    COMPUTED_BANK_BASE = max(0, base - len(COMPUTED_BANK_NAMES))
    DYNAMIC_BANK_BASE = base


def is_csv_pseudo_id(bank_id: int) -> bool:
    return int(bank_id) >= CSV_PSEUDO_BASE


def csv_name_from_pseudo_id(bank_id: int) -> str | None:
    idx = int(bank_id) - CSV_PSEUDO_BASE
    return CSV_BANK_NAMES[idx] if 0 <= idx < len(CSV_BANK_NAMES) else None


def set_flash_table_catalog(flash_names) -> None:
    """按设备 Flash 中实际存在的开关角表刷新动态表目录。

    本函数只登记设备端（STRATEGY,DYNAMIC）上报的表并推导动态表 ID；
    「开关角表」下拉的完整可选列表由 bank_names_for_family 给出——它是
    设备动态表与本地 CSV 目录的合并结果。
    """
    global _LOCAL_CSV_DISPLAY_CACHE
    _LOCAL_CSV_DISPLAY_CACHE = None  # 设备表变化时清除本地 CSV 缓存
    names = [str(name).strip() for name in flash_names or [] if str(name).strip()]
    for display in list(CSV_DISPLAY_TO_NAME):
        ALT_BANK_TO_ID.pop(display, None)
    for bank_id in list(ALT_BANK_FROM_ID):
        if bank_id >= DYNAMIC_BANK_BASE:
            ALT_BANK_FROM_ID.pop(bank_id, None)
    CSV_BANK_NAMES[:] = names
    FLASH_TABLE_NAMES.clear()
    FLASH_TABLE_NAMES.update(names)
    CSV_DISPLAY_TO_NAME.clear()
    CSV_NAME_TO_DISPLAY.clear()
    for idx, name in enumerate(names):
        display = name + CSV_FLASH_TAG
        CSV_DISPLAY_TO_NAME[display] = name
        CSV_NAME_TO_DISPLAY[name] = display
        bank_id = DYNAMIC_BANK_BASE + idx
        ALT_BANK_TO_ID[display] = bank_id
        ALT_BANK_FROM_ID[bank_id] = display


def set_csv_bank_catalog(csv_names, flash_names) -> None:
    """以设备目录为准设置 Flash 表目录。"""
    set_flash_table_catalog(flash_names if flash_names is not None else csv_names)


# DTC 磁链轨迹：对外开放六边形/十八边形/圆形，内核保留 12c+6 通用构造
DTC_EDGES_AUTO = 0
DTC_EDGES_CIRCLE = 1          # 圆形轨迹的线协议边数编码（不属于 12c+6 族）
DTC_EDGES_CHOICES = (6, 18, DTC_EDGES_CIRCLE)
DTC_FIRMWARE_MAX_EDGES = 66   # 固件内部构造上限，不对外开放

# 上位机字段值：数字为边数，"圆"/"CIRCLE" 为圆形轨迹。
DTC_EDGE_TEXT_CIRCLE = "圆"


def dtc_edges_valid(edges: int) -> bool:
    return edges == DTC_EDGES_CIRCLE or edges == 6 or \
        (edges > 6 and (edges - 6) % 12 == 0)


def dtc_shape_encode(edges, ratio_limit_1f: bool) -> int:
    """DTCGEONORM 第 4 字段：shape = edges*2 + (1/f 开关 ? 1 : 0)。"""
    text = str(edges).strip().upper()
    if text in ("圆", "圆形", "CIRCLE"):
        e = DTC_EDGES_CIRCLE
    else:
        e = 0 if text in ("", "AUTO", "0") else int(text)
    if e and not dtc_edges_valid(e):
        raise ValueError("DTC 轨迹无效")
    return e * 2 + (1 if ratio_limit_1f else 0)


def dtc_shape_decode(shape: int) -> tuple[int, bool]:
    """返回 (edges, ratio_limit_1f)；edges=0 为线协议保留字段，不作自适应选择。"""
    s = int(shape)
    return s >> 1, bool(s & 1)


def dtc_edges_text(edges: int) -> str:
    """线协议边数编码 → 上位机字段文本。"""
    return DTC_EDGE_TEXT_CIRCLE if edges == DTC_EDGES_CIRCLE else str(edges)


def swa_angles_per_quadrant(bank_id: int) -> int:
    """Switching angles in the first quadrant, as reported by the model."""
    try:
        return int(SWA_MODEL[int(bank_id)].get("a_num", SWA_PULSES.get(int(bank_id), 0)))
    except (KeyError, TypeError, ValueError):
        return int(SWA_PULSES.get(int(bank_id), 0) or 0)


def swa_edges_per_cycle(bank_id: int) -> int:
    """Switching edges per electrical cycle per phase: four quadrants."""
    return 4 * swa_angles_per_quadrant(bank_id)


def swa_equivalent_switching_hz(fundamental_hz: float, bank_id: int) -> float:
    """Device switching rate: one switching period is an on plus an off edge."""
    return float(fundamental_hz) * float(swa_edges_per_cycle(bank_id)) * 0.5


def apply_poly_model_banks(banks) -> int:
    """Replace the SWAngle catalog using the generated poly_model.c/.h metadata.

    The generated header enum defines IDs and the generated C bank table defines
    names/model dimensions.  This function intentionally does not infer model
    identities from hard-coded counts or symbol-name patterns.
    """
    normalized = []
    seen_ids = set()
    seen_names = set()
    for bank in banks or []:
        try:
            bank_id = int(bank["id"])
            name = str(bank["name"]).strip()
            a_num = int(bank["a_num"])
            seg_num = int(bank.get("seg_num", 0) or 0)
            m_min = float(bank.get("m_min", 0.0) or 0.0)
            m_max = float(bank.get("m_max", 0.0) or 0.0)
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
        if bank_id < 0 or not name or bank_id in seen_ids or name in seen_names:
            continue
        if a_num < 0 or seg_num < 0:
            continue
        seen_ids.add(bank_id)
        seen_names.add(name)
        normalized.append((bank_id, name, a_num, seg_num, m_min, m_max))
    # CP/EP 由固件运行时计算，不出现在生成的 poly_model.c；
    # 查表 bank 数量从当前模型目录取得，计算型紧接其后。
    global COMPUTED_BANK_BASE, DYNAMIC_BANK_BASE
    lookup_count = len(normalized)
    COMPUTED_BANK_BASE = lookup_count
    DYNAMIC_BANK_BASE = lookup_count + len(COMPUTED_BANK_NAMES)
    normalized.extend(
        (lookup_count + i, name, 0, 0, 0.0, 1.0)
        for i, name in enumerate(COMPUTED_BANK_NAMES)
    )
    normalized.sort(key=lambda item: item[0])
    if not normalized:
        return 0
    ids = [item[0] for item in normalized]
    if ids != list(range(len(ids))):
        return 0

    BANKS[:] = [item[1] for item in normalized]
    BANK_TO_ID.clear()
    BANK_FROM_ID.clear()
    ALT_BANKS[:] = BANKS
    ALT_BANK_TO_ID.clear()
    ALT_BANK_FROM_ID.clear()
    SWA_PULSES.clear()
    SWA_MODEL.clear()
    BANK_NAMES_BY_ID.clear()
    for bank_id, name, a_num, seg_num, m_min, m_max in normalized:
        BANK_TO_ID[name] = bank_id
        BANK_FROM_ID[bank_id] = name
        ALT_BANK_TO_ID[name] = bank_id
        ALT_BANK_FROM_ID[bank_id] = name
        BANK_NAMES_BY_ID[bank_id] = name
        SWA_PULSES[bank_id] = a_num
        SWA_MODEL[bank_id] = {
            "name": name,
            "a_num": a_num,
            "seg_num": seg_num,
            "m_min": m_min,
            "m_max": m_max,
        }
    return len(normalized)


def set_firmware_bank_catalog(entries) -> None:
    """Replace bank labels/IDs with the live firmware catalog.

    New firmware reports the strategy dimensions together with each name.  For
    older firmware, retain matching metadata parsed locally from poly_model.c;
    never guess an angle count from the generated symbol's spelling.
    """
    normalized = []
    seen_ids = set()
    seen_names = set()
    local_models = {int(key): dict(value) for key, value in SWA_MODEL.items()}
    for entry in entries:
        bank_id = int(entry[0])
        symbol_name = str(entry[1]).strip()
        if len(entry) >= 4:
            try:
                reported_a_num = int(entry[2])
                reported_seg_num = int(entry[3])
                model = {}
                if reported_a_num > 0:
                    model["a_num"] = reported_a_num
                if reported_seg_num > 0:
                    model["seg_num"] = reported_seg_num
            except (TypeError, ValueError):
                model = None
        else:
            model = None
        if not 0 <= bank_id <= 65534 or not symbol_name or "," in symbol_name:
            raise ValueError("固件开关角策略目录字段无效")
        if bank_id in seen_ids or symbol_name in seen_names:
            raise ValueError("固件开关角策略目录存在重复 ID 或名称")
        seen_ids.add(bank_id)
        seen_names.add(symbol_name)
        normalized.append((bank_id, symbol_name, model))
    normalized.sort(key=lambda item: item[0])
    if not normalized:
        raise ValueError("固件没有报告任何开关角策略")
    if [item[0] for item in normalized] != list(range(len(normalized))):
        raise ValueError("固件开关角策略 ID 不连续，与 poly_model.h 枚举不一致")

    # 固件可能只上报查表 bank；无论如何都保留 CP/EP 可选，
    # 计算型策略无需查表模型。
    known_ids = {item[0] for item in normalized}
    known_names = {item[1] for item in normalized}
    for i, name in enumerate(COMPUTED_BANK_NAMES):
        bid = COMPUTED_BANK_BASE + i
        if bid not in known_ids and name not in known_names:
            normalized.append((bid, name, {}))
    normalized.sort(key=lambda item: item[0])

    BANKS[:] = [name for _bank_id, name, _model in normalized]
    BANK_TO_ID.clear()
    BANK_FROM_ID.clear()
    BANK_NAMES_BY_ID.clear()
    ALT_BANKS[:] = BANKS
    ALT_BANK_TO_ID.clear()
    ALT_BANK_FROM_ID.clear()
    SWA_PULSES.clear()
    SWA_MODEL.clear()
    for bank_id, name, firmware_model in normalized:
        BANK_TO_ID[name] = bank_id
        BANK_FROM_ID[bank_id] = name
        BANK_NAMES_BY_ID[bank_id] = name
        ALT_BANK_TO_ID[name] = bank_id
        ALT_BANK_FROM_ID[bank_id] = name
        model = dict(local_models.get(bank_id, {}))
        if firmware_model is not None:
            model.update(firmware_model)
        model["name"] = name
        # 本地解析的 a_num/seg_num 为基准，固件值优先；两者均无时上报 0。
        a_num = int(model.get("a_num", 0) or 0)
        seg_num = int(model.get("seg_num", 0) or 0)
        if a_num > 0:
            SWA_PULSES[bank_id] = a_num
        model["a_num"] = a_num
        model["seg_num"] = seg_num
        SWA_MODEL[bank_id] = model


def encode_parameter_segment_command(segment_line: str, group: str) -> str:
    """Wrap one editor segment in the canonical PARAM,SEG,A|D frame."""
    if group not in ("A", "D"):
        raise ValueError("参数组必须为 A（加速）或 D（减速）")
    fields = segment_line.strip().split(",")
    expected_tag = "ASEG" if group == "A" else "DSEG"
    if len(fields) < 5 or fields[0] != expected_tag:
        raise ValueError(f"频段行标签与参数组不一致：{segment_line}")
    fields[0] = "PARAM"
    fields.insert(1, "SEG")
    fields.insert(2, group)
    return ",".join(fields)


def scaled(text: str, multiplier: int, field_name: str) -> int:
    try:
        value = float(text.strip())
    except (ValueError, AttributeError):
        raise ValueError(f"{field_name}必须是数字")
    if not (value == value and abs(value) != float("inf")):
        raise ValueError(f"{field_name}必须是有限数值")
    return int(round(value * multiplier))


def unscale(value: str, multiplier: int) -> str:
    return f"{int(value) / multiplier:.6f}".rstrip("0").rstrip(".") or "0"


def carrier_frequency_for_strategy(mode: str, fundamental_hz: float,
                                   async_carrier_hz: float = 0.0,
                                   sync_ratio: float = 1.0,
                                   swa_bank_id: int = 0,
                                   square_chop: str = "SYNC",
                                   square_pulses_per_step: float = 0.0) -> float:
    """Single source of truth for carrier-Hz reconstruction and strategy plots."""
    fundamental_hz = max(0.0, float(fundamental_hz))
    if mode == "SYNC":
        return fundamental_hz * max(0.0, float(sync_ratio))
    if mode == "SWAngle":
        bank = int(round(swa_bank_id))
        # 由模型自身 a_num 推导：每周期四个象限、每开关周期两个开关沿。
        edges = swa_edges_per_cycle(bank)
        if edges <= 0:
            return fundamental_hz * float(SWA_PULSES.get(bank, 1))
        return fundamental_hz * float(edges) * 0.5
    if mode == "SQUARE":
        # 方波的"载波"就是斩波频率：同步斩波每步 N 个脉冲，每电周期 6N 次；
        # ASYNC 直接就是载波字段本身（恒定或随基波变化）。
        if square_chop == "ASYNC":
            return max(0.0, float(async_carrier_hz))
        pulses = float(square_pulses_per_step) if square_pulses_per_step else float(SQUARE_SIXSTEP_PULSES_PER_STEP)
        return fundamental_hz * 6.0 * max(0.0, pulses)
    return max(0.0, float(async_carrier_hz))


def bank_id_for_wire_name(name: str) -> int:
    """把线协议 bank 名解析为数字 ID（本地目录查找，未知返回 65535）。"""
    text = str(name or "").strip()
    bank_id = ALT_BANK_TO_ID.get(text)
    if bank_id is not None:
        return bank_id
    for idx, comp_name in enumerate(COMPUTED_BANK_NAMES):
        if comp_name.upper() == text.upper():
            return COMPUTED_BANK_BASE + idx
    return 65535


def bank_wire_name_for_display(display) -> str:
    """把「具体策略」下拉显示名转换为线协议 bank 名。

    设备动态表与计算型的显示名即固件策略名；本地 CSV 表按
    CSV_DISPLAY_TO_NAME 映射回原始表名。AUTO 返回 AUTO。
    """
    if is_pending_display(display):
        raise ValueError(
            f"开关角表 {strip_pending_tag(display)} 尚未烧录到设备，"
            f"请先在「固件与开关角表」面板完成烧录后再使用")
    text = str(display or "").strip()
    if not text or text.startswith(ALT_BANK_AUTO):
        return "AUTO"
    name = CSV_DISPLAY_TO_NAME.get(text)
    if name:
        return name
    for comp_name in COMPUTED_BANK_NAMES:
        if comp_name.upper() == text.upper():
            return comp_name
    return text


def carrier_frequency_from_parameter(fundamental_hz: float, mode_id: int, carrier_field) -> float:
    """Decode the compact carrier descriptor sent by firmware into Hz。

    SWAngle 模式的 carrier_field 为 bank 策略名，其余模式为载波参数（Hz）。
    """
    if mode_id == 1:
        try:
            sync_ratio = float(carrier_field)
        except (TypeError, ValueError):
            return 0.0
        return carrier_frequency_for_strategy("SYNC", fundamental_hz, sync_ratio=sync_ratio)
    if mode_id == 2:
        bank = bank_id_for_wire_name(carrier_field)
        if bank == 65535:
            return 0.0
        return carrier_frequency_for_strategy("SWAngle", fundamental_hz, swa_bank_id=bank)
    if mode_id == 3:
        # 方波上报的是实际斩波频率（Hz）。
        try:
            return max(0.0, float(carrier_field))
        except (TypeError, ValueError):
            return 0.0
    if mode_id == 5:
        return 0.0  # DTC 直接切换电压矢量，无载波。
    try:
        async_hz = float(carrier_field)
    except (TypeError, ValueError):
        return 0.0
    return carrier_frequency_for_strategy("ASYNC", fundamental_hz, async_carrier_hz=async_hz)



VOFA_INTERVAL_MIN_MS = 1
VOFA_INTERVAL_MAX_MS = 1000
VOFA_INTERVAL_DEFAULT_MS = 10

MODE_NAMES = {"ASYNC": "异步", "SYNC": "同步", "SWAngle": "开关角", "MID60": "中间60°",
              "FOLD": "折角", "SQUARE": "方波", "DTC": "磁链滞环", "CASCADE": "级联"}
MODE_COLORS = {"ASYNC": "#1769aa", "SYNC": "#16835b", "SWAngle": "#b06b00", "MID60": "#c2185b",
               "FOLD": "#00838f", "SQUARE": "#7b4bb7", "DTC": "#b42318", "CASCADE": "#5c6bc0"}


def ntc_temperature_c(adc_value: float, config: dict | None = None) -> float:
    """按固件下发的 NTC 参数把 ADC 码换算为摄氏度。

    config 缺省时使用 5 k 上拉 + 47 k@25C + B=4130 的原有模型，向后兼容。
    topology=0 表示 NTC 接地下拉（上拉电阻接 VREF），1 表示 NTC 接 VREF
    且下拉电阻接地。端点码值超出对数定义域，返回 NaN 供界面提示超量程。
    """
    cfg = config or {}
    full_scale = float(cfg.get("adc_full_scale", 4095) or 4095)
    pull = float(cfg.get("ntc_pull_ohms", 5000) or 5000)
    nominal = float(cfg.get("ntc_nominal_ohms", 47000) or 47000)
    beta = float(cfg.get("ntc_beta", 4130) or 4130)
    ref_c = float(cfg.get("ntc_ref_c_x100", 2500)) / 100.0
    topology = int(cfg.get("ntc_topology", 0) or 0)
    if cfg.get("ntc_enabled", 1) in (0, False):
        return float("nan")
    n = int(round(float(adc_value)))
    if n <= 0 or n >= int(full_scale) or beta <= 0.0 or nominal <= 0.0 or pull <= 0.0:
        return float("nan")
    if topology == 1:
        r_ntc = pull * (full_scale - n) / n
    else:
        r_ntc = pull * n / (full_scale - n)
    resistance_ratio = r_ntc / nominal
    if resistance_ratio <= 0.0:
        return float("nan")
    inverse_kelvin = (1.0 / (ref_c + 273.15)) + (1.0 / beta) * math.log(resistance_ratio)
    if inverse_kelvin <= 0.0:
        return float("nan")
    return (1.0 / inverse_kelvin) - 273.15


def format_temperature(temp_c: float) -> str:
    """Return a readable temperature or an out-of-range sensor indication."""
    if not math.isfinite(float(temp_c)):
        return "无效（NTC ADC 越界）"
    return f"{float(temp_c):.2f} °C"
