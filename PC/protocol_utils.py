#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Protocol constants, telemetry conversions, and waveform frame helpers."""
from __future__ import annotations

import math

BAUD_DEFAULT = "115200"
# Rates both the firmware (36 MHz APB1 USART2) and common USB-UART bridges
# (CH340 / CP210x / FT232) accept. This list is authoritative: the host may
# only ever request one of these, never an arbitrary number, so the MCU's
# whitelist and the PC combo box can never disagree.
# Standard UART rate ladder (integer divisions of 1.8432 MHz), which is also
# what every mainstream USB-UART bridge accepts:
#   9600 / 19200 / 38400 / 57600 / 115200 / 230400 / 460800 / 921600
# 921600 is the ladder ceiling and the only top speed supported by ALL common
# bridges (classic CP2102 tops out there; CH340/FT232 allow more). 1 Mbps and
# 2 Mbps divide exactly on this MCU but are not standard rates and are dropped:
# CP2102 cannot do 1 Mbps, and 2 Mbps leaves only a 5 us RXNE interrupt period.
# Keep this list byte-identical to s_supported_baud[] in Core/Src/usart2_io.c.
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
    # Firmware reports actual time as integer nanoseconds. Subtract half a
    # nanosecond before ceiling so reading 667 ns for DTG=48 and applying it
    # again remains DTG=48 instead of drifting upward to 49.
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
# Sized against the firmware SRAM budget (STM32F103C8T6: 20 KiB). Each segment
# costs SRAM three times over (acceleration set + deceleration set + UART
# staging buffer), so these must stay equal to MODIFIY_PARAMETER_CAPACITY /
# MODIFIY_CASCADE_TIER_CAPACITY in Core/Inc/modifiy.h.
MAX_DEVICE_SEGMENTS = 16
MAX_DEVICE_CASCADE_TIERS = 8
DEFAULT_SEGMENT_COUNT = 8

# Frequency ceilings, kept in sync with the firmware MODIFIY_* macros.
# Wire units are 0.1 Hz for every frequency field and microseconds for the
# random-carrier interval.
FUNDAMENTAL_MAX_HZ = 20_000.0
CARRIER_MAX_HZ = 100_000.0
RANDOM_AMPLITUDE_MAX_HZ = 19_999.9
RANDOM_INTERVAL_MIN_MS = 0.05
RANDOM_INTERVAL_MAX_MS = 65_535.0
FREQ_MAX_X10 = int(round(FUNDAMENTAL_MAX_HZ * FREQ_SCALE))
CARRIER_MAX_X10 = int(round(CARRIER_MAX_HZ * FREQ_SCALE))
RANDOM_AMPLITUDE_MAX_X10 = int(round(RANDOM_AMPLITUDE_MAX_HZ * FREQ_SCALE))
INTERVAL_SCALE = 1_000  # milliseconds on screen -> microseconds on the wire
RANDOM_INTERVAL_MIN_US = int(round(RANDOM_INTERVAL_MIN_MS * INTERVAL_SCALE))
RANDOM_INTERVAL_MAX_US = int(round(RANDOM_INTERVAL_MAX_MS * INTERVAL_SCALE))
PROTOCOL_HELLO = "HELLO,VESC_VVVF,READY"

# --- VESC standard wire format --------------------------------------------
# One format only: control/config text travels in COMM_TERMINAL_CMD (20) frames
# and the board answers with COMM_PRINT (21) frames. Waveform batches travel in
# COMM_CUSTOM_APP_DATA (36) frames. No raw ASCII or single-byte dialect remains.
VESC_START_SHORT = 0x02
VESC_START_MEDIUM = 0x03
VESC_END = 0x03
VESC_COMM_FW_VERSION = 0
VESC_COMM_TERMINAL_CMD = 20
VESC_COMM_PRINT = 21
VESC_COMM_CUSTOM_APP_DATA = 36
COMPACT_OK = "OK"
COMPACT_ERR = "ERR"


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
    """Byte-wise VESC frame decoder; tolerates split and coalesced reads."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._state = 0          # 0 idle, 1 length, 2 payload, 3 crc
        self._length = 0
        self._header_bytes = 0
        self._pos = 0
        self._payload = bytearray()
        self._crc_high = 0
        self._crc_low = 0

    def feed(self, data: bytes | bytearray) -> list[bytes]:
        frames: list[bytes] = []
        for byte in data:
            retried = False
            while True:
                if self._state == 0:
                    if byte == VESC_START_SHORT:
                        self._state = 1
                        self._header_bytes = 1
                        self._length = 0
                        self._pos = 0
                        break
                    if byte == VESC_START_MEDIUM:
                        self._state = 1
                        self._header_bytes = 2
                        self._length = 0
                        self._pos = 0
                        break
                    break
                if self._state == 1:
                    self._length = (self._length << 8) | byte
                    self._pos += 1
                    if self._pos >= self._header_bytes:
                        if self._length == 0 or self._length > 4096:
                            self.reset()
                            retried = True
                            continue
                        self._payload = bytearray()
                        self._pos = 0
                        self._state = 2
                    break
                if self._state == 2:
                    self._payload.append(byte)
                    if len(self._payload) >= self._length:
                        self._state = 3
                    break
                # state 3: CRC high, CRC low, end byte
                if self._pos == 0:
                    self._crc_high = byte
                    self._pos = 1
                    break
                if self._pos == 1:
                    self._crc_low = byte
                    self._pos = 2
                    break
                crc_rx = (self._crc_high << 8) | self._crc_low
                if byte == VESC_END and crc_rx == vesc_crc16(self._payload):
                    frames.append(bytes(self._payload))
                self.reset()
                break
            if retried:
                # Re-process the offending byte as a possible new frame start.
                if byte in (VESC_START_SHORT, VESC_START_MEDIUM):
                    self._state = 1
                    self._header_bytes = 1 if byte == VESC_START_SHORT else 2
                    self._length = 0
                    self._pos = 0
        return frames


def compact_command(canonical: str) -> str:
    """Canonical CSV text for one command."""
    return canonical.strip("\r\n")


def expand_compact_reply(canonical: str, wire: str) -> str:
    """VESC replies are already canonical and pass through unchanged."""
    return wire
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
        # v2: each PWM sample carries all three TRUE phase duties (U/V/W from
        # TIM1 CCR1/CCR2/CCR3) plus the little-endian period word. No phase is
        # inferred on the host.
        payload_length = count * 5
    elif frame_type == WAVE_STREAM_TYPE_EVENT and 1 <= count <= 64:
        payload_length = count * 2
    elif frame_type == WAVE_STREAM_TYPE_DTC_COMPACT and 1 <= count <= 64:
        # DTC compact records: one byte normally; code 31 in the 5-bit delta
        # field escapes to a following uint16 delta (all time units are 8 us).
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
        # Binary current records: 8 bytes each = Iu/Iv/Iw (int16 LE, mA) plus
        # the DC-bus voltage (uint16 LE, 0.1 V units). All engineering-unit
        # conversion happened on the MCU via its existing ADC helpers; the host
        # only rescales mA->A and 0.1 V->V, with no sensor constants involved.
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
        # First acquisition: no complete marker yet, anchor to the newest one so
        # the sweep can start filling towards the right.
        for marker in reversed(markers):
            trigger_time = float(marker[0])
            if floor_s <= trigger_time <= now_s + eps:
                return marker
    return None


MODE_LABELS = {
    "异步调制": "ASYNC", "同步调制": "SYNC", "开关角调制": "CHM",
    "方波调制": "SQUARE", "级联": "CASCADE", "磁链滞环（DTC）": "DTC",
}
MODE_FROM_CODE = {value: key for key, value in MODE_LABELS.items()}
BASE_MODE_LABELS = {key: value for key, value in MODE_LABELS.items() if value != "CASCADE"}
CASCADE_CHILD_MODE_LABELS = {key: value for key, value in MODE_LABELS.items() if value not in ("CASCADE", "DTC")}
CARRIER_LABELS = {"固定载波（FIXED）": "FIXED", "自动载波（AUTO）": "AUTO"}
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
#           6N*f；N = 1 且 m = 1.273 就是原来的六步方波，报文为 SYNC,1。
#   ASYNC - 独立斩波频率：取自载波字段，恒定（FIXED）或随基波按斜率变化
#           （AUTO），并可叠加随机偏移。
SQUARE_CHOP_LABELS = {
    "同步倍频载波": "SYNC",
    "独立斩波频率": "ASYNC",
}
SQUARE_CHOP_FROM_CODE = {value: key for key, value in SQUARE_CHOP_LABELS.items()}
# 开关二：续流方式（与载波来源正交，所以方波共 2x2 种组合）。取值与 VESC
# 的 pwm_mode 一致，报文里是紧跟模式名的一个纯数字字段。
#   0 - 非同步续流：回流桥臂低边常通，关断期电流走输出桥臂低边体二极管。
#   1 - 同步整流  ：回流桥臂低边同步斩波，关断期两个低边 MOSFET 同时续流。
SQUARE_PWM_LABELS = {
    "二极管续流（120°，回流常通）": 0,
    "同步整流（120°，回流斩波）": 1,
    "三相同时斩波（180°）": 2,
}
SQUARE_PWM_FROM_CODE = {code: label for label, code in SQUARE_PWM_LABELS.items()}
SQUARE_PWM_DEFAULT = 0
# 原来的六步方波 = 同步斩波每步 1 个脉冲、满占空比（调制比 m = 1.273）。
SQUARE_SIXSTEP_PULSES_PER_STEP = 1
# 与固件 MODIFIY_SQUARE_MAX_PULSES_PER_STEP 同值：sync_n = 6N 必须落在 uint16 内。
SQUARE_MAX_PULSES_PER_STEP = 10922
RATIO_LABELS = {"固定调制比（FIXED）": "FIXED", "自动调制比（AUTO）": "AUTO"}
RATIO_FROM_CODE = {value: key for key, value in RATIO_LABELS.items()}
WAVEFORMS = [
    "SPWM 正弦参考（三角载波）", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
    "THI_SINE 正弦三次谐波注入", "THI_TRIANGLE 三角三次谐波注入", "DPWM3",
]
WAVEFORM_TO_ID = {name: index for index, name in enumerate(WAVEFORMS)}
WAVEFORM_FROM_ID = {index: name for index, name in enumerate(WAVEFORMS)}
# Bank IDs are protocol indices from the firmware's poly_model.h enum. Until a
# connected firmware reports its catalog, show neutral placeholders instead of
# embedding strategy names in the PC application. Lists/dicts are mutated in place
# because strategy_editor imports these objects directly.
ALT_BANK_AUTO = "自动选择（AUTO）"
# Populated from the local poly_model.c/.h at startup, then confirmed by the
# live STRATEGY,CATALOG response.  Do not mirror generated strategy names here.
BANKS: list[str] = []
BANK_TO_ID = {name: index for index, name in enumerate(BANKS)}
BANK_FROM_ID = {index: name for index, name in enumerate(BANKS)}
ALT_BANKS = list(BANKS)
ALT_BANK_TO_ID = dict(BANK_TO_ID)
ALT_BANK_FROM_ID = dict(BANK_FROM_ID)
# Populated at runtime from STRATEGY,CATALOG returned by the MCU.
#: Switching angles per quadrant (0..90 deg), straight from poly_model's a_num.
CHM_PULSES: dict[int, int] = {}
CHM_MODEL: dict[int, dict] = {}
BANK_NAMES_BY_ID: dict[int, str] = {}

# ===== 计算型开关角策略（CP / EP） =====
# 固件 poly_model.h: 前 4 个 bank 是查表策略，之后连续 11 个 bank 由解析式
# 实时计算开关角，没有查表模型（STRATEGY,CATALOG 里 a_num/seg_num 上报为 0）。
COMPUTED_BANK_BASE = 4
COMPUTED_BANK_NAMES = (
    "CP15", "CP13", "CP11", "CP9", "CP7", "CP5", "CP3",
    "EP9", "EP7", "EP5", "EP3",
)
BANK_FAMILY_LOOKUP = "查表策略"
BANK_FAMILY_CP = "CP"
BANK_FAMILY_EP = "EP"
BANK_FAMILIES = (BANK_FAMILY_LOOKUP, BANK_FAMILY_CP, BANK_FAMILY_EP)


def computed_bank_name(bank_id: int) -> str | None:
    """计算型策略的显示名；非 CP/EP bank 返回 None。"""
    idx = int(bank_id) - COMPUTED_BANK_BASE
    return COMPUTED_BANK_NAMES[idx] if 0 <= idx < len(COMPUTED_BANK_NAMES) else None


def bank_family(bank_id: int) -> str:
    idx = int(bank_id) - COMPUTED_BANK_BASE
    if idx < 0:
        return BANK_FAMILY_LOOKUP
    return BANK_FAMILY_CP if idx < 7 else BANK_FAMILY_EP


def bank_names_for_family(family: str) -> list[str]:
    """两级选择：先选族，再选具体型号。"""
    if family == BANK_FAMILY_CP:
        return list(COMPUTED_BANK_NAMES[:7])
    if family == BANK_FAMILY_EP:
        return list(COMPUTED_BANK_NAMES[7:])
    return [BANK_FROM_ID[i] for i in sorted(BANK_FROM_ID) if i < COMPUTED_BANK_BASE]


# ===== DTC 磁链轨迹：对外开放六边形/十八边形/圆形，内核保留 12c+6 通用构造 =====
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


def chm_angles_per_quadrant(bank_id: int) -> int:
    """Switching angles in the first quadrant, as reported by the model."""
    try:
        return int(CHM_MODEL[int(bank_id)].get("a_num", CHM_PULSES.get(int(bank_id), 0)))
    except (KeyError, TypeError, ValueError):
        return int(CHM_PULSES.get(int(bank_id), 0) or 0)


def chm_edges_per_cycle(bank_id: int) -> int:
    """Switching edges per electrical cycle per phase: four quadrants."""
    return 4 * chm_angles_per_quadrant(bank_id)


def chm_equivalent_switching_hz(fundamental_hz: float, bank_id: int) -> float:
    """Device switching rate: one switching period is an on plus an off edge."""
    return float(fundamental_hz) * float(chm_edges_per_cycle(bank_id)) * 0.5


def apply_poly_model_banks(banks) -> int:
    """Replace the CHM catalog using the generated poly_model.c/.h metadata.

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
    # CP/EP are computed at runtime by the firmware (no local CSV model), so
    # they never appear in the generated poly_model.c. Append them with a zero
    # angle count: they stay selectable in the editor without being injected
    # into the auto-generated default CHM segments.
    normalized.extend(
        (COMPUTED_BANK_BASE + i, name, 0, 0, 0.0, 1.0)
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
    CHM_PULSES.clear()
    CHM_MODEL.clear()
    BANK_NAMES_BY_ID.clear()
    for bank_id, name, a_num, seg_num, m_min, m_max in normalized:
        BANK_TO_ID[name] = bank_id
        BANK_FROM_ID[bank_id] = name
        ALT_BANK_TO_ID[name] = bank_id
        ALT_BANK_FROM_ID[bank_id] = name
        BANK_NAMES_BY_ID[bank_id] = name
        CHM_PULSES[bank_id] = a_num
        CHM_MODEL[bank_id] = {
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
    local_models = {int(key): dict(value) for key, value in CHM_MODEL.items()}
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

    # Older firmware reports only the four lookup banks. Keep CP/EP selectable
    # in the editor either way; the computed strategies need no lookup model.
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
    CHM_PULSES.clear()
    CHM_MODEL.clear()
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
        # Locally parsed a_num/seg_num are the baseline; firmware values, when
        # present, take precedence. Report zero if neither source provides them.
        a_num = int(model.get("a_num", 0) or 0)
        seg_num = int(model.get("seg_num", 0) or 0)
        if a_num > 0:
            CHM_PULSES[bank_id] = a_num
        model["a_num"] = a_num
        model["seg_num"] = seg_num
        CHM_MODEL[bank_id] = model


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
                                   chm_bank_id: int = 0,
                                   square_chop: str = "SYNC",
                                   square_pulses_per_step: float = 0.0) -> float:
    """Single source of truth for carrier-Hz reconstruction and strategy plots."""
    fundamental_hz = max(0.0, float(fundamental_hz))
    if mode == "SYNC":
        return fundamental_hz * max(0.0, float(sync_ratio))
    if mode == "CHM":
        bank = int(round(chm_bank_id))
        # Derived from the model's own a_num: four quadrants per cycle and two
        # switching edges per switching period. No hard-coded pulse table.
        edges = chm_edges_per_cycle(bank)
        if edges <= 0:
            return fundamental_hz * float(CHM_PULSES.get(bank, 1))
        return fundamental_hz * float(edges) * 0.5
    if mode == "SQUARE":
        # 方波的"载波"就是斩波频率：同步斩波每步 N 个脉冲，每电周期 6N 次；
        # ASYNC 直接就是载波字段本身（恒定或随基波变化）。
        if square_chop == "ASYNC":
            return max(0.0, float(async_carrier_hz))
        pulses = float(square_pulses_per_step) if square_pulses_per_step else float(SQUARE_SIXSTEP_PULSES_PER_STEP)
        return fundamental_hz * 6.0 * max(0.0, pulses)
    return max(0.0, float(async_carrier_hz))


def carrier_frequency_from_parameter(fundamental_hz: float, mode_id: int, carrier_parameter: float) -> float:
    """Decode the compact carrier descriptor sent by firmware into Hz."""
    if mode_id == 1:
        return carrier_frequency_for_strategy("SYNC", fundamental_hz, sync_ratio=carrier_parameter)
    if mode_id == 2:
        return carrier_frequency_for_strategy("CHM", fundamental_hz, chm_bank_id=int(round(carrier_parameter)))
    if mode_id == 3:
        # 方波上报的是实际斩波频率（Hz），不再是一个占位常数。
        return max(0.0, float(carrier_parameter))
    if mode_id == 5:
        return 0.0  # DTC directly switches voltage vectors; there is no carrier.
    return carrier_frequency_for_strategy("ASYNC", fundamental_hz, async_carrier_hz=carrier_parameter)



VOFA_INTERVAL_MIN_MS = 1
VOFA_INTERVAL_MAX_MS = 1000
VOFA_INTERVAL_DEFAULT_MS = 10

MODE_NAMES = {"ASYNC": "异步", "SYNC": "同步", "CHM": "开关角", "SQUARE": "方波", "DTC": "磁链滞环"}
MODE_COLORS = {"ASYNC": "#1769aa", "SYNC": "#16835b", "CHM": "#b06b00", "SQUARE": "#7b4bb7", "DTC": "#b42318"}


def ntc_temperature_c(adc_value: float) -> float:
    """Convert the NTC divider ADC count to Celsius using the configured beta model.

    The endpoint counts 0 and 4095 are outside the logarithm's domain and
    are reported as NaN so the UI can display a sensor-range warning.
    """
    n = int(round(float(adc_value)))
    if n <= 0 or n >= 4095:
        return float("nan")
    resistance_ratio = (5000.0 * n) / (47000.0 * (4095.0 - n))
    inverse_kelvin = (1.0 / 298.15) + (1.0 / 4130.0) * math.log(resistance_ratio)
    if inverse_kelvin <= 0.0:
        return float("nan")
    return (1.0 / inverse_kelvin) - 273.15


def format_temperature(temp_c: float) -> str:
    """Return a readable temperature or an out-of-range sensor indication."""
    if not math.isfinite(float(temp_c)):
        return "无效（NTC ADC 越界）"
    return f"{float(temp_c):.2f} °C"
