#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Parameter segment editors and theoretical strategy plots."""
from __future__ import annotations

import tkinter as tk
from tkinter import ttk, messagebox

try:
    from .protocol_utils import (
        RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, MODE_LABELS,
        MODE_FROM_CODE, BASE_MODE_LABELS, CASCADE_CHILD_MODE_LABELS, CARRIER_LABELS, CARRIER_FROM_CODE,
        RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS, WAVEFORM_TO_ID,
        SQUARE_CHOP_LABELS, SQUARE_CHOP_FROM_CODE, SQUARE_SIXSTEP_PULSES_PER_STEP,
        SQUARE_PWM_LABELS, SQUARE_PWM_FROM_CODE, SQUARE_PWM_DEFAULT,
        SQUARE_MAX_PULSES_PER_STEP,
        WAVEFORM_FROM_ID, BANKS, BANK_TO_ID, BANK_FROM_ID, ALT_BANK_AUTO,
        ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID, encode_parameter_segment_command,
        scaled, unscale, carrier_frequency_for_strategy,
        carrier_frequency_from_parameter, MODE_NAMES, MODE_COLORS, CHM_PULSES,
        chm_equivalent_switching_hz,
        BANK_FAMILIES, BANK_FAMILY_LOOKUP, BANK_FAMILY_CP, BANK_FAMILY_EP,
        bank_family, bank_names_for_family, computed_bank_name, COMPUTED_BANK_BASE,
        dtc_shape_encode, dtc_shape_decode, dtc_edges_valid, DTC_EDGES_AUTO,
        DTC_EDGES_CHOICES, DTC_FIRMWARE_MAX_EDGES,
        FREQ_MAX_X10, CARRIER_MAX_X10, RANDOM_AMPLITUDE_MAX_X10,
        INTERVAL_SCALE, RANDOM_INTERVAL_MIN_US, RANDOM_INTERVAL_MAX_US,
    )
except ImportError:
    from protocol_utils import (
        RATIO_SCALE, EXP_SCALE, FREQ_SCALE, MAX_DEVICE_SEGMENTS,
        MAX_DEVICE_CASCADE_TIERS, DEFAULT_SEGMENT_COUNT, MODE_LABELS,
        MODE_FROM_CODE, BASE_MODE_LABELS, CASCADE_CHILD_MODE_LABELS, CARRIER_LABELS, CARRIER_FROM_CODE,
        RATIO_LABELS, RATIO_FROM_CODE, WAVEFORMS, WAVEFORM_TO_ID,
        SQUARE_CHOP_LABELS, SQUARE_CHOP_FROM_CODE, SQUARE_SIXSTEP_PULSES_PER_STEP,
        SQUARE_PWM_LABELS, SQUARE_PWM_FROM_CODE, SQUARE_PWM_DEFAULT,
        SQUARE_MAX_PULSES_PER_STEP,
        WAVEFORM_FROM_ID, BANKS, BANK_TO_ID, BANK_FROM_ID, ALT_BANK_AUTO,
        ALT_BANKS, ALT_BANK_TO_ID, ALT_BANK_FROM_ID, encode_parameter_segment_command,
        scaled, unscale, carrier_frequency_for_strategy,
        carrier_frequency_from_parameter, MODE_NAMES, MODE_COLORS, CHM_PULSES,
        chm_equivalent_switching_hz,
        BANK_FAMILIES, BANK_FAMILY_LOOKUP, BANK_FAMILY_CP, BANK_FAMILY_EP,
        bank_family, bank_names_for_family, computed_bank_name, COMPUTED_BANK_BASE,
        dtc_shape_encode, dtc_shape_decode, dtc_edges_valid, DTC_EDGES_AUTO,
        DTC_EDGES_CHOICES, DTC_FIRMWARE_MAX_EDGES,
        FREQ_MAX_X10, CARRIER_MAX_X10, RANDOM_AMPLITUDE_MAX_X10,
        INTERVAL_SCALE, RANDOM_INTERVAL_MIN_US, RANDOM_INTERVAL_MAX_US,
    )


# HFI 的频率/幅度是设备参数，只能来自固件回读或用户输入；本机不设默认值。
HFI_FREQUENCY_SCALE = 10
HFI_AMPLITUDE_SCALE = 1_000_000
HFI_MIN_FREQUENCY_HZ = 1.0
HFI_MAX_FREQUENCY_HZ = 48_000.0
HFI_MIN_AMPLITUDE = 0.0
HFI_MAX_AMPLITUDE = 2.0

import dtc_geometry  # 上位机侧磁链轨迹几何生成（通用 12c+6 内折六边形族 / 圆）

# DTC band parameters and default values (APK loop-width source: fixed width;
# transition stays 0.3 s low-pass / 0.1 s MODULATION delay).
#   FIXED_LOOP_WIDTH_MICROSECONDS = 1.1 us（与 APK 对齐；44.1 kHz 节拍）
#     The APK evaluates its own width on a 44.1 kHz simulation step, so the raw
#     number cannot be copied to this 20 kHz loop. Measured on the board at
#     60 Hz: 0.5 us -> 3912 Hz, 8 us -> 1838 Hz, 20 us -> 2058 Hz (flat minimum
#     at 8 us; anything below it is per-tick chatter and sounds far higher than
#     the APK).
#   loopWidthLowPassSeconds       = 0.3 s   (enabled)
#   loopWidthDelaySeconds         = 0.1 s   (MODULATION)
#   loopWidthSampleHoldEnabled    = true
#   loopWidthUpdatesPerSecond     = 4
#   dtcLoopWidthCurveY1/Y2       = 1.1
#   dtcLoopWidthMPowX2           = 1.2     (MAXIMUM_TRACKABLE_HEXAGON_FLUX_MI)
#   FOLD                         = 10 deg  -> 十八边
# DTC 字段表只描述"有哪些字段"以及选择器/开关的合法枚举，不再携带任何参数值。
# 每个数值都来自固件回读的 DTCFG/DTCGEONORM 块；固件行里没有该可选块时保持
# 空值，下发时不附加该块（固件按旧布局解析），因此本机不会编造参数写回设备。
DTC_DEFAULTS = {
    "dtc_source": "FIXED_LOOP_WIDTH_MICROSECONDS", "dtc_width_us": "",
    "dtc_smoothing": False, "dtc_lowpass": True, "dtc_sample_hold": True,
    "dtc_delay_mode": "MODULATION", "dtc_delay_s": "",
    "dtc_curve_enabled": False, "dtc_curve_y1": "", "dtc_curve_y2": "",
    "dtc_curve_exp": "", "dtc_mpow_enabled": False, "dtc_mpow_a": "",
    "dtc_mpow_x1": "", "dtc_mpow_x2": "", "dtc_mpow_y1": "",
    "dtc_mpow_y2": "", "dtc_prewarm": False,
    "dtc_fold_angle_deg": "", "dtc_flux_radius_norm": "",
    "dtc_edges": "", "dtc_ratio_limit_1f": False,
    "dtc_flux_track_limit": "",
    "dtc_lowpass_s": "", "dtc_updates_per_second": "",
    "dtc_geometry_mode": "",
}
# Index in this list is the wire value sent in DTCGEONORM field [7].
#   1 AUTO   : usesDsc(), <18 Hz hexagon / >=18 Hz 十八边
#   2 AUTO       : firmware frequency-adaptive 12c+6 family
DTC_GEOMETRY_MODE_LABELS = ["固定边数", "自动(18Hz 切换 6/18 边)",
                            "频率自适应(12c+6)"]
# CHM 计算型策略的两级选择与 EP 可选线协议字段 EDGE=<deg>（0..30°，仅 EP 生效）。
# 它属于 CHM 频段而非 DTC，单独维护，不会被写进 DTC 参数行。
CHM_DEFAULTS = {
    "chm_bank_family": BANK_FAMILY_LOOKUP,
    # EDGE 是 EP 专属可选字段：固件行没带就保持未读取，下发时不附加。
    "chm_ep_edge_deg": "",
}
DTC_WIRE_SCALE = 1000
DTC_TICKS_PER_SECOND = 441000  # 44.1 kHz 控制节拍 × 10（与 resolve_folds 的 freq_x10 同尺度）
DTC_MIN_TICKS_PER_EDGE = 13     # 6 × 44100 / 20000，与 Core/Src/dtc.c 一致
# 12c+6 族可持续增加：6 / 18 / 30 / … / 102 边；圆形磁链为连续参数轨迹。
DTC_EDGE_STYLES = (["跟随设置(12c+6)", "六边形(6)", "内折十八边(DTC)"]
                   + [f"内折{6 + 12 * c}边" for c in range(2, 9)]
                   + ["圆形磁链(SVPWM 矢量)"])


def _dtc_protocol_fields(values):
    """Serialize DTC-only controls. Integers keep the CSV protocol locale independent."""
    # DTCFG 是定长 19 列，不能只发一部分：任何一列没从固件读到，就整块省略，
    # 固件按旧布局解析并保留自身参数，本机不用默认值补齐。有值的 19 列全部
    # 原样送回，避免回读-下发往返时丢掉设备上的设置。
    _numeric = ("dtc_width_us", "dtc_delay_s", "dtc_curve_y1", "dtc_curve_y2",
                "dtc_curve_exp", "dtc_mpow_a", "dtc_mpow_x1", "dtc_mpow_x2",
                "dtc_mpow_y1", "dtc_mpow_y2")
    def _raw(key):
        v = values[key]
        return str(v.get() if hasattr(v, "get") else v).strip()
    def _bool(key):
        v = values[key]
        return bool(v.get() if hasattr(v, "get") else v)
    if any(not _raw(key) for key in _numeric):
        return []
    def number(key, label, scale=1000, low=0, high=10_000_000):
        value = scaled(values[key].get() if hasattr(values[key], "get") else values[key], scale, label)
        if not low <= value <= high:
            raise ValueError(f"{label} 超出允许范围")
        return value
    source = {"FIXED_LOOP_WIDTH_MICROSECONDS": 0, "MODULATION": 1}.get(
        values["dtc_source"].get() if hasattr(values["dtc_source"], "get") else values["dtc_source"])
    delay_mode_value = values["dtc_delay_mode"].get() if hasattr(values["dtc_delay_mode"], "get") else values["dtc_delay_mode"]
    delay_mode = {"OFF": 0, "FREQUENCY": 1, "MODULATION": 2, "BOTH": 3}.get(delay_mode_value)
    if delay_mode is None and delay_mode_value == "FIXED_DELAY":
        legacy_delay_enabled = values.get("dtc_variable_delay", False)
        legacy_delay_enabled = legacy_delay_enabled.get() if hasattr(legacy_delay_enabled, "get") else legacy_delay_enabled
        delay_mode = 3 if legacy_delay_enabled else 0
    if source is None or delay_mode is None:
        raise ValueError("DTC 环宽来源或延迟模式无效")
    def flag(key):
        v = values[key].get() if hasattr(values[key], "get") else values[key]
        return "1" if bool(v) else "0"
    def option(key):
        v = values[key]
        return v.get() if hasattr(v, "get") else v
    width = number("dtc_width_us", "DTC 环宽微秒", 1000, 1, 100_000_000)
    delay = number("dtc_delay_s", "DTC 延迟时间", 1000, 0, 600)
    cy1 = number("dtc_curve_y1", "DTC 频率曲线 Y1", 1000, 0, 10_000_000)
    cy2 = number("dtc_curve_y2", "DTC 频率曲线 Y2", 1000, 0, 10_000_000)
    cexp = number("dtc_curve_exp", "DTC 频率曲线指数", 1000, 50, 8000)
    ma = number("dtc_mpow_a", "DTC 调制比幂指数 A", 1000, 50, 8000)
    mx1 = number("dtc_mpow_x1", "DTC 调制比曲线 X1", 1000, 0, 2000)
    mx2 = number("dtc_mpow_x2", "DTC 调制比曲线 X2", 1000, 1, 2000)
    my1 = number("dtc_mpow_y1", "DTC 调制比曲线 Y1", 1000, 0, 10_000_000)
    my2 = number("dtc_mpow_y2", "DTC 调制比曲线 Y2", 1000, 0, 10_000_000)
    if mx2 <= mx1:
        raise ValueError("DTC 调制比曲线必须满足 X2 > X1")
    # DTCFG column 5 is the "variable delay" option bit. The default
    # (MODULATION delay mode, 0.1 s) has it enabled, so derive it from the mode
    # instead of hard-coding 0. The firmware requires both this bit and a
    # non-OFF delay mode before it defers a width change.
    variable_delay = "1" if delay_mode != 0 else "0"
    parts = ["DTCFG", str(source), str(width), flag("dtc_smoothing"), flag("dtc_lowpass"),
             flag("dtc_sample_hold"), variable_delay, str(delay_mode), str(delay),
             flag("dtc_curve_enabled"), str(cy1), str(cy2), str(cexp), flag("dtc_mpow_enabled"),
             str(ma), str(mx1), str(mx2), str(my1), str(my2), flag("dtc_prewarm")]
    # 几何块 fold/radius 是 DTCGEONORM 的起点，两项都读到才追加。其后的可选
    # 字段必须按固件顺序连续追加：固件是按位置顺序解析的，跳过中间一项会让
    # 后面的数字错列，因此在第一个没读到的字段处停止（读到的必然是前缀）。
    if not (_raw("dtc_fold_angle_deg") and _raw("dtc_flux_radius_norm")):
        return parts
    geo = [str(number("dtc_fold_angle_deg", "DTC 折角 FOLD（度）", 1000, 1000, 20000)),
           str(number("dtc_flux_radius_norm", "DTC 无量纲轨迹基准半径", 1000, 1, 4000))]

    def _flux_track():
        try:
            value = int(_raw("dtc_flux_track_limit"))
        except (TypeError, ValueError) as exc:
            raise ValueError("DTC 频率降低标定 K 必须为整数") from exc
        if not 1 <= value <= 100_000_000:
            raise ValueError("DTC 频率降低标定 K 超出允许范围（1～100000000）")
        return str(value)

    def _updates():
        try:
            value = int(_raw("dtc_updates_per_second"))
        except (TypeError, ValueError) as exc:
            raise ValueError("DTC 环宽刷新频率必须为整数") from exc
        if not 1 <= value <= 100:
            raise ValueError("DTC 环宽刷新频率超出允许范围（1～100 Hz）")
        return str(value)

    def _geometry_mode():
        label = option("dtc_geometry_mode")
        if label not in DTC_GEOMETRY_MODE_LABELS:
            raise ValueError("DTC 几何模式无效")
        return str(DTC_GEOMETRY_MODE_LABELS.index(label))

    tail = (
        ("dtc_edges", lambda: str(dtc_shape_encode(option("dtc_edges"),
                                                   _bool("dtc_ratio_limit_1f")))),
        ("dtc_flux_track_limit", _flux_track),
        ("dtc_lowpass_s", lambda: str(number("dtc_lowpass_s", "DTC 环宽低通时间", 1000, 0, 600))),
        ("dtc_updates_per_second", _updates),
        ("dtc_geometry_mode", _geometry_mode),
    )
    for key, build in tail:
        if not _raw(key):
            break
        geo.append(build())
    return parts + ["DTCGEONORM"] + geo


def _load_dtc_protocol_fields(fields, start, values):
    """Load optional DTCFG; rows without it leave the DTC fields unread."""
    if start >= len(fields) or fields[start] != "DTCFG":
        return start
    if len(fields) - start < 20:
        raise ValueError("DTC 参数字段不完整")
    t = fields[start + 1:start + 20]
    try:
        ints = [int(x) for x in t]
    except ValueError as exc:
        raise ValueError("DTC 参数字段必须为整数编码") from exc
    if ints[0] not in (0, 1) or any(v not in (0, 1) for v in (ints[2], ints[3], ints[4], ints[5], ints[8], ints[12], ints[18])) or ints[6] not in (0, 1, 2, 3):
        raise ValueError("DTC 枚举或布尔字段无效")
    if not (1 <= ints[1] <= 100_000_000 and 0 <= ints[7] <= 600 and
            0 <= ints[9] <= 10_000_000 and 0 <= ints[10] <= 10_000_000 and
            50 <= ints[11] <= 8000 and 50 <= ints[13] <= 8000 and
            0 <= ints[14] < ints[15] <= 2000 and
            0 <= ints[16] <= 10_000_000 and 0 <= ints[17] <= 10_000_000):
        raise ValueError("DTC 参数超出范围")
    values["dtc_source"].set("FIXED_LOOP_WIDTH_MICROSECONDS" if ints[0] == 0 else "MODULATION")
    values["dtc_width_us"].set(f"{ints[1] / 1000:g}")
    for key, idx in (("dtc_smoothing",2),("dtc_lowpass",3),("dtc_sample_hold",4)):
        values[key].set(bool(ints[idx]))
    # Translate legacy FIXED_DELAY + enable-bit rows into the enum.
    delay_mode = ints[6]
    if ints[5] and delay_mode == 0:
        delay_mode = 3
    if "dtc_variable_delay" in values:
        values["dtc_variable_delay"].set(False)
    values["dtc_delay_mode"].set(("OFF", "FREQUENCY", "MODULATION", "BOTH")[delay_mode])
    values["dtc_delay_s"].set(f"{ints[7] / 1000:g}")
    values["dtc_curve_enabled"].set(bool(ints[8]))
    for key, idx in (("dtc_curve_y1",9),("dtc_curve_y2",10),("dtc_curve_exp",11),
                     ("dtc_mpow_a",13),("dtc_mpow_x1",14),("dtc_mpow_x2",15),
                     ("dtc_mpow_y1",16),("dtc_mpow_y2",17)):
        values[key].set(f"{ints[idx] / 1000:g}")
    values["dtc_mpow_enabled"].set(bool(ints[12]))
    values["dtc_prewarm"].set(bool(ints[18]))
    next_pos = start + 20
    # 几何扩展是可选的：没回读到的字段保持空值，下发时按顺序只追加读到的
    # 前缀，固件对缺省项保留自身参数，本机不用默认值填充。先清空上一次的
    # 读数，避免设备改了几何后本机还留着旧值。
    for key in ("dtc_fold_angle_deg", "dtc_flux_radius_norm", "dtc_edges",
                "dtc_flux_track_limit", "dtc_lowpass_s", "dtc_updates_per_second",
                "dtc_geometry_mode"):
        if key in values:
            values[key].set("")
    if "dtc_ratio_limit_1f" in values:
        values["dtc_ratio_limit_1f"].set(False)
    if next_pos < len(fields) and fields[next_pos] in ("DTCGEONORM", "DTCGEO"):
        if len(fields) - next_pos < 3:
            raise ValueError("DTC 几何参数字段不完整")
        geometry_tag = fields[next_pos]
        try:
            fold_mdeg, encoded_radius = map(int, fields[next_pos + 1:next_pos + 3])
        except ValueError as exc:
            raise ValueError("DTC 几何参数必须为整数编码") from exc
        if geometry_tag == "DTCGEO":
            # Legacy wire unit: 800 ticks represented the old 80 mWb base radius.
            radius_norm_x1000 = (encoded_radius * 1000 + 400) // 800
            radius_valid = 1 <= encoded_radius <= 3000
        else:
            radius_norm_x1000 = encoded_radius
            radius_valid = 1 <= radius_norm_x1000 <= 4000
        if not (1000 <= fold_mdeg <= 20000 and radius_valid and
                1 <= radius_norm_x1000 <= 4000):
            raise ValueError("DTC 几何参数超出范围")
        values["dtc_fold_angle_deg"].set(f"{fold_mdeg / 1000:g}")
        values["dtc_flux_radius_norm"].set(f"{radius_norm_x1000 / 1000:g}")
        next_pos += 3
        # 可选第 4 字段 shape = edges*2 + options。旧上位机只发 3 个字段，
        # 后面紧跟 HFI 组；只有纯数字才属于 DTCGEONORM，其余留给外层解析。
        edges_value = None
        ratio_limit_value = None
        if next_pos < len(fields) and fields[next_pos].isdigit():
            edges, ratio_limit = dtc_shape_decode(int(fields[next_pos]))
            if edges and not dtc_edges_valid(edges):
                raise ValueError(f"DTC shape 中的边数 {edges} 不属于 12c+6 族")
            edges_value = "AUTO" if edges == DTC_EDGES_AUTO else str(edges)
            ratio_limit_value = ratio_limit
            next_pos += 1
        # 可选第 5 字段：1/f 频率降低标定 K。旧上位机只发 4 个字段，
        # 后面紧跟 HFI 组；只有纯数字才属于 DTCGEONORM，其余留给外层解析。
        if next_pos < len(fields) and fields[next_pos].isdigit():
            flux_track = int(fields[next_pos])
            if not (1 <= flux_track <= 100_000_000):
                raise ValueError("DTC 频率降低标定 K 超出允许范围")
            values["dtc_flux_track_limit"].set(str(flux_track))
            next_pos += 1
        # 可选第 6～8 字段：环宽低通时间(ms)、调度刷新频率(Hz)、几何模式。
        # 顺序固定，遇到非数字（HFI 组）即停止，保证旧行兼容。
        for key, low, high, conv in (
            ("dtc_lowpass_s", 0, 600, lambda v: f"{v / 1000:g}"),
            ("dtc_updates_per_second", 1, 100, str),
            ("dtc_geometry_mode", 0, len(DTC_GEOMETRY_MODE_LABELS) - 1,
             lambda v: DTC_GEOMETRY_MODE_LABELS[v]),
        ):
            if not (next_pos < len(fields) and fields[next_pos].isdigit()):
                break
            value = int(fields[next_pos])
            if not (low <= value <= high):
                raise ValueError(f"DTC {key} 超出允许范围（{low}～{high}）")
            values[key].set(conv(value))
            next_pos += 1
        if edges_value is not None and "dtc_edges" in values:
            values["dtc_edges"].set(edges_value)
        if ratio_limit_value is not None and "dtc_ratio_limit_1f" in values:
            values["dtc_ratio_limit_1f"].set(bool(ratio_limit_value))
    return next_pos
# Signed 32-bit protocol field at 1e6 counts per modulation unit.
RATIO_WIRE_MAX_SCALED = 2_147_483_000
RATIO_WIRE_MAX = RATIO_WIRE_MAX_SCALED / RATIO_SCALE

# Physical modulation ceilings expressed as the sine-SPWM equivalent voltage
# ratio (SPWM sine at m=1 is the 100% reference). These are the values shown in
# the editor and in the APK; the firmware stores the RAW m of its own reference
# generator, so THI needs a conversion on the wire.
#   SPWM / DPWM* : sine reference peaks at m -> ceiling 1.0
#                  (DPWM only offsets one phase reference by 1-max/1-min in
#                   spwm.c, so its fundamental stays at m: measured 1.000 at m=1)
#   THI_SINE     : sin(x)+sin(3x)/6, firmware gain 2/sqrt(3), m=1 is full scale
#   THI_TRIANGLE : sin(x)+tri(3x)/6, firmware gain 74099/65536 = 1.130665
#   switch angle : polygon model is defined over 0..4/pi = 1.27324
#   DTC          : APK MAXIMUM_DTC_MODULATION_INDEX = 1.233
#   square       : full-scale m=1.273 (≈4/pi), no clamp field (firmware exempts this mode)
SQRT3 = 3.0 ** 0.5
THI_SINE_GAIN = 2.0 / SQRT3          # 1.1547005
THI_TRIANGLE_GAIN = 74099.0 / 65536.0  # 1.130661
# 调制比上限是设备侧钳位参数，随 ASEG/DSEG 行回读，本机不再按模式预置
# "物理极限"。THI 增益只用于等效电压比与固件原始 m 之间的显示口径换算。
def ratio_limit_to_wire(limit: float, mode: str, waveform: str = "") -> float:
    """Equivalent voltage ratio -> raw m expected by the firmware clamp."""
    if mode in ("ASYNC", "SYNC"):
        index = WAVEFORM_TO_ID.get(waveform, 0)
        if index == 6:
            return limit / THI_SINE_GAIN
        if index == 7:
            return limit / THI_TRIANGLE_GAIN
    return limit


def ratio_limit_from_wire(limit: float, mode: str, waveform: str = "") -> float:
    """Raw m read from the firmware -> equivalent voltage ratio for the editor."""
    if mode in ("ASYNC", "SYNC"):
        index = WAVEFORM_TO_ID.get(waveform, 0)
        if index == 6:
            return limit * THI_SINE_GAIN
        if index == 7:
            return limit * THI_TRIANGLE_GAIN
    return limit


def _hfi_protocol_fields(enabled, frequency, amplitude, harmonic, amplitude_proportional, mode="ASYNC"):
    """Serialize validated HFI settings independently from the enable switch.

    Firmware rows carry the HFI block with real frequency/amplitude values even
    when injection is off. When those values were never read back (older row
    layout without the optional block) the block is omitted entirely instead of
    inventing local defaults - the firmware accepts the original layout.
    """
    f_text = str(frequency).strip()
    a_text = str(amplitude).strip()
    if not f_text and not a_text:
        if not enabled:
            return []
        raise ValueError("HFI 已启用，请填写从固件读取或手工设定的注入频率和幅度")
    try:
        f = float(f_text)
        a = float(a_text)
    except (TypeError, ValueError):
        raise ValueError("HFI 频率和幅度必须是数字")
    if not (f == f and abs(f) != float("inf") and a == a and abs(a) != float("inf")):
        raise ValueError("HFI 频率和幅度必须是有限数字")
    if not (HFI_MIN_FREQUENCY_HZ <= f <= HFI_MAX_FREQUENCY_HZ):
        raise ValueError(f"HFI 频率必须在 {HFI_MIN_FREQUENCY_HZ:g}～{HFI_MAX_FREQUENCY_HZ:g} Hz")
    if not (HFI_MIN_AMPLITUDE <= a <= HFI_MAX_AMPLITUDE):
        raise ValueError(f"HFI 幅度必须在 {HFI_MIN_AMPLITUDE:g}～{HFI_MAX_AMPLITUDE:g}")
    return ["HFI", str(int(bool(enabled) and mode == "ASYNC")),
            str(int(round(f * HFI_FREQUENCY_SCALE))),
            str(int(round(a * HFI_AMPLITUDE_SCALE))),
            str(int(bool(harmonic))), str(int(bool(amplitude_proportional)))]

def _load_hfi_protocol_fields(fields, start, enabled_var, frequency_var, amplitude_var,
                              harmonic_var, amplitude_proportional_var):
    """Load an optional HFI suffix; rows without it stay unread, not defaulted."""
    if start >= len(fields):
        enabled_var.set(False)
        frequency_var.set("")
        amplitude_var.set("")
        harmonic_var.set(False)
        amplitude_proportional_var.set(False)
        return start
    if len(fields) - start != 6 or fields[start] != "HFI":
        raise ValueError("HFI 参数字段格式错误")
    try:
        enabled = int(fields[start + 1]); frequency = int(fields[start + 2]) / HFI_FREQUENCY_SCALE
        amplitude = int(fields[start + 3]) / HFI_AMPLITUDE_SCALE
        harmonic = int(fields[start + 4]); amplitude_proportional = int(fields[start + 5])
    except (ValueError, IndexError):
        raise ValueError("HFI 参数字段不是有效数值")
    if enabled not in (0, 1) or harmonic not in (0, 1) or amplitude_proportional not in (0, 1):
        raise ValueError("HFI 布尔参数必须为 0 或 1")
    if not (HFI_MIN_FREQUENCY_HZ <= frequency <= HFI_MAX_FREQUENCY_HZ and
            HFI_MIN_AMPLITUDE <= amplitude <= HFI_MAX_AMPLITUDE):
        raise ValueError("HFI 参数超出归一化范围")
    enabled_var.set(enabled == 1)
    frequency_var.set(f"{frequency:g}")
    amplitude_var.set(f"{amplitude:g}")
    harmonic_var.set(harmonic == 1)
    amplitude_proportional_var.set(amplitude_proportional == 1)
    return start + 6

class CascadeTierEditor(ttk.Frame):
    """One dynamic child strategy inside a CASCADE parent segment."""

    def __init__(self, parent, local_index: int, on_change=None):
        super().__init__(parent, padding=3)
        self.local_index = local_index
        self.on_change = on_change
        self.extras = {}
        self._refresh_after_id = None
        # 数值一律留空：CascadeTierEditor 的所有参数由固件 PARAM,CASCADE 行回填，
        # 或由用户手工填写。本机不携带任何预置的策略参数值。
        self.ratio_min = tk.StringVar(value="")
        self.ratio_max = tk.StringVar(value="")
        self.mode_var = tk.StringVar(value="异步调制")
        self.carrier_mode = tk.StringVar(value="固定载波（FIXED）")
        self.carrier_fixed = tk.StringVar(value="")
        self.carrier_start = tk.StringVar(value="")
        self.carrier_end = tk.StringVar(value="")
        self.carrier_exp = tk.StringVar(value="")
        self.waveform = tk.StringVar(value=WAVEFORMS[0])
        self.sync_ratio = tk.StringVar(value="")
        # The catalog is generated from Core/Inc/poly_model.h and
        # Core/Src/poly_model.c. Never assume a fixed strategy count or index.
        self.bank = tk.StringVar(value=(BANKS[-1] if BANKS else ""))
        for key, default in DTC_DEFAULTS.items():
            if isinstance(default, bool):
                setattr(self, key, tk.BooleanVar(value=default))
            else:
                setattr(self, key, tk.StringVar(value=default))
        self.chm_bank_family = tk.StringVar(value=BANK_FAMILY_LOOKUP)
        self.random_enabled = tk.BooleanVar(value=False)
        self.random_range = tk.StringVar(value="")
        self.random_interval = tk.StringVar(value="")
        self.hfi_enabled = tk.BooleanVar(value=False)
        self.hfi_frequency = tk.StringVar(value="")
        self.hfi_amplitude = tk.StringVar(value="")
        self.hfi_harmonic_proportional = tk.BooleanVar(value=False)
        self.hfi_amplitude_proportional = tk.BooleanVar(value=False)
        for name, var in (("调制比下限 m ≥", self.ratio_min), ("级联区间终点 m <", self.ratio_max)):
            row = ttk.Frame(self)
            row.pack(fill="x", pady=1)
            ttk.Label(row, text=name, width=18).pack(side="left")
            ent = ttk.Entry(row, textvariable=var, width=12)
            ent.pack(side="left")
            ent.bind("<FocusOut>", self._changed)
        row = ttk.Frame(self)
        row.pack(fill="x", pady=1)
        ttk.Label(row, text="调制策略", width=18).pack(side="left")
        ttk.Combobox(row, textvariable=self.mode_var, values=list(CASCADE_CHILD_MODE_LABELS.keys()),
                     state="readonly", width=18).pack(side="left")
        self.mode_var.trace_add("write", lambda *_: self._schedule_refresh())
        self.detail = ttk.LabelFrame(self, text="当前策略参数", padding=3)
        self.detail.pack(fill="x", pady=4)
        for var in (self.ratio_min, self.ratio_max, self.mode_var, self.carrier_mode,
                    self.carrier_fixed, self.carrier_start, self.carrier_end, self.carrier_exp,
                    self.waveform, self.sync_ratio, self.bank, self.random_enabled,
                    self.random_range, self.random_interval, self.hfi_enabled, self.hfi_frequency,
                    self.hfi_amplitude, self.hfi_harmonic_proportional,
                    self.hfi_amplitude_proportional, self.chm_bank_family):
            var.trace_add("write", lambda *_: self._notify())
        self._sync_bank_family()
        self.refresh_fields()

    def _changed(self, _event=None):
        self._notify()

    def _schedule_refresh(self):
        # 与 SegmentEditor 同理：不在 Combobox 的事件回调里销毁控件本身。
        if self._refresh_after_id:
            return
        try:
            self._refresh_after_id = self.after_idle(self._do_refresh)
        except tk.TclError:
            pass

    def _do_refresh(self):
        self._refresh_after_id = None
        try:
            if self.winfo_exists():
                self.refresh_fields()
        except tk.TclError:
            pass

    def _notify(self):
        if self.on_change:
            try:
                self.on_change()
            except Exception:
                pass

    def _family_names(self):
        return bank_names_for_family(self.chm_bank_family.get()) or ALT_BANKS or [""]

    def _sync_bank_family(self):
        name = self.bank.get()
        bank_id = ALT_BANK_TO_ID.get(name, BANK_TO_ID.get(name))
        family = (bank_family(bank_id) if bank_id is not None else BANK_FAMILY_LOOKUP)
        if self.chm_bank_family.get() != family:
            self.chm_bank_family.set(family)
        names = self._family_names()
        if names and name not in names:
            self.bank.set(names[0])

    def _on_bank_family_changed(self):
        names = self._family_names()
        if names and self.bank.get() not in names:
            self.bank.set(names[0])
        self._schedule_refresh()

    def refresh_fields(self):
        self._sync_bank_family()
        for w in self.detail.winfo_children():
            w.destroy()
        mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        row = 0

        def field(label, var, values=None, width=14):
            nonlocal row
            ttk.Label(self.detail, text=label).grid(row=row, column=0, sticky="w", padx=3, pady=2)
            if values is None:
                widget = ttk.Entry(self.detail, textvariable=var, width=width)
            else:
                widget = ttk.Combobox(self.detail, textvariable=var, values=values,
                                      state="readonly", width=width)
                widget.bind("<<ComboboxSelected>>", lambda _event: self._schedule_refresh())
            widget.grid(row=row, column=1, sticky="w", padx=3, pady=2)
            row += 1
            return widget

        if mode == "ASYNC":
            field("载波模式", self.carrier_mode, list(CARRIER_LABELS.keys()), 20)
            if self.carrier_mode.get() == "固定载波（FIXED）":
                field("固定载波频率 Hz", self.carrier_fixed)
            else:
                field("载波起点 Hz", self.carrier_start)
                field("载波终点 Hz", self.carrier_end)
                field("载波变化指数", self.carrier_exp)
            field("参考波形", self.waveform, WAVEFORMS, 24)
            ttk.Label(self.detail, text="随机载波").grid(row=row, column=0, sticky="w", padx=3, pady=2)
            ttk.Checkbutton(self.detail, variable=self.random_enabled, text="启用",
                            command=self._schedule_refresh).grid(
                row=row, column=1, sticky="w", padx=3, pady=2)
            row += 1
            if self.random_enabled.get():
                field("随机幅度 ±Hz", self.random_range)
                field("随机间隔 ms(≥0.05)", self.random_interval)
            ttk.Label(self.detail, text="高频注入 HFI").grid(row=row, column=0, sticky="w", padx=3, pady=2)
            ttk.Checkbutton(self.detail, variable=self.hfi_enabled, text="启用（独立开关）",
                            command=self._schedule_refresh).grid(row=row, column=1, sticky="w", padx=3, pady=2)
            row += 1
            if self.hfi_enabled.get():
                field("谐波阶次 / 比例系数" if self.hfi_harmonic_proportional.get() else "注入频率 Hz", self.hfi_frequency)
                field("注入幅度（0～2）", self.hfi_amplitude)
                ttk.Checkbutton(self.detail, text="频率比例 / 谐波模式",
                    variable=self.hfi_harmonic_proportional, command=self._schedule_refresh).grid(
                    row=row, column=0, columnspan=2, sticky="w", padx=3, pady=2)
                row += 1
                ttk.Checkbutton(self.detail, text="注入幅度随调制比缩放",
                    variable=self.hfi_amplitude_proportional, command=self._notify).grid(
                    row=row, column=0, columnspan=2, sticky="w", padx=3, pady=2)
                row += 1
        elif mode == "SYNC":
            field("同步载波比（整数 ≥ 2）", self.sync_ratio)
            field("参考波形", self.waveform, WAVEFORMS, 24)
        elif mode == "CHM":
            family_cb = field("策略族（先选族）", self.chm_bank_family,
                              list(BANK_FAMILIES), 20)
            family_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_bank_family_changed())
            field("具体策略", self.bank, self._family_names(), 24)
        self._notify()

    def export_state(self):
        return {
            "ratio_min": self.ratio_min.get(), "ratio_max": self.ratio_max.get(),
            "mode_var": self.mode_var.get(), "carrier_mode": self.carrier_mode.get(),
            "carrier_fixed": self.carrier_fixed.get(), "carrier_start": self.carrier_start.get(),
            "carrier_end": self.carrier_end.get(), "carrier_exp": self.carrier_exp.get(),
            "waveform": self.waveform.get(), "sync_ratio": self.sync_ratio.get(),
            "bank": self.bank.get(), "chm_bank_family": self.chm_bank_family.get(),
            "random_enabled": self.random_enabled.get(),
            "random_range": self.random_range.get(), "random_interval": self.random_interval.get(),
            "hfi_enabled": self.hfi_enabled.get(), "hfi_frequency": self.hfi_frequency.get(),
            "hfi_amplitude": self.hfi_amplitude.get(),
            "hfi_harmonic_proportional": self.hfi_harmonic_proportional.get(),
            "hfi_amplitude_proportional": self.hfi_amplitude_proportional.get(),
            APK_EXT_KEY: dict(self.extras),
        }

    def import_state(self, state):
        # 导入期间必须屏蔽变更通知：镜像（accel→decel）本身就是通过
        # import_state 写变量的，写变量又触发 30 ms 变更通知，通知回到
        # _on_strategy_editor_change 再触发一次镜像——形成 30 ms 一轮的
        # 自激回路，主线程持续在做控件树遍历与布局，界面因此发顿。
        # 导入是「程序写入」，不是「用户编辑」，本来就不该产生编辑事件。
        previous = getattr(self, "_importing_state", False)
        self._importing_state = True
        try:
            self.extras = dict(state.get(APK_EXT_KEY) or {})
            for name, value in state.items():
                if name == APK_EXT_KEY:
                    continue
                if hasattr(self, name):
                    getattr(self, name).set(value)
            self._sync_bank_family()
            self.refresh_fields()
        finally:
            self._importing_state = previous

    def to_protocol_fields(self, group: str, global_index: int, parent_index: int, local_index: int) -> str:
        mode = MODE_LABELS[self.mode_var.get()]
        rmin = scaled(self.ratio_min.get(), RATIO_SCALE, "级联调制比下限")
        rmax = scaled(self.ratio_max.get(), RATIO_SCALE, "级联调制比上限")
        if not (0 <= rmin < rmax <= RATIO_WIRE_MAX_SCALED):
            raise ValueError("级联调制比范围必须满足 0 ≤ 下限 < 上限且不超过通信数值范围")
        carrier_mode = CARRIER_LABELS[self.carrier_mode.get()]
        if mode == "ASYNC":
            if carrier_mode == "FIXED":
                start = end = scaled(self.carrier_fixed.get(), FREQ_SCALE, "固定载波频率")
                exp = EXP_SCALE
            else:
                start = scaled(self.carrier_start.get(), FREQ_SCALE, "载波起点")
                end = scaled(self.carrier_end.get(), FREQ_SCALE, "载波终点")
                exp = scaled(self.carrier_exp.get(), EXP_SCALE, "载波变化指数")
            if not (1 <= start <= CARRIER_MAX_X10 and 1 <= end <= CARRIER_MAX_X10 and 1 <= exp <= 100000):
                raise ValueError("异步载波参数超出范围（载波 0.1～100000 Hz）")
        else:
            start = end = scaled(self.carrier_fixed.get(), FREQ_SCALE, "载波频率")
            exp = EXP_SCALE
        sync = int(self.sync_ratio.get())
        if mode == "SYNC" and not 2 <= sync <= 65535:
            raise ValueError("同步载波比必须在 2～65535")
        bank = ALT_BANK_TO_ID.get(self.bank.get(), 65535)
        if mode == "CHM" and bank != 65535 and bank not in BANK_FROM_ID:
            raise ValueError("开关角表无效；请从已读取的 poly_model / 固件策略目录中选择一个开关角表")
        random_enabled = int(bool(self.random_enabled.get())) if mode == "ASYNC" else 0
        random_amp = scaled(self.random_range.get(), FREQ_SCALE, "随机载波幅度") if random_enabled else 0
        interval = scaled(self.random_interval.get(), INTERVAL_SCALE, "随机载波间隔") if random_enabled else 100000
        if random_enabled and not (
                0 <= random_amp <= RANDOM_AMPLITUDE_MAX_X10
                and RANDOM_INTERVAL_MIN_US <= interval <= RANDOM_INTERVAL_MAX_US):
            raise ValueError("随机载波参数超出范围（幅度 <20000 Hz，间隔 0.05～65535 ms）")
        waveform = WAVEFORM_TO_ID.get(self.waveform.get(), 0) if mode in ("ASYNC", "SYNC") else 0
        base = ["PARAM", "CASCADE", group, str(global_index), str(parent_index), str(local_index),
                str(rmin), str(rmax), mode, str(waveform), carrier_mode,
                str(start), str(end), str(exp), str(sync), str(bank), str(random_enabled), str(random_amp),
                str(interval)]
        base += _hfi_protocol_fields(self.hfi_enabled.get(), self.hfi_frequency.get(),
            self.hfi_amplitude.get(), self.hfi_harmonic_proportional.get(),
            self.hfi_amplitude_proportional.get(), mode=mode)
        return ",".join(base)

    def load_protocol_fields(self, fields):
        if len(fields) not in (19, 25) or fields[:2] != ["PARAM", "CASCADE"]:
            raise ValueError("级联参数格式错误")
        self.ratio_min.set(unscale(fields[6], RATIO_SCALE))
        self.ratio_max.set(unscale(fields[7], RATIO_SCALE))
        self.mode_var.set(MODE_FROM_CODE[fields[8]])
        self.waveform.set(WAVEFORM_FROM_ID[int(fields[9])])
        self.carrier_mode.set(CARRIER_FROM_CODE.get(fields[10], "固定载波（FIXED）"))
        self.carrier_start.set(unscale(fields[11], FREQ_SCALE))
        self.carrier_end.set(unscale(fields[12], FREQ_SCALE))
        self.carrier_exp.set(unscale(fields[13], EXP_SCALE))
        self.carrier_fixed.set(unscale(fields[11], FREQ_SCALE))
        self.sync_ratio.set(fields[14])
        self.bank.set(ALT_BANK_FROM_ID.get(int(fields[15]), ALT_BANKS[0] if ALT_BANKS else ""))
        self.random_enabled.set(fields[16] == "1")
        self.random_range.set(unscale(fields[17], FREQ_SCALE))
        self.random_interval.set(unscale(fields[18], INTERVAL_SCALE))
        _load_hfi_protocol_fields(fields, 19, self.hfi_enabled, self.hfi_frequency,
            self.hfi_amplitude, self.hfi_harmonic_proportional, self.hfi_amplitude_proportional)
        self._sync_bank_family()
        self.refresh_fields()


class SegmentEditor(ttk.Frame):
    """Frequency segment. CASCADE owns a dynamic list of ratio-range strategies."""

    def __init__(self, parent: ttk.Notebook, index: int):
        super().__init__(parent, padding=5)
        self.index = index
        self.on_change = None
        self.editable = True
        self.cascade_tiers = []
        # 面板重建 / 曲线重绘都合并到事件循环空闲时执行：Combobox 的
        # <<ComboboxSelected>> 回调若在事件尚未派发完就销毁该控件，Tk 会
        # 在返回后访问已删除的窗口，表现为整个界面卡死。
        self._refresh_after_id = None
        self._notify_after_id = None
        self._detail_sig = None
        self._detail_built = False
        self._setting_ratio_limit = False
        # 上限字段当前的显示口径 (mode, waveform)。界面用等效电压比显示，
        # 固件存原始 m，切换波形时靠它把同一物理钳位换算到新口径。
        self._ratio_limit_ctx = ("ASYNC", WAVEFORMS[0])
        # import_state 逐字段赋值期间挂起显示口径换算，避免导入过程被
        # trace 触发的 refresh_fields 反复改写。
        self._importing_state = False
        # APK JSON extension payload (c8t6Ext): fields the APK schema cannot
        # express but the firmware needs, carried through editor states.
        self.extras = {}
        # 所有数值参数留空，直到固件 PARAM,GET 回读或用户手工填写。下拉里的
        # 模式/波形/开关只是线协议的枚举选项，不是策略参数值。
        self.mode_var = tk.StringVar(value="异步调制")
        self.freq_start = tk.StringVar(value="")
        self.freq_end = tk.StringVar(value="")
        self.carrier_mode = tk.StringVar(value="自动载波（AUTO）")
        self.carrier_fixed = tk.StringVar(value="")
        self.carrier_start = tk.StringVar(value="")
        self.carrier_end = tk.StringVar(value="")
        self.carrier_exp = tk.StringVar(value="")
        self.waveform = tk.StringVar(value=WAVEFORMS[0])
        self.ratio_mode = tk.StringVar(value="自动调制比（AUTO）")
        self.ratio_fixed = tk.StringVar(value="")
        self.ratio_start = tk.StringVar(value="")
        self.ratio_end = tk.StringVar(value="")
        self.ratio_exp = tk.StringVar(value="")
        self.ratio_limit = tk.StringVar(value="")
        self.compensation = tk.StringVar(value="")
        self.random_enabled = tk.BooleanVar(value=False)
        self.random_range = tk.StringVar(value="")
        self.random_interval = tk.StringVar(value="")
        self.hfi_enabled = tk.BooleanVar(value=False)
        self.hfi_frequency = tk.StringVar(value="")
        self.hfi_amplitude = tk.StringVar(value="")
        self.hfi_harmonic_proportional = tk.BooleanVar(value=False)
        self.hfi_amplitude_proportional = tk.BooleanVar(value=False)
        self.sync_ratio = tk.StringVar(value="")
        # 方波两个独立开关。载波来源：同步倍频载波时 sync_ratio 是每一步
        # （60° 电角度）的脉冲数，纯六步就是 1；独立斩波频率时载波频率由
        # carrier_mode / carrier_* 字段给出。
        self.square_chop = tk.StringVar(value=SQUARE_CHOP_FROM_CODE["SYNC"])
        # 续流方式：导通拓扑固定是 120° 浮空（一桥臂斩波、一桥臂常通/斩波、
        # 第三相浮空），这个开关决定回流桥臂是"常通"还是"同步斩波"。
        self.square_pwm = tk.StringVar(value=SQUARE_PWM_FROM_CODE[SQUARE_PWM_DEFAULT])
        # Same generated catalog as the cascade tier; no hard-coded bank index.
        self.bank = tk.StringVar(value=(BANKS[-1] if BANKS else ""))
        # DTC controls must exist for every mode, not only while a DTC
        # segment is displayed: the change trace below and _add_dtc_fields()
        # both read them unconditionally, while the widgets themselves are only
        # packed for DTC segments. Mirrors CascadeTierEditor.__init__.
        for key, default in DTC_DEFAULTS.items():
            if isinstance(default, bool):
                setattr(self, key, tk.BooleanVar(value=default))
            else:
                setattr(self, key, tk.StringVar(value=default))
        for key, default in CHM_DEFAULTS.items():
            setattr(self, key, tk.StringVar(value=default))
        self.dtc_geometry_hint = tk.StringVar(value="")
        # 磁链轨迹预览配置：默认跟随实际下发的 12c+6 边数，与固件几何一致。
        self.dtc_trajectory_style = tk.StringVar(value=DTC_EDGE_STYLES[0])
        self._dtc_preview_canvas = None
        self._dtc_preview_after_id = None
        self._sync_bank_family()
        self._update_dtc_geometry_hint()
        # DTC 预览只在 DTC 面板真正存在时绘制；批量回填会连续写十几个变量，
        # 合并到一次空闲回调，避免每个 trace 都同步重画整张轨迹。
        for var in (self.dtc_trajectory_style, self.dtc_fold_angle_deg,
                    self.dtc_flux_radius_norm, self.dtc_edges,
                    self.dtc_ratio_limit_1f, self.freq_start, self.freq_end):
            var.trace_add("write", lambda *_: self._schedule_dtc_preview())
        common = ttk.LabelFrame(self, text="频段", padding=4)
        common.pack(fill="x")
        ttk.Label(common, text="调制模式").grid(row=0, column=0, sticky="w", padx=3, pady=3)
        ttk.Combobox(common, textvariable=self.mode_var, values=list(MODE_LABELS.keys()),
                     state="readonly", width=16).grid(row=0, column=1, sticky="w", padx=3, pady=3)
        ttk.Label(common, text="基波起点 Hz").grid(row=0, column=2, sticky="w", padx=3, pady=3)
        ttk.Entry(common, textvariable=self.freq_start, width=12).grid(row=0, column=3, sticky="w", padx=3, pady=3)
        ttk.Label(common, text="基波终点 Hz").grid(row=0, column=4, sticky="w", padx=3, pady=3)
        ttk.Entry(common, textvariable=self.freq_end, width=12).grid(row=0, column=5, sticky="w", padx=3, pady=3)
        self.mode_var.trace_add("write", lambda *_: self._schedule_refresh())
        self.waveform.trace_add("write", lambda *_: self._schedule_refresh())
        self.detail = ttk.LabelFrame(self, text="模式参数", padding=4)
        self.detail.pack(fill="both", expand=True, pady=(4, 0))
        for var in (
            self.mode_var, self.freq_start, self.freq_end, self.carrier_mode, self.carrier_fixed,
            self.carrier_start, self.carrier_end, self.carrier_exp, self.waveform, self.ratio_mode,
            self.ratio_fixed, self.ratio_start, self.ratio_end, self.ratio_exp, self.ratio_limit,
            self.compensation, self.random_enabled, self.random_range, self.random_interval,
            self.hfi_enabled, self.hfi_frequency, self.hfi_amplitude,
            self.hfi_harmonic_proportional, self.hfi_amplitude_proportional,
            self.sync_ratio, self.bank, self.square_chop, self.square_pwm,
            *(getattr(self, key) for key in DTC_DEFAULTS),
            *(getattr(self, key) for key in CHM_DEFAULTS),
        ):
            var.trace_add("write", lambda *_: self._notify_change())
        self.refresh_fields()

    def _schedule_refresh(self):
        """合并同一轮 Tk 事件里的多次重建请求，且不在控件事件内部销毁它。"""
        if getattr(self, "_refresh_after_id", None):
            return
        try:
            self._refresh_after_id = self.after_idle(self._do_refresh)
        except tk.TclError:
            pass

    def _do_refresh(self):
        self._refresh_after_id = None
        try:
            if self.winfo_exists():
                self.refresh_fields()
        except tk.TclError:
            pass

    def _emit_change(self):
        self._notify_after_id = None
        if self.on_change and self.winfo_exists():
            try:
                self.on_change()
            except Exception:
                pass

    def _notify_change(self):
        # 输入一个数字只触发一次曲线重绘，避免连续按键时界面掉帧。
        if self.on_change is None or getattr(self, "_notify_after_id", None):
            return
        # 程序性导入（镜像、回读固件参数）不产生编辑事件，否则与
        # _on_strategy_editor_change 的镜像动作互相触发，形成 30 ms 自激回路。
        if getattr(self, "_importing_state", False):
            return
        try:
            self._notify_after_id = self.after(30, self._emit_change)
        except tk.TclError:
            pass

    def _detail_signature(self):
        """决定字段布局的变量集合；没变就不重建控件。"""
        mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        # DTC / 级联的字段依赖更多状态，保留原样全量重建。
        if mode not in ("ASYNC", "SYNC", "CHM", "SQUARE"):
            return None
        sig = [mode, str(self.ratio_mode.get()),
               "1" if self.random_enabled.get() else "0",
               "1" if self.hfi_enabled.get() else "0",
               "1" if self.hfi_harmonic_proportional.get() else "0"]
        if mode in ("ASYNC", "SYNC", "SQUARE"):
            sig.append(str(self.carrier_mode.get()))
        if mode == "SQUARE":
            sig.append(str(SQUARE_PWM_LABELS.get(self.square_pwm.get(), SQUARE_PWM_DEFAULT)))
            sig.append(SQUARE_CHOP_LABELS.get(self.square_chop.get(), "SYNC"))
        if mode == "CHM":
            sig += [str(self.chm_bank_family.get()), str(self.bank.get()),
                    "1" if self._is_ep_bank() else "0"]
        return tuple(sig)

    def _set_ratio_limit(self, value):
        self._setting_ratio_limit = True
        try:
            self.ratio_limit.set(value)
        finally:
            self._setting_ratio_limit = False

    def _reset_ratio_limit(self):
        """「取默认」按钮：恢复固件回读的原始上限，本机不保存任何默认上限。"""
        raw = getattr(self, "_firmware_ratio_limit", None)
        if raw is None:
            return
        _mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        _wf = self.waveform.get() if _mode in ("ASYNC", "SYNC") else ""
        self._set_ratio_limit(f"{ratio_limit_from_wire(raw, _mode, _wf):g}")
        self._ratio_limit_ctx = (_mode, _wf)
        self._notify_change()

    def _family_names(self):
        """当前策略族下的具体型号列表；目录未加载时退回到全部可见型号。"""
        return bank_names_for_family(self.chm_bank_family.get()) or ALT_BANKS or [""]

    def _is_ep_bank(self) -> bool:
        """当前开关角策略是否为 EP（解析式、带可调边缘角）家族。

        EDGE 是 EP 专属参数：CP 与查表策略都由固件按自身几何直接算角，
        没有这个可调量，因此界面上不该出现、报文里也不该追加。
        """
        name = str(self.bank.get() or "").strip().upper()
        bank_id = ALT_BANK_TO_ID.get(self.bank.get(), 65535)
        if bank_id != 65535:
            return bank_family(bank_id) == BANK_FAMILY_EP
        # 策略目录尚未从固件回读时 ALT_BANK_TO_ID 为空，此时按固件固定的
        # EP 型号表判断（EP9/EP7/EP5/EP3），而不是前缀匹配，避免误判查表策略。
        return name in bank_names_for_family(BANK_FAMILY_EP)

    def _sync_bank_family(self):
        """由当前 bank 反推两级选择器里的族，避免加载旧配置后显示错位。"""
        name = self.bank.get()
        bank_id = ALT_BANK_TO_ID.get(name, BANK_TO_ID.get(name))
        family = bank_family(bank_id) if bank_id is not None else BANK_FAMILY_LOOKUP
        if self.chm_bank_family.get() != family:
            self.chm_bank_family.set(family)
        names = self._family_names()
        if names and name not in names:
            self.bank.set(names[0])

    def _on_bank_family_changed(self):
        names = self._family_names()
        if names and self.bank.get() not in names:
            self.bank.set(names[0])
        self._schedule_refresh()

    def _dtc_edges_for_preview(self) -> tuple[int, str]:
        """返回 (实际边数, 说明)。AUTO 时按频段中点基波频率复现固件 resolve_folds()。"""
        text = str(self.dtc_edges.get()).strip().upper()
        if text in ("", "AUTO", "0"):
            try:
                fs, fe = float(self.freq_start.get()), float(self.freq_end.get())
            except (TypeError, ValueError):
                fs, fe = 0.0, 50.0
            freq = max(0.1, (fs + fe) / 2.0)
            ticks = DTC_TICKS_PER_SECOND / (freq * 10.0)
            folds = 0
            max_folds = (DTC_FIRMWARE_MAX_EDGES - 6) // 12
            for k in range(1, max_folds + 1):
                if (6 + 12 * k) * DTC_MIN_TICKS_PER_EDGE > ticks:
                    break
                folds = k
            edges = 6 + 12 * folds
            return edges, f"AUTO→约{edges}边(f≈{freq:g}Hz)"
        try:
            edges = int(float(text))
        except (TypeError, ValueError):
            return 18, "边数无效，按 18 边预览"
        if edges < 6:
            return 6, "边数下限为 6，按 6 边预览"
        if not dtc_edges_valid(edges):
            lower = 6 + 12 * ((edges - 6) // 12)
            upper = lower + 12
            nearest = lower if (edges - lower) <= (upper - edges) else upper
            return nearest, f"{edges} 不属于 12c+6 族，按最近 {nearest} 边预览"
        return edges, f"固定{edges}边"

    def _schedule_dtc_preview(self):
        if getattr(self, "_dtc_preview_after_id", None):
            return
        try:
            self._dtc_preview_after_id = self.after_idle(self._flush_dtc_preview)
        except tk.TclError:
            pass

    def _flush_dtc_preview(self):
        self._dtc_preview_after_id = None
        # 非 DTC 模式没有轨迹面板；canvas 已随上一轮面板重建销毁时也不画。
        canvas = getattr(self, "_dtc_preview_canvas", None)
        if canvas is None or not canvas.winfo_exists():
            return
        if MODE_LABELS.get(self.mode_var.get()) != "DTC":
            return
        self._update_dtc_geometry_hint()
        self._draw_dtc_trajectory()

    def _update_dtc_geometry_hint(self):
        try:
            fold = float(self.dtc_fold_angle_deg.get())
        except (TypeError, ValueError):
            self.dtc_geometry_hint.set("FOLD 请输入 1～20°；POLYGON_K 将由 FOLD 自动计算。")
            return
        if not 1.0 <= fold <= 20.0:
            self.dtc_geometry_hint.set("FOLD 允许范围为 1～20°；POLYGON_K = 1 − FOLD/60°。")
            return
        edges, note = self._dtc_edges_for_preview()
        fold_limit = dtc_geometry.max_fold_for_edges(edges)
        k = 1.0 - fold / 60.0
        extra = ""
        if edges > DTC_FIRMWARE_MAX_EDGES:
            extra = (f" 固件当前编译上限为 {DTC_FIRMWARE_MAX_EDGES} 边，将自动钳到该上限；"
                     "不会退回 18 边。")
        if fold > fold_limit:
            extra += f" FOLD 将被固件钳到 {fold_limit:.3f}° 以保持 {edges} 边可构造。"
        self.dtc_geometry_hint.set(
            f"当前 POLYGON_K = {k:.6f}（K = 1 − FOLD/60°）；{note}。"
            "固件按 FOLD + 边数用定点整数实时重建整张 12c+6 几何表并进入 DTC 滞环 ISR，"
            "上位机预览与固件同构，不再是单独的示意图形。"
            "无量纲基准半径 R_n 只改变轨迹尺度，最终尺度为 R_n×调制比 m。"
            "磁链边数填入具体值即为硬设置，严格按该边数重建（不受几何模式/频率覆盖）；"
            "只有填 AUTO 时才由几何模式/频率决定，高频允许自然坍缩为六脉冲。"
            "1/f 钳位为可选模式（默认关闭）。"
            "运行中修改几何参数后，停止并重新启动 DTC 生效。" + extra)

    def _draw_dtc_trajectory(self, canvas=None):
        """在 DTC 面板内实时绘制通用 12c+6 内折六边形族磁链轨迹预览。

        几何由 PC 端 dtc_geometry 生成，与固件 dtc.c::build_geometry() 同构；
        固件会用同一组 FOLD + 边数在 ISR 中重建真实轨迹，不是仅上位机预览。
        线协议只下发 DTCGEONORM 的 FOLD / 半径 / shape，不下发顶点表。
        """
        if canvas is not None:
            self._dtc_preview_canvas = canvas
        canvas = getattr(self, "_dtc_preview_canvas", None)
        if canvas is None:
            return
        try:
            w = int(canvas["width"]); h = int(canvas["height"])
        except (TypeError, tk.TclError):
            return
        canvas.delete("all")
        cx, cy, R = w // 2, h // 2, min(w, h) // 2 - 18

        # 参考圆（虚线）
        canvas.create_oval(cx - R, cy - R, cx + R, cy + R, outline="#bbbbbb", dash=(3, 3))

        style_disp = self.dtc_trajectory_style.get()
        try:
            fold = float(self.dtc_fold_angle_deg.get())
        except ValueError:
            fold = 10.0
        try:
            radius = float(self.dtc_flux_radius_norm.get())
        except ValueError:
            radius = 1.0
        # "跟随设置" 直接用固件实际边数；其余为手动对比用的固定形状。
        kind = None
        edges = None
        label = style_disp
        if style_disp.startswith("跟随"):
            edges, note = self._dtc_edges_for_preview()
            label = f"内折{edges}边 · {note}"
        elif style_disp.startswith("六边形"):
            kind, label = "HEX", "六边形(6边)"
        elif style_disp.startswith("圆"):
            kind, label = "CIRCLE", "圆形磁链(SVPWM 矢量合成)"
        elif style_disp.startswith("内折"):
            digits = "".join(ch for ch in style_disp if ch.isdigit())
            edges = int(digits) if digits else 18
            label = f"内折{edges}边"
        else:
            kind, label = "FOLDED18", "内折十八边(DTC)"
        if edges is not None:
            # 与固件一致：为保持 (c+1)·FOLD < 60°，高边数时钳制 FOLD。
            fold = min(fold, dtc_geometry.max_fold_for_edges(edges))
        try:
            # 预览以半径=1 绘制（避免 R>1 时溢出画布），真实半径在标题中标注。
            verts = (dtc_geometry.build_flux_trajectory(edges=edges, fold_deg=fold, radius=1.0)
                     if edges is not None else
                     dtc_geometry.build_flux_trajectory(kind, fold_deg=fold, radius=1.0))
        except Exception:
            verts = []
        vertex_count = edges if edges is not None else len(verts)

        pts = []
        seen = set()
        for vx, vy in verts:
            # 去除相邻边共享的角点重复，避免画零长边、并精确计数。
            key = (round(vx, 4), round(vy, 4))
            if key in seen:
                continue
            seen.add(key)
            pts.append(cx + vx * R)
            pts.append(cy - vy * R)  # 画布 y 轴向下，取反
        if len(pts) >= 6:
            canvas.create_polygon(pts, outline="#b42318", fill="", width=2)
            for i in range(0, len(pts), 2):
                canvas.create_oval(pts[i] - 2, pts[i + 1] - 2,
                                   pts[i] + 2, pts[i + 1] + 2, fill="#1769aa")
        canvas.create_text(cx, h - 8,
                           text=f"{label}（{vertex_count} 顶点，R={radius:.2f}）",
                           fill="#333333")

    def set_editable(self, editable):
        self.editable = bool(editable)

        def walk(widget):
            try:
                if isinstance(widget, ttk.Entry):
                    widget.configure(state="normal" if editable else "disabled")
                elif isinstance(widget, ttk.Combobox):
                    widget.configure(state="readonly" if editable else "disabled")
                elif isinstance(widget, (ttk.Button, ttk.Checkbutton)):
                    widget.configure(state="normal" if editable else "disabled")
            except tk.TclError:
                pass
            for child in widget.winfo_children():
                walk(child)
        walk(self)

    def add_field(self, row, col, label, variable, kind="entry", values=None, width=16):
        ttk.Label(self.detail, text=label).grid(row=row, column=col * 2, sticky="w", padx=3, pady=3)
        if kind == "combo":
            w = ttk.Combobox(self.detail, textvariable=variable, values=values or [], state="readonly", width=width)
        elif kind == "check":
            w = ttk.Checkbutton(self.detail, variable=variable, text="启用", command=self._schedule_refresh)
        else:
            w = ttk.Entry(self.detail, textvariable=variable, width=width)
        if kind == "combo":
            w.bind("<<ComboboxSelected>>", lambda _event: self._schedule_refresh())
        w.grid(row=row, column=col * 2 + 1, sticky="w", padx=3, pady=3)
        return w

    def _add_ratio_fields(self, row):
        if RATIO_LABELS.get(self.ratio_mode.get()) == "FIXED":
            self.add_field(row, 0, "固定调制比 m (≥0，可过调制)", self.ratio_fixed)
            row += 1
        else:
            self.add_field(row, 0, "调制比起点 m (≥0)", self.ratio_start)
            self.add_field(row, 1, "调制比终点 m (≥0)", self.ratio_end)
            row += 1
            self.add_field(row, 0, "调制比变化指数", self.ratio_exp)
            row += 1
        self.add_field(row, 0, "调制比补偿值", self.compensation)
        # 调制比上限：按等效电压比输入（SPWM 正弦满调制 = 1），默认取当前
        # 模式的物理极限；THI 在发送时折算为固件原始 m。方波的极限是
        # m = 1.273（≈4/pi），对应满占空比 D = 1。
        self.add_field(row, 1, "调制比上限（等效电压比，默认=模式极限）", self.ratio_limit)
        ttk.Button(self.detail, text="取默认", width=7,
                   command=self._reset_ratio_limit).grid(row=row, column=4, sticky="w", padx=(0, 3))
        row += 1
        ttk.Label(self.detail, foreground="#666666", text=(
            "各模式默认极限：SPWM/DPWM 1.000，THI_SINE 1.155，THI_TRIANGLE 1.131，"
            "开关角/方波 1.273，DTC 1.233。"
            "THI 波形在固件内已归一化到峰值 1.0，下发时自动折算为原始 m（界面 1.155 → 固件 1.000）；"
            "起点/终点/固定值仍是固件原始 m（THI 填 1.000 即等效 1.155）。"),
            wraplength=900).grid(row=row, column=0, columnspan=2, sticky="w", padx=3, pady=2)
        return row + 1

    def _add_dtc_fields(self, row):
        self.add_field(row, 0, "环宽来源", self.dtc_source, "combo",
                       ["MODULATION", "FIXED_LOOP_WIDTH_MICROSECONDS"], 30)
        self.add_field(row, 1, "基础环宽 μs", self.dtc_width_us)
        row += 1
        self.add_field(row, 0, "环宽平滑", self.dtc_smoothing, "check")
        self.add_field(row, 1, "环宽低通", self.dtc_lowpass, "check")
        row += 1
        self.add_field(row, 0, "采样保持", self.dtc_sample_hold, "check")
        self.add_field(row, 1, "延迟模式", self.dtc_delay_mode, "combo",
                       ["OFF", "FREQUENCY", "MODULATION", "BOTH"], 18)
        row += 1
        self.add_field(row, 0, "延迟时间 s", self.dtc_delay_s)
        self.add_field(row, 1, "环宽低通时间 s", self.dtc_lowpass_s)
        row += 1
        self.add_field(row, 0, "环宽调度刷新 Hz（默认 4）", self.dtc_updates_per_second)
        row += 1
        self.add_field(row, 0, "频率环宽曲线", self.dtc_curve_enabled, "check")
        row += 1
        if self.dtc_curve_enabled.get():
            self.add_field(row, 0, "频率曲线 Y1", self.dtc_curve_y1)
            self.add_field(row, 1, "频率曲线 Y2", self.dtc_curve_y2)
            row += 1
            self.add_field(row, 0, "频率曲线指数", self.dtc_curve_exp)
            row += 1
        self.add_field(row, 0, "调制比幂函数曲线", self.dtc_mpow_enabled, "check")
        row += 1
        if self.dtc_mpow_enabled.get():
            self.add_field(row, 0, "幂指数 A", self.dtc_mpow_a)
            self.add_field(row, 1, "调制比 X1", self.dtc_mpow_x1)
            row += 1
            self.add_field(row, 0, "调制比 X2", self.dtc_mpow_x2)
            self.add_field(row, 1, "输出 Y1", self.dtc_mpow_y1)
            row += 1
            self.add_field(row, 0, "输出 Y2", self.dtc_mpow_y2)
            row += 1
        self.add_field(row, 0, "预热环宽", self.dtc_prewarm, "check")
        row += 1
        self.add_field(row, 0, "几何模式（提供的几种方式）", self.dtc_geometry_mode, "combo",
                       DTC_GEOMETRY_MODE_LABELS, 30)
        row += 1
        self.add_field(row, 0, "磁链边数（可编辑：AUTO 或任意 6+12c）", self.dtc_edges,
                       "entry", width=18)
        self.add_field(row, 1, "1/f 钳位（可选，默认关闭）", self.dtc_ratio_limit_1f, "check")
        row += 1
        self.add_field(row, 0, "1/f 降低拐点标定 K（拐点频率≈K/10000 Hz）", self.dtc_flux_track_limit)
        self.add_field(row, 1, "内折折角 FOLD（°，1～20）", self.dtc_fold_angle_deg)
        row += 1
        self.add_field(row, 0, "无量纲轨迹基准半径 R（默认1.0 n.u.）", self.dtc_flux_radius_norm)
        row += 1
        ttk.Label(self.detail, text=(
            "磁链边数可填任意 12c+6（6/18/30/42/54/66/…）或 AUTO："
            "填入具体边数即为硬设置，固件严格按该边数重建几何（不受几何模式与频率覆盖）；"
            "填 AUTO 时才由几何模式/基波频率决定边数。"),
            wraplength=900).grid(row=row, column=0, columnspan=4, sticky="w", padx=3, pady=2)
        row += 1

        # 磁链轨迹预览：与固件 dtc.c::build_geometry() 同构的 6/18 几何。
        preview = ttk.LabelFrame(self.detail, text="磁链轨迹预览（六边形/十八边形）", padding=4)
        preview.grid(row=row, column=0, columnspan=4, sticky="w", padx=3, pady=4)
        row += 1
        ttk.Label(preview, text="轨迹形状").grid(row=0, column=0, sticky="w", padx=3, pady=2)
        shape_cb = ttk.Combobox(preview, textvariable=self.dtc_trajectory_style,
                                values=DTC_EDGE_STYLES,
                                state="readonly", width=28)
        shape_cb.grid(row=0, column=1, sticky="w", padx=3, pady=2)
        shape_cb.bind("<<ComboboxSelected>>", lambda _e: self._schedule_dtc_preview())
        canvas = tk.Canvas(preview, width=320, height=240, bg="#ffffff",
                           relief="sunken", borderwidth=1)
        canvas.grid(row=1, column=0, columnspan=2, sticky="w", padx=3, pady=3)
        self._dtc_preview_canvas = canvas
        self._draw_dtc_trajectory(canvas)

        ttk.Label(self.detail, textvariable=self.dtc_geometry_hint,
            wraplength=900).grid(row=row, column=0, columnspan=4, sticky="w", padx=3, pady=4)
        return row + 1

    def _dtc_values(self):
        return {key: getattr(self, key) for key in DTC_DEFAULTS}

    def refresh_fields(self):
        self._sync_bank_family()
        # 面板上的参数值只有两个来源：固件回读的 ASEG/DSEG 行，或用户手工输入。
        # 上位机不为任何模式预置默认值，切换模式也不改写已有数值（否则回读值
        # 会在一次 refresh 后被本地常量悄悄覆盖）。这里只做等效电压比与固件
        # 原始 m 之间的显示口径换算，物理量本身不变。
        _mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        _wf = self.waveform.get() if _mode in ("ASYNC", "SYNC") else ""
        _prev_mode, _prev_wf = getattr(self, "_ratio_limit_ctx", (_mode, _wf))
        if (not getattr(self, "_importing_state", False) and _prev_mode == _mode
                and _prev_wf != _wf):
            try:
                _raw = ratio_limit_to_wire(float(self.ratio_limit.get()), _prev_mode, _prev_wf)
                self._set_ratio_limit(f"{ratio_limit_from_wire(_raw, _mode, _wf):g}")
            except (TypeError, ValueError):
                pass
        self._ratio_limit_ctx = (_mode, _wf)
        sig = self._detail_signature()
        if sig is not None and self._detail_built and sig == self._detail_sig:
            # 只是字段内容变化，布局不变：保留现有控件，避免闪烁与掉帧。
            self._notify_change()
            return

        saved_tiers = getattr(self, "_pending_cascade_states", None)
        if saved_tiers is None:
            saved_tiers = ([tier.export_state() for tier in self.cascade_tiers]
                           if self.cascade_tiers else getattr(self, "_cascade_state_cache", []))
        saved_tiers = list(saved_tiers)
        self._cascade_state_cache = saved_tiers
        self._pending_cascade_states = None
        for tier in self.cascade_tiers:
            try:
                tier.destroy()
            except tk.TclError:
                pass
        self.cascade_tiers = []
        for w in self.detail.winfo_children():
            w.destroy()
        mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        row = 0
        if mode == "ASYNC":
            self.add_field(row, 0, "载波模式", self.carrier_mode, "combo", list(CARRIER_LABELS.keys()), 20)
            row += 1
            if CARRIER_LABELS.get(self.carrier_mode.get()) == "FIXED":
                self.add_field(row, 0, "固定载波 Hz", self.carrier_fixed)
                row += 1
            else:
                self.add_field(row, 0, "载波起点 Hz", self.carrier_start)
                self.add_field(row, 1, "载波终点 Hz", self.carrier_end)
                row += 1
                self.add_field(row, 0, "载波变化指数", self.carrier_exp)
                row += 1
            self.add_field(row, 0, "参考波形", self.waveform, "combo", WAVEFORMS, 24)
            row += 1
            self.add_field(row, 0, "调制比模式", self.ratio_mode, "combo", list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
            self.add_field(row, 0, "随机载波", self.random_enabled, "check")
            row += 1
            if self.random_enabled.get():
                self.add_field(row, 0, "随机范围 ±Hz", self.random_range)
                self.add_field(row, 1, "更新间隔 ms(≥0.05)", self.random_interval)
                row += 1
            self.add_field(row, 0, "高频注入 HFI", self.hfi_enabled, "check")
            row += 1
            if self.hfi_enabled.get():
                self.add_field(row, 0, "谐波阶次 / 比例系数" if self.hfi_harmonic_proportional.get() else "注入频率 Hz", self.hfi_frequency)
                self.add_field(row, 1, "注入幅度（0～2）", self.hfi_amplitude)
                row += 1
                self.add_field(row, 0, "频率比例 / 谐波模式", self.hfi_harmonic_proportional, "check")
                self.add_field(row, 1, "幅度随调制比缩放", self.hfi_amplitude_proportional, "check")
                row += 1
                ttk.Label(self.detail,
                    text="独立启用开关；注入频率受实际载波采样率限制，建议载波频率明显高于注入频率。",
                    wraplength=820).grid(row=row, column=0, columnspan=4, sticky="w", padx=3, pady=3)
        elif mode == "SYNC":
            self.add_field(row, 0, "同步载波比（整数 ≥ 2）", self.sync_ratio)
            row += 1
            self.add_field(row, 0, "参考波形", self.waveform, "combo", WAVEFORMS, 24)
            row += 1
            self.add_field(row, 0, "调制比模式", self.ratio_mode, "combo", list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
        elif mode == "CHM":
            family_cb = self.add_field(row, 0, "策略族（先选族）", self.chm_bank_family,
                                       "combo", list(BANK_FAMILIES), 22)
            family_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_bank_family_changed())
            row += 1
            bank_cb = self.add_field(row, 0, "具体策略", self.bank, "combo", self._family_names(), 24)
            # 切换具体策略会改变 CP/EP 身份，EP 专属参数要随之出现或消失。
            bank_cb.bind("<<ComboboxSelected>>", lambda _e: self._schedule_refresh())
            row += 1
            if self._is_ep_bank():
                # EDGE 只对 EP 有意义：CP 与查表策略没有这个可调量，非 EP 的
                # 开关角频段不再显示本行，报文里也不追加 EDGE=。
                self.add_field(row, 0, "EP 边缘角 EDGE（°，0～30）", self.chm_ep_edge_deg)
                row += 1
                ttk.Label(self.detail, text=(
                    "EP 为解析式开关角策略，边缘角由固件按 EDGE 实时计算；"
                    "EDGE=<deg> 作为可选字段附加在本 CHM 频段参数行末尾。"
                    "CP 与查表策略不使用该参数，级联子策略暂不支持 EDGE。"),
                    wraplength=900).grid(row=row, column=0, columnspan=4, sticky="w", padx=3, pady=2)
                row += 1
            self.add_field(row, 0, "调制比模式", self.ratio_mode, "combo", list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
        elif mode == "DTC":
            self.add_field(row, 0, "调制比模式", self.ratio_mode, "combo", list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
            row = self._add_dtc_fields(row)
        elif mode == "SQUARE":
            # 两个开关：载波来源（同步倍频 / 独立频率）与"拓扑 + 续流方式"。
            # 后者三档：0/1 是 120° 浮空下的二极管续流与同步整流，2 换成
            # 180° 三桥臂同时斩波（拓扑本身改变，不只是续流路径）。
            self.add_field(row, 0, "载波来源", self.square_chop, "combo",
                           list(SQUARE_CHOP_LABELS.keys()), 16)
            self.add_field(row, 1, "续流方式", self.square_pwm, "combo",
                           list(SQUARE_PWM_LABELS.keys()), 24)
            row += 1
            chop = SQUARE_CHOP_LABELS.get(self.square_chop.get(), "SYNC")
            if chop == "ASYNC":
                # 独立斩波频率：频率来源与异步调制完全一致（恒定 / 随基波变化）。
                self.add_field(row, 0, "斩波频率来源", self.carrier_mode, "combo",
                               list(CARRIER_LABELS.keys()), 20)
                row += 1
                if CARRIER_LABELS.get(self.carrier_mode.get()) == "FIXED":
                    self.add_field(row, 0, "斩波频率 Hz", self.carrier_fixed)
                    row += 1
                else:
                    self.add_field(row, 0, "斩波起点 Hz", self.carrier_start)
                    self.add_field(row, 1, "斩波终点 Hz", self.carrier_end)
                    row += 1
                    self.add_field(row, 0, "斩波变化指数", self.carrier_exp)
                    row += 1
            else:
                self.add_field(row, 0, "每步脉冲数", self.sync_ratio)
                row += 1
            self.add_field(row, 0, "调制比模式", self.ratio_mode, "combo",
                           list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
            if chop == "ASYNC":
                self.add_field(row, 0, "随机斩波", self.random_enabled, "check")
                row += 1
                if self.random_enabled.get():
                    self.add_field(row, 0, "随机范围 ±Hz", self.random_range)
                    self.add_field(row, 1, "更新间隔 ms", self.random_interval)
                    row += 1
        else:
            self.add_field(row, 0, "级联基础调制比模式", self.ratio_mode, "combo", list(RATIO_LABELS.keys()), 20)
            row += 1
            row = self._add_ratio_fields(row)
            buttons = ttk.Frame(self.detail)
            buttons.grid(row=row, column=0, columnspan=6, sticky="w", pady=4)
            row += 1
            ttk.Button(buttons, text="添加级联策略段", command=self.add_cascade_tier).pack(side="left", padx=3)
            ttk.Button(buttons, text="删除选中级联策略段", command=self.delete_cascade_tier).pack(side="left", padx=3)
            self.cascade_notebook = ttk.Notebook(self.detail)
            self.cascade_notebook.grid(row=row, column=0, columnspan=8, sticky="nsew", pady=3)
            for i, tier_state in enumerate(saved_tiers):
                tier = CascadeTierEditor(self.cascade_notebook, i, self._notify_change)
                tier.import_state(tier_state)
                self.cascade_tiers.append(tier)
                self.cascade_notebook.add(tier, text=f"级联策略 {i + 1}")
            self.detail.grid_rowconfigure(row, weight=1)
        self._detail_sig = sig
        self._detail_built = True
        self._notify_change()

    def add_cascade_tier(self):
        app = self.winfo_toplevel()
        owner = getattr(app, "editors", [])
        if self not in owner:
            owner = getattr(app, "decel_editors", [])
        total = sum(len(ed.cascade_tiers) for ed in owner)
        if total >= MAX_DEVICE_CASCADE_TIERS:
            messagebox.showwarning("级联策略容量",
                f"该方向的级联策略已达到固件 SRAM 预算上限 {MAX_DEVICE_CASCADE_TIERS} 条；可删除不需要的策略后再添加。")
            return
        tier = CascadeTierEditor(self.cascade_notebook if hasattr(self, "cascade_notebook") else self.detail,
                                 len(self.cascade_tiers), self._notify_change)
        self.cascade_tiers.append(tier)
        self._schedule_refresh()
        self._notify_change()

    def delete_cascade_tier(self):
        if not self.cascade_tiers:
            return
        try:
            selected = self.cascade_notebook.index(self.cascade_notebook.select())
        except Exception:
            selected = len(self.cascade_tiers) - 1
        tier = self.cascade_tiers.pop(max(0, min(selected, len(self.cascade_tiers) - 1)))
        tier.destroy()
        self._pending_cascade_states = [t.export_state() for t in self.cascade_tiers]
        self._schedule_refresh()
        self._notify_change()

    def export_state(self):
        names = ("mode_var", "freq_start", "freq_end", "carrier_mode", "carrier_fixed", "carrier_start", "carrier_end",
                 "carrier_exp", "waveform", "ratio_mode", "ratio_fixed", "ratio_start", "ratio_end", "ratio_exp",
                 "ratio_limit", "compensation", "random_enabled", "random_range", "random_interval",
                 "hfi_enabled", "hfi_frequency", "hfi_amplitude", "hfi_harmonic_proportional",
                 "hfi_amplitude_proportional", "sync_ratio", "bank", "square_chop",
                 "square_pwm",
                 *DTC_DEFAULTS.keys(), *CHM_DEFAULTS.keys())
        state = {name: getattr(self, name).get() for name in names}
        state["cascade_tiers"] = [x.export_state() for x in self.cascade_tiers]
        state[APK_EXT_KEY] = dict(self.extras)
        return state

    def import_state(self, state):
        # 早期配置把 DTC 段写成「十八边形磁链滞环」；统一规范成 DTC 标签，
        # 避免旧配置回退显示成异步调制。
        if state.get("mode_var") in ("十八边形磁链滞环（DTC）", "FOLDED18", "十八边形磁链滞环"):
            state = dict(state)
            state["mode_var"] = MODE_FROM_CODE["DTC"]
        # 方波斩波曾经分三档（固定/自动/同步）；现在只有独立频率/同步倍频
        # 两档，旧的“固定斩波”“自动斩波”统一折成独立频率，频率来源由
        # carrier_mode 决定。
        _old_chop = state.get("square_chop")
        if _old_chop in ("固定斩波（恒定频率）", "自动斩波（频率随基波变化）"):
            state = dict(state)
            state["carrier_mode"] = CARRIER_FROM_CODE[
                "FIXED" if _old_chop.startswith("固定") else "AUTO"]
            state["square_chop"] = SQUARE_CHOP_FROM_CODE["ASYNC"]
        elif _old_chop in ("同步斩波（每 60° 脉冲固定次数）", "异步斩波（恒定或随基波变化）"):
            # 带括号后缀的旧标签：只改标签，参数原样保留。
            state = dict(state)
            state["square_chop"] = SQUARE_CHOP_FROM_CODE[
                "SYNC" if _old_chop.startswith("同步") else "ASYNC"]
        elif _old_chop in ("同步斩波", "异步斩波"):
            # 上一版的两个标签：语义是载波来源，直接映射到新标签。
            state = dict(state)
            state["square_chop"] = SQUARE_CHOP_FROM_CODE[
                "SYNC" if _old_chop.startswith("同步") else "ASYNC"]
        if "square_pwm" not in state:
            # 新增的续流开关：旧状态一律按 120° 浮空 + 二极管续流的经典形态。
            state = dict(state)
            state["square_pwm"] = SQUARE_PWM_FROM_CODE[SQUARE_PWM_DEFAULT]
        self.extras = dict(state.get(APK_EXT_KEY) or {})
        tiers_state = state.get("cascade_tiers", [])
        self._importing_state = True
        try:
            for name, value in state.items():
                if name in ("cascade_tiers", APK_EXT_KEY):
                    continue
                if hasattr(self, name):
                    getattr(self, name).set(value)
        finally:
            self._importing_state = False
        for tier in self.cascade_tiers:
            try:
                tier.destroy()
            except tk.TclError:
                pass
        self.cascade_tiers = []
        self._pending_cascade_states = list(tiers_state)
        # 导入的 ratio_limit 已是等效电压比口径：登记口径，避免 refresh_fields
        # 把它当成上一个模式的数值再换算一次。
        _mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        self._ratio_limit_ctx = (_mode, self.waveform.get() if _mode in ("ASYNC", "SYNC") else "")
        self._sync_bank_family()
        self._schedule_refresh()
        self._notify_change()

    def _append_square_chop(self, parts):
        """方波斩波块：SYNC,<N> 或 ASYNC[,<start>,<end>,<exp>]。

        SYNC 的 N 是每电周期的斩波脉冲数，与同步调制的载波比同口径，纯六步
        就是 SYNC,60。ASYNC 直接给斩波频率（Hz×10）：恒定形式只有一个值，
        随基波变化时给起止频率与指数，与异步载波的字段口径完全一致。
        返回实际使用的斩波方式代码，供调用方决定是否追加随机块。
        """
        chop = SQUARE_CHOP_LABELS.get(self.square_chop.get(), "SYNC")
        if chop == "ASYNC":
            if CARRIER_LABELS.get(self.carrier_mode.get()) == "FIXED":
                hz = scaled(self.carrier_fixed.get(), FREQ_SCALE, "斩波频率")
                if not 1 <= hz <= CARRIER_MAX_X10:
                    raise ValueError("斩波频率必须在 0.1～100000 Hz")
                parts += ["ASYNC", str(hz)]
            else:
                start = scaled(self.carrier_start.get(), FREQ_SCALE, "斩波起点")
                end = scaled(self.carrier_end.get(), FREQ_SCALE, "斩波终点")
                exp = scaled(self.carrier_exp.get(), EXP_SCALE, "斩波变化指数")
                if not (1 <= start <= CARRIER_MAX_X10 and 1 <= end <= CARRIER_MAX_X10
                        and 1 <= exp <= 100000):
                    raise ValueError("自动斩波参数超出范围（斩波 0.1～100000 Hz）")
                parts += ["ASYNC", str(start), str(end), str(exp)]
        else:
            try:
                chops = int(str(self.sync_ratio.get()).strip())
            except (TypeError, ValueError) as exc:
                raise ValueError("斩波脉冲数必须是整数") from exc
            if not 1 <= chops <= SQUARE_MAX_PULSES_PER_STEP:
                raise ValueError(f"每步脉冲数必须在 1～{SQUARE_MAX_PULSES_PER_STEP}")
            parts += ["SYNC", str(chops)]
        return chop

    def _append_ratio(self, parts):
        # 行末的 ratio 字段是调制比上限：固件在 Modifiy_ApplyOutputScale /
        # ApplyRatioMultiplier 的末端对它钳位，方波以外的所有模式都生效。
        # 旧版本这里写死通信上限，导致界面上的值改了也不下发。
        mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        wf = self.waveform.get() if mode in ("ASYNC", "SYNC") else ""
        # 界面上限用等效电压比，固件钳位收的是原始 m：THI 需按波形增益折算。
        limit = scaled(self.ratio_limit.get(), RATIO_SCALE, "调制比上限")
        raw_limit = ratio_limit_to_wire(limit / RATIO_SCALE, mode, wf)
        limit = int(round(raw_limit * RATIO_SCALE))
        if not 0 <= limit <= RATIO_WIRE_MAX_SCALED:
            raise ValueError("调制比上限必须大于等于 0，且在通信数值范围内")
        if RATIO_LABELS[self.ratio_mode.get()] == "FIXED":
            fixed = scaled(self.ratio_fixed.get(), RATIO_SCALE, "固定调制比")
            if not 0 <= fixed <= RATIO_WIRE_MAX_SCALED:
                raise ValueError("调制比必须大于等于 0，且在通信数值范围内")
            parts += ["FIXED", str(fixed), str(limit)]
        else:
            start = scaled(self.ratio_start.get(), RATIO_SCALE, "调制比起点")
            end = scaled(self.ratio_end.get(), RATIO_SCALE, "调制比终点")
            exp = scaled(self.ratio_exp.get(), EXP_SCALE, "调制比指数")
            if not (0 <= start <= RATIO_WIRE_MAX_SCALED and 0 <= end <= RATIO_WIRE_MAX_SCALED and 1 <= exp <= 100_000):
                raise ValueError("调制比必须大于等于 0，且在通信数值范围内")
            parts += ["AUTO", str(start), str(end), str(exp), str(limit)]
        comp = scaled(self.compensation.get(), RATIO_SCALE, "调制比补偿")
        if not -RATIO_WIRE_MAX_SCALED <= comp <= RATIO_WIRE_MAX_SCALED:
            raise ValueError("调制比补偿超出通信数值范围")
        parts.append(str(comp))

    def to_protocol_line(self, tag="SEG"):
        if tag not in ("SEG", "ASEG", "DSEG"):
            raise ValueError("未知参数表类型")
        mode = MODE_LABELS[self.mode_var.get()]
        fs = scaled(self.freq_start.get(), FREQ_SCALE, "频段起点")
        fe = scaled(self.freq_end.get(), FREQ_SCALE, "频段终点")
        if fs < 0 or fe <= fs or fe > FREQ_MAX_X10:
            raise ValueError(f"频段 {self.index + 1} 必须满足 0 ≤ 起点 < 终点 ≤ 20000 Hz")
        if mode == "DTC" and fe > 4000:
            # 44.1 kHz 控制节拍下 18 条边按每边 6 拍算可撑到 408 Hz；再高会退化到
            # 六边形（每半周 3 脉冲）。固件 DTC_MAX_FREQUENCY_X10 与之同值。
            raise ValueError("DTC 基波频率上限为 400 Hz（44.1 kHz 控制节拍下 18 边几何的上限）")
        parts = [tag, str(self.index), mode, str(fs), str(fe)]
        if mode == "ASYNC":
            cm = CARRIER_LABELS[self.carrier_mode.get()]
            parts.append(cm)
            if cm == "FIXED":
                x = scaled(self.carrier_fixed.get(), FREQ_SCALE, "固定载波")
                if not 1 <= x <= CARRIER_MAX_X10:
                    raise ValueError("固定载波必须在 0.1～100000 Hz")
                parts.append(str(x))
            else:
                a = scaled(self.carrier_start.get(), FREQ_SCALE, "载波起点")
                b = scaled(self.carrier_end.get(), FREQ_SCALE, "载波终点")
                e = scaled(self.carrier_exp.get(), EXP_SCALE, "载波指数")
                if not (1 <= a <= CARRIER_MAX_X10 and 1 <= b <= CARRIER_MAX_X10 and 1 <= e <= 100000):
                    raise ValueError("自动载波参数超出范围（载波 0.1～100000 Hz）")
                parts += [str(a), str(b), str(e)]
            parts.append(str(WAVEFORM_TO_ID[self.waveform.get()]))
            self._append_ratio(parts)
            parts.append("1" if self.random_enabled.get() else "0")
            if self.random_enabled.get():
                rr = scaled(self.random_range.get(), FREQ_SCALE, "随机载波范围")
                ri = scaled(self.random_interval.get(), INTERVAL_SCALE, "随机载波间隔")
                if not 0 <= rr <= RANDOM_AMPLITUDE_MAX_X10 or not RANDOM_INTERVAL_MIN_US <= ri <= RANDOM_INTERVAL_MAX_US:
                    raise ValueError("随机载波参数超出范围（幅度 <20000 Hz，间隔 0.05～65535 ms）")
                parts += [str(rr), str(ri)]
        elif mode == "SYNC":
            sync = int(self.sync_ratio.get())
            if not 2 <= sync <= 65535:
                raise ValueError("同步载波比必须在 2～65535")
            parts += [str(sync), str(WAVEFORM_TO_ID[self.waveform.get()])]
            self._append_ratio(parts)
        elif mode == "CHM":
            bank_id = ALT_BANK_TO_ID.get(self.bank.get(), 65535)
            parts.append(str(bank_id))
            self._append_ratio(parts)
            # EDGE 是 EP 专属可选字段：固件行没回读该字段时保持未读取，
            # 下发时不附加，固件按旧布局解析，不用本机默认值替代。
            edge_text = str(self.chm_ep_edge_deg.get()).strip()
            if self._is_ep_bank() and edge_text:
                try:
                    edge = int(round(float(edge_text)))
                except (TypeError, ValueError) as exc:
                    raise ValueError("EP 边缘角 EDGE 必须是 0～30 的整数") from exc
                if not 0 <= edge <= 30:
                    raise ValueError("EP 边缘角 EDGE 必须为 0～30°")
                parts.append(f"EDGE={edge}")
        elif mode == "DTC":
            offset = float(self.compensation.get())
            if RATIO_LABELS.get(self.ratio_mode.get()) == "FIXED":
                values = [float(self.ratio_fixed.get())]
            else:
                values = [float(self.ratio_start.get()), float(self.ratio_end.get())]
            if any((value + offset) < 0.0 or (value + offset) > 2.0 for value in values):
                raise ValueError("DTC 调制比（含补偿）必须在 0～2.0 之间")
            self._append_ratio(parts)
            parts += _dtc_protocol_fields(self._dtc_values())
        elif mode == "SQUARE":
            # 续流方式是紧跟模式名的纯数字字段，取值与 VESC pwm_mode 一致。
            parts.append(str(SQUARE_PWM_LABELS.get(self.square_pwm.get(), SQUARE_PWM_DEFAULT)))
            chop = self._append_square_chop(parts)
            self._append_ratio(parts)
            if chop == "ASYNC":
                parts.append("1" if self.random_enabled.get() else "0")
                if self.random_enabled.get():
                    rr = scaled(self.random_range.get(), FREQ_SCALE, "随机斩波范围")
                    ri = scaled(self.random_interval.get(), INTERVAL_SCALE, "随机斩波间隔")
                    if not 0 <= rr <= RANDOM_AMPLITUDE_MAX_X10 or not RANDOM_INTERVAL_MIN_US <= ri <= RANDOM_INTERVAL_MAX_US:
                        raise ValueError("随机斩波参数超出范围（幅度 <20000 Hz，间隔 0.05～65535 ms）")
                    parts += [str(rr), str(ri)]
        elif mode == "CASCADE":
            self._append_ratio(parts)
            if not self.cascade_tiers:
                raise ValueError(f"级联频段 {self.index + 1} 至少需要一条级联策略")
            if len(self.cascade_tiers) > MAX_DEVICE_CASCADE_TIERS:
                raise ValueError("级联策略超过固件 SRAM 预算")
            seen = []
            for tier in self.cascade_tiers:
                fields = tier.to_protocol_fields("A", 0, self.index, tier.local_index).split(",")
                lo, hi = int(fields[6]), int(fields[7])
                if seen and lo < seen[-1][1]:
                    raise ValueError("级联策略调制比区间不得重叠，按下限从低到高排列")
                seen.append((lo, hi))
        parts += _hfi_protocol_fields(self.hfi_enabled.get(), self.hfi_frequency.get(),
            self.hfi_amplitude.get(), self.hfi_harmonic_proportional.get(),
            self.hfi_amplitude_proportional.get(), mode=mode)
        return ",".join(parts)

    def load_protocol_line(self, line):
        t = line.strip().split(",")
        if len(t) < 5 or t[0] not in ("ASEG", "DSEG", "SEG") or int(t[1]) != self.index:
            raise ValueError(f"无法解析频段数据：{line}")
        mode = t[2]
        self.mode_var.set(MODE_FROM_CODE[mode])
        self.freq_start.set(unscale(t[3], FREQ_SCALE))
        self.freq_end.set(unscale(t[4], FREQ_SCALE))
        pos = 5
        if mode == "ASYNC":
            cm = t[pos]
            pos += 1
            self.carrier_mode.set(CARRIER_FROM_CODE[cm])
            if cm == "FIXED":
                self.carrier_fixed.set(unscale(t[pos], FREQ_SCALE))
                pos += 1
            else:
                self.carrier_start.set(unscale(t[pos], FREQ_SCALE))
                self.carrier_end.set(unscale(t[pos + 1], FREQ_SCALE))
                self.carrier_exp.set(unscale(t[pos + 2], EXP_SCALE))
                pos += 3
            self.waveform.set(WAVEFORM_FROM_ID[int(t[pos])])
            pos += 1
            pos = self._load_ratio(t, pos)
            enabled = int(t[pos])
            pos += 1
            self.random_enabled.set(enabled == 1)
            if enabled:
                self.random_range.set(unscale(t[pos], FREQ_SCALE))
                self.random_interval.set(unscale(t[pos + 1], INTERVAL_SCALE))
                pos += 2
        elif mode == "SYNC":
            self.sync_ratio.set(t[pos])
            self.waveform.set(WAVEFORM_FROM_ID[int(t[pos + 1])])
            pos += 2
            pos = self._load_ratio(t, pos)
        elif mode == "CHM":
            self.bank.set(ALT_BANK_FROM_ID.get(int(t[pos]), ALT_BANKS[0] if ALT_BANKS else ""))
            pos += 1
            pos = self._load_ratio(t, pos)
            if pos < len(t) and t[pos].startswith("EDGE="):
                try:
                    edge = int(t[pos][5:])
                except ValueError as exc:
                    raise ValueError("EP 边缘角 EDGE 字段无效") from exc
                if not 0 <= edge <= 30:
                    raise ValueError("EP 边缘角 EDGE 必须为 0～30°")
                self.chm_ep_edge_deg.set(str(edge))
                pos += 1
            self._sync_bank_family()
        elif mode == "CASCADE":
            pos = self._load_ratio(t, pos)
        elif mode == "DTC":
            pos = self._load_ratio(t, pos)
            pos = _load_dtc_protocol_fields(t, pos, self._dtc_values())
        elif mode == "SQUARE":
            def _num(token):
                return token.lstrip("+-").isdigit()

            # 紧跟模式名的是拓扑/续流方式（0 = 120° 二极管续流、1 = 120°
            # 同步整流、2 = 180° 三桥臂斩波）。旧行没有这个字段，按 0 处理；
            # 它与以字母开头的载波块（ASYNC/SYNC）和调制比块（FIXED/AUTO）
            # 不会混淆，因为固件只在这个位置允许纯数字。
            if pos < len(t) and _num(t[pos]):
                code = int(t[pos])
                self.square_pwm.set(SQUARE_PWM_FROM_CODE.get(code, SQUARE_PWM_DEFAULT))
                pos += 1
            else:
                self.square_pwm.set(SQUARE_PWM_FROM_CODE[SQUARE_PWM_DEFAULT])

            if pos < len(t) and t[pos] == "ASYNC":
                # ASYNC,<hz> 为恒定斩波；ASYNC,<start>,<end>,<exp> 为随基波
                # 变化。第一个数字后面还是数字就是后者，与固件判定一致。
                pos += 1
                self.square_chop.set(SQUARE_CHOP_FROM_CODE["ASYNC"])
                hz = unscale(t[pos], FREQ_SCALE)
                self.carrier_fixed.set(hz)
                self.carrier_start.set(hz)
                self.carrier_end.set(hz)
                pos += 1
                if pos < len(t) and _num(t[pos]):
                    self.carrier_mode.set(CARRIER_FROM_CODE["AUTO"])
                    self.carrier_end.set(unscale(t[pos], FREQ_SCALE))
                    self.carrier_exp.set(unscale(t[pos + 1], EXP_SCALE))
                    pos += 2
                else:
                    self.carrier_mode.set(CARRIER_FROM_CODE["FIXED"])
                pos = self._load_ratio(t, pos)
                if pos < len(t) and t[pos] != "HFI":
                    enabled = int(t[pos])
                    pos += 1
                    self.random_enabled.set(enabled == 1)
                    if enabled:
                        self.random_range.set(unscale(t[pos], FREQ_SCALE))
                        self.random_interval.set(unscale(t[pos + 1], INTERVAL_SCALE))
                        pos += 2
                else:
                    self.random_enabled.set(False)
            elif pos < len(t) and t[pos] == "SYNC":
                pos += 1
                self.square_chop.set(SQUARE_CHOP_FROM_CODE["SYNC"])
                self.sync_ratio.set(t[pos])
                self.random_enabled.set(False)
                pos += 1
                pos = self._load_ratio(t, pos)
            else:
                # 旧行：没有斩波块，只有调制比块或直接是 HFI。等价于纯六步，
                # 即 SYNC,1（每步 1 个脉冲）。
                self.square_chop.set(SQUARE_CHOP_FROM_CODE["SYNC"])
                self.sync_ratio.set(str(SQUARE_SIXSTEP_PULSES_PER_STEP))
                self.random_enabled.set(False)
                if pos < len(t) and t[pos] in RATIO_FROM_CODE:
                    pos = self._load_ratio(t, pos)
                    if pos < len(t) and t[pos] != "HFI":
                        enabled = int(t[pos])
                        pos += 1
                        self.random_enabled.set(enabled == 1)
                        if enabled:
                            self.random_range.set(unscale(t[pos], FREQ_SCALE))
                            self.random_interval.set(unscale(t[pos + 1], INTERVAL_SCALE))
                            pos += 2
                else:
                    self.ratio_mode.set(RATIO_FROM_CODE["FIXED"])
                    self.ratio_fixed.set("1")
        pos = _load_hfi_protocol_fields(t, pos, self.hfi_enabled, self.hfi_frequency,
            self.hfi_amplitude, self.hfi_harmonic_proportional, self.hfi_amplitude_proportional)
        if pos != len(t):
            raise ValueError(f"参数行字段数无效：{line}")
        # 批量回读会连续载入十几段，不要在每段里同步销毁/重建整个面板。
        self._schedule_refresh()

    def _load_ratio(self, t, pos):
        mode = t[pos]
        pos += 1
        self.ratio_mode.set(RATIO_FROM_CODE[mode])
        # 固件回读的是原始 m；THI 波形要乘回等效电压比才能与界面口径一致。
        ui_mode = MODE_LABELS.get(self.mode_var.get(), "ASYNC")
        wf = self.waveform.get() if ui_mode in ("ASYNC", "SYNC") else ""
        if mode == "FIXED":
            self.ratio_fixed.set(unscale(t[pos], RATIO_SCALE))
            raw_limit = float(unscale(t[pos + 1], RATIO_SCALE))
            self._set_ratio_limit(f"{ratio_limit_from_wire(raw_limit, ui_mode, wf):g}")
            pos += 2
        else:
            self.ratio_start.set(unscale(t[pos], RATIO_SCALE))
            self.ratio_end.set(unscale(t[pos + 1], RATIO_SCALE))
            self.ratio_exp.set(unscale(t[pos + 2], EXP_SCALE))
            raw_limit = float(unscale(t[pos + 3], RATIO_SCALE))
            self._set_ratio_limit(f"{ratio_limit_from_wire(raw_limit, ui_mode, wf):g}")
            pos += 4
        # 固件的原始钳位值留档：用户改过上限后可以按「取默认」恢复，而本机
        # 不持有任何按模式写死的默认上限。
        self._firmware_ratio_limit = raw_limit
        self._ratio_limit_ctx = (ui_mode, wf)
        self.compensation.set(unscale(t[pos], RATIO_SCALE))
        return pos + 1


MODE_NAMES = {"ASYNC": "异步", "SYNC": "同步", "CHM": "开关角", "SQUARE": "方波", "DTC": "磁链滞环"}
MODE_COLORS = {"ASYNC": "#1769aa", "SYNC": "#16835b", "CHM": "#b06b00", "SQUARE": "#7b4bb7", "DTC": "#b42318"}


def _editor_mode(editor: SegmentEditor) -> str:
    selected = MODE_LABELS.get(editor.mode_var.get(), "ASYNC")
    if selected == "CASCADE":
        if editor.cascade_tiers:
            return MODE_LABELS.get(editor.cascade_tiers[0].mode_var.get(), "ASYNC")
        return "ASYNC"
    return selected


def _state_mode(state: dict[str, object]) -> str:
    selected = MODE_LABELS.get(str(state.get("mode_var", "异步调制")), "ASYNC")
    if selected == "CASCADE":
        tiers = state.get("cascade_tiers", [])
        if tiers:
            return MODE_LABELS.get(str(tiers[0].get("mode_var", "异步调制")), "ASYNC")
        return "ASYNC"
    return selected


def _curve_value(start: float, end: float, exponent: float, t: float) -> float:
    t = max(0.0, min(1.0, t))
    return start + (end - start) * (t ** exponent)


def _segment_ratio(editor: SegmentEditor, freq: float) -> float:
    mode = MODE_LABELS.get(editor.mode_var.get(), "ASYNC")
    fs, fe = float(editor.freq_start.get()), float(editor.freq_end.get())
    # 方波调制比 m 是等效电压比：D = m/1.273（脉冲宽度和 / 一步方波长度），
    # m = 1.273 时为满占空比。
    if RATIO_LABELS.get(editor.ratio_mode.get(), "AUTO") == "FIXED":
        value = float(editor.ratio_fixed.get())
    else:
        t = 0.0 if fe <= fs else (freq - fs) / (fe - fs)
        value = _curve_value(float(editor.ratio_start.get()), float(editor.ratio_end.get()),
                             float(editor.ratio_exp.get()), t)
    # No SPWM/SVPWM/DPWM operating m ceiling: permit overmodulation.
    return max(0.0, value + float(editor.compensation.get()))


def _segment_carrier(editor: SegmentEditor, freq: float) -> tuple[float, str]:
    mode = MODE_LABELS.get(editor.mode_var.get(), "ASYNC")
    if mode == "CASCADE":
        return _cascade_carrier(editor, freq)
    fs, fe = float(editor.freq_start.get()), float(editor.freq_end.get())
    t = 0.0 if fe <= fs else (freq - fs) / (fe - fs)
    if mode == "ASYNC":
        if CARRIER_LABELS.get(editor.carrier_mode.get()) == "FIXED":
            fc = float(editor.carrier_fixed.get())
        else:
            fc = _curve_value(float(editor.carrier_start.get()), float(editor.carrier_end.get()),
                              float(editor.carrier_exp.get()), t)
        return fc, mode
    if mode == "SYNC":
        return freq * float(editor.sync_ratio.get()), mode
    if mode == "CHM":
        bank_id = ALT_BANK_TO_ID.get(editor.bank.get(), 65535)
        return chm_equivalent_switching_hz(freq, bank_id), mode
    if mode == "SQUARE":
        if SQUARE_CHOP_LABELS.get(editor.square_chop.get(), "SYNC") == "ASYNC":
            if CARRIER_LABELS.get(editor.carrier_mode.get()) == "FIXED":
                return float(editor.carrier_fixed.get()), mode
            return _curve_value(float(editor.carrier_start.get()), float(editor.carrier_end.get()),
                                float(editor.carrier_exp.get()), t), mode
        return freq * 6.0 * float(editor.sync_ratio.get()), mode
    if mode == "DTC":
        return 0.0, mode
    return freq, mode


def _cascade_carrier(editor: SegmentEditor, freq: float) -> tuple[float, str]:
    if MODE_LABELS.get(editor.mode_var.get()) != "CASCADE":
        return _segment_carrier(editor, freq)
    ratio = _segment_ratio(editor, freq)
    for tier in editor.cascade_tiers:
        lo, hi = float(tier.ratio_min.get()), float(tier.ratio_max.get())
        if lo <= ratio < hi or (tier is editor.cascade_tiers[-1] and ratio == hi):
            mode = MODE_LABELS.get(tier.mode_var.get(), "ASYNC")
            fs, fe = float(editor.freq_start.get()), float(editor.freq_end.get())
            t = 0.0 if fe <= fs else (freq - fs) / (fe - fs)
            if mode == "ASYNC":
                cm = CARRIER_LABELS.get(tier.carrier_mode.get(), "FIXED")
                fc = (float(tier.carrier_fixed.get()) if cm == "FIXED" else
                      _curve_value(float(tier.carrier_start.get()), float(tier.carrier_end.get()),
                                   float(tier.carrier_exp.get()), t))
                return fc, mode
            if mode == "SYNC":
                return freq * float(tier.sync_ratio.get()), mode
            if mode == "CHM":
                bank_id = BANK_TO_ID.get(tier.bank.get(), 65535)
                return chm_equivalent_switching_hz(freq, bank_id), mode
            return freq, mode
    return _segment_carrier_for_cascade_fallback(editor, freq)


def _segment_carrier_for_cascade_fallback(editor, freq):
    if not editor.cascade_tiers:
        return float(freq), "ASYNC"
    tier = editor.cascade_tiers[-1]
    mode = MODE_LABELS.get(tier.mode_var.get(), "ASYNC")
    if mode == "SYNC":
        return freq * float(tier.sync_ratio.get()), mode
    if mode == "CHM":
        bank_id = BANK_TO_ID.get(tier.bank.get(), 65535)
        return chm_equivalent_switching_hz(freq, bank_id), mode
    if mode == "ASYNC":
        cm = CARRIER_LABELS.get(tier.carrier_mode.get(), "FIXED")
        return (float(tier.carrier_fixed.get()) if cm == "FIXED" else
                _curve_value(float(tier.carrier_start.get()), float(tier.carrier_end.get()),
                             float(tier.carrier_exp.get()), 0.5)), mode
    return freq, mode


class StrategyPlotFrame(ttk.Frame):
    """Dependency-free theoretical trajectory plots using Tk Canvas."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=8)
        self.app = app
        ttk.Label(self, text="载波频率 Hz",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        self.strategy = tk.Canvas(self, height=285, background="white", highlightthickness=1,
                                  highlightbackground="#b8b8b8")
        self.strategy.pack(fill="x", expand=False, pady=(4, 0))
        self.mode_lane = tk.Canvas(self, height=42, background="white", highlightthickness=1,
                                   highlightbackground="#b8b8b8")
        self.mode_lane.pack(fill="x", expand=False, pady=(0, 10))
        ttk.Label(self, text="调制比",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        self.ratio = tk.Canvas(self, height=245, background="white", highlightthickness=1,
                               highlightbackground="#b8b8b8")
        self.ratio.pack(fill="both", expand=True, pady=(4, 0))
        for canvas in (self.strategy, self.mode_lane, self.ratio):
            canvas.bind("<Configure>", lambda _event: self.app.refresh_curves())

    def refresh(self):
        try:
            rows = []
            strategy_sets = [("accel", self.app.editors)]
            if not self.app.accel_decel_same_var.get():
                strategy_sets.append(("decel", self.app.decel_editors))
            for side, editors in strategy_sets:
                for ed in editors:
                    fs, fe = float(ed.freq_start.get()), float(ed.freq_end.get())
                    if fe <= fs:
                        raise ValueError("频段终点必须大于起点")
                    mode = _editor_mode(ed)
                    vals = [_cascade_carrier(ed, fs + (fe - fs) * k / 40.0)[0] for k in range(41)]
                    ratios = [_segment_ratio(ed, fs + (fe - fs) * k / 40.0) for k in range(41)]
                    rows.append((side, ed, mode, fs, fe, vals, ratios))
            if not rows:
                # 空表只可能来自“尚未从固件读取”，不是用户删光了频段。
                if not self.app.editors and not self.app.decel_editors:
                    raise ValueError("尚未从固件读取调制策略：连接后会自动读取")
                raise ValueError("请至少保留一个频段")
            self._draw_strategy(rows)
            self._draw_mode_lane(rows)
            self._draw_ratio(rows)
        except (ValueError, TypeError, KeyError, ZeroDivisionError) as exc:
            for canvas in (self.strategy, self.mode_lane, self.ratio):
                canvas.delete("all")
                canvas.create_text(18, 18, anchor="nw", text=f"参数尚不完整：{exc}", fill="#a33")

    @staticmethod
    def _x(freq, max_freq, left, right):
        return left + (right - left) * freq / max_freq if max_freq > 0 else left

    def _draw_strategy(self, rows):
        c = self.strategy
        c.delete("all")
        w, h = max(400, c.winfo_width()), max(180, c.winfo_height())
        left, right, top, bottom = 58, w - 58, 20, h - 34
        max_freq = max(row[4] for row in rows)
        max_hz = max(max(vals) for _side, _ed, _mode, _fs, _fe, vals, _ratios in rows)
        y_hz_max = max(1.0, max_hz * 1.05)
        legend = "加速：实线；减速：虚线" if not self.app.accel_decel_same_var.get() else "加减速一致：当前显示共同策略"
        c.create_text(12, 8, anchor="nw", text=f"载波频率 (Hz)    f_base max={max_freq:.1f} Hz    {legend}", fill="#333")
        for i in range(5):
            val = y_hz_max * i / 4.0
            y = bottom - (bottom - top) * i / 4.0
            c.create_line(left, y, right, y, fill="#e3e7eb")
            c.create_text(left - 8, y, text=f"{val:g}", anchor="e", fill="#555")
        for i in range(6):
            f = max_freq * i / 5.0
            x = self._x(f, max_freq, left, right)
            c.create_line(x, top, x, bottom, fill="#f0f0f0")
            c.create_text(x, bottom + 4, text=f"{f:g}", anchor="n", fill="#555")
        c.create_line(left, top, left, bottom, fill="#333", width=1)
        c.create_line(right, top, right, bottom, fill="#333", width=1)
        c.create_line(left, bottom, right, bottom, fill="#333", width=1)
        for side, ed, mode, fs, fe, vals, _ratios in rows:
            points, coords = [], []
            for k, val in enumerate(vals):
                f = fs + (fe - fs) * k / (len(vals) - 1)
                x = self._x(f, max_freq, left, right)
                y = bottom - (bottom - top) * val / y_hz_max
                coords.append((x, y, f))
                points.extend((x, y))
            if len(points) >= 4:
                if MODE_LABELS.get(ed.mode_var.get()) == "CASCADE":
                    for p0, p1 in zip(coords, coords[1:]):
                        _carrier, active_mode = _cascade_carrier(ed, (p0[2] + p1[2]) / 2.0)
                        options = {"fill": MODE_COLORS.get(active_mode, MODE_COLORS[mode]), "width": 2}
                        if side == "decel":
                            options["dash"] = (6, 3)
                        c.create_line(p0[0], p0[1], p1[0], p1[1], **options)
                elif side == "decel":
                    c.create_line(*points, fill=MODE_COLORS[mode], width=2, dash=(6, 3))
                else:
                    c.create_line(*points, fill=MODE_COLORS[mode], width=2)
            bx = self._x(fs, max_freq, left, right)
            c.create_line(bx, top, bx, bottom, fill="#929292", dash=(3, 4))
            if mode == "CHM":
                c.create_text((self._x(fs, max_freq, left, right) + self._x(fe, max_freq, left, right)) / 2,
                              top + 10, text=f"N={int(vals[0])}", fill=MODE_COLORS[mode])
            elif mode == "SQUARE":
                chop = SQUARE_CHOP_LABELS.get(ed.square_chop.get(), "SYNC")
                try:
                    if chop == "SYNC":
                        label = f"N={int(float(ed.sync_ratio.get()))}"
                    elif CARRIER_LABELS.get(ed.carrier_mode.get()) == "FIXED":
                        label = f"{float(ed.carrier_fixed.get()):g} Hz"
                    else:
                        label = "AUTO"
                except (TypeError, ValueError):
                    label = "N/A"
                c.create_text((self._x(fs, max_freq, left, right) + self._x(fe, max_freq, left, right)) / 2,
                              top + 10, text=label, fill=MODE_COLORS[mode])
        c.create_text((left + right) / 2, h - 5, text="基波频率 (Hz)", anchor="s", fill="#333")

    def _draw_mode_lane(self, rows):
        c = self.mode_lane
        c.delete("all")
        w, h = max(400, c.winfo_width()), max(30, c.winfo_height())
        left, right = 58, w - 58
        max_freq = max(row[4] for row in rows)
        show_both = not self.app.accel_decel_same_var.get()
        for side, ed, mode, fs, fe, vals, _ratios in rows:
            x1, x2 = self._x(fs, max_freq, left, right), self._x(fe, max_freq, left, right)
            if show_both:
                y1, y2 = ((3, h / 2 - 1) if side == "accel" else (h / 2 + 1, h - 3))
            else:
                y1, y2 = (3, h - 3)
            c.create_rectangle(x1, y1, x2, y2, fill=MODE_COLORS[mode], outline="white")
            display_mode = "级联" if MODE_LABELS.get(ed.mode_var.get()) == "CASCADE" else MODE_NAMES[mode]
            label = f"{'加速' if side == 'accel' else '减速'} {display_mode} {fs:g}–{fe:g} Hz"
            if x2 - x1 < 82:
                label = "级联" if MODE_LABELS.get(ed.mode_var.get()) == "CASCADE" else MODE_NAMES[mode]
            c.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=label, fill="white",
                          font=("TkDefaultFont", 8, "bold"))

    def _draw_ratio(self, rows):
        c = self.ratio
        c.delete("all")
        w, h = max(400, c.winfo_width()), max(160, c.winfo_height())
        left, right, top, bottom = 58, w - 20, 20, h - 32
        max_freq = max(row[4] for row in rows)
        max_ratio = max(1.0, max(max(row[6]) for row in rows))
        # Autoscale the preview so overmodulation remains visible above m=1.0.
        y_max = max(0.25, (int(max_ratio * 4 + 0.999) / 4.0))
        for i in range(6):
            val = y_max * i / 5.0
            y = bottom - (bottom - top) * i / 5.0
            c.create_line(left, y, right, y, fill="#e3e7eb")
            c.create_text(left - 8, y, text=f"{val:.2f}", anchor="e", fill="#555")
        for i in range(6):
            f = max_freq * i / 5.0
            x = self._x(f, max_freq, left, right)
            c.create_line(x, top, x, bottom, fill="#f0f0f0")
            c.create_text(x, bottom + 4, text=f"{f:g}", anchor="n", fill="#555")
        c.create_line(left, top, left, bottom, fill="#333")
        c.create_line(left, bottom, right, bottom, fill="#333")
        for side, _ed, mode, fs, fe, _vals, ratios in rows:
            pts = []
            for k, val in enumerate(ratios):
                f = fs + (fe - fs) * k / (len(ratios) - 1)
                x = self._x(f, max_freq, left, right)
                y = bottom - (bottom - top) * min(y_max, val) / y_max
                pts.extend((x, y))
            if len(pts) >= 4:
                if side == "decel":
                    c.create_line(*pts, fill=MODE_COLORS[mode], width=2, dash=(6, 3))
                else:
                    c.create_line(*pts, fill=MODE_COLORS[mode], width=2)
            x = self._x(fs, max_freq, left, right)
            c.create_line(x, top, x, bottom, fill="#999", dash=(3, 4))
        c.create_text((left + right) / 2, h - 4, text="基波频率 (Hz)", anchor="s", fill="#333")


# === APK schedule JSON interop =============================================
# The Android app persists its modulation schedule as
#   {"id", "name", "accelSchedule": {"bands": [...]}, "decelSchedule": {...}}
# where every band is anchored by startHz and the next band's startHz is its
# end. The helpers below translate that structure to/from the SegmentEditor
# state dictionaries. DTC transition defaults follow the firmware defaults:
# fixed 0.5 us loop width, 0.3 s low-pass, 0.1 s MODULATION delay, sample-hold
# and 4 loop-width updates per second.
import uuid

APK_KIND_TO_MODE = {
    "异步SPWM": "ASYNC", "异步调制": "ASYNC", "异步": "ASYNC",
    "同步SPWM": "SYNC", "同步调制": "SYNC", "同步": "SYNC",
    "CHM": "CHM", "开关角调制": "CHM", "SHE": "CHM",
    "1分频": "SQUARE", "方波": "SQUARE", "方波调制": "SQUARE",
    "自定义级联": "CASCADE", "级联": "CASCADE",
    "DTC": "DTC", "磁链滞环（DTC）": "DTC", "磁链滞环": "DTC",
}
APK_MODE_TO_KIND = {
    "ASYNC": "异步SPWM", "SYNC": "同步SPWM", "CHM": "CHM",
    "SQUARE": "1分频", "CASCADE": "自定义级联", "DTC": "DTC",
}
APK_WAVEFORM_TO_NAME = {
    "SPWM": "SPWM 正弦参考（三角载波）",
    "DPWM0": "DPWM0", "DPWM1": "DPWM1", "DPWM2": "DPWM2",
    "DPWM_MIN": "DPWM_MIN", "DPWM_MAX": "DPWM_MAX",
    "THI": "THI_SINE 正弦三次谐波注入",
    "THI_SINE": "THI_SINE 正弦三次谐波注入",
    "THI_TRIANGLE": "THI_TRIANGLE 三角三次谐波注入",
    "DPWM3": "DPWM3",
}
APK_NAME_TO_WAVEFORM = {name: key for key, name in APK_WAVEFORM_TO_NAME.items()}
# The APK schedule is open-ended: the last band has no stored end frequency.
# 400 Hz is the firmware's DTC ceiling (18 edges x 6 ticks at 44.1 kHz) and the
# safest general default for the last band.
APK_LAST_BAND_END_HZ = 400.0
APK_CHM_MODULATION_LIMIT = 1.246


def _apk_fmt(value, digits=6):
    try:
        return f"{float(value):.{digits}g}"
    except (TypeError, ValueError):
        return "0"


def _apk_num(source, key, default=0.0):
    try:
        return float(source.get(key, default))
    except (TypeError, ValueError, AttributeError):
        return float(default)


def _apk_bool(source, key):
    return bool(source.get(key, False)) if isinstance(source, dict) else False


def _apk_bank_for_pulse(pulse, alt_index=0):
    """Map an APK chmPulse count to a poly_model bank id when the catalog
    exposes the same pulse count; otherwise leave the AUTO placeholder."""
    try:
        pulse = int(pulse)
    except (TypeError, ValueError):
        pulse = 0
    if pulse <= 0:
        return ALT_BANK_AUTO
    # poly_model's a_num counts switching angles per 90 deg; the APK stores the
    # pulse number, which is 2*a_num+1 (L2Chm9Alt1 -> a_num=4 -> pulse 9).
    # CP/EP banks are computed at runtime and have a_num=0, so they never match.
    candidates = sorted(int(b) for b, p in CHM_PULSES.items()
                        if int(b) < COMPUTED_BANK_BASE and 2 * int(p) + 1 == pulse)
    if not candidates:
        return ALT_BANK_AUTO
    chosen = candidates[min(max(int(alt_index), 0), len(candidates) - 1)]
    return BANK_FROM_ID.get(chosen, ALT_BANK_AUTO)


# --- APK JSON extension: fields the APK schema cannot express ---------------
# Everything lives in one per-band object so a strict APK reader ignores it and
# a C8T6 round trip is lossless. APK-native keys are never renamed.
APK_EXT_KEY = "c8t6Ext"
APK_EXT_STATE_FIELDS = (
    "compensation",
    "hfi_frequency", "hfi_amplitude",
    "hfi_harmonic_proportional", "hfi_amplitude_proportional",
    "chm_ep_edge_deg",
    "dtc_source", "dtc_width_us", "dtc_smoothing", "dtc_lowpass",
    "dtc_sample_hold", "dtc_delay_mode", "dtc_delay_s",
    "dtc_mpow_enabled", "dtc_mpow_a", "dtc_mpow_x1", "dtc_mpow_x2",
    "dtc_mpow_y1", "dtc_mpow_y2", "dtc_prewarm",
    "dtc_fold_angle_deg", "dtc_flux_radius_norm", "dtc_edges",
    "dtc_ratio_limit_1f", "dtc_flux_track_limit",
    "dtc_lowpass_s", "dtc_updates_per_second", "dtc_geometry_mode",
)
# APK-native fields with no editor widget: keep the source value verbatim.
APK_EXT_PASSTHROUGH_FIELDS = (
    "spwmInvertCarrier", "sheBase", "chm5Alt3LowModulationOffset",
    "chmModulationLimit",
    "asyncCarrierPowX1", "asyncCarrierPowX2", "asyncCarrierPowXAxis",
)


def _apk_ext(source, outgoing=False):
    """Single entry point for the c8t6Ext object.

    incoming (outgoing=False): read the extension from an APK band and adopt
        the APK-native fields that have no editor widget.
    outgoing (outgoing=True): rebuild it from the live editor state so edits
        win, and record the exact bank name (CP/EP identity).
    """
    raw = source.get(APK_EXT_KEY)
    ext = dict(raw) if isinstance(raw, dict) else {}
    if outgoing:
        for key in APK_EXT_STATE_FIELDS:
            if key in source:
                ext[key] = source[key]
        bank = str(source.get("bank", ""))
        if bank:
            ext["bank"] = bank
    else:
        for key in APK_EXT_PASSTHROUGH_FIELDS:
            if key in source and key not in ext:
                ext[key] = source[key]
        if "id" in source and "bandId" not in ext:
            ext["bandId"] = source["id"]
        # Keep the exact waveform encoding. "THI"+false and "SPWM"+false both
        # look like plain SPWM to the editor, but APK distinguishes them.
        ext.setdefault("spwmRaw", [
            str(source.get("spwmReferenceSelection", "SPWM")),
            bool(source.get("spwmEnableTHI", False)),
            _apk_waveform_name(source),
        ])
        if "chmPulse" in source:
            ext.setdefault("chmPulse", source["chmPulse"])
        if "chmAltIndex" in source:
            ext.setdefault("chmAltIndex", source["chmAltIndex"])
    return ext


def _apk_pulse_for_bank(name):
    bank_id = BANK_TO_ID.get(str(name))
    if bank_id is None or int(bank_id) >= COMPUTED_BANK_BASE:
        return 0
    a_num = int(CHM_PULSES.get(bank_id, 0) or 0)
    return 2 * a_num + 1 if a_num > 0 else 0


def _apk_carrier_fields(band):
    carrier = _apk_num(band, "asyncCarrierHz", 500.0)
    y1 = _apk_num(band, "asyncCarrierPowY1", carrier)
    y2 = _apk_num(band, "asyncCarrierPowY2", carrier)
    a = _apk_num(band, "asyncCarrierPowA", 1.0)
    if _apk_bool(band, "useAsyncCarrierPow") and y1 > 0 and y2 > 0:
        return ("自动载波（AUTO）", _apk_fmt(carrier), _apk_fmt(y1),
                _apk_fmt(y2), _apk_fmt(a))
    return ("固定载波（FIXED）", _apk_fmt(carrier), _apk_fmt(carrier),
            _apk_fmt(carrier), "1")


def _apk_waveform_name(band):
    ref = str(band.get("spwmReferenceSelection", "SPWM")).upper()
    if ref == "THI":
        # spwmEnableTHI is the actual switch: THI stored but disabled is plain SPWM.
        return (APK_WAVEFORM_TO_NAME["THI"] if _apk_bool(band, "spwmEnableTHI")
                else WAVEFORMS[0])
    return APK_WAVEFORM_TO_NAME.get(ref, WAVEFORMS[0])


def _apk_ratio_fields(band):
    mode = int(_apk_num(band, "modulationIndexMode", 0))
    y1 = _apk_num(band, "modIndexCurveY1", 0.5)
    y2 = _apk_num(band, "modIndexCurveY2", 1.5)
    a = _apk_num(band, "modIndexCurveA", 1.0)
    if mode == 2:
        return ("固定调制比（FIXED）", _apk_fmt(y1), _apk_fmt(y1),
                _apk_fmt(y1), "1")
    return ("自动调制比（AUTO）", "0", _apk_fmt(y1), _apk_fmt(y2), _apk_fmt(a))


def _apk_random_fields(band):
    enabled = _apk_bool(band, "useRandomCarrier")
    # Bands store bandRandomCarrier*, cascade steps store stepRandomCarrier*.
    amp = _apk_num(band, "bandRandomCarrierRange",
                   _apk_num(band, "stepRandomCarrierRange", 100.0))
    interval_s = _apk_num(band, "bandRandomCarrierInterval",
                          _apk_num(band, "stepRandomCarrierInterval", 2.0e-4))
    return (enabled, _apk_fmt(amp), _apk_fmt(max(0.05, interval_s * 1000.0)))


def _apk_cascade_tiers(band):
    steps = band.get("cascadeSteps") or []
    tiers = []
    for i, step in enumerate(steps):
        if not isinstance(step, dict):
            continue
        low = max(0.0, _apk_num(step, "thresholdM", 0.0))
        high = (_apk_num(steps[i + 1], "thresholdM", 2.0)
                if i + 1 < len(steps) else 2.0)
        high = max(low + 1e-6, high)
        mode = APK_KIND_TO_MODE.get(str(step.get("kind", "异步SPWM")), "ASYNC")
        if mode == "CASCADE":
            mode = "ASYNC"
        cmode, cfixed, cstart, cend, cexp = _apk_carrier_fields(step)
        renabled, rrange, rinterval = _apk_random_fields(step)
        step_ext = _apk_ext(step)
        bank = _apk_bank_for_pulse(_apk_num(step, "chmPulse", 0),
                                   _apk_num(step, "chmAltIndex", 0))
        if str(step_ext.get("bank", "")) in ALT_BANK_TO_ID:
            bank = str(step_ext["bank"])
        tier = {
            "ratio_min": _apk_fmt(low), "ratio_max": _apk_fmt(high),
            "mode_var": MODE_FROM_CODE[mode],
            "carrier_mode": cmode, "carrier_fixed": cfixed,
            "carrier_start": cstart, "carrier_end": cend, "carrier_exp": cexp,
            "waveform": _apk_waveform_name(step),
            "sync_ratio": str(max(2, int(_apk_num(step, "syncDivider", 15)))),
            "bank": bank,
            "chm_bank_family": BANK_FAMILY_LOOKUP,
            "random_enabled": renabled,
            "random_range": rrange, "random_interval": rinterval,
            "hfi_enabled": _apk_bool(step, "enableHighFrequencyInjection"),
            "hfi_frequency": "",
            "hfi_amplitude": "",
            "hfi_harmonic_proportional": False,
            "hfi_amplitude_proportional": False,
        }
        for key in APK_EXT_STATE_FIELDS:
            if key in step_ext:
                tier[key] = step_ext[key]
        tier[APK_EXT_KEY] = step_ext
        tiers.append(tier)
    return tiers


def apk_band_to_state(band, freq_start, freq_end):
    """Convert one APK band to a SegmentEditor.import_state() dictionary."""
    if not isinstance(band, dict):
        raise ValueError("APK 频段必须是对象")
    mode = APK_KIND_TO_MODE.get(str(band.get("kind", "异步SPWM")), "ASYNC")
    cmode, cfixed, cstart, cend, cexp = _apk_carrier_fields(band)
    rmode, rfixed, rstart, rend, rexp = _apk_ratio_fields(band)
    renabled, rrange, rinterval = _apk_random_fields(band)
    ext = _apk_ext(band)
    apk_limit = (_apk_num(band, "modulationIndexLimit", 0.0)
                 or _apk_num(band, "chmModulationLimit", 0.0))
    state = {key: value for key, value in DTC_DEFAULTS.items()}
    state.update({key: value for key, value in CHM_DEFAULTS.items()})
    state.update({
        "mode_var": MODE_FROM_CODE[mode],
        "freq_start": _apk_fmt(freq_start),
        "freq_end": _apk_fmt(freq_end),
        "carrier_mode": cmode, "carrier_fixed": cfixed,
        "carrier_start": cstart, "carrier_end": cend, "carrier_exp": cexp,
        "waveform": _apk_waveform_name(band),
        "ratio_mode": rmode, "ratio_fixed": rfixed,
        "ratio_start": rstart, "ratio_end": rend, "ratio_exp": rexp,
        # APK 的 modulationIndexLimit 与界面同为等效电压比口径。APK 没写该
        # 字段时保持未读取，不用本机按模式编造的物理极限替代。
        "ratio_limit": _apk_fmt(apk_limit) if apk_limit else "",
        "compensation": "0.0",
        "random_enabled": renabled,
        "random_range": rrange, "random_interval": rinterval,
        "hfi_enabled": _apk_bool(band, "enableHighFrequencyInjection"),
        "hfi_frequency": "",
        "hfi_amplitude": "",
        "hfi_harmonic_proportional": False,
        "hfi_amplitude_proportional": False,
        "sync_ratio": str(max(2, int(_apk_num(band, "syncDivider", 15)))),
        "bank": _apk_bank_for_pulse(_apk_num(band, "chmPulse", 0),
                                    _apk_num(band, "chmAltIndex", 0)),
        "dtc_curve_enabled": _apk_bool(band, "useDTCLoopWidthPow"),
        "dtc_curve_y1": _apk_fmt(_apk_num(band, "dtcLoopWidthPowY1", 1.1)),
        "dtc_curve_y2": _apk_fmt(_apk_num(band, "dtcLoopWidthPowY2", 1.1)),
        "dtc_curve_exp": _apk_fmt(_apk_num(band, "dtcLoopWidthPowA", 1.0)),
        "cascade_tiers": _apk_cascade_tiers(band),
    })
    # The extension object wins over APK-derived defaults for every field the
    # APK schema cannot express (CP/EP identity, EDGE, DTC scheduler, HFI ...).
    for key in APK_EXT_STATE_FIELDS:
        if key in ext:
            state[key] = ext[key]
    if str(ext.get("bank", "")) in ALT_BANK_TO_ID:
        state["bank"] = str(ext["bank"])
    state[APK_EXT_KEY] = ext
    return state


def apk_schedule_to_states(schedule, last_end_hz=APK_LAST_BAND_END_HZ):
    bands = (schedule or {}).get("bands") or []
    states = []
    for i, band in enumerate(bands):
        start = _apk_num(band, "startHz", 0.0)
        end = (_apk_num(bands[i + 1], "startHz", last_end_hz)
               if i + 1 < len(bands) else last_end_hz)
        if end <= start:
            end = start + 0.1
        states.append(apk_band_to_state(band, start, end))
    return states


def apk_json_to_editor_states(payload, last_end_hz=APK_LAST_BAND_END_HZ):
    """Return (accel_states, decel_states, same_flag) from APK schedule JSON.

    The APK schema is the only persisted format. There is deliberately no
    second/native schema and no cross-format converter, so the file that the
    PC writes is exactly the file the APK reads.
    """
    if not isinstance(payload, dict):
        raise ValueError("JSON 根节点必须是对象")
    if "accelSchedule" not in payload and "decelSchedule" not in payload:
        raise ValueError("JSON 中缺少 accelSchedule/decelSchedule，不是 APK 调度格式")
    accel = apk_schedule_to_states(payload.get("accelSchedule"), last_end_hz)
    decel = apk_schedule_to_states(payload.get("decelSchedule"), last_end_hz)
    if not accel and not decel:
        raise ValueError("APK JSON 中没有 accelSchedule/decelSchedule 频段")
    if not accel:
        accel = [dict(item) for item in decel]
    if not decel:
        decel = [dict(item) for item in accel]
    return accel, decel, accel == decel


def _apk_band_from_state(state, index=0):
    """Convert one SegmentEditor state to an APK-schema band."""
    mode = MODE_LABELS.get(str(state.get("mode_var", "异步调制")), "ASYNC")
    cmode = CARRIER_LABELS.get(str(state.get("carrier_mode", "固定载波（FIXED）")), "FIXED")
    rmode = RATIO_LABELS.get(str(state.get("ratio_mode", "自动调制比（AUTO）")), "AUTO")
    waveform = str(state.get("waveform", WAVEFORMS[0]))
    ref = APK_NAME_TO_WAVEFORM.get(waveform, "SPWM")
    ext = _apk_ext(state, outgoing=True)
    bank = str(state.get("bank", ""))
    bank_id = BANK_TO_ID.get(bank)
    pulse = _apk_pulse_for_bank(bank)
    alt_index = 0
    if pulse > 0:
        same_pulse = sorted(int(b) for b, p in CHM_PULSES.items()
                            if int(b) < COMPUTED_BANK_BASE and 2 * int(p) + 1 == pulse)
        if bank_id in same_pulse:
            alt_index = same_pulse.index(int(bank_id))
    # If the bank was not changed, keep the exact source pulse/alt so tables
    # this catalog does not ship (e.g. 11-pulse) still survive the round trip.
    try:
        raw_pulse = int(ext["chmPulse"])
        raw_alt = int(ext.get("chmAltIndex", 0))
    except (KeyError, TypeError, ValueError):
        raw_pulse = raw_alt = None
    if raw_pulse is not None and _apk_bank_for_pulse(raw_pulse, raw_alt) == bank:
        pulse, alt_index = raw_pulse, raw_alt
    carrier_fixed = _apk_num(state, "carrier_fixed", 500.0)
    if cmode == "AUTO":
        use_pow = True
        y1 = _apk_num(state, "carrier_start", carrier_fixed)
        y2 = _apk_num(state, "carrier_end", carrier_fixed)
        a = _apk_num(state, "carrier_exp", 1.0)
    else:
        use_pow = False
        y1 = y2 = carrier_fixed
        a = 1.0
    if rmode == "FIXED":
        mi_mode = 2
        my1 = my2 = _apk_num(state, "ratio_fixed", 0.0)
        ma = 1.0
    else:
        mi_mode = 1
        my1 = _apk_num(state, "ratio_start", 0.0)
        my2 = _apk_num(state, "ratio_end", 1.0)
        ma = _apk_num(state, "ratio_exp", 1.0)
    try:
        chm_limit = float(ext.get("chmModulationLimit", APK_CHM_MODULATION_LIMIT))
    except (TypeError, ValueError):
        chm_limit = APK_CHM_MODULATION_LIMIT
    if not 0.0 < chm_limit <= 2.0:
        chm_limit = APK_CHM_MODULATION_LIMIT
    raw = ext.get("spwmRaw")
    if isinstance(raw, list) and len(raw) == 3 and raw[2] == waveform:
        spwm_sel, spwm_thi = str(raw[0]), bool(raw[1])
    else:
        spwm_sel = "THI" if ref == "THI_SINE" else ref
        spwm_thi = ref == "THI_SINE"
    band = {
        "id": str(ext.get("bandId") or uuid.uuid4()),
        "startHz": _apk_num(state, "freq_start", 0.0),
        "kind": APK_MODE_TO_KIND.get(mode, "异步SPWM"),
        "asyncCarrierHz": carrier_fixed,
        "syncDivider": int(_apk_num(state, "sync_ratio", 15)),
        "spwmReferenceSelection": spwm_sel,
        "spwmEnableTHI": spwm_thi,
        "spwmInvertCarrier": bool(ext.get("spwmInvertCarrier", False)),
        "enableHighFrequencyInjection": bool(state.get("hfi_enabled", False)),
        "sheBase": str(ext.get("sheBase", "SHE11")),
        "chmPulse": pulse,
        "chmAltIndex": alt_index,
        "chmModulationLimit": chm_limit,
        "chm5Alt3LowModulationOffset": bool(ext.get("chm5Alt3LowModulationOffset", True)),
        "useAsyncCarrierPow": use_pow,
        "asyncCarrierPowY1": y1,
        "asyncCarrierPowY2": y2,
        "asyncCarrierPowA": a,
        "useDTCLoopWidthPow": bool(state.get("dtc_curve_enabled", False)),
        "dtcLoopWidthPowY1": _apk_num(state, "dtc_curve_y1", 1.1),
        "dtcLoopWidthPowY2": _apk_num(state, "dtc_curve_y2", 1.1),
        "dtcLoopWidthPowA": _apk_num(state, "dtc_curve_exp", 1.0),
        "useCustomCascade": mode == "CASCADE",
        "useRandomCarrier": bool(state.get("random_enabled", False)),
        "bandRandomCarrierRange": _apk_num(state, "random_range", 100.0),
        "bandRandomCarrierInterval": max(0.05, _apk_num(state, "random_interval", 100.0)) / 1000.0,
        "modulationIndexMode": mi_mode,
        "modIndexCurveY1": my1,
        "modIndexCurveY2": my2,
        "modIndexCurveA": ma,
        "cascadeSteps": [],
    }
    # Some APK builds carry the carrier-curve X axis on bands as well; only
    # echo it when the source had it, to keep the band layout APK-native.
    for key in ("asyncCarrierPowX1", "asyncCarrierPowX2", "asyncCarrierPowXAxis"):
        if key in ext:
            band[key] = ext[key]
    if mode == "CASCADE":
        band["cascadeSteps"] = [
            _apk_step_from_tier(tier) for tier in state.get("cascade_tiers", [])
        ]
    band[APK_EXT_KEY] = ext
    return band


def _apk_step_from_tier(tier):
    mode = MODE_LABELS.get(str(tier.get("mode_var", "异步调制")), "ASYNC")
    if mode == "CASCADE":
        mode = "ASYNC"
    cmode = CARRIER_LABELS.get(str(tier.get("carrier_mode", "固定载波（FIXED）")), "FIXED")
    carrier_fixed = _apk_num(tier, "carrier_fixed", 500.0)
    if cmode == "AUTO":
        use_pow = True
        y1 = _apk_num(tier, "carrier_start", carrier_fixed)
        y2 = _apk_num(tier, "carrier_end", carrier_fixed)
        a = _apk_num(tier, "carrier_exp", 1.0)
    else:
        use_pow = False
        y1 = y2 = carrier_fixed
        a = 1.0
    waveform = str(tier.get("waveform", WAVEFORMS[0]))
    ref = APK_NAME_TO_WAVEFORM.get(waveform, "SPWM")
    ext = _apk_ext(tier, outgoing=True)
    bank = str(tier.get("bank", ""))
    bank_id = BANK_TO_ID.get(bank)
    pulse = _apk_pulse_for_bank(bank)
    alt_index = 0
    if pulse > 0:
        same_pulse = sorted(int(b) for b, p in CHM_PULSES.items()
                            if int(b) < COMPUTED_BANK_BASE and 2 * int(p) + 1 == pulse)
        if bank_id in same_pulse:
            alt_index = same_pulse.index(int(bank_id))
    try:
        raw_pulse = int(ext["chmPulse"])
        raw_alt = int(ext.get("chmAltIndex", 0))
    except (KeyError, TypeError, ValueError):
        raw_pulse = raw_alt = None
    if raw_pulse is not None and _apk_bank_for_pulse(raw_pulse, raw_alt) == bank:
        pulse, alt_index = raw_pulse, raw_alt
    try:
        chm_limit = float(ext.get("chmModulationLimit", APK_CHM_MODULATION_LIMIT))
    except (TypeError, ValueError):
        chm_limit = APK_CHM_MODULATION_LIMIT
    if not 0.0 < chm_limit <= 2.0:
        chm_limit = APK_CHM_MODULATION_LIMIT
    raw = ext.get("spwmRaw")
    if isinstance(raw, list) and len(raw) == 3 and raw[2] == waveform:
        spwm_sel, spwm_thi = str(raw[0]), bool(raw[1])
    else:
        spwm_sel = "THI" if ref == "THI_SINE" else ref
        spwm_thi = ref == "THI_SINE"
    step = {
        "id": str(ext.get("bandId") or uuid.uuid4()),
        "thresholdM": _apk_num(tier, "ratio_min", 0.0),
        "kind": APK_MODE_TO_KIND.get(mode, "异步SPWM"),
        "asyncCarrierHz": carrier_fixed,
        "syncDivider": int(_apk_num(tier, "sync_ratio", 15)),
        "spwmReferenceSelection": spwm_sel,
        "spwmEnableTHI": spwm_thi,
        "spwmInvertCarrier": bool(ext.get("spwmInvertCarrier", False)),
        "enableHighFrequencyInjection": bool(tier.get("hfi_enabled", False)),
        "sheBase": str(ext.get("sheBase", "SHE11")),
        "chmPulse": pulse,
        "chmAltIndex": alt_index,
        "chmModulationLimit": chm_limit,
        "chm5Alt3LowModulationOffset": bool(ext.get("chm5Alt3LowModulationOffset", True)),
        "useAsyncCarrierPow": use_pow,
        "asyncCarrierPowY1": y1,
        "asyncCarrierPowY2": y2,
        "asyncCarrierPowA": a,
        "asyncCarrierPowX1": float(ext.get("asyncCarrierPowX1", 0.5)),
        "asyncCarrierPowX2": float(ext.get("asyncCarrierPowX2", 1.5)),
        "asyncCarrierPowXAxis": str(ext.get("asyncCarrierPowXAxis", "基频")),
        "useRandomCarrier": bool(tier.get("random_enabled", False)),
        "stepRandomCarrierRange": _apk_num(tier, "random_range", 100.0),
        "stepRandomCarrierInterval": max(
            0.05, _apk_num(tier, "random_interval", 100.0)) / 1000.0,
    }
    step[APK_EXT_KEY] = ext
    return step


def editor_states_to_apk_json(accel_states, decel_states, name="导出的调制策略",
                              schedule_id=None):
    """Build an APK-schema schedule from editor states (write side).

    Pass the imported id/name back in to update an existing APK profile instead
    of creating a new one on every save.
    """
    return {
        "id": str(schedule_id or uuid.uuid4()),
        "name": str(name),
        "accelSchedule": {
            "bands": [_apk_band_from_state(state, i)
                      for i, state in enumerate(accel_states)]
        },
        "decelSchedule": {
            "bands": [_apk_band_from_state(state, i)
                      for i, state in enumerate(decel_states)]
        },
    }


