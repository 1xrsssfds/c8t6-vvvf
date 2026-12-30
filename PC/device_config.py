# -*- coding: utf-8 -*-
"""元件参数布局、默认值、校验与设备读写。

布局与 Core/Inc/device_config.h 完全一致（小端定长 964 字节）：
  头 52 字节 + 35 个引脚描述（每个 26 字节）+ 2 字节补齐。
所有编辑值最终通过 CFG,BEGIN/DATA/FINISH 直接写入固件预留 Flash 页，
不使用任何本地旁路文件保存设备参数。
"""

from __future__ import annotations

import copy
import struct
import sys
import threading
import zlib

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError:
    tk = None

CFG_MAGIC = 0x454C4D43
CFG_VERSION = 1
CFG_PIN_COUNT = 35
CFG_LABEL_LEN = 18
CFG_SIZE = 964

MODE_NAMES = {
    0: "输入", 1: "推挽输出", 2: "开漏输出", 3: "复用推挽",
    4: "复用开漏", 5: "模拟", 6: "EXTI 上升沿",
}
PULL_NAMES = {0: "无", 1: "上拉", 2: "下拉"}
LEVEL_NAMES = {0: "低电平", 1: "高电平"}
FUNC_NAMES = {
    0: "GPIO", 1: "ADC 通道", 2: "USART2_TX", 3: "USART2_RX",
    4: "TIM1_CH1", 5: "TIM1_CH2", 6: "TIM1_CH3", 7: "TIM1_CH4",
    8: "TIM1_CH1N", 9: "TIM1_CH2N", 10: "TIM1_CH3N", 11: "TIM1_BKIN",
    12: "TIM4_CH1", 13: "TIM4_CH2", 14: "SWDIO", 15: "SWCLK", 16: "EXTI",
}
ROLE_NAMES = {
    0: "未分配",
    1: "U 相电流采样", 2: "V 相电流采样", 3: "W 相电流采样",
    4: "母线电压采样", 5: "温度采样 (NTC/IPM)",
    6: "编码器 A 相", 7: "编码器 B 相", 8: "编码器 Z 索引",
    9: "刹车/故障输入", 10: "母线泄放使能",
    11: "调试串口 TX", 12: "调试串口 RX",
    13: "电机 PWM 输出", 14: "按键输入",
}
# 当前固件没有油门采样与控制链路，界面仅作为不可实现提示项。
UNSUPPORTED_ROLE_NAME = "油门输入（当前固件未实现）"
ROLE_MEASUREMENT = (1, 2, 3, 4, 5)
ROLE_UNIQUE = tuple(range(6, 13))
ROLE_PWM = 13
ROLE_KEY = 14

CURRENT_MODE_NAMES = {0: "低端采样", 1: "相线采样"}
NTC_TOPOLOGY_NAMES = {0: "NTC 接地下拉（上拉电阻到 VREF）", 1: "NTC 接 VREF（下拉电阻接地）"}

_HEADER_FMT = "<IHHIHHIIIHBBIIHhBBHI"
_PIN_FMT = "<8B18s"
_HEADER_SIZE = struct.calcsize(_HEADER_FMT)
_PIN_SIZE = struct.calcsize(_PIN_FMT)
assert _HEADER_SIZE == 52 and _PIN_SIZE == 26
assert _HEADER_SIZE + _PIN_SIZE * CFG_PIN_COUNT + 2 == CFG_SIZE

# 与 device_config.c 的默认引脚表一致：PA0..PA15, PB0..PB15, PC13..PC15
_RAW_PINS = [
    (0, 0, "CURR_U_LOW", 5, 0, 0, 1),
    (0, 1, "CURR_V_LOW", 5, 0, 0, 1),
    (0, 2, "USART2_TX", 3, 0, 0, 2),
    (0, 3, "USART2_RX", 0, 1, 0, 3),
    (0, 4, "CURR_W_LOW", 5, 0, 0, 1),
    (0, 5, "VBUS_SENSE", 5, 0, 0, 1),
    (0, 6, "IPM_TEMP", 5, 0, 0, 1),
    (0, 7, "", 0, 0, 0, 0),
    (0, 8, "TIM1_CH1", 3, 0, 0, 4),
    (0, 9, "TIM1_CH2", 3, 0, 0, 5),
    (0, 10, "TIM1_CH3", 3, 0, 0, 6),
    (0, 11, "TIM1_CH4", 3, 0, 0, 7),
    (0, 12, "", 0, 0, 0, 0),
    (0, 13, "SWDIO", 3, 0, 0, 14),
    (0, 14, "SWCLK", 3, 0, 0, 15),
    (0, 15, "", 0, 0, 0, 0),
    (1, 0, "", 0, 0, 0, 0),
    (1, 1, "", 0, 0, 0, 0),
    (1, 2, "", 0, 0, 0, 0),
    (1, 3, "", 0, 0, 0, 0),
    (1, 4, "", 0, 0, 0, 0),
    (1, 5, "BUS_DISCHARGE_EN", 1, 0, 0, 0),
    (1, 6, "ENC_A", 0, 1, 0, 12),
    (1, 7, "ENC_B", 0, 1, 0, 13),
    (1, 8, "KEY_DOWN", 0, 1, 0, 0),
    (1, 9, "ENC_Z", 6, 0, 0, 16),
    (1, 10, "KEY_UP", 0, 1, 0, 0),
    (1, 11, "", 0, 0, 0, 0),
    (1, 12, "IPM_FAULT_BKIN", 0, 1, 0, 11),
    (1, 13, "TIM1_CH1N", 3, 0, 0, 8),
    (1, 14, "TIM1_CH2N", 3, 0, 0, 9),
    (1, 15, "TIM1_CH3N", 3, 0, 0, 10),
    (2, 13, "", 0, 0, 0, 0),
    (2, 14, "", 0, 0, 0, 0),
    (2, 15, "", 0, 0, 0, 0),
]
assert len(_RAW_PINS) == CFG_PIN_COUNT

# 各引脚默认应用功能（与固件 k_default_cfg 一致）
_DEFAULT_ROLES = {
    0: 1, 1: 2, 2: 11, 3: 12, 4: 3, 5: 4, 6: 5,
    8: 13, 9: 13, 10: 13, 11: 13,
    21: 10, 22: 6, 23: 7, 24: 14, 25: 8, 26: 14, 28: 9,
    29: 13, 30: 13, 31: 13,
}


def _pin_name(port: int, pin: int) -> str:
    return ("P" + "ABC"[port] + str(pin)) if 0 <= port <= 2 else "?"


PIN_DEFS = []
for _idx, (_port, _pin, _label, _mode, _pull, _level, _func) in enumerate(_RAW_PINS):
    _used = bool(_label)
    PIN_DEFS.append({
        "index": _idx,
        "port": _port,
        "pin": _pin,
        "name": _pin_name(_port, _pin),
        "label": _label,
        "mode": _mode,
        "pull": _pull,
        "level": _level,
        "func": _func,
        "role": _DEFAULT_ROLES.get(_idx, 0),
        "used": _used,
        "locked": _func in (14, 15),
    })


def default_config() -> dict:
    cfg = {
        "magic": CFG_MAGIC,
        "version": CFG_VERSION,
        "size": CFG_SIZE,
        "crc32": 0,
        "adc_vref_mv": 3300,
        "adc_full_scale": 4095,
        "bus_div_top_ohms": 596000,
        "bus_div_bottom_ohms": 2000,
        "shunt_microohm": 12352,
        "shunt_gain": 50,
        "current_sample_mode": 0,
        "ntc_pull_ohms": 5000,
        "ntc_nominal_ohms": 47000,
        "ntc_beta": 4130,
        "ntc_ref_c_x100": 2500,
        "ntc_topology": 0,
        "ntc_enabled": 1,
        "pin_count": CFG_PIN_COUNT,
        "pins": [],
    }
    for d in PIN_DEFS:
        cfg["pins"].append({
            "port": d["port"], "pin": d["pin"], "mode": d["mode"],
            "pull": d["pull"], "level": d["level"], "func": d["func"],
            "remap": 0, "role": d["role"], "label": d["label"],
        })
    return cfg


def ntc_model_params(cfg: dict) -> dict:
    return {
        "adc_full_scale": cfg.get("adc_full_scale", 4095),
        "ntc_pull_ohms": cfg.get("ntc_pull_ohms", 5000),
        "ntc_nominal_ohms": cfg.get("ntc_nominal_ohms", 47000),
        "ntc_beta": cfg.get("ntc_beta", 4130),
        "ntc_ref_c_x100": cfg.get("ntc_ref_c_x100", 2500),
        "ntc_topology": cfg.get("ntc_topology", 0),
        "ntc_enabled": cfg.get("ntc_enabled", 1),
    }


# STM32F103C8T6 各引脚可复用的外设信号（仅列出本项目使用的功能）。
_ADC_FUNCS = {1}
_AF_OUT_FUNCS = {2, 4, 5, 6, 7, 8, 9, 10, 14, 15}
_INPUT_FUNCS = {3, 11, 12, 13}


def pin_capabilities(index: int) -> list[int]:
    port, pin = PIN_DEFS[index]["port"], PIN_DEFS[index]["pin"]
    funcs = [0]  # GPIO
    if port == 1 and pin == 9:
        funcs.append(16)  # PB9 索引脉冲 EXTI
    if port == 0:
        if pin <= 7:
            funcs.append(1)  # ADC_IN0..7
        extra = {2: 2, 3: 3, 8: 4, 9: 5, 10: 6, 11: 7}
        if pin in extra:
            funcs.append(extra[pin])
        if pin == 13:
            funcs = [14]  # SWDIO 固定
        elif pin == 14:
            funcs = [15]  # SWCLK 固定
    elif port == 1:
        if pin <= 1:
            funcs.append(1)  # ADC_IN8/9
        extra = {6: 12, 7: 13, 12: 11, 13: 8, 14: 9, 15: 10}
        if pin in extra:
            funcs.append(extra[pin])
    # PC13..PC15 仅 GPIO/EXTI
    return sorted(set(funcs))


def _auto_recommended_mode(func: int, current: int | None = None) -> int:
    if func == 1:
        return 5  # 模拟
    if func in _AF_OUT_FUNCS:
        return 3  # 复用推挽
    if func in _INPUT_FUNCS:
        return 0  # 输入
    if func == 16:
        return 6  # EXTI 上升沿
    # GPIO：保留当前输入/输出模式，否则默认输入
    if current in (0, 1, 2):
        return current
    return 0


def allowed_roles(index: int) -> list[int]:
    """该引脚支持的应用功能。

    - ADC 测量功能（电流/电压/温度）可在任意可作 ADC 的普通引脚间迁移；
    - 编码器、串口、刹车、泄放、PWM、按键由片上外设固定引脚决定，不可改配；
    - 其它引脚为 GPIO/EXTI 自由引脚（仅 0=未分配）。
    """
    d = PIN_DEFS[index]
    port, pin = d["port"], d["pin"]
    fixed = {
        (0, 2): 11, (0, 3): 12,
        (1, 5): 10, (1, 6): 6, (1, 7): 7, (1, 9): 8, (1, 12): 9,
        (1, 8): 14, (1, 10): 14,
    }
    if (port, pin) in fixed:
        return [fixed[(port, pin)]]
    caps = pin_capabilities(index)
    if any(f in (4, 5, 6, 7, 8, 9, 10) for f in caps):
        return [13]  # TIM1 PWM 输出固定引脚
    if 1 in caps:
        return [0, 1, 2, 3, 4, 5]
    return [0]


def role_auto_setup(role: int, index: int) -> dict | None:
    """选择某应用功能时推荐的外设/电气配置；不支持的组合返回 None。"""
    if role == 0:
        return None
    if role not in allowed_roles(index):
        return None
    if role in ROLE_MEASUREMENT:
        return {"func": 1, "mode": 5, "pull": 0, "level": 0}
    if role == 6:
        return {"func": 12, "mode": 0, "pull": 1, "level": 0}
    if role == 7:
        return {"func": 13, "mode": 0, "pull": 1, "level": 0}
    if role == 8:
        return {"func": 16, "mode": 6, "pull": 0, "level": 0}
    if role == 9:
        return {"func": 11, "mode": 0, "pull": 1, "level": 0}
    if role == 10:
        return {"func": 0, "mode": 1, "pull": 0, "level": 0}
    if role == 11:
        return {"func": 2, "mode": 3, "pull": 0, "level": 0}
    if role == 12:
        return {"func": 3, "mode": 0, "pull": 1, "level": 0}
    if role == 13:
        f = PIN_DEFS[index]["func"]
        if f not in (4, 5, 6, 7, 8, 9, 10):
            return None
        return {"func": f, "mode": 3, "pull": 0, "level": 0}
    if role == 14:
        return {"func": 0, "mode": 0, "pull": 1, "level": 0}
    return None


def allowed_functions(index: int) -> list[int]:
    return pin_capabilities(index)


def recommended_mode(func: int, current: int | None = None) -> int:
    return _auto_recommended_mode(func, current)


def recommended_pull(cfg_pin: dict, index: int) -> int:
    pulls = allowed_pulls(cfg_pin, index)
    return 0 if 0 in pulls else pulls[0]


def allowed_modes(cfg_pin: dict, index: int) -> list[int]:
    func = int(cfg_pin.get("func", 0))
    if func not in pin_capabilities(index):
        return []
    if func == 1:
        return [5]
    if func in _AF_OUT_FUNCS:
        return [3]
    if func in _INPUT_FUNCS:
        return [0]
    if func == 16:
        return [6]
    if func == 0:
        return [0, 1, 2]
    return []


def allowed_pulls(cfg_pin: dict, index: int) -> list[int]:
    mode = int(cfg_pin.get("mode", 0))
    if mode in (0, 6):
        return [0, 1, 2]
    return [0]


def allowed_levels(cfg_pin: dict, index: int) -> list[int]:
    mode = int(cfg_pin.get("mode", 0))
    if mode in (1, 2):
        return [0, 1]
    return [0]


def label_valid(label: str) -> bool:
    data = label.encode("ascii", errors="ignore")
    if len(data) > CFG_LABEL_LEN - 1:
        return False
    return all(0x20 <= b <= 0x7E and b != 0x2C for b in data)


def validate_config(cfg: dict) -> list[str]:
    errors: list[str] = []
    if int(cfg.get("version", 0)) != CFG_VERSION:
        errors.append("配置版本不支持")
    if not 500 <= int(cfg.get("adc_vref_mv", 0)) <= 5000:
        errors.append("ADC 参考电压需在 500～5000 mV")
    if not 1 <= int(cfg.get("adc_full_scale", 0)) <= 4095:
        errors.append("ADC 满量程码需在 1～4095")
    if not 1 <= int(cfg.get("bus_div_top_ohms", 0)) <= 10_000_000:
        errors.append("母线分压上电阻超出范围")
    if not 1 <= int(cfg.get("bus_div_bottom_ohms", 0)) <= 1_000_000:
        errors.append("母线分压下电阻超出范围")
    if not 1 <= int(cfg.get("shunt_microohm", 0)) <= 100_000_000:
        errors.append("电流采样电阻超出范围（uOhm）")
    if not 1 <= int(cfg.get("shunt_gain", 0)) <= 10000:
        errors.append("电流放大倍率超出范围")
    if int(cfg.get("current_sample_mode", 0)) not in CURRENT_MODE_NAMES:
        errors.append("电流采样模式无效")
    if not 1 <= int(cfg.get("ntc_pull_ohms", 0)) <= 10_000_000:
        errors.append("NTC 分压电阻超出范围")
    if not 1 <= int(cfg.get("ntc_nominal_ohms", 0)) <= 10_000_000:
        errors.append("NTC 标称阻值超出范围")
    if not 100 <= int(cfg.get("ntc_beta", 0)) <= 20000:
        errors.append("NTC B 值超出范围")
    if not -5000 <= int(cfg.get("ntc_ref_c_x100", 0)) <= 15000:
        errors.append("NTC 参考温度超出范围")
    if int(cfg.get("ntc_topology", 0)) not in NTC_TOPOLOGY_NAMES:
        errors.append("NTC 拓扑无效")
    if int(cfg.get("ntc_enabled", 1)) not in (0, 1):
        errors.append("NTC 使能值无效")
    pins = cfg.get("pins") or []
    if len(pins) != CFG_PIN_COUNT:
        errors.append(f"引脚数量必须为 {CFG_PIN_COUNT}")
        return errors
    role_counts = {}
    for i, p in enumerate(pins):
        d = PIN_DEFS[i]
        if int(p.get("port", -1)) != d["port"] or int(p.get("pin", -1)) != d["pin"]:
            errors.append(f"{d['name']}: 引脚编号与固定位置不一致")
            continue
        label = str(p.get("label", ""))
        if not label_valid(label):
            errors.append(f"{d['name']}: 标签仅允许 1～17 个可打印字符且不能含逗号")
        func = int(p.get("func", -1))
        if func not in allowed_functions(i):
            errors.append(f"{d['name']}: 该引脚不支持功能 {func}")
            continue
        mode = int(p.get("mode", -1))
        if mode not in allowed_modes(p, i):
            errors.append(f"{d['name']}: 当前信号不允许该模式")
            continue
        pull = int(p.get("pull", -1))
        if pull not in allowed_pulls(p, i):
            errors.append(f"{d['name']}: 当前模式不允许该上下拉")
        if int(p.get("level", -1)) not in allowed_levels(p, i):
            errors.append(f"{d['name']}: 输出电平无效")
        if int(p.get("remap", 0)) != 0:
            errors.append(f"{d['name']}: 重映射字段当前必须为 0")
        role = int(p.get("role", 0))
        if role not in allowed_roles(i):
            errors.append(f"{d['name']}: 当前固件不支持该引脚功能 {ROLE_NAMES.get(role, role)}")
            continue
        role_counts[role] = role_counts.get(role, 0) + 1
        need = role_auto_setup(role, i)
        if need is not None:
            if (int(p.get("func", -1)), int(p.get("mode", -1))) != (need["func"], need["mode"]):
                errors.append(f"{d['name']}: 功能“{ROLE_NAMES[role]}”需要外设/模式匹配")
    for role in list(ROLE_MEASUREMENT) + list(ROLE_UNIQUE):
        if role_counts.get(role, 0) != 1:
            errors.append(f"引脚功能“{ROLE_NAMES[role]}”必须且只能分配到一个支持的引脚")
    if role_counts.get(ROLE_KEY, 0) > 2:
        errors.append("按键输入功能最多分配到两个引脚")
    return errors


def crc32_canonical(image: bytes) -> int:
    data = bytearray(image)
    data[0:4] = b"\0\0\0\0"
    data[8:12] = b"\0\0\0\0"
    return zlib.crc32(bytes(data)) & 0xFFFFFFFF


def pack_config(cfg: dict) -> bytes:
    buf = bytearray()
    buf += struct.pack(
        _HEADER_FMT,
        CFG_MAGIC, CFG_VERSION, CFG_SIZE, 0,
        int(cfg["adc_vref_mv"]), int(cfg["adc_full_scale"]),
        int(cfg["bus_div_top_ohms"]), int(cfg["bus_div_bottom_ohms"]),
        int(cfg["shunt_microohm"]), int(cfg["shunt_gain"]),
        int(cfg["current_sample_mode"]), 0,
        int(cfg["ntc_pull_ohms"]), int(cfg["ntc_nominal_ohms"]),
        int(cfg["ntc_beta"]), int(cfg["ntc_ref_c_x100"]),
        int(cfg["ntc_topology"]), int(cfg["ntc_enabled"]), 0,
        CFG_PIN_COUNT,
    )
    for i, p in enumerate(cfg.get("pins") or []):
        label = str(p.get("label", "")).encode("ascii", errors="ignore")[:CFG_LABEL_LEN - 1]
        label = label.ljust(CFG_LABEL_LEN, b"\0")
        buf += struct.pack(
            _PIN_FMT,
            int(p.get("port", 0)), int(p.get("pin", 0)), int(p.get("mode", 0)),
            int(p.get("pull", 0)), int(p.get("level", 0)), int(p.get("func", 0)),
            int(p.get("remap", 0)), int(p.get("role", 0)), label,
        )
    buf += b"\0\0"
    assert len(buf) == CFG_SIZE
    crc = crc32_canonical(bytes(buf))
    struct.pack_into("<I", buf, 8, crc)
    return bytes(buf)


def unpack_config(image: bytes) -> dict:
    if len(image) < CFG_SIZE:
        raise ValueError("配置镜像长度不足")
    (magic, version, size, crc, vref, full, top, bottom, shunt, gain, mode,
     _r0, ntc_pull, ntc_nom, ntc_beta, ntc_ref, ntc_topo, ntc_en, _r1,
     pin_count) = struct.unpack_from(_HEADER_FMT, image, 0)
    cfg = {
        "magic": magic, "version": version, "size": size, "crc32": crc,
        "adc_vref_mv": vref, "adc_full_scale": full,
        "bus_div_top_ohms": top, "bus_div_bottom_ohms": bottom,
        "shunt_microohm": shunt, "shunt_gain": gain,
        "current_sample_mode": mode,
        "ntc_pull_ohms": ntc_pull, "ntc_nominal_ohms": ntc_nom,
        "ntc_beta": ntc_beta, "ntc_ref_c_x100": ntc_ref,
        "ntc_topology": ntc_topo, "ntc_enabled": ntc_en,
        "pin_count": pin_count, "pins": [],
    }
    off = _HEADER_SIZE
    for _ in range(CFG_PIN_COUNT):
        vals = struct.unpack_from(_PIN_FMT, image, off)
        off += _PIN_SIZE
        cfg["pins"].append({
            "port": vals[0], "pin": vals[1], "mode": vals[2], "pull": vals[3],
            "level": vals[4], "func": vals[5], "remap": vals[6], "role": vals[7],
            "label": vals[8].split(b"\0", 1)[0].decode("ascii", errors="ignore"),
        })
    return cfg


def read_config_via_send(send_one, timeout: float = 1.0) -> dict:
    """从固件 CFG,GET 读回当前生效配置；Flash 无效时固件返回默认值。"""
    def ask(cmd: str) -> list[str]:
        resp = send_one(cmd, timeout=timeout, log_io=False)
        if not resp:
            raise RuntimeError(f"设备未应答：{cmd}")
        return [part.strip() for part in resp.split(",")]

    info = ask("CFG,GET,INFO")
    if info[:2] != ["CFG", "INFO"] or len(info) < 6:
        raise RuntimeError(f"CFG,INFO 应答格式错误：{info}")
    cfg = default_config()
    cfg["version"] = int(info[2])
    cfg["_flash_valid"] = int(info[3]) == 1
    cfg["crc32"] = int(info[4])
    cfg["size"] = int(info[5])

    adc = ask("CFG,GET,ADC")
    if adc[:2] != ["CFG", "ADC"] or len(adc) < 6:
        raise RuntimeError(f"CFG,ADC 应答格式错误：{adc}")
    cfg["adc_vref_mv"] = int(adc[2])
    cfg["adc_full_scale"] = int(adc[3])
    cfg["bus_div_top_ohms"] = int(adc[4])
    cfg["bus_div_bottom_ohms"] = int(adc[5])

    cur = ask("CFG,GET,CUR")
    if cur[:2] != ["CFG", "CUR"] or len(cur) < 5:
        raise RuntimeError(f"CFG,CUR 应答格式错误：{cur}")
    cfg["shunt_microohm"] = int(cur[2])
    cfg["shunt_gain"] = int(cur[3])
    cfg["current_sample_mode"] = int(cur[4])

    ntc = ask("CFG,GET,NTC")
    if ntc[:2] != ["CFG", "NTC"] or len(ntc) < 8:
        raise RuntimeError(f"CFG,NTC 应答格式错误：{ntc}")
    cfg["ntc_pull_ohms"] = int(ntc[2])
    cfg["ntc_nominal_ohms"] = int(ntc[3])
    cfg["ntc_beta"] = int(ntc[4])
    cfg["ntc_ref_c_x100"] = int(ntc[5])
    cfg["ntc_topology"] = int(ntc[6])
    cfg["ntc_enabled"] = int(ntc[7])

    pins_resp = ask("CFG,GET,PINS")
    if pins_resp[:2] != ["CFG", "PINS"] or len(pins_resp) < 3:
        raise RuntimeError(f"CFG,PINS 应答格式错误：{pins_resp}")
    count = int(pins_resp[2])
    pins = []
    for idx in range(count):
        row = ask(f"CFG,GET,PIN,{idx}")
        if row[:2] != ["CFG", "PIN"] or len(row) < 11:
            raise RuntimeError(f"CFG,PIN,{idx} 应答格式错误：{row}")
        pins.append({
            "port": int(row[2]), "pin": int(row[3]), "mode": int(row[4]),
            "pull": int(row[5]), "level": int(row[6]), "func": int(row[7]),
            "remap": int(row[8]), "role": int(row[9]), "label": row[10],
        })
    cfg["pins"] = pins
    return cfg


def write_config_via_send(send_one, cfg: dict, progress=None) -> int:
    """按 BEGIN/DATA/FINISH 把完整配置镜像写入固件 Flash 预留页。

    返回规范化 CRC32；任一步失败会发送 ABORT 并抛出异常。
    """
    errors = validate_config(cfg)
    if errors:
        raise ValueError("；".join(errors))
    image = pack_config(cfg)
    crc = struct.unpack_from("<I", image, 8)[0]
    total = len(image) - 4
    try:
        resp = send_one(f"CFG,BEGIN,{len(image)},{crc:08X}", timeout=2.0, log_io=False)
        if not (resp or "").strip().startswith("OK,CFG,BEGIN"):
            raise RuntimeError(f"配置写入被拒绝：{resp!r}")
        offset = 4
        while offset < len(image):
            chunk = image[offset:offset + 64]
            resp = send_one(
                f"CFG,DATA,{offset},{chunk.hex().upper()}", timeout=2.0, log_io=False)
            expect = f"OK,CFG,DATA,{offset + len(chunk)}"
            if not (resp or "").strip().startswith(expect):
                raise RuntimeError(f"配置数据写入失败 @ {offset}：{resp!r}")
            offset += len(chunk)
            if progress:
                progress(offset - 4, total)
        resp = send_one(f"CFG,FINISH,{crc:08X}", timeout=3.0, log_io=False)
        if not (resp or "").strip().startswith("OK,CFG,FINISH"):
            raise RuntimeError(f"配置校验失败：{resp!r}")
        return crc
    except Exception:
        try:
            send_one("CFG,ABORT", timeout=0.8, log_io=False)
        except Exception:
            pass
        raise


# 面板内沿用 dc. 前缀引用本模块常量与函数
dc = sys.modules[__name__]


class DeviceConfigTab(ttk.Frame):
    def __init__(self, master, app):
        super().__init__(master, padding=8)
        self.app = app
        self.cfg = dc.default_config()
        self.cfg["_flash_valid"] = False
        self._busy = False
        self.selected_index = None
        self._vars = {}
        self._build_ui()
        self._sync_ui_from_cfg()

    # ---------- 界面 ----------
    def _build_ui(self):
        head = ttk.Frame(self)
        head.pack(fill="x", pady=(0, 6))
        ttk.Label(head, text="元件参数（采样、NTC、引脚功能，写入设备 Flash 配置页）",
                  font=("TkDefaultFont", 10, "bold")).pack(side="left")
        btns = ttk.Frame(head)
        btns.pack(side="right")
        self.read_btn = ttk.Button(btns, text="读取设备配置", command=self.read_from_device)
        self.read_btn.pack(side="left", padx=(0, 4))
        self.write_btn = ttk.Button(btns, text="写入设备 Flash", command=self.write_to_device)
        self.write_btn.pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="恢复默认值", command=self._load_defaults).pack(side="left")

        self.source_var = tk.StringVar(value="当前显示：固件默认参数（尚未读取设备）")
        ttk.Label(self, textvariable=self.source_var, foreground="#475569").pack(anchor="w")

        form = ttk.LabelFrame(self, text="电压 / 电流 / NTC 参数", padding=6)
        form.pack(fill="x", pady=(4, 6))
        fields = [
            ("adc_vref_mv", "ADC 参考电压 (mV)"),
            ("adc_full_scale", "ADC 满量程码"),
            ("bus_div_top_ohms", "母线分压上电阻 (Ω)"),
            ("bus_div_bottom_ohms", "母线分压下电阻 (Ω)"),
            ("shunt_microohm", "采样电阻 (µΩ)"),
            ("shunt_gain", "放大倍率"),
            ("ntc_pull_ohms", "NTC 上拉/分压电阻 (Ω)"),
            ("ntc_nominal_ohms", "NTC 标称阻值 (Ω)"),
            ("ntc_beta", "NTC B 值"),
            ("ntc_ref_c", "NTC 参考温度 (°C)"),
        ]
        for idx, (key, label) in enumerate(fields):
            r, c = divmod(idx, 3)
            ttk.Label(form, text=label).grid(row=r, column=c * 2, sticky="w", padx=(0 if c == 0 else 10, 2), pady=2)
            var = tk.StringVar()
            self._vars[key] = var
            ttk.Entry(form, textvariable=var, width=14).grid(row=r, column=c * 2 + 1, sticky="w", pady=2)

        row = (len(fields) + 2) // 3
        ttk.Label(form, text="电流采样模式").grid(row=row, column=0, sticky="w", pady=2)
        self.cur_mode_var = tk.StringVar()
        self.cur_mode_cb = ttk.Combobox(form, textvariable=self.cur_mode_var, state="readonly", width=14,
                                        values=[dc.CURRENT_MODE_NAMES[k] for k in sorted(dc.CURRENT_MODE_NAMES)])
        self.cur_mode_cb.grid(row=row, column=1, sticky="w", pady=2)
        ttk.Label(form, text="NTC 拓扑").grid(row=row, column=2, sticky="w", padx=(10, 2), pady=2)
        self.ntc_topo_var = tk.StringVar()
        self.ntc_topo_cb = ttk.Combobox(form, textvariable=self.ntc_topo_var, state="readonly", width=30,
                                        values=[dc.NTC_TOPOLOGY_NAMES[k] for k in sorted(dc.NTC_TOPOLOGY_NAMES)])
        self.ntc_topo_cb.grid(row=row, column=3, columnspan=2, sticky="w", pady=2)
        row += 1
        self.ntc_enabled_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(form, text="启用 NTC 温度采样", variable=self.ntc_enabled_var).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(4, 0))

        pin_area = ttk.LabelFrame(self, text="引脚功能（CubeMX 风格：功能 → 模式 → 上下拉/电平）", padding=6)
        pin_area.pack(fill="both", expand=True)
        left = ttk.Frame(pin_area)
        left.pack(side="left", fill="both", expand=True)
        cols = ("name", "label", "role", "func", "mode", "pull", "level")
        self.pin_tree = ttk.Treeview(left, columns=cols, show="headings", height=13, selectmode="browse")
        for col, text, width in (("name", "引脚", 55), ("label", "标签", 105),
                                 ("role", "引脚功能", 115), ("func", "外设模式", 88),
                                 ("mode", "GPIO 模式", 78), ("pull", "上下拉", 60),
                                 ("level", "电平", 55)):
            self.pin_tree.heading(col, text=text)
            self.pin_tree.column(col, width=width, anchor="w" if col == "label" else "center")
        self.pin_tree.pack(side="left", fill="both", expand=True)
        sb = ttk.Scrollbar(left, orient="vertical", command=self.pin_tree.yview)
        sb.pack(side="left", fill="y")
        self.pin_tree.configure(yscrollcommand=sb.set)
        self.pin_tree.bind("<<TreeviewSelect>>", self._on_pin_selected)

        right = ttk.LabelFrame(pin_area, text="所选引脚", padding=6)
        right.pack(side="left", fill="y", padx=(8, 0))
        self.pin_name_var = tk.StringVar(value="未选择")
        ttk.Label(right, textvariable=self.pin_name_var, font=("TkDefaultFont", 10, "bold")).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 4))

        def add_combo(row, label, attr, width=22):
            ttk.Label(right, text=label).grid(row=row, column=0, sticky="w", pady=2)
            var = tk.StringVar()
            cb = ttk.Combobox(right, textvariable=var, state="readonly", width=width)
            cb.grid(row=row, column=1, sticky="w", pady=2)
            setattr(self, attr + "_var", var)
            setattr(self, attr + "_cb", cb)
            return cb

        self.role_cb = add_combo(1, "引脚功能", "pin_role", width=26)
        self.func_cb = add_combo(2, "外设模式", "pin_func")
        self.mode_cb = add_combo(3, "GPIO 模式", "pin_mode")
        self.pull_cb = add_combo(4, "上下拉", "pin_pull")
        self.level_cb = add_combo(5, "电平", "pin_level")
        ttk.Label(right, text="标签").grid(row=6, column=0, sticky="w", pady=2)
        self.pin_label_var = tk.StringVar()
        ttk.Entry(right, textvariable=self.pin_label_var, width=24).grid(row=6, column=1, sticky="w", pady=2)
        self.apply_pin_btn = ttk.Button(right, text="应用引脚修改", command=self._apply_selected_pin)
        self.apply_pin_btn.grid(row=7, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ttk.Label(right, text="提示：电流/电压/温度采样可在 ADC 引脚间迁移；\n"
                              "编码器/串口/刹车/PWM 功能由外设固定引脚决定。\n"
                              + dc.UNSUPPORTED_ROLE_NAME + "：固件无对应采样与控制链路，\n选择后会提示并拒绝写入。",
                  foreground="#9a3412", justify="left").grid(row=8, column=0, columnspan=2, sticky="w", pady=(6, 0))
        self.role_cb.bind("<<ComboboxSelected>>", self._on_role_changed)
        self.func_cb.bind("<<ComboboxSelected>>", self._on_func_changed)
        self.mode_cb.bind("<<ComboboxSelected>>", self._on_mode_changed)
        self.pull_cb.bind("<<ComboboxSelected>>", self._on_pull_or_level_changed)
        self.level_cb.bind("<<ComboboxSelected>>", self._on_pull_or_level_changed)

        bottom = ttk.Frame(self)
        bottom.pack(fill="x", pady=(6, 0))
        self.progress = ttk.Progressbar(bottom, mode="determinate", maximum=100)
        self.progress.pack(fill="x", pady=(0, 3))
        self.status_var = tk.StringVar(value="就绪：修改后点击“写入设备 Flash”，写入前需关断输出")
        ttk.Label(bottom, textvariable=self.status_var, foreground="#475569").pack(anchor="w")

    # ---------- 状态与转换 ----------
    def _set_status(self, text):
        self.status_var.set(text)
        try:
            self.app.log(f"[CFG] {text}")
        except Exception:
            pass

    def _require_link(self, silent=False):
        ser = getattr(self.app, "ser", None)
        if ser is not None and getattr(ser, "is_open", False):
            return True
        if not silent:
            messagebox.showwarning("未连接串口", "请先连接设备后再读写元件参数", parent=self)
        return False

    def _send(self, cmd, timeout=1.0, log_io=False):
        return self.app.send_one(cmd, timeout=timeout, log_io=log_io)

    def _set_busy(self, busy):
        self._busy = bool(busy)
        state = "disabled" if busy else "normal"
        try:
            self.read_btn.configure(state=state)
            self.write_btn.configure(state=state)
        except tk.TclError:
            pass

    @staticmethod
    def _fmt_float(value, places=2):
        return f"{float(value):.{places}f}"

    def _sync_ui_from_cfg(self):
        cfg = self.cfg
        for key in ("adc_vref_mv", "adc_full_scale", "bus_div_top_ohms",
                    "bus_div_bottom_ohms", "shunt_microohm", "shunt_gain",
                    "ntc_pull_ohms", "ntc_nominal_ohms", "ntc_beta"):
            self._vars[key].set(str(int(cfg.get(key, 0))))
        self._vars["ntc_ref_c"].set(self._fmt_float(int(cfg.get("ntc_ref_c_x100", 0)) / 100.0))
        self.cur_mode_var.set(dc.CURRENT_MODE_NAMES.get(int(cfg.get("current_sample_mode", 0)),
                                                       dc.CURRENT_MODE_NAMES[0]))
        self.ntc_topo_var.set(dc.NTC_TOPOLOGY_NAMES.get(int(cfg.get("ntc_topology", 0)),
                                                       dc.NTC_TOPOLOGY_NAMES[0]))
        self.ntc_enabled_var.set(bool(cfg.get("ntc_enabled", 1)))
        self._populate_pin_tree()
        if self.selected_index is not None:
            self._load_pin_detail()
        else:
            self._load_pin_detail()

    def _populate_pin_tree(self):
        self.pin_tree.delete(*self.pin_tree.get_children())
        for idx, p in enumerate(self.cfg.get("pins", [])):
            d = dc.PIN_DEFS[idx]
            self.pin_tree.insert("", "end", iid=str(idx), values=(
                d["name"], p.get("label", ""),
                dc.ROLE_NAMES.get(int(p.get("role", 0)), str(p.get("role"))),
                dc.FUNC_NAMES.get(int(p.get("func", 0)), str(p.get("func"))),
                dc.MODE_NAMES.get(int(p.get("mode", 0)), str(p.get("mode"))),
                dc.PULL_NAMES.get(int(p.get("pull", 0)), str(p.get("pull"))),
                dc.LEVEL_NAMES.get(int(p.get("level", 0)), str(p.get("level"))),
            ))
        if self.selected_index is None and self.cfg.get("pins"):
            self.selected_index = 0
        if self.selected_index is not None:
            iid = str(self.selected_index)
            if self.pin_tree.exists(iid):
                self.pin_tree.selection_set(iid)
                self.pin_tree.see(iid)

    def _update_pin_row(self, idx):
        p = self.cfg["pins"][idx]
        self.pin_tree.item(str(idx), values=(
            dc.PIN_DEFS[idx]["name"], p.get("label", ""),
            dc.ROLE_NAMES.get(int(p.get("role", 0)), str(p.get("role"))),
            dc.FUNC_NAMES.get(int(p.get("func", 0)), str(p.get("func"))),
            dc.MODE_NAMES.get(int(p.get("mode", 0)), str(p.get("mode"))),
            dc.PULL_NAMES.get(int(p.get("pull", 0)), str(p.get("pull"))),
            dc.LEVEL_NAMES.get(int(p.get("level", 0)), str(p.get("level"))),
        ))

    # ---------- 引脚编辑 ----------
    def _on_pin_selected(self, _event=None):
        sel = self.pin_tree.selection()
        if not sel:
            return
        self.selected_index = int(sel[0])
        self._load_pin_detail()

    def _load_pin_detail(self):
        if self.selected_index is None or self.selected_index >= len(self.cfg.get("pins", [])):
            return
        idx = self.selected_index
        p = self.cfg["pins"][idx]
        func = int(p.get("func", 0))
        self.pin_name_var.set(f"{dc.PIN_DEFS[idx]['name']}  ({dc.PIN_DEFS[idx]['label'] or '自由引脚'})")
        allowed_roles = dc.allowed_roles(idx)
        self.role_cb.configure(values=[dc.ROLE_NAMES[r] for r in allowed_roles] + [dc.UNSUPPORTED_ROLE_NAME])
        self.pin_role_var.set(dc.ROLE_NAMES.get(int(p.get("role", 0)), dc.ROLE_NAMES[0]))
        funcs = dc.allowed_functions(idx)
        self.func_cb.configure(values=[dc.FUNC_NAMES[f] for f in funcs])
        self.pin_func_var.set(dc.FUNC_NAMES.get(func, str(func)))
        # 已分配固定外设功能的引脚不允许改动信号类型，否则校验必然失败
        self.func_cb.configure(state="disabled" if int(p.get("role", 0)) else "readonly")
        # 选择功能后刷新模式/上下拉/电平可选集
        self._refresh_pin_choices(update_values=True)

    def _refresh_pin_choices(self, update_values=False):
        idx = self.selected_index
        if idx is None:
            return
        p = self.cfg["pins"][idx]
        func = int(p.get("func", 0))
        modes = dc.allowed_modes(p, idx)
        if modes and int(p.get("mode", 0)) not in modes:
            p["mode"] = dc.recommended_mode(func, int(p.get("mode", 0)))
        self.mode_cb.configure(values=[dc.MODE_NAMES[m] for m in dc.allowed_modes(p, idx)])
        self.pin_mode_var.set(dc.MODE_NAMES.get(int(p.get("mode", 0)), ""))
        pulls = dc.allowed_pulls(p, idx)
        if pulls and int(p.get("pull", 0)) not in pulls:
            p["pull"] = 0
        self.pull_cb.configure(values=[dc.PULL_NAMES[v] for v in dc.allowed_pulls(p, idx)])
        self.pin_pull_var.set(dc.PULL_NAMES.get(int(p.get("pull", 0)), ""))
        levels = dc.allowed_levels(p, idx)
        if levels and int(p.get("level", 0)) not in levels:
            p["level"] = 0
        self.level_cb.configure(values=[dc.LEVEL_NAMES[v] for v in dc.allowed_levels(p, idx)])
        self.pin_level_var.set(dc.LEVEL_NAMES.get(int(p.get("level", 0)), ""))
        self.pin_label_var.set(p.get("label", ""))
        if update_values:
            self._update_pin_row(idx)

    @staticmethod
    def _name_to_id(name, mapping):
        for key, value in mapping.items():
            if value == name:
                return key
        return None

    def _on_role_changed(self, _event=None):
        if self.pin_role_var.get() == dc.UNSUPPORTED_ROLE_NAME:
            self._set_status("当前固件未实现油门输入采样与控制链路，无法配置该功能")
            try:
                messagebox.showwarning(
                    "该引脚功能无法实现",
                    "当前固件没有油门（模拟量/脉冲）输入采样和闭环控制链路，\n"
                    "无法把引脚配置为“油门输入”。\n"
                    "请选择其它已实现的引脚功能，或先升级固件。",
                    parent=self)
            except tk.TclError:
                pass
            idx = self.selected_index
            if idx is not None:
                self.pin_role_var.set(dc.ROLE_NAMES.get(int(self.cfg["pins"][idx].get("role", 0)), dc.ROLE_NAMES[0]))

    def _on_func_changed(self, _event=None):
        idx = self.selected_index
        if idx is None:
            return
        p = self.cfg["pins"][idx]
        func = self._name_to_id(self.pin_func_var.get(), dc.FUNC_NAMES)
        if func is None or func not in dc.allowed_functions(idx):
            return
        p["func"] = func
        p["mode"] = dc.recommended_mode(func, int(p.get("mode", 0)))
        if p["mode"] not in (0, 6):
            p["pull"] = 0
            p["level"] = 0
        else:
            p["level"] = 0
        self._refresh_pin_choices(update_values=True)

    def _on_mode_changed(self, _event=None):
        idx = self.selected_index
        if idx is None:
            return
        p = self.cfg["pins"][idx]
        mode = self._name_to_id(self.pin_mode_var.get(), dc.MODE_NAMES)
        if mode is not None and mode in dc.allowed_modes(p, idx):
            p["mode"] = mode
        self._refresh_pin_choices(update_values=True)

    def _on_pull_or_level_changed(self, _event=None):
        idx = self.selected_index
        if idx is None:
            return
        p = self.cfg["pins"][idx]
        pull = self._name_to_id(self.pin_pull_var.get(), dc.PULL_NAMES)
        if pull is not None and pull in dc.allowed_pulls(p, idx):
            p["pull"] = pull
        level = self._name_to_id(self.pin_level_var.get(), dc.LEVEL_NAMES)
        if level is not None and level in dc.allowed_levels(p, idx):
            p["level"] = level
        self._update_pin_row(idx)

    def _apply_selected_pin(self):
        idx = self.selected_index
        if idx is None:
            return
        role_name = self.pin_role_var.get()
        if role_name == dc.UNSUPPORTED_ROLE_NAME:
            self._on_role_changed()
            return
        role = self._name_to_id(role_name, dc.ROLE_NAMES)
        if role is None or role not in dc.allowed_roles(idx):
            self._set_status("该引脚不支持所选引脚功能，未修改")
            return
        trial = copy.deepcopy(self.cfg)
        p = trial["pins"][idx]
        p["role"] = role
        p["label"] = self.pin_label_var.get().strip()
        p["remap"] = 0
        if role != 0:
            need = dc.role_auto_setup(role, idx)
            if need is None:
                self._set_status("所选引脚功能与当前引脚不兼容，未修改")
                return
            p.update(need)
            # 唯一功能（五路采样、编码器、刹车、串口等）分配到新引脚时，
            # 自动从其他引脚移除同一角色。
            if role in dc.ROLE_MEASUREMENT or role in dc.ROLE_UNIQUE:
                for j, other in enumerate(trial["pins"]):
                    if j != idx and int(other.get("role", 0)) == role:
                        other["role"] = 0
        else:
            func = self._name_to_id(self.pin_func_var.get(), dc.FUNC_NAMES)
            mode = self._name_to_id(self.pin_mode_var.get(), dc.MODE_NAMES)
            pull = self._name_to_id(self.pin_pull_var.get(), dc.PULL_NAMES)
            level = self._name_to_id(self.pin_level_var.get(), dc.LEVEL_NAMES)
            if None in (func, mode, pull, level):
                self._set_status("引脚选项无效，未修改")
                return
            p["func"], p["mode"], p["pull"], p["level"] = func, mode, pull, level
        errs = dc.validate_config(trial)
        if errs:
            self._set_status("引脚修改无效：" + errs[0])
            try:
                messagebox.showerror("引脚配置无效", "\n".join(errs[:10]), parent=self)
            except tk.TclError:
                pass
            self._load_pin_detail()
            return
        self.cfg = trial
        for j, other in enumerate(self.cfg["pins"]):
            self._update_pin_row(j)
        self._load_pin_detail()
        self._set_status(f"{dc.PIN_DEFS[idx]['name']} 已设置为“{role_name}”（本地待写入）")

    # ---------- 表单收集 ----------
    def _collect_cfg(self):
        """把表单值收集成完整配置字典；格式错误抛出 ValueError。"""
        cfg = copy.deepcopy(self.cfg)
        int_fields = ("adc_vref_mv", "adc_full_scale", "bus_div_top_ohms",
                      "bus_div_bottom_ohms", "shunt_microohm", "shunt_gain",
                      "ntc_pull_ohms", "ntc_nominal_ohms", "ntc_beta")
        for key in int_fields:
            text = self._vars[key].get().strip()
            try:
                cfg[key] = int(text, 10)
            except ValueError:
                raise ValueError(f"参数 {key} 不是整数：{text!r}")
        try:
            temp_c = float(self._vars["ntc_ref_c"].get().strip())
        except ValueError:
            raise ValueError("NTC 参考温度不是数值")
        cfg["ntc_ref_c_x100"] = int(round(temp_c * 100.0))
        mode = dc.CURRENT_MODE_NAMES and self._name_to_id(self.cur_mode_var.get(), dc.CURRENT_MODE_NAMES)
        if mode is None:
            raise ValueError("电流采样模式无效")
        cfg["current_sample_mode"] = mode
        topo = self._name_to_id(self.ntc_topo_var.get(), dc.NTC_TOPOLOGY_NAMES)
        if topo is None:
            raise ValueError("NTC 拓扑无效")
        cfg["ntc_topology"] = topo
        cfg["ntc_enabled"] = 1 if self.ntc_enabled_var.get() else 0
        cfg["version"] = dc.CFG_VERSION
        cfg["size"] = dc.CFG_SIZE
        cfg["pin_count"] = dc.CFG_PIN_COUNT
        cfg["magic"] = dc.CFG_MAGIC
        return cfg

    def _load_defaults(self):
        if self._busy:
            return
        self.cfg = dc.default_config()
        self.cfg["_flash_valid"] = False
        self.selected_index = None
        self.source_var.set("当前显示：固件默认参数（尚未写入设备）")
        self._sync_ui_from_cfg()
        self._set_status("已恢复默认参数到界面；点击“写入设备 Flash”后才会生效")

    # ---------- 设备读取/写入 ----------
    def read_from_device(self, silent=False):
        if self._busy:
            return
        if not self._require_link(silent):
            return
        self._set_busy(True)
        self._set_status("正在从设备读取元件参数...")
        self.progress.configure(value=0)

        def worker():
            try:
                cfg = dc.read_config_via_send(self._send)
                self.app._ui_on_main(self._on_read_ok, cfg, silent)
            except Exception as exc:
                self.app._ui_on_main(self._on_task_error, "读取元件参数失败", exc, silent)
            finally:
                self.app._ui_on_main(self._finish_task)

        threading.Thread(target=worker, daemon=True, name="cfg-read").start()

    def auto_read(self):
        """连接成功后静默读取一次；失败只写日志，不打断连接。"""
        self.app._ui_on_main(self._auto_read_main)

    def _auto_read_main(self):
        if self._busy or not self._require_link(silent=True):
            return
        self.read_from_device(silent=True)

    def _on_read_ok(self, cfg, silent):
        self.cfg = cfg
        self.source_var.set(
            "当前显示：设备 Flash 配置" if cfg.get("_flash_valid", True)
            else "当前显示：设备当前生效的固件默认参数（Flash 配置无效）")
        if self.selected_index is None:
            self.selected_index = 0
        elif self.selected_index >= len(cfg.get("pins", [])):
            self.selected_index = 0
        self._sync_ui_from_cfg()
        self.progress.configure(value=0)
        self._set_status("已从设备读取当前配置")
        if not silent:
            try:
                self.app.log(f"[CFG] 读取成功：{len(cfg.get('pins', []))} 个引脚，"
                             f"Flash 有效={bool(cfg.get('_flash_valid', True))}")
            except Exception:
                pass

    def _finish_task(self):
        self._set_busy(False)

    def _on_task_error(self, title, exc, silent=False):
        self.progress.configure(value=0)
        self._set_status(f"{title}：{exc}")
        if not silent:
            try:
                messagebox.showerror(title, str(exc), parent=self)
            except tk.TclError:
                pass

    def write_to_device(self):
        if self._busy:
            return
        if not self._require_link():
            return
        try:
            cfg = self._collect_cfg()
        except Exception as exc:
            self._set_status(f"参数格式错误：{exc}")
            messagebox.showerror("参数格式错误", str(exc), parent=self)
            return
        errors = dc.validate_config(cfg)
        if errors:
            self._set_status("参数校验失败：" + "；".join(errors[:3]))
            messagebox.showerror("参数校验失败", "\n".join(errors[:12]), parent=self)
            return
        self._set_busy(True)
        self.progress.configure(value=0)
        self._set_status("正在写入设备 Flash（需输出关断）...")

        def on_progress(done, total):
            pct = int(done * 100 / total) if total else 0
            self.app._ui_on_main(self.progress.configure, value=pct)

        def worker():
            try:
                crc = dc.write_config_via_send(self._send, cfg, progress=on_progress)
                actual = dc.read_config_via_send(self._send)
                self.app._ui_on_main(self._on_write_ok, actual, crc)
            except Exception as exc:
                self.app._ui_on_main(self._on_task_error, "写入元件参数失败", exc, False)
            finally:
                self.app._ui_on_main(self._finish_task)

        threading.Thread(target=worker, daemon=True, name="cfg-write").start()

    def _on_write_ok(self, cfg, crc):
        self.cfg = cfg
        self.source_var.set("当前显示：设备 Flash 配置（已回读确认）")
        self.selected_index = min(self.selected_index or 0, max(len(cfg.get("pins", [])) - 1, 0))
        self._sync_ui_from_cfg()
        self.progress.configure(value=100)
        self._set_status(f"写入并回读确认成功：CRC32=0x{crc:08X}")
        try:
            self.app.log(f"[CFG] Flash 配置写入成功，回读确认 CRC32=0x{crc:08X}")
        except Exception:
            pass
