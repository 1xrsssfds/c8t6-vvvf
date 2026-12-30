#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DTC 全局高级参数与环宽—频率曲线面板（上位机）。

与固件 Core/Inc/dtc.h 的 DTCAdvancedIndex_t / Core/Src/dtc.c 的 s_adv_* 对齐。

音调/环宽只有一个调节入口：本面板的可变节点数（1～17 个）(频率, 环宽) 曲线。
节点可在图上直接二维拖动（横向改频率、纵向改环宽），也可点选后输入精确频率
与环宽；节点数设为 1 即为恒定环宽。未使用的节点槽位在发送时填为与末节点同频
同宽，固件归一化后自动合并忽略，协议仍固定为 49 项 DTCADV。
固件按频率排序后做光滑三次 Hermite 插值，松开鼠标或点「设定」即实时下发。
同一张图同步显示音调随频率的变化曲线 f_sw(f)。

其余 DTC 高级参数沿用主窗口「读参数 / 发参数」的读写约定，每行也可单点「立即」。
"""

import threading
import tkinter as tk
from tkinter import ttk

from protocol_utils import MODE_LABELS

# 与 Core/Inc/dtc.h 的 DTCAdvancedIndex_t 前 15 项严格对齐。
# kind: "int" 直接填入 uint16 原始值；"enum" 用下拉选择。
DTC_GLOBAL_SPECS = [
    # idx, key, 显示名, 单位提示, kind, min, max, default, choices
    (0,  "MUTE_FREQ_X10",    "上电静音频率门限", "×0.1 Hz（低于此频率不输出）", "int", 0, 2000, 5),
    (1,  "MUTE_RATIO",       "静音调制比门限",   "×1000（MI 低于此值不输出）",   "int", 0, 2000, 20),
    (2,  "SOFTSTART_MS",     "软启动保持零矢量", "ms（上电后保持零矢量时长）",   "int", 0, 1000, 5),
    (3,  "MIN_SWITCH_TICKS", "最小换流间隔",     "44.1 kHz 控制拍数（≥1）",      "int", 1, 200, 1),
    (4,  "FLUX_STEP_MODE",   "磁链积分步长模式", "0固定/1×MI/2×MI×f/50Hz",      "enum", 0, 2, 0,
        {0: "固定步长", 1: "×调制比 MI", 2: "×MI×f/50Hz"}),
    (5,  "FLUX_STEP_GAIN",   "积分步长增益",     "×1000",                        "int", 0, 4000, 1000),
    (6,  "WIDTH_SLEW",       "环宽相对步进上限", "×1000（每刷新最大相对步长，≥1000 即不限）", "int", 1, 1000, 250),
    (7,  "MI_MODE",          "调制比 MI 来源",   "0策略表/1 V/f/2 手动",         "enum", 0, 2, 0,
        {0: "策略表", 1: "V/f 曲线", 2: "手动固定"}),
    (8,  "MI_MANUAL",        "手动 MI 值",       "×1000（MI_MODE=2 时生效）",    "int", 0, 2000, 1000),
    (9,  "MI_GAIN",          "MI 总增益",        "×1000",                        "int", 0, 2000, 1000),
    (10, "VF_OFFSET",        "V/f 起始偏移",     "×1000（0.01=10）",             "int", 0, 1000, 10),
    (11, "VF_SLOPE",         "V/f 斜率",         "×1000（1.27324=1273）",        "int", 0, 4000, 1273),
    (12, "VF_KNEE_X10",      "V/f 拐点频率",     "×0.1 Hz（60 Hz=600）",         "int", 1, 2000, 600),
    (13, "DSC_MIN_FREQ_X10", "DSC 切换频率（保留）", "×0.1 Hz（不参与几何切换）", "int", 0, 2000, 180),
    (14, "MAX_MI",           "MI 滤波上限",      "×1000（1.2=1200）",            "int", 1, 2000, 1200),
]

# 环宽曲线节点与固件 DTC_CURVE_* 严格一致：
# 最多 17 对 (频率×0.1Hz, 环宽×0.01µs)，实际启用数 1～17，频率不写死 400 Hz。
DTC_CURVE_POINTS = 17
DTC_CURVE_MIN_FREQ_X10 = 0
DTC_CURVE_MAX_FREQ_X10 = 65535
DTC_CURVE_MIN_CS = 1
DTC_CURVE_MAX_CS = 60000
DTC_CURVE_DEFAULT_STEP_X10 = 250   # 默认节点间距 25 Hz
DTC_CURVE_DEFAULT_CS = 110         # 默认环宽 1.10 µs
DTC_GLOBAL_COUNT = len(DTC_GLOBAL_SPECS)

# 线协议 DTCADV,GET / SET 的完整 49 项（前 15 项全局参数 + 17 对曲线节点槽位）。
DTC_ADV_SPECS = DTC_GLOBAL_SPECS + [
    spec
    for i in range(DTC_CURVE_POINTS)
    for spec in (
        (DTC_GLOBAL_COUNT + 2 * i, f"CURVE_F{i}", f"环宽节点 {i} 频率",
         "×0.1 Hz", "int", DTC_CURVE_MIN_FREQ_X10, DTC_CURVE_MAX_FREQ_X10,
         i * DTC_CURVE_DEFAULT_STEP_X10),
        (DTC_GLOBAL_COUNT + 2 * i + 1, f"CURVE_W{i}", f"环宽节点 {i} 环宽",
         "×0.01 µs", "int", DTC_CURVE_MIN_CS, DTC_CURVE_MAX_CS,
         DTC_CURVE_DEFAULT_CS),
    )
]
DTC_ADV_COUNT = len(DTC_ADV_SPECS)

# 滞环开关频率解析模型（与 dtc.c 同构）：
#   D = MI*f/63.7（有效矢量占空比，峰值 D=0.5 -> MI*f≈32）
#   f_sw ≈ 9400 * D(1-D) / width_us
DTC_FSW_COEF = 9400.0
DTC_D_FACTOR = 63.7


def _default_curve_nodes():
    return [(i * DTC_CURVE_DEFAULT_STEP_X10, DTC_CURVE_DEFAULT_CS)
            for i in range(DTC_CURVE_POINTS)]


def _decode_curve_nodes(values):
    """从固件 49 项 DTCADV 值中解析实际启用的节点数（1～17）。

    未使用的槽位由上位机填为与末节点同频同宽，固件归一化按同频合并；
    这里按相同规则去重，即得到实际生效的节点列表。
    """
    nodes = []
    for i in range(DTC_CURVE_POINTS):
        try:
            f = int(values[DTC_GLOBAL_COUNT + 2 * i])
            w = int(values[DTC_GLOBAL_COUNT + 2 * i + 1])
        except (IndexError, TypeError, ValueError):
            continue
        f = max(DTC_CURVE_MIN_FREQ_X10, min(DTC_CURVE_MAX_FREQ_X10, f))
        w = max(DTC_CURVE_MIN_CS, min(DTC_CURVE_MAX_CS, w))
        nodes.append((f, w))
    nodes.sort(key=lambda n: n[0])
    # 同频只保留最后一次写入（与 dtc_curve_normalize 一致）。
    merged = []
    for f, w in nodes:
        if merged and merged[-1][0] == f:
            merged[-1] = (f, w)
        else:
            merged.append((f, w))
    return merged or [(0, DTC_CURVE_DEFAULT_CS)]


def _encode_curve_nodes(nodes):
    """把 N 个有效节点填充到 17 对槽位，其余重复末节点供固件归一化合并。"""
    ordered = sorted(nodes, key=lambda n: n[0])[:DTC_CURVE_POINTS]
    tail = ordered[-1] if ordered else (0, DTC_CURVE_DEFAULT_CS)
    out = list(ordered)
    while len(out) < DTC_CURVE_POINTS:
        out.append(tail)
    return out


class DTCAdvancedPanel(ttk.Frame):
    """DTC 全局高级参数面板，挂到上位机主窗口的 Notebook 上。"""

    def __init__(self, master, app, **kwargs):
        super().__init__(master, **kwargs)
        self._app = app
        self._device_values = None  # 最近一次从设备读回的 49 项，或 None
        # 参数来自固件读回或用户显式下发；未就绪时 collect_values() 返回 None，
        # 主窗口「发参数」会跳过 DTCADV 下发。曲线本身始终可拖拽预览。
        self._ready = False
        self._entries = [None] * DTC_GLOBAL_COUNT
        self._curve_nodes = _default_curve_nodes()
        self._selected_node = 0
        self._drag_index = None
        self._sending = False
        self._build_ui()
        self._build_curve_editor()
        self._draw_curve()

    # 值读取辅助
    def _entry_int(self, idx):
        """读取某项全局参数当前 UI 值，非法时回退默认值。"""
        kind, widget, _meta = self._entries[idx]
        if kind == "enum":
            text = widget.get().strip()
            try:
                return int(text.split(":", 1)[0]) if ":" in text else int(text)
            except (TypeError, ValueError):
                return int(DTC_GLOBAL_SPECS[idx][7])
        try:
            return int(widget.get().strip())
        except (ValueError, AttributeError):
            return int(DTC_GLOBAL_SPECS[idx][7])

    def _sorted_nodes(self):
        """按频率升序返回节点对列表（不改变拖拽中的原始顺序）。"""
        return sorted(self._curve_nodes, key=lambda n: n[0])

    def _curve_width_us(self, f_x10):
        """按固件同构的光滑三次 Hermite 插值求环宽（µs）。"""
        nodes = self._sorted_nodes()
        if len(nodes) == 1 or f_x10 <= nodes[0][0]:
            return nodes[0][1] / 100.0
        if f_x10 >= nodes[-1][0]:
            return nodes[-1][1] / 100.0
        last = len(nodes) - 1
        for i in range(last):
            if f_x10 <= nodes[i + 1][0]:
                break
        h = nodes[i + 1][0] - nodes[i][0]
        if h <= 0:
            return nodes[i + 1][1] / 100.0
        t = (f_x10 - nodes[i][0]) / h
        t2, t3 = t * t, t * t * t
        h00 = 2 * t3 - 3 * t2 + 1
        h10 = t3 - 2 * t2 + t
        h01 = -2 * t3 + 3 * t2
        h11 = t3 - t2
        w0, w1 = nodes[i][1] / 100.0, nodes[i + 1][1] / 100.0
        dw = w1 - w0

        def tangent(k):
            if 0 < k < last and nodes[k + 1][0] > nodes[k - 1][0]:
                dws = (nodes[k + 1][1] - nodes[k - 1][1]) / 100.0
                dfs = nodes[k + 1][0] - nodes[k - 1][0]
                d = dws / dfs * h
            else:
                d = dw
            lim = 3 * abs(dw)
            return max(-lim, min(lim, d))

        val = w0 * h00 + tangent(i) * h10 + w1 * h01 + tangent(i + 1) * h11
        return max(0.01, min(600.0, val))

    def collect_values(self):
        """收集全部 49 项 DTCADV 当前值；未就绪或有空项时返回 None。"""
        if not self._ready:
            return None
        values = []
        for idx in range(DTC_GLOBAL_COUNT):
            kind, widget, _meta = self._entries[idx]
            if kind == "int" and not widget.get().strip():
                return None
            values.append(self._entry_int(idx))
        for f, w in _encode_curve_nodes(self._curve_nodes):
            values.extend((f, w))
        return values

    def is_ready(self) -> bool:
        """是否已有可下发的参数（来自固件读回，或用户逐项填满并应用曲线）。"""
        return bool(self._ready)

    def _check_complete(self):
        """用户手工填满全部全局项后，视为可下发。"""
        for _kind, widget, _meta in self._entries:
            if not widget.get().strip():
                self._ready = False
                self._set_status("尚未从固件读取：连接后自动读回，读回前不会下发",
                                 error=True)
                return
        self._ready = True
        self._set_status("已填写全部参数，随主窗口「发参数」统一下发")

    def apply_values(self, values):
        """把设备读回的 DTCADV 值填到 UI（供上电/读参数调用）。"""
        if not values or len(values) < DTC_GLOBAL_COUNT:
            return
        ok = 0
        for idx in range(DTC_GLOBAL_COUNT):
            try:
                val = int(values[idx])
            except (TypeError, ValueError):
                continue
            kind, widget, meta = self._entries[idx]
            if kind == "enum":
                match = next((f"{k}:{v}" for k, v in meta.items() if k == val), None)
                if match:
                    widget.set(match)
            else:
                widget.delete(0, "end")
                widget.insert(0, str(val))
            ok += 1
        if len(values) >= DTC_ADV_COUNT:
            self._curve_nodes = _decode_curve_nodes(values)
            ok += 2 * len(self._curve_nodes)
        self._selected_node = min(self._selected_node, len(self._curve_nodes) - 1)
        self._device_values = self.collect_values()
        self._ready = True
        self._sync_node_controls()
        self._set_status(f"已从固件读回 {ok}/{DTC_ADV_COUNT} 项（启用 {len(self._curve_nodes)} 个节点）")
        self._draw_curve()

    def reset_to_defaults(self):
        """就地回填出厂默认值，不发送（显式操作，回填后允许下发）。"""
        for idx, spec in enumerate(DTC_GLOBAL_SPECS):
            default = spec[7]
            kind, widget, meta = self._entries[idx]
            if kind == "enum":
                match = next((f"{k}:{v}" for k, v in meta.items() if k == default), None)
                if match:
                    widget.set(match)
            else:
                widget.delete(0, "end")
                widget.insert(0, str(default))
        self._curve_nodes = _default_curve_nodes()
        self._selected_node = 0
        self._device_values = None
        self._ready = True
        self._sync_node_controls()
        self._set_status("已回填默认值，可点「应用曲线」或主窗口「发参数」下发")
        self._draw_curve()

    # 实时下发
    def _validated_value(self, idx):
        """校验并返回某行当前 UI 原始整数；空值/非数字/越界返回 None。"""
        _spec = DTC_GLOBAL_SPECS[idx]
        kind, widget, meta = self._entries[idx]
        text = widget.get().strip()
        if not text:
            return None
        try:
            if kind == "enum":
                val = int(text.split(":", 1)[0])
                return val if val in meta else None
            val = int(text)
        except (ValueError, AttributeError, TypeError):
            return None
        vmin, vmax = meta
        return val if vmin <= val <= vmax else None

    def _send_live(self, pairs, desc):
        """后台线程逐项发送 DTCADV,SET，不重传整张策略表，完成后回 UI 更新状态。"""
        app = getattr(self, "_app", None)
        ser = getattr(app, "ser", None)
        if app is None or ser is None or not getattr(ser, "is_open", False):
            self._set_status("串口未连接：实时下发需要先连接设备", error=True)
            return
        if self._sending:
            self._set_status("上一次下发尚未完成，请稍候", error=True)
            return
        self._sending = True

        def worker():
            failed = []
            for idx, val in pairs:
                try:
                    resp = app.send_one(f"DTCADV,SET,{idx},{val}", timeout=0.8)
                    if not (resp and resp.startswith(f"OK,DTCADV,{idx}")):
                        failed.append(f"#{idx}={val}（{resp or '无应答'}）")
                except Exception as exc:
                    failed.append(f"#{idx}={val}（{exc}）")

            def done():
                self._sending = False
                if failed:
                    self._set_status(f"{desc} 下发失败：" + "；".join(failed[:3]),
                                     error=True)
                else:
                    self._set_status(f"{desc} 已实时下发（{len(self._curve_nodes)} 个节点）",
                                     error=False)
                self._draw_curve()

            try:
                app._ui_on_main(done)
            except Exception:
                try:
                    done()
                except Exception:
                    pass

        threading.Thread(target=worker, daemon=True, name="dtc-live-set").start()

    def _send_live_single(self, idx):
        if not self._ready:
            self._set_status("请先连接并从固件读取参数后再实时下发", error=True)
            return
        val = self._validated_value(idx)
        if val is None:
            self._set_status(f"参数 #{idx} 为空或超出允许范围", error=True)
            return
        self._send_live([(idx, val)], f"参数 #{idx}")

    def _curve_pairs(self):
        """返回 17 对槽位的 DTCADV,SET 序号与值；未用槽位也下发以清除旧节点。"""
        pairs = []
        for i, (f, w) in enumerate(_encode_curve_nodes(self._curve_nodes)):
            pairs.append((DTC_GLOBAL_COUNT + 2 * i, f))
            pairs.append((DTC_GLOBAL_COUNT + 2 * i + 1, w))
        return pairs

    def _send_all_live(self):
        if not self._ready:
            self._set_status("请先连接并从固件读取参数后再实时下发", error=True)
            return
        pairs = []
        for idx in range(DTC_GLOBAL_COUNT):
            val = self._validated_value(idx)
            if val is None:
                self._set_status(f"参数 #{idx} 为空或超出允许范围", error=True)
                return
            pairs.append((idx, val))
        pairs.extend(self._curve_pairs())
        self._send_live(pairs, "全部 DTC 参数与环宽曲线")

    def _apply_curve_live(self):
        """把当前全部有效曲线节点实时下发，音调立即随曲线改变。"""
        if not self._ready:
            self._set_status("请先连接并从固件读取参数后再下发曲线", error=True)
            return
        self._send_live(self._curve_pairs(), "环宽曲线")

    def _smooth_curve(self):
        """三点平滑，端点不变；只改界面，需点「应用曲线」下发。"""
        nodes = self._sorted_nodes()
        for i in range(1, len(nodes) - 1):
            w = int(round(0.25 * nodes[i - 1][1] +
                          0.5 * nodes[i][1] +
                          0.25 * nodes[i + 1][1]))
            nodes[i] = (nodes[i][0], max(DTC_CURVE_MIN_CS, min(DTC_CURVE_MAX_CS, w)))
        self._curve_nodes = nodes
        self._draw_curve()

    def _even_frequencies(self):
        """保留当前环宽，把全部节点频率在 0～当前最高频率间均匀重排。"""
        nodes = self._sorted_nodes()
        fmax = max(n[0] for n in nodes)
        n = len(nodes)
        step = fmax / (n - 1) if n > 1 and fmax > 0 else 0
        self._curve_nodes = [(int(round(i * step)), w)
                             for i, (_f, w) in enumerate(nodes)]
        self._sync_node_controls()
        self._draw_curve()

    def _flat_curve(self):
        """一键拉平为 1.10 µs（保留当前频率分布）；只改界面，需点「应用曲线」下发。"""
        self._curve_nodes = [(f, DTC_CURVE_DEFAULT_CS)
                             for f, _w in self._sorted_nodes()]
        self._draw_curve()

    def _read_curve(self):
        """从固件重新读回 DTCADV,GET 并刷新曲线。"""
        app = getattr(self, "_app", None)
        if app is None or not getattr(getattr(app, "ser", None), "is_open", False):
            self._set_status("串口未连接：无法读回曲线", error=True)
            return

        def worker():
            try:
                resp = app.send_one("DTCADV,GET", timeout=2.0)
                if not (resp and resp.startswith("DTCADV,")):
                    raise RuntimeError(resp or "无应答")
                vals = [int(v) for v in resp.split(",")[1:]]
                if len(vals) < DTC_ADV_COUNT:
                    raise RuntimeError(f"仅返回 {len(vals)} 项，需要 {DTC_ADV_COUNT} 项")
                nodes = _decode_curve_nodes(vals)

                def done():
                    self._curve_nodes = nodes
                    self._selected_node = min(self._selected_node, len(nodes) - 1)
                    self._ready = True
                    self._sync_node_controls()
                    self._set_status(f"已从固件读回环宽曲线（{len(nodes)} 个节点）")
                    self._draw_curve()

                app._ui_on_main(done)
            except Exception as exc:
                def fail():
                    self._set_status(f"读回曲线失败：{exc}", error=True)
                try:
                    app._ui_on_main(fail)
                except Exception:
                    pass

        threading.Thread(target=worker, daemon=True, name="dtc-curve-read").start()

    # 节点数量与精确值编辑
    def _set_node_count(self, count):
        """调整启用节点数 1～17：增多时按当前曲线插值补点，减少时截断尾部。"""
        count = max(1, min(DTC_CURVE_POINTS, int(count)))
        nodes = self._sorted_nodes()
        if count == len(nodes):
            return
        if count < len(nodes):
            nodes = nodes[:count]
        else:
            fmax = max(n[0] for n in nodes)
            if fmax == 0:
                # 单节点位于 0 Hz 时，按默认 25 Hz 间距展开，给出可拖动的频率跨度。
                fmax = DTC_CURVE_DEFAULT_STEP_X10 * (count - 1)
            # 在现有最高频率内按曲线当前形状均匀取样补点，避免突变。
            freqs = [fmax * i / (count - 1) for i in range(count)] if count > 1 else [0]
            nodes = [(int(round(f)),
                      max(DTC_CURVE_MIN_CS,
                          min(DTC_CURVE_MAX_CS,
                              int(round(self._curve_width_us(int(round(f * 10.0))) * 100.0)))))
                     for f in freqs]
        self._curve_nodes = nodes
        self._selected_node = min(self._selected_node, len(nodes) - 1)
        self._sync_node_controls()
        self._draw_curve()

    def _add_node(self):
        """在当前节点右侧插入一个按曲线插值得到的新节点。"""
        nodes = self._sorted_nodes()
        if len(nodes) >= DTC_CURVE_POINTS:
            self._set_status(f"最多 {DTC_CURVE_POINTS} 个节点", error=True)
            return
        i = min(self._selected_node, len(nodes) - 1)
        f0, w0 = nodes[i]
        if i + 1 < len(nodes):
            f1, w1 = nodes[i + 1]
            f = (f0 + f1) // 2
            w = (w0 + w1) // 2
        else:
            f = min(DTC_CURVE_MAX_FREQ_X10, f0 + DTC_CURVE_DEFAULT_STEP_X10)
            w = w0
        nodes.insert(i + 1, (f, w))
        self._curve_nodes = nodes
        self._selected_node = i + 1
        self._sync_node_controls()
        self._draw_curve()

    def _remove_node(self):
        """删除当前选中节点（至少保留 1 个）。"""
        nodes = self._sorted_nodes()
        if len(nodes) <= 1:
            self._set_status("至少保留 1 个节点（单节点即恒定环宽）", error=True)
            return
        i = min(self._selected_node, len(nodes) - 1)
        nodes.pop(i)
        self._curve_nodes = nodes
        self._selected_node = min(i, len(nodes) - 1)
        self._sync_node_controls()
        self._draw_curve()

    def _select_node(self, idx):
        """点选/拖拽节点后同步精确编辑栏。"""
        self._selected_node = max(0, min(idx, len(self._curve_nodes) - 1))
        self._sync_node_controls()

    def _sync_node_controls(self):
        """把当前节点数、选中节点及其精确值同步到控件，不触发下发。"""
        if not hasattr(self, "_node_count_var"):
            return
        nodes = self._sorted_nodes()
        self._curve_nodes = nodes
        self._selected_node = max(0, min(self._selected_node, len(nodes) - 1))
        self._node_count_var.set(str(len(nodes)))
        labels = [f"#{i}: {f / 10.0:g} Hz / {w / 100.0:g} µs"
                  for i, (f, w) in enumerate(nodes)]
        self._node_select["values"] = labels
        self._node_select_var.set(labels[self._selected_node])
        f, w = nodes[self._selected_node]
        self._node_freq_var.set(f"{f / 10.0:g}")
        self._node_width_var.set(f"{w / 100.0:g}")

    def _on_node_selected(self, _event=None):
        try:
            idx = self._node_select.current()
        except Exception:
            idx = -1
        if idx >= 0:
            self._select_node(idx)
            self._draw_curve()

    def _apply_exact_node(self):
        """把精确输入的频率(Hz)/环宽(µs)写入选中节点并实时下发。"""
        idx = min(self._selected_node, len(self._curve_nodes) - 1)
        try:
            f_x10 = int(round(float(self._node_freq_var.get().strip()) * 10.0))
            cs = int(round(float(self._node_width_var.get().strip()) * 100.0))
        except (ValueError, AttributeError):
            self._set_status("节点频率/环宽需为数字", error=True)
            return
        f_x10 = max(DTC_CURVE_MIN_FREQ_X10, min(DTC_CURVE_MAX_FREQ_X10, f_x10))
        cs = max(DTC_CURVE_MIN_CS, min(DTC_CURVE_MAX_CS, cs))
        self._curve_nodes[idx] = (f_x10, cs)
        self._curve_nodes = self._sorted_nodes()
        self._selected_node = self._curve_nodes.index((f_x10, cs))
        self._sync_node_controls()
        self._draw_curve()
        self._apply_curve_live()

    def _set_status(self, text, error=False):
        self._status.configure(text=text, foreground="#b42318" if error else "#1a7f37")

    # UI 构建
    def _build_ui(self):
        top = ttk.Frame(self)
        top.pack(fill="x", padx=6, pady=(4, 2))
        ttk.Button(top, text="恢复默认值", command=self.reset_to_defaults).pack(side="left", padx=2)
        ttk.Button(top, text="立即下发 DTC 参数", command=self._send_all_live).pack(side="left", padx=2)
        self._status = ttk.Label(
            top,
            text="尚未从固件读取：连接后自动读回，读回前不会下发",
            foreground="#b42318",
        )
        self._status.pack(side="left", padx=8)

        canvas = tk.Canvas(self)
        vscroll = ttk.Scrollbar(self, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=vscroll.set)
        canvas.pack(side="left", fill="both", expand=True, padx=(6, 0), pady=2)
        vscroll.pack(side="right", fill="y", pady=2)

        inner = ttk.Frame(canvas)
        inner_id = canvas.create_window((0, 0), window=inner, anchor="nw")

        hdr = ttk.Frame(inner)
        hdr.grid(row=0, column=0, columnspan=5, sticky="w", pady=(0, 2))
        for col, title in enumerate(("#", "参数", "值（固件原始整数）", "单位 / 换算", "实时")):
            ttk.Label(hdr, text=title, width=(3 if col == 0 else 16 if col == 2 else 22),
                      font=("TkDefaultFont", 9, "bold")).grid(row=0, column=col, sticky="w")
        for row, spec in enumerate(DTC_GLOBAL_SPECS, start=1):
            idx, _key, label, unit, kind, _vmin, _vmax, _default, *rest = spec
            ttk.Label(inner, text=str(idx), width=3).grid(row=row, column=0, sticky="e", padx=(0, 4))
            ttk.Label(inner, text=label, width=22, anchor="w").grid(row=row, column=1, sticky="w")
            if kind == "enum":
                choices = rest[0]
                var = tk.StringVar(value="")
                cb = ttk.Combobox(inner, textvariable=var, state="readonly", width=14)
                cb["values"] = [f"{k}:{v}" for k, v in choices.items()]
                cb.grid(row=row, column=2, sticky="w", padx=2)
                cb.bind("<<ComboboxSelected>>",
                        lambda _e, i=idx: (self._check_complete(), self._draw_curve()))
                self._entries[idx] = ("enum", var, choices)
            else:
                ent = ttk.Entry(inner, width=14)
                ent.grid(row=row, column=2, sticky="w", padx=2)
                ent.bind("<KeyRelease>",
                         lambda _e: (self._check_complete(), self._draw_curve()))
                ent.bind("<FocusOut>", lambda _e: self._draw_curve())
                ent.bind("<Return>", lambda _e, i=idx: self._send_live_single(i))
                self._entries[idx] = ("int", ent, (spec[5], spec[6]))
            ttk.Label(inner, text=unit, foreground="#555555").grid(row=row, column=3, sticky="w", padx=4)
            ttk.Button(inner, text="立即", width=5,
                       command=lambda i=idx: self._send_live_single(i)).grid(
                           row=row, column=4, sticky="w", padx=2)

        def _on_configure(_event):
            canvas.configure(scrollregion=canvas.bbox("all"))
        inner.bind("<Configure>", _on_configure)
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(inner_id, width=e.width))

    # 环宽—频率曲线编辑器（唯一音调入口）
    def _build_curve_editor(self):
        frame = ttk.LabelFrame(
            self, text="环宽—频率曲线与音调预览（拖拽节点或输入精确值，松开/设定即实时生效）",
            padding=4)
        frame.pack(fill="x", padx=6, pady=(2, 6))

        bar = ttk.Frame(frame)
        bar.pack(fill="x")
        ttk.Button(bar, text="应用曲线", command=self._apply_curve_live).pack(side="left", padx=2)
        ttk.Button(bar, text="读回曲线", command=self._read_curve).pack(side="left", padx=2)
        ttk.Button(bar, text="平滑", command=self._smooth_curve).pack(side="left", padx=2)
        ttk.Button(bar, text="均匀频率", command=self._even_frequencies).pack(side="left", padx=2)
        ttk.Button(bar, text="拉平 1.10 µs", command=self._flat_curve).pack(side="left", padx=2)
        self._curve_info = ttk.Label(bar, text="拖动节点：左右改频率、上下改环宽；悬停查看音调",
                                     foreground="#555555")
        self._curve_info.pack(side="left", padx=8)

        # 节点数与精确值编辑栏：拖拽与输入框双向同步
        edit = ttk.Frame(frame)
        edit.pack(fill="x", pady=(3, 0))
        ttk.Label(edit, text="节点数（1=恒定环宽）：").pack(side="left", padx=(2, 2))
        self._node_count_var = tk.StringVar(value=str(len(self._curve_nodes)))
        count_spin = ttk.Spinbox(edit, from_=1, to=DTC_CURVE_POINTS, width=3,
                                 textvariable=self._node_count_var,
                                 command=lambda: self._set_node_count(
                                     self._node_count_var.get()))
        count_spin.pack(side="left", padx=2)
        count_spin.bind("<Return>", lambda _e: self._set_node_count(
            self._node_count_var.get()))
        count_spin.bind("<FocusOut>", lambda _e: self._set_node_count(
            self._node_count_var.get()))
        ttk.Button(edit, text="+节点", width=7, command=self._add_node).pack(side="left", padx=2)
        ttk.Button(edit, text="-节点", width=7, command=self._remove_node).pack(side="left", padx=2)
        ttk.Label(edit, text="选中：").pack(side="left", padx=(10, 2))
        self._node_select_var = tk.StringVar(value="")
        self._node_select = ttk.Combobox(edit, textvariable=self._node_select_var,
                                         state="readonly", width=24)
        self._node_select.pack(side="left", padx=2)
        self._node_select.bind("<<ComboboxSelected>>", self._on_node_selected)
        ttk.Label(edit, text="频率 Hz：").pack(side="left", padx=(8, 2))
        self._node_freq_var = tk.StringVar(value="0")
        freq_ent = ttk.Entry(edit, textvariable=self._node_freq_var, width=8)
        freq_ent.pack(side="left", padx=2)
        ttk.Label(edit, text="环宽 µs：").pack(side="left", padx=(6, 2))
        self._node_width_var = tk.StringVar(value="1.10")
        width_ent = ttk.Entry(edit, textvariable=self._node_width_var, width=8)
        width_ent.pack(side="left", padx=2)
        ttk.Button(edit, text="设定", width=6, command=self._apply_exact_node).pack(
            side="left", padx=2)
        freq_ent.bind("<Return>", lambda _e: self._apply_exact_node())
        width_ent.bind("<Return>", lambda _e: self._apply_exact_node())
        self._sync_node_controls()

        self._curve_canvas = tk.Canvas(frame, width=660, height=320, bg="#ffffff",
                                       relief="sunken", borderwidth=1)
        self._curve_canvas.pack(fill="both", expand=True, padx=3, pady=3)
        self._curve_canvas.bind("<Configure>", lambda _e: self._draw_curve())
        self._curve_canvas.bind("<ButtonPress-1>", self._on_curve_press)
        self._curve_canvas.bind("<B1-Motion>", self._on_curve_drag)
        self._curve_canvas.bind("<ButtonRelease-1>", self._on_curve_release)
        self._curve_canvas.bind("<Double-Button-1>", self._on_curve_double)
        self._curve_canvas.bind("<Motion>", self._on_curve_hover)
        self._curve_geom = None

    def _curve_mapping(self):
        """返回绘图区矩形与两条 Y 轴量程；X 轴上限随最高节点频率动态变化。"""
        canvas = self._curve_canvas
        w, h = canvas.winfo_width(), canvas.winfo_height()
        left, right, top, bottom = 58, 62, 24, 34
        plot_w, plot_h = w - left - right, h - top - bottom
        if plot_w <= 20 or plot_h <= 20:
            return None
        xmax_hz = max(100.0, max(n[0] for n in self._curve_nodes) / 10.0 * 1.10)
        xstep = next((s for s in (10, 20, 50, 100, 200, 500, 1000, 2000,
                                  5000, 10000, 20000) if xmax_hz / s <= 10), 50000.0)
        xmax_hz = xstep * 10  # 整齐的显示上限，不写死 400 Hz
        wmax = max(2.0, max(n[1] for n in self._curve_nodes) / 100.0 * 1.15)
        wstep = next((s for s in (0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500)
                      if wmax / s <= 8), 1000.0)
        wy_max = wstep * 8
        _label, _freqs, fsws = self._compute_fsw(xmax_hz)
        peak = max(fsws) if fsws else 0.0
        fstep = 10 ** max(2, len(f"{max(1000.0, peak * 1.15):.0f}") - 2)
        fsw_max = fstep * 10
        return left, right, top, bottom, plot_w, plot_h, xmax_hz, wy_max, fsw_max

    def _on_curve_press(self, event):
        geom = self._curve_mapping()
        if geom is None:
            return
        left, _r, _t, _b, plot_w, _ph, xmax_hz, _wy, _fy = geom
        best = min(range(len(self._curve_nodes)),
                   key=lambda i: abs(event.x - (left + plot_w *
                                                (self._curve_nodes[i][0] / 10.0) / xmax_hz)))
        px = left + plot_w * (self._curve_nodes[best][0] / 10.0) / xmax_hz
        if abs(event.x - px) > 24:
            return
        self._drag_index = best
        self._select_node(best)
        self._set_node_from_xy(best, event.x, event.y, geom)
        self._draw_curve()

    def _set_node_from_xy(self, idx, x, y, geom):
        left, _r, top, _b, plot_w, plot_h, xmax_hz, wy_max, _fy = geom
        fx = max(0.0, min(1.0, (x - left) / plot_w))
        f_x10 = max(DTC_CURVE_MIN_FREQ_X10,
                    min(DTC_CURVE_MAX_FREQ_X10, int(round(fx * xmax_hz * 10.0))))
        wy = max(0.0, min(1.0, 1.0 - (y - top) / plot_h))
        cs = max(DTC_CURVE_MIN_CS,
                 min(DTC_CURVE_MAX_CS, int(round(wy * wy_max * 100.0))))
        self._curve_nodes[idx] = (f_x10, cs)
        self._sync_node_controls()

    def _on_curve_drag(self, event):
        geom = self._curve_mapping()
        if geom is None or self._drag_index is None:
            return
        self._set_node_from_xy(self._drag_index, event.x, event.y, geom)
        self._draw_curve()

    def _on_curve_release(self, _event):
        if self._drag_index is None:
            return
        self._drag_index = None
        self._curve_nodes = self._sorted_nodes()
        self._selected_node = min(self._selected_node, len(self._curve_nodes) - 1)
        self._sync_node_controls()
        self._draw_curve()
        self._apply_curve_live()

    def _on_curve_double(self, event):
        """双击曲线空白处新增节点（不超过 17 个），并定位到该点。"""
        geom = self._curve_mapping()
        if geom is None or len(self._curve_nodes) >= DTC_CURVE_POINTS:
            return
        left, _r, top, _b, plot_w, plot_h, xmax_hz, wy_max, _fy = geom
        fx = max(0.0, min(1.0, (event.x - left) / plot_w))
        f_x10 = int(round(fx * xmax_hz * 10.0))
        wy = max(0.0, min(1.0, 1.0 - (event.y - top) / plot_h))
        cs = max(DTC_CURVE_MIN_CS,
                 min(DTC_CURVE_MAX_CS, int(round(wy * wy_max * 100.0))))
        nodes = self._sorted_nodes()
        nodes.append((f_x10, cs))
        self._curve_nodes = sorted(nodes, key=lambda n: n[0])
        self._selected_node = self._curve_nodes.index((f_x10, cs))
        self._sync_node_controls()
        self._draw_curve()

    def _on_curve_hover(self, event):
        geom = self._curve_mapping()
        if geom is None:
            return
        left, _r, _t, _b, plot_w, _ph, xmax_hz, _wy, _fy = geom
        f_hz = max(0.0, min(xmax_hz, (event.x - left) / plot_w * xmax_hz))
        self._update_curve_info(f_hz)

    def _update_curve_info(self, f_hz):
        mi_label, mi_func = self._mi_trajectory()
        mi_gain = self._entry_int(9) / 1000.0
        max_mi = self._entry_int(14) / 1000.0
        mi = min(max_mi, max(0.0, mi_func(f_hz) * mi_gain))
        w = self._curve_width_us(int(round(f_hz * 10.0)))
        d = mi * f_hz / DTC_D_FACTOR
        fsw = DTC_FSW_COEF * d * (1.0 - d) / max(0.01, w) if f_hz > 0 and d < 1.0 else 0.0
        self._curve_info.configure(
            text=f"f={f_hz:.0f} Hz：环宽 {w:.2f} µs，f_sw≈{fsw:.0f} Hz（{mi_label}，MI={mi:.2f}）")

    # 音调模型与绘图
    def _dtc_segment_mi(self):
        """从加速策略里找 DTC 段，返回其 MI 轨迹函数；找不到返回 None。"""
        app = getattr(self, "_app", None)
        for ed in (getattr(app, "editors", None) or []):
            try:
                mode = MODE_LABELS.get(ed.mode_var.get(), "")
            except Exception:
                continue
            if mode != "DTC":
                continue
            try:
                comp = float(ed.compensation.get())
                if "FIXED" in str(ed.ratio_mode.get()):
                    val = float(ed.ratio_fixed.get())
                    return lambda f, v=val, c=comp: v + c
                rs, re = float(ed.ratio_start.get()), float(ed.ratio_end.get())
                ex = float(ed.ratio_exp.get())
                fs, fe = float(ed.freq_start.get()), float(ed.freq_end.get())

                def mi(f, rs=rs, re=re, ex=ex, fs=fs, fe=fe, c=comp):
                    span = (fe - fs) if fe > fs else 1.0
                    t = max(0.0, min(1.0, (f - fs) / span))
                    return rs + (re - rs) * (t ** ex) + c
                return mi
            except Exception:
                continue
        return None

    def _mi_trajectory(self):
        """返回 (标签, func)，func(f_hz) -> MI（无量纲 0..1.2）。"""
        mi_mode = self._entry_int(7)
        if mi_mode == 2:
            manual = self._entry_int(8) / 1000.0
            return "手动 MI", lambda f: manual
        if mi_mode == 1:
            vf_off = self._entry_int(10) / 1000.0
            vf_slope = self._entry_int(11) / 1000.0
            vf_knee = self._entry_int(12) / 10.0
            return "V/f", lambda f: vf_off + vf_slope * f / vf_knee
        func = self._dtc_segment_mi()
        if func is not None:
            return "策略表(DTC 段调制比)", func
        vf_off = self._entry_int(10) / 1000.0
        vf_slope = self._entry_int(11) / 1000.0
        vf_knee = self._entry_int(12) / 10.0
        return "策略表(近似 V/f)", lambda f: vf_off + vf_slope * f / vf_knee

    def _compute_fsw(self, xmax_hz=400.0):
        """返回 (MI 轨迹标签, 频率采样点, f_sw 采样点)，范围跟随曲线 X 轴。"""
        mi_label, mi_func = self._mi_trajectory()
        mi_gain = self._entry_int(9) / 1000.0
        max_mi = self._entry_int(14) / 1000.0
        count = 200
        freqs = [xmax_hz * i / count for i in range(count + 1)]
        fsws = []
        for f in freqs:
            if f <= 0:
                fsws.append(0.0)
                continue
            mi = min(max_mi, max(0.0, mi_func(f) * mi_gain))
            w = max(0.01, self._curve_width_us(int(round(f * 10.0))))
            d = mi * f / DTC_D_FACTOR
            fsw = DTC_FSW_COEF * d * (1.0 - d) / w if d < 1.0 else 0.0
            fsws.append(fsw)
        return mi_label, freqs, fsws

    def _draw_curve(self):
        canvas = getattr(self, "_curve_canvas", None)
        geom = self._curve_mapping() if canvas is not None else None
        if canvas is None or geom is None:
            return
        left, right, top, bottom, plot_w, plot_h, xmax_hz, wy_max, fsw_max = geom
        self._curve_geom = geom
        canvas.delete("all")

        def sx(f):
            return left + plot_w * (f / xmax_hz)

        def sy_w(us):
            return top + plot_h * (1.0 - us / wy_max)

        def sy_f(hz):
            return top + plot_h * (1.0 - hz / fsw_max)

        # 水平网格：左轴环宽 µs，右轴开关频率 Hz
        for i in range(9):
            y = top + plot_h * i / 8
            canvas.create_line(left, y, left + plot_w, y,
                               fill="#e8e8e8" if i % 2 == 0 else "#f3f3f3")
            canvas.create_text(left - 6, y, text=f"{wy_max * (1 - i / 8):.1f}",
                               anchor="e", fill="#1f5fa9", font=("TkDefaultFont", 8))
            canvas.create_text(left + plot_w + 6, y,
                               text=f"{fsw_max * (1 - i / 8):.0f}",
                               anchor="w", fill="#b42318", font=("TkDefaultFont", 8))
        # X 轴刻度：按整齐步长，不写死 400 Hz
        xstep = xmax_hz / 10.0
        for i in range(11):
            f = xstep * i
            x = sx(f)
            canvas.create_line(x, top + plot_h, x, top + plot_h + 4, fill="#aaaaaa")
            canvas.create_text(x, top + plot_h + 13, text=f"{f:.0f}", anchor="n",
                               fill="#888888", font=("TkDefaultFont", 8))
        canvas.create_rectangle(left, top, left + plot_w, top + plot_h, outline="#cccccc")

        # DTC 物理几何上限参考线（仅提示，不限制曲线频率范围）
        if 400.0 < xmax_hz:
            x400 = sx(400.0)
            canvas.create_line(x400, top, x400, top + plot_h,
                               fill="#bbbbbb", dash=(2, 4))
            canvas.create_text(x400 + 3, top + 3, text="DTC 几何上限 400 Hz",
                               anchor="nw", fill="#999999", font=("TkDefaultFont", 8))

        # 音调曲线 f_sw(f)
        mi_label, freqs, fsws = self._compute_fsw(xmax_hz)
        fpts = [(sx(f), sy_f(v)) for f, v in zip(freqs, fsws)]
        for a, b in zip(fpts, fpts[1:]):
            canvas.create_line(a[0], a[1], b[0], b[1], fill="#b42318", width=2)
        # 光滑环宽曲线（与固件 Hermite 插值同构）
        wpts = [(sx(f), sy_w(self._curve_width_us(int(round(f * 10.0)))))
                for f in freqs]
        for a, b in zip(wpts, wpts[1:]):
            canvas.create_line(a[0], a[1], b[0], b[1], fill="#1f5fa9", width=2)
        # 可拖拽节点，选中节点以橙色高亮
        for i, (f_x10, cs) in enumerate(self._curve_nodes):
            x, y = sx(f_x10 / 10.0), sy_w(cs / 100.0)
            active = (i == self._drag_index)
            selected = (i == self._selected_node)
            r = 6 if (active or selected) else 3
            canvas.create_oval(x - r, y - r, x + r, y + r,
                               fill="#e58e26" if selected else
                                    ("#1f5fa9" if active else "#ffffff"),
                               outline="#e58e26" if selected else "#1f5fa9",
                               width=2)

        peak = max(fsws) if fsws else 0.0
        if peak > 0:
            pi = fsws.index(peak)
            px, py = sx(freqs[pi]), sy_f(peak)
            canvas.create_line(px, py, px, top + plot_h, fill="#b42318", dash=(3, 3))
            canvas.create_text(px, top - 6, text=f"音调峰值 {peak:.0f} Hz @ {freqs[pi]:.0f} Hz",
                               fill="#b42318", anchor="s", font=("TkDefaultFont", 9, "bold"))
        canvas.create_text(left, 6, anchor="w", fill="#1f5fa9",
                           text=f"蓝：光滑环宽 µs（左轴，{len(self._curve_nodes)} 节点可拖拽）   "
                                f"红：f_sw 音调 Hz（右轴，MI：{mi_label}）",
                           font=("TkDefaultFont", 9, "bold"))
        if not self._ready:
            canvas.create_text(left + plot_w / 2, top + 16, anchor="n",
                               fill="#9a3412",
                               text="尚未从固件读回：可先拖拽预览，连接并读参数后松开节点即下发",
                               font=("TkDefaultFont", 9))
