#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DTC 全局高级参数面板（上位机）。

与固件 Core/Src/dtc.c 中的 DTC_ADV_* 全局高级参数一一对应。

交互约定（本面板不再单独读写）：
- 上电 / 点主窗口「读参数」时，固件的 DTCADV,GET 应答会统一填回本面板；
- 点主窗口「发参数」时，本面板当前值随调制策略一起统一下发（DTCADV,SET）；
- 因此本面板只负责「编辑」，不再提供独立的读取/写入按钮，也不需要先读后写。
- 「恢复默认值」只就地回填出厂值，不立即发送。

本面板底部内嵌一张「滞环开关频率 f_sw(f)」预览，随参数变化实时重绘，模型
与固件 dtc.c 的环宽/阈值/占空比计算同构（见 _compute_fsw）。
"""

import tkinter as tk
from tkinter import ttk

from protocol_utils import MODE_LABELS

# 与 Core/Inc/dtc.h 的 DTCAdvancedIndex_t / s_adv_* 严格对齐。
# kind: "int" 直接填入 uint16 原始值；"enum" 用下拉选择。
# scale 仅用于 UI 显示提示（不影响下发的原始整数）。
DTC_ADV_SPECS = [
    # idx, key, 显示名, 单位提示, kind, min, max, default, choices
    (0,  "MUTE_FREQ_X10",    "上电静音频率门限", "×0.1 Hz（低于此频率不输出）", "int", 0, 2000, 5),
    (1,  "MUTE_RATIO",       "静音调制比门限",   "×1000（MI 低于此值不输出）",   "int", 0, 2000, 20),
    (2,  "SOFTSTART_MS",     "软启动保持零矢量", "ms（上电后保持零矢量时长）",   "int", 0, 1000, 5),
    (3,  "MIN_SWITCH_TICKS", "最小换流间隔",     "20kHz 节拍数（≥1）",           "int", 1, 200, 1),
    (4,  "FLUX_STEP_MODE",   "磁链积分步长模式", "0固定/1×MI/2×MI×f/50Hz",      "enum", 0, 2, 0,
        {0: "固定步长", 1: "×调制比 MI", 2: "×MI×f/50Hz"}),
    (5,  "FLUX_STEP_GAIN",   "积分步长增益",     "×1000",                        "int", 0, 4000, 1000),
    (6,  "WIDTH_SLEW",       "环宽相对步进上限", "×1000（每刷新最大相对步长，≥1000 即不限）", "int", 1, 1000, 250),
    (7,  "MI_MODE",          "调制比 MI 来源",   "0策略表/1 V/f/2 手动",     "enum", 0, 2, 0,
        {0: "策略表", 1: "V/f 曲线", 2: "手动固定"}),
    (8,  "MI_MANUAL",        "手动 MI 值",       "×1000（MI_MODE=2 时生效）",    "int", 0, 2000, 1000),
    (9,  "MI_GAIN",          "MI 总增益",        "×1000",                        "int", 0, 2000, 1000),
    (10, "VF_OFFSET",        "V/f 起始偏移",     "×1000（0.01=10）",         "int", 0, 1000, 10),
    (11, "VF_SLOPE",         "V/f 斜率",         "×1000（1.27324=1273）",    "int", 0, 4000, 1273),
    (12, "VF_KNEE_X10",      "V/f 拐点频率",     "×0.1 Hz（60Hz=600）",      "int", 1, 2000, 600),
    (13, "DSC_MIN_FREQ_X10", "DSC 切换频率",     "×0.1 Hz（18Hz=180，低于此用 6 边）", "int", 0, 2000, 180),
    (14, "MAX_MI",           "MI 滤波上限",      "×1000（1.2=1200）",        "int", 1, 2000, 1200),
]

DTC_ADV_COUNT = len(DTC_ADV_SPECS)

# 滞环开关频率解析模型（与 dtc.c 同构）：
#   D = MI*f/63.7（有效矢量占空比，峰值 D=0.5 -> MI*f≈32）
#   f_sw ≈ 9400 * D(1-D) / width_us
DTC_FSW_COEF = 9400.0
DTC_D_FACTOR = 63.7


class DTCAdvancedPanel(ttk.Frame):
    """DTC 全局高级参数面板，挂到上位机主窗口的 Notebook 上。"""

    def __init__(self, master, app, **kwargs):
        super().__init__(master, **kwargs)
        self._app = app
        self._device_values = None  # 最近一次从设备读回的值，或 None
        # 参数只能来自固件或用户显式填写：未就绪时输入框为空、预览不画、
        # collect_values() 返回 None，主窗口的「发参数」会跳过 DTCADV 下发。
        self._ready = False
        self._entries = [None] * DTC_ADV_COUNT
        self._build_ui()
        self._build_preview()
        self._draw_fsw()

    # ---- 值读取辅助 ------------------------------------------------------
    def _entry_int(self, idx):
        """读取某参数当前 UI 值，非法时回退默认值。"""
        kind, widget, meta = self._entries[idx]
        if kind == "enum":
            text = widget.get().strip()
            try:
                return int(text.split(":", 1)[0]) if ":" in text else int(text)
            except (TypeError, ValueError):
                return int(DTC_ADV_SPECS[idx][7])
        try:
            return int(widget.get().strip())
        except (ValueError, AttributeError):
            return int(DTC_ADV_SPECS[idx][7])

    # ---- 对外接口：供主窗口统一下发 / 读回填用 ---------------------------
    def collect_values(self):
        """收集全部 23 项当前 UI 值；未就绪或有空项时返回 None。"""
        if not self._ready:
            return None
        values = []
        for idx in range(DTC_ADV_COUNT):
            kind, widget, _meta = self._entries[idx]
            if kind == "int" and not widget.get().strip():
                return None
            values.append(self._entry_int(idx))
        return values

    def is_ready(self) -> bool:
        """是否已有可下发的参数（来自固件读回，或用户逐项填满）。"""
        return bool(self._ready)

    def _check_complete(self):
        """用户手工填满全部项后，视为可下发。"""
        for idx, (kind, widget, _meta) in enumerate(self._entries):
            if not widget.get().strip():
                self._ready = False
                self._set_status("尚未从固件读取：连接后自动读回，读回前不会下发",
                                 error=True)
                return
        self._ready = True
        self._set_status("已填写全部参数，随主窗口「发参数」统一下发")

    def apply_values(self, values):
        """把设备读回的值填到 UI（供上电/读参数调用）。"""
        if not values or len(values) < DTC_ADV_COUNT:
            return
        ok = 0
        for idx, spec in enumerate(DTC_ADV_SPECS):
            try:
                val = int(values[idx])
            except (TypeError, ValueError):
                continue
            kind, widget, meta = self._entries[idx]
            if kind == "enum":
                choices = meta
                match = next((f"{k}:{v}" for k, v in choices.items() if k == val), None)
                if match:
                    widget.set(match)
            else:
                widget.delete(0, "end")
                widget.insert(0, str(val))
            ok += 1
        self._device_values = [self._entry_int(i) for i in range(DTC_ADV_COUNT)]
        self._ready = True
        self._set_status(f"已从固件读回 {ok}/{DTC_ADV_COUNT} 项")
        self._draw_fsw()

    def reset_to_defaults(self):
        """就地回填出厂默认值，不发送（显式操作，回填后允许下发）。"""
        for idx, spec in enumerate(DTC_ADV_SPECS):
            default = spec[7]
            kind, widget, meta = self._entries[idx]
            if kind == "enum":
                choices = meta
                match = next((f"{k}:{v}" for k, v in choices.items() if k == default), None)
                if match:
                    widget.set(match)
            else:
                widget.delete(0, "end")
                widget.insert(0, str(default))
        self._device_values = None
        self._ready = True
        self._set_status("已回填默认值，随主窗口「发参数」统一下发")
        self._draw_fsw()

    # ---- UI 构建 --------------------------------------------------------
    def _set_status(self, text, error=False):
        self._status.configure(text=text, foreground="#b42318" if error else "#1a7f37")

    def _build_ui(self):
        top = ttk.Frame(self)
        top.pack(fill="x", padx=6, pady=(4, 2))
        ttk.Button(top, text="恢复默认值", command=self.reset_to_defaults).pack(side="left", padx=2)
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
        hdr.grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 2))
        ttk.Label(hdr, text="#", width=3, font=("TkDefaultFont", 9, "bold")).grid(row=0, column=0)
        ttk.Label(hdr, text="参数", width=22, font=("TkDefaultFont", 9, "bold")).grid(row=0, column=1)
        ttk.Label(hdr, text="值（固件原始整数）", width=16, font=("TkDefaultFont", 9, "bold")).grid(row=0, column=2)
        ttk.Label(hdr, text="单位 / 换算", font=("TkDefaultFont", 9, "bold")).grid(row=0, column=3)

        for row, spec in enumerate(DTC_ADV_SPECS, start=1):
            idx, key, label, unit, kind, vmin, vmax, default, *rest = spec
            ttk.Label(inner, text=str(idx), width=3).grid(row=row, column=0, sticky="e", padx=(0, 4))
            ttk.Label(inner, text=label, width=22, anchor="w").grid(row=row, column=1, sticky="w")
            if kind == "enum":
                choices = rest[0]
                var = tk.StringVar(value="")
                cb = ttk.Combobox(inner, textvariable=var, state="readonly", width=14)
                cb["values"] = [f"{k}:{v}" for k, v in choices.items()]
                cb.grid(row=row, column=2, sticky="w", padx=2)
                cb.bind("<<ComboboxSelected>>",
                        lambda _e: (self._check_complete(), self._draw_fsw()))
                self._entries[idx] = ("enum", var, choices)
            else:
                ent = ttk.Entry(inner, width=14)
                ent.grid(row=row, column=2, sticky="w", padx=2)
                ent.bind("<KeyRelease>",
                         lambda _e: (self._check_complete(), self._draw_fsw()))
                ent.bind("<FocusOut>", lambda _e: self._draw_fsw())
                self._entries[idx] = ("int", ent, (vmin, vmax))
            ttk.Label(inner, text=unit, foreground="#555555").grid(row=row, column=3, sticky="w", padx=4)

        def _on_configure(_event):
            canvas.configure(scrollregion=canvas.bbox("all"))
        inner.bind("<Configure>", _on_configure)
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(inner_id, width=e.width))

    # ---- f_sw 预览 ------------------------------------------------------
    def _build_preview(self):
        preview = ttk.LabelFrame(self, text="滞环开关频率预览 f_sw(f)（随参数实时刷新）", padding=4)
        preview.pack(fill="x", padx=6, pady=(2, 6))
        self._preview_canvas = tk.Canvas(preview, width=640, height=300, bg="#ffffff",
                                         relief="sunken", borderwidth=1)
        self._preview_canvas.pack(fill="both", expand=True, padx=3, pady=3)
        self._preview_canvas.bind("<Configure>", lambda _e: self._draw_fsw())

    def _dtc_segment_mi(self):
        """从加速策略里找 DTC 段，返回其 MI 轨迹函数；找不到返回 None。"""
        app = getattr(self, "_app", None)
        editors = getattr(app, "editors", None) or []
        for ed in editors:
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
                rs = float(ed.ratio_start.get())
                re = float(ed.ratio_end.get())
                ex = float(ed.ratio_exp.get())
                fs = float(ed.freq_start.get())
                fe = float(ed.freq_end.get())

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

    def _fixed_width_us(self):
        """环宽曲线关闭时的兜底固定环宽（策略段 dtc_width_us），默认 1.1 µs。"""
        app = getattr(self, "_app", None)
        for ed in (getattr(app, "editors", None) or []):
            try:
                if MODE_LABELS.get(ed.mode_var.get(), "") == "DTC":
                    return float(ed.dtc_width_us.get())
            except Exception:
                continue
        return 1.1

    def _width_us(self, f, mi):
        """复现固件 loop_width_target_x1000，返回 µs。

        环宽来自固定环宽兜底，或频率幂律曲线按当前策略段 [fs,fe]
        归一化（Y1->Y2，指数 a）。
        """
        app = getattr(self, "_app", None)
        w = 1.1
        for ed in (getattr(app, "editors", None) or []):
            try:
                if MODE_LABELS.get(ed.mode_var.get(), "") != "DTC":
                    continue
            except (ValueError, AttributeError, TypeError):
                continue
            w = 1.1
            try:
                if bool(ed.dtc_curve_enabled.get()):
                    fs = float(ed.freq_start.get())
                    fe = float(ed.freq_end.get())
                    if fe > fs:
                        y1 = float(ed.dtc_curve_y1.get())
                        y2 = float(ed.dtc_curve_y2.get())
                        a = float(ed.dtc_curve_exp.get())
                        t = min(1.0, max(0.0, (f - fs) / (fe - fs)))
                        w = y1 + (y2 - y1) * (t ** a)
                        break
                w = float(ed.dtc_width_us.get())
            except (ValueError, AttributeError, TypeError):
                w = 1.1
            break
        # source=MODULATION 时环宽再乘 MI（与固件 refresh_loop_threshold 一致）。
        return w * max(0.0, mi)

    def _compute_fsw(self):
        mi_label, mi_func = self._mi_trajectory()
        mi_gain = self._entry_int(9) / 1000.0
        max_mi = self._entry_int(14) / 1000.0
        freqs = list(range(0, 401, 2))
        fsws = []
        for f in freqs:
            if f <= 0:
                fsws.append(0.0)
                continue
            mi = mi_func(f) * mi_gain
            if mi > max_mi:
                mi = max_mi
            if mi < 0.0:
                mi = 0.0
            w = self._width_us(f, mi)
            if w <= 0.01:
                w = 0.01
            d = mi * f / DTC_D_FACTOR
            if d >= 1.0:
                fsw = 0.0
            else:
                fsw = DTC_FSW_COEF * d * (1.0 - d) / w
            fsws.append(fsw)
        return mi_label, freqs, fsws

    def _draw_fsw(self):
        canvas = getattr(self, "_preview_canvas", None)
        if canvas is None:
            return
        try:
            w = canvas.winfo_width()
            h = canvas.winfo_height()
        except tk.TclError:
            return
        if w <= 20 or h <= 20:
            return
        canvas.delete("all")
        if not self._ready:
            canvas.create_text(
                w / 2, h / 2,
                text="尚未从固件读取 DTC 高级参数\n连接后会自动读回，预览将随之刷新",
                fill="#9a3412", justify="center",
                font=("TkDefaultFont", 10),
            )
            return
        mi_label, freqs, fsws = self._compute_fsw()
        peak = max(fsws) if fsws else 0.0
        ymax = peak * 1.15 if peak > 1 else 10.0
        left, right, top, bottom = 52, 16, 18, 36
        plot_w = w - left - right
        plot_h = h - top - bottom
        if plot_w <= 0 or plot_h <= 0:
            return
        fmax = 400.0

        def sx(f):
            return left + plot_w * (f / fmax)

        def sy(v):
            return top + plot_h * (1.0 - v / ymax)

        # 网格 + Y 刻度
        for gv in range(0, 6):
            v = ymax * gv / 5
            y = sy(v)
            canvas.create_line(left, y, left + plot_w, y, fill="#e6e6e6")
            canvas.create_text(left - 6, y, text=f"{v:.0f}", anchor="e",
                               fill="#888888", font=("TkDefaultFont", 8))
        # X 刻度
        for gf in range(0, 11):
            f = fmax * gf / 10
            x = sx(f)
            canvas.create_line(x, top + plot_h, x, top + plot_h + 4, fill="#aaaaaa")
            canvas.create_text(x, top + plot_h + 14, text=f"{f:.0f}", anchor="n",
                               fill="#888888", font=("TkDefaultFont", 8))
        # 边框
        canvas.create_rectangle(left, top, left + plot_w, top + plot_h, outline="#cccccc")
        # 曲线
        if len(freqs) == len(fsws) and len(freqs) > 1:
            pts = [(sx(f), sy(v)) for f, v in zip(freqs, fsws)]
            for a, b in zip(pts, pts[1:]):
                canvas.create_line(a[0], a[1], b[0], b[1], fill="#b42318", width=2)
        # 峰值标记
        if peak > 0 and fsws:
            pi = fsws.index(max(fsws))
            pf = freqs[pi]
            px, py = sx(pf), sy(peak)
            canvas.create_line(px, py, px, top + plot_h, fill="#b42318", dash=(3, 3))
            canvas.create_text(px, top - 6, text=f"峰值 {peak:.0f} Hz @ {pf:.0f} Hz",
                               fill="#b42318", anchor="s", font=("TkDefaultFont", 9, "bold"))
        # 标题 / 说明
        canvas.create_text(left, 6, anchor="w", fill="#333333",
                           text=f"f_sw(f)  —  MI 轨迹：{mi_label}",
                           font=("TkDefaultFont", 9, "bold"))
        canvas.create_text(left + plot_w, h - 8, anchor="e", fill="#888888",
                           text="X：基波频率(Hz)   Y：滞环开关频率(Hz)",
                           font=("TkDefaultFont", 8))
