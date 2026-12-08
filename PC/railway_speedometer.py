#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Japanese railway-cab-inspired speedometer widget, separated for easy styling."""
from __future__ import annotations

import math
import tkinter as tk


class RailwaySpeedometer(tk.Canvas):
    """Japanese railway-cab-inspired analog speed indicator (km/h)."""
    MAX_SPEED_KMH = 120.0

    def __init__(self, parent, width=440, height=238):
        super().__init__(parent, width=width, height=height, background="#252a30",
                         highlightthickness=1, highlightbackground="#111418")
        self.speed_kmh = 0.0
        self.bind("<Configure>", lambda _event: self.redraw())
        self.redraw()

    def set_speed(self, speed_kmh):
        try:
            value = float(speed_kmh)
            if not math.isfinite(value):
                value = 0.0
        except (TypeError, ValueError):
            value = 0.0
        value = max(0.0, value)
        if abs(value - self.speed_kmh) >= 0.05:
            self.speed_kmh = value
            self.redraw()

    @staticmethod
    def _point(cx, cy, radius, angle_deg):
        angle = math.radians(angle_deg)
        return cx + radius * math.cos(angle), cy - radius * math.sin(angle)

    def redraw(self):
        self.delete("all")
        w = max(300, self.winfo_width(), self.winfo_reqwidth())
        h = max(190, self.winfo_height(), self.winfo_reqheight())
        cx = w / 2.0
        cy = h * 0.505
        radius = max(72.0, min((w - 34.0) * 0.34, (h - 24.0) * 0.455))

        # Layered metal bezel and an ivory instrument face, inspired by Japanese cab meters.
        self.create_oval(cx - radius - 11, cy - radius - 11,
                         cx + radius + 11, cy + radius + 11,
                         fill="#07090b", outline="#5f666b", width=3)
        self.create_oval(cx - radius - 5, cy - radius - 5,
                         cx + radius + 5, cy + radius + 5,
                         fill="#aeb5b9", outline="#202428", width=2)
        self.create_oval(cx - radius, cy - radius, cx + radius, cy + radius,
                         fill="#f4f1e4", outline="#25292c", width=2)

        for value in range(0, 121, 2):
            fraction = value / self.MAX_SPEED_KMH
            angle = 225.0 - 270.0 * fraction
            major = (value % 20 == 0)
            medium = (value % 10 == 0)
            outer = radius * 0.91
            inner = radius * (0.74 if major else (0.80 if medium else 0.84))
            x1, y1 = self._point(cx, cy, inner, angle)
            x2, y2 = self._point(cx, cy, outer, angle)
            self.create_line(x1, y1, x2, y2, fill="#171a1c",
                             width=2 if major else (1.3 if medium else 1))
            if major:
                lx, ly = self._point(cx, cy, radius * 0.62, angle)
                self.create_text(lx, ly, text=str(value), fill="#111416",
                                  font=("Arial", max(9, int(radius * 0.105)), "bold"))

        # Needle is clipped to the calibrated dial; the center value remains readable.
        dial_speed = min(self.MAX_SPEED_KMH, self.speed_kmh)
        angle = 225.0 - 270.0 * dial_speed / self.MAX_SPEED_KMH
        tip_x, tip_y = self._point(cx, cy, radius * 0.60, angle)
        tail_x, tail_y = self._point(cx, cy, radius * 0.13, angle + 180.0)
        self.create_line(tail_x, tail_y, tip_x, tip_y, fill="#a51f25", width=5,
                         capstyle=tk.ROUND)
        self.create_oval(cx - 7, cy - 7, cx + 7, cy + 7,
                         fill="#222629", outline="#0a0c0d", width=2)
        self.create_text(cx, cy + radius * 0.30, text=f"{self.speed_kmh:.1f}",
                         fill="#111416", font=("Arial", max(12, int(radius * 0.15)), "bold"))
        self.create_text(cx, cy + radius * 0.49, text="km/h", fill="#222629",
                         font=("Arial", max(9, int(radius * 0.085), 10), "bold"))
        if self.speed_kmh > self.MAX_SPEED_KMH:
            self.create_text(cx, h - 5, text=f"超过表盘量程 {self.MAX_SPEED_KMH:.0f} km/h",
                             fill="#ffd166", font=("TkDefaultFont", 8), anchor="s")

