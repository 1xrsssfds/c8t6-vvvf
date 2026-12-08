#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Simple motor/gearbox/wheel model for estimated train speed."""
from __future__ import annotations

import math


def estimate_train_speed_kmh(
    fundamental_hz: float,
    pole_count: int,
    slip_percent: float,
    driving_gear_teeth: int,
    driven_gear_teeth: int,
    wheel_diameter_m: float,
) -> float:
    """Estimate wheel speed from inverter frequency and a reduction gearbox.

    ``pole_count`` is the motor's total number of magnetic poles, not pole pairs.
    ``driving_gear_teeth`` is the motor-side pinion and ``driven_gear_teeth`` is
    the wheel-axle gear. Wheel diameter is required to convert wheel RPM into km/h.
    This is an estimate; it does not model tyre wear, wheel slip, or losses.
    """
    f = float(fundamental_hz)
    slip = float(slip_percent)
    diameter = float(wheel_diameter_m)
    poles = int(pole_count)
    drive_teeth = int(driving_gear_teeth)
    driven_teeth = int(driven_gear_teeth)

    if not math.isfinite(f) or f < 0:
        raise ValueError("基波频率必须是非负有限数值")
    if poles < 2 or poles > 48 or poles % 2:
        raise ValueError("电机极数必须是 2～48 之间的偶数")
    if not math.isfinite(slip) or not 0.0 <= slip <= 20.0:
        raise ValueError("转差率必须在 0～20% 之间")
    if not 1 <= drive_teeth <= 1000 or not 1 <= driven_teeth <= 1000:
        raise ValueError("主动/从动齿轮齿数必须在 1～1000 之间")
    if not math.isfinite(diameter) or not 0.2 <= diameter <= 2.0:
        raise ValueError("车轮直径必须在 0.2～2.0 m 之间")

    synchronous_motor_rpm = 120.0 * f / poles
    motor_rpm = synchronous_motor_rpm * (1.0 - slip / 100.0)
    wheel_rpm = motor_rpm * drive_teeth / driven_teeth
    return wheel_rpm * math.pi * diameter * 60.0 / 1000.0
