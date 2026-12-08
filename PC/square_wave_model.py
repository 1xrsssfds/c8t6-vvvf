"""Host-side six-step commutation model (BLHeli structure).

Why this file exists
--------------------
The MCU is a waveform generator. For an open-loop square drive every gate state
at time t is a deterministic function of the strategy parameters, so the host
can rebuild the switching sequence locally instead of asking the MCU to sample
and ship it.

That is also the only way to see the chopping at all. At N pulses per step and
fundamental f the carrier is 6·N·f. For N=60 and f=100 Hz that is 36 kHz; one
gate edge pair per carrier means ~72k events/s, while a 115200 link carries
about 5.7k. The old firmware "solution" sampled the electrical angle instead of
the gates, which by construction can never show a carrier - the trace stayed a
six-step level no matter what the duty was.

BLHeli's real structure, reproduced here
----------------------------------------
* Six 60-degree sectors, 120-degree conduction.
* Each sector drives one phase high (PWM leg), one phase low (return leg) and
  leaves the third floating with BOTH outputs disabled.
* N carrier periods per sector, so carrier frequency = 6·N·f.
* Two freewheel flavours, matching VESC pwm_mode:
    0 - non-synchronous: the return leg's low side stays on for the whole
        carrier, the winding freewheels through it.
    1 - synchronous rectification: the return leg is chopped in phase with the
        sourcing leg, exactly what spwm_floating_compares() programs with
        ccr_source = (ARR+high)/2 and ccr_sink = (ARR-high)/2.
* pwm_mode 2 is the 180-degree three-leg variant: no phase floats, all three
  legs chop complementarily.

Phase voltages are normalised to the DC bus and referenced to the negative rail,
which is what a gate-level view actually shows:

    high side on            -> 1.0
    low side on / body diode-> 0.0
    floating (both off)     -> 0.5  (back-EMF lifts the terminal near mid-bus)

Line voltage is the difference of two phase voltages, so it lands in
{-1, -0.5, 0, +0.5, +1}: the +/-0.5 plateaus are the floating-phase intervals,
the +/-1 plateaus are conduction, and the chopped segments inside a carrier are
what the operator wants to see.
"""

from __future__ import annotations

import math

# 120-degree conduction table, one row per 60-degree sector.
# +1 sources current (PWM leg), -1 sinks current (return leg), 0 floats.
SECTOR_STATES = (
    (1, -1, 0),    #   0- 60 deg   U+ V- Wf
    (1, 0, -1),    #  60-120 deg   U+ W- Vf
    (0, 1, -1),    # 120-180 deg   V+ W- Uf
    (-1, 1, 0),    # 180-240 deg   V+ U- Wf
    (-1, 0, 1),    # 240-300 deg   W+ U- Vf
    (0, -1, 1),    # 300-360 deg   W+ V- Uf
)

PWM_MODE_NON_SYNC = 0
PWM_MODE_SYNC = 1
PWM_MODE_THREE_PHASE = 2


def _clamp01(value: float) -> float:
    return 0.0 if value < 0.0 else (1.0 if value > 1.0 else value)


class SquareWaveModel:
    """Deterministic gate-level model of the square strategy."""

    def __init__(self):
        self.enabled = False
        self.freq_hz = 0.0
        self.duty = 1.0
        self.pulses_per_step = 1
        self.pwm_mode = PWM_MODE_NON_SYNC
        self._key = None
        self._template = []          # [(offset within one electrical period, level)]
        self._period = 0.0
        self._phase_cache = ([], [], [])
        self._phase_cache_key = None

    # ------------------------------------------------------------------ setup
    def configure(self, freq_hz: float, duty: float, pulses_per_step: int,
                  pwm_mode: int) -> bool:
        """Update parameters; return True when the cached template was rebuilt.

        `duty` is the chopping duty in [0, 1], NOT the modulation ratio m.
        Firmware maps m to duty with D = m/1.273 (m=1.273 gives D=1).
        """
        try:
            freq = float(freq_hz)
        except (TypeError, ValueError):
            freq = 0.0
        try:
            d = _clamp01(float(duty))
        except (TypeError, ValueError):
            d = 1.0
        try:
            n = max(1, int(pulses_per_step))
        except (TypeError, ValueError):
            n = 1
        try:
            mode = int(pwm_mode)
        except (TypeError, ValueError):
            mode = PWM_MODE_NON_SYNC
        if mode not in (PWM_MODE_NON_SYNC, PWM_MODE_SYNC, PWM_MODE_THREE_PHASE):
            mode = PWM_MODE_NON_SYNC

        self.freq_hz = max(0.0, freq)
        self.duty = d
        self.pulses_per_step = n
        self.pwm_mode = mode
        self.enabled = True

        key = (round(self.freq_hz, 9), round(d, 6), n, mode)
        if key == self._key:
            return False
        self._key = key
        self._build_template()
        return True

    def disable(self):
        self.enabled = False
        self._key = None
        self._template = []
        self._phase_cache = ([], [], [])
        self._phase_cache_key = None

    # -------------------------------------------------------------- primitives
    @staticmethod
    def _pole_120(role: int, sub: float, duty: float, mode: int) -> float:
        if role == 0:
            return 0.5                       # floating: back-EMF lifts the terminal
        if mode == PWM_MODE_SYNC:
            lo = (1.0 - duty) * 0.5
            hi = (1.0 + duty) * 0.5
            if role > 0:
                return 1.0 if sub < hi else 0.0
            return 1.0 if sub < lo else 0.0
        if role > 0:
            return 1.0 if sub < duty else 0.0
        return 0.0                           # return leg low side: on all carrier

    @staticmethod
    def _pole_180(deg: float, sub: float, duty: float) -> float:
        positive_half = (deg % 360.0) < 180.0
        if positive_half:
            return 1.0 if sub < duty else 0.0
        return 0.0 if sub < duty else 1.0

    @classmethod
    def _line_level(cls, sector: int, sub: float, duty: float, mode: int) -> float:
        if mode == PWM_MODE_THREE_PHASE:
            deg = (sector + sub) * 60.0
            return (cls._pole_180(deg, sub, duty)
                    - cls._pole_180(deg + 240.0, sub, duty))
        role_u, role_v, _role_w = SECTOR_STATES[sector % 6]
        return (cls._pole_120(role_u, sub, duty, mode)
                - cls._pole_120(role_v, sub, duty, mode))

    @staticmethod
    def _breakpoints(duty: float, mode: int):
        if mode == PWM_MODE_THREE_PHASE:
            return (0.0, duty, 1.0)
        if mode == PWM_MODE_SYNC:
            return (0.0, (1.0 - duty) * 0.5, (1.0 + duty) * 0.5, 1.0)
        return (0.0, duty, 1.0)

    # ------------------------------------------------------------------ cache
    def _build_template(self):
        """One electrical period of edges, without duplication per carrier."""
        if self.freq_hz <= 0.0:
            self._template = []
            self._period = 0.0
            return
        period = 1.0 / self.freq_hz
        n = self.pulses_per_step
        carriers = 6 * n
        tc = period / carriers
        duty = self.duty
        mode = self.pwm_mode
        breaks = self._breakpoints(duty, mode)

        edges = []
        previous = None
        for k in range(carriers):
            sector = k // n
            for i in range(len(breaks) - 1):
                start, end = breaks[i], breaks[i + 1]
                if end - start <= 1e-12:
                    continue
                level = self._line_level(sector, (start + end) * 0.5, duty, mode)
                if previous is None or abs(level - previous) > 1e-9:
                    edges.append(((k + start) * tc, level))
                    previous = level
        self._template = edges
        self._period = period

    # ------------------------------------------------------------------ query
    @classmethod
    def _phase_levels(cls, sector: int, sub: float, duty: float, mode: int):
        """Per-leg terminal voltage in {0.0, 0.5, 1.0}.

        1.0 high side on, 0.0 low side on, 0.5 BOTH outputs off (the leg floats).
        This is the actual gate state, not the line voltage: the line voltage
        hides the chopping on the floating sector, because there the floating
        phase contributes its back-EMF instead of a switched level.
        """
        if mode == PWM_MODE_THREE_PHASE:
            out = []
            for phase in range(3):
                deg = (sector + sub) * 60.0 + phase * 120.0
                out.append(cls._pole_180(deg, sub, duty))
            return tuple(out)
        roles = SECTOR_STATES[sector % 6]
        return tuple(cls._pole_120(role, sub, duty, mode) for role in roles)

    def _build_phase_templates(self):
        """One electrical period of edges per phase, cached with the levels."""
        if self._phase_cache_key == self._key:
            return self._phase_cache
        if self.freq_hz <= 0.0:
            self._phase_cache = ([], [], [])
            self._phase_cache_key = self._key
            return self._phase_cache

        period = 1.0 / self.freq_hz
        n = self.pulses_per_step
        carriers = 6 * n
        tc = period / carriers
        duty = self.duty
        mode = self.pwm_mode
        breaks = self._breakpoints(duty, mode)

        templates = ([], [], [])
        previous = [None, None, None]
        for k in range(carriers):
            sector = k // n
            for i in range(len(breaks) - 1):
                start, end = breaks[i], breaks[i + 1]
                if end - start <= 1e-12:
                    continue
                levels = self._phase_levels(sector, (start + end) * 0.5, duty, mode)
                for phase in range(3):
                    if previous[phase] is None or abs(levels[phase] - previous[phase]) > 1e-9:
                        templates[phase].append(((k + start) * tc, levels[phase]))
                        previous[phase] = levels[phase]
        self._phase_cache = templates
        self._phase_cache_key = self._key
        return templates

    def level_at(self, t: float, origin: float = 0.0) -> float:
        if not self.enabled or self.freq_hz <= 0.0:
            return 0.0
        n = self.pulses_per_step
        x = (t - origin) * self.freq_hz * 6.0 * n
        k = int(math.floor(x))
        sub = x - k
        sector = (k // n) % 6
        return self._line_level(sector, sub, self.duty, self.pwm_mode)

    def edges(self, t_start: float, t_end: float, origin: float = 0.0,
              max_points: int = 20000) -> list:
        """Edge list covering [t_start, t_end], ascending in time."""
        if t_end <= t_start:
            return [(t_start, self.level_at(t_start, origin))]
        if not self.enabled or self.freq_hz <= 0.0:
            return [(t_start, 0.0)]
        if not self._template:
            self._build_template()

        period = self._period
        points = [(t_start, self.level_at(t_start, origin))]
        if not self._template or period <= 0.0:
            return points

        first = int(math.floor((t_start - origin) / period)) - 1
        last = int(math.ceil((t_end - origin) / period)) + 1
        cycle_count = last - first + 1
        # Guard against a pathological window (e.g. 100 ms at 40 kHz carrier):
        # the canvas cannot show more than a few thousand segments anyway.
        budget = max(64, max_points // max(1, len(self._template)))
        if cycle_count > budget:
            first = last - budget + 1

        out = []
        for cycle in range(first, last + 1):
            base = origin + cycle * period
            for offset, level in self._template:
                t = base + offset
                if t_start < t <= t_end:
                    out.append((t, level))
        out.sort(key=lambda item: item[0])
        # Coalesce duplicate timestamps so the renderer never draws zero-width steps.
        merged = points
        for t, level in out:
            if abs(level - merged[-1][1]) <= 1e-9:
                continue
            merged.append((t, level))
        return merged

    def phase_edges(self, t_start: float, t_end: float, origin: float = 0.0,
                    max_points: int = 20000) -> list:
        """Three edge lists (U, V, W) of leg terminal voltage in [t_start, t_end].

        Each entry is (time, level) with level in {0.0 low side, 0.5 floating,
        1.0 high side}. This is the gate state the MCU actually drives, so the
        chopping is visible on every sector instead of only where the line
        voltage happens to expose it.
        """
        zeros = [(t_start, 0.5), (t_start, 0.5), (t_start, 0.5)]
        if t_end <= t_start or not self.enabled or self.freq_hz <= 0.0:
            return zeros

        templates = self._build_phase_templates()
        period = self._period
        if period <= 0.0 or not any(templates):
            first = self._phase_levels(0, 0.0, self.duty, self.pwm_mode)
            return [[(t_start, first[p])] for p in range(3)]

        n = self.pulses_per_step
        x = (t_start - origin) * self.freq_hz * 6.0 * n
        k = int(math.floor(x))
        start_levels = self._phase_levels((k // n) % 6, x - k,
                                          self.duty, self.pwm_mode)

        first = int(math.floor((t_start - origin) / period)) - 1
        last = int(math.ceil((t_end - origin) / period)) + 1
        longest = max(1, max(len(t) for t in templates))
        budget = max(64, max_points // longest)
        if last - first + 1 > budget:
            first = last - budget + 1

        merged = [[(t_start, start_levels[p])] for p in range(3)]
        collected = ([], [], [])
        for cycle in range(first, last + 1):
            base = origin + cycle * period
            for phase in range(3):
                for offset, level in templates[phase]:
                    t = base + offset
                    if t_start < t <= t_end:
                        collected[phase].append((t, level))
        for phase in range(3):
            collected[phase].sort(key=lambda item: item[0])
            for t, level in collected[phase]:
                if abs(level - merged[phase][-1][1]) <= 1e-9:
                    continue
                merged[phase].append((t, level))
        return merged
