# -*- coding: utf-8 -*-
"""Read the switch-angle strategy catalog from ``poly_model.c`` / ``poly_model.h``.

The PC resolves strategy *names* from the locally generated model files: the
firmware reports only ``id,a_num,seg_num`` on the wire and keeps display names
out of the C structs.  Two generator layouts are accepted:

* current (Q16, LUT-capable)::

      const poly_m_t poly_model_m_min_q = 0U;
      const PolyModel_t model_L2Chm3Alt1 = {a_num, seg_num, q_shift, ...};
      const SwitchAngleBank_t switchangle_banks[] = {
          { switchangle_bank_L2Chm3Alt1, 1, 0U, 83427U, switchangle_name_L2Chm3Alt1 },
      };

* legacy (float m range, polynomial only)::

      const float poly_model_m_min = 0.0f;
      const PolyModel_t model_L2Chm3Alt1 = {m_min, m_max, a_num, seg_num, q_shift, ...};

Strategy names come from the generated ``switchangle_name_*`` string table when
present, else from the bank symbol.  Nothing is guessed from symbol spelling:
``a_num``/``seg_num`` are always read from the generated tables.

This module is only a *fallback* for offline editing; while a board is connected
the firmware catalog stays authoritative for dimensions.
"""

from __future__ import annotations

import os
import re

__all__ = [
    "find_project_root",
    "load_switchangle_banks",
    "describe_bank",
]

_ENUM_RE = re.compile(r"enum\s*\{(.*?)\}", re.S)
_ENUM_ITEM_RE = re.compile(r"(\w+)\s*=\s*(\d+)")
_REGION_RE = re.compile(r"\{\s*\d+\s*,\s*\d+\s*,\s*&model_(\w+)\s*\}")

# --- model initialisers -----------------------------------------------------
# Current layout: { a_num, seg_num, q_shift, b, c, ... }
# The 4th token must be the b[] array name, never another number: that keeps
# this pattern from mis-reading the intermediate layout that stored both Q16
# m bounds in front of a_num.
_MODEL_NEW_RE = re.compile(
    r"const\s+PolyModel_t\s+model_(\w+)\s*=\s*\{\s*"
    r"(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*[A-Za-z_]",
    re.S,
)
# Legacy layout: { m_min, m_max, a_num, seg_num, q_shift, b, c, lv }
_MODEL_OLD_RE = re.compile(
    r"const\s+PolyModel_t\s+model_(\w+)\s*=\s*\{\s*"
    r"([-\d.eE+]+)[fUu]*\s*,\s*([-\d.eE+]+)[fUu]*\s*,"
    r"\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)",
    re.S,
)

# --- global modulation-ratio range -----------------------------------------
_RANGE_Q16_RE = re.compile(r"const\s+poly_m_t\s+poly_model_m_(min|max)_q\s*=\s*(\d+)")
_RANGE_FLOAT_RE = re.compile(
    r"const\s+float\s+poly_model_m_(min|max)\s*=\s*([-\d.eE+]+)f"
)

# --- switch-angle banks -----------------------------------------------------
# static const ModelRegion_t switchangle_bank_<sym>[...] = { {qs, qe, &model_X}, ... };
_BANK_DEF_RE = re.compile(
    r"static\s+const\s+ModelRegion_t\s+switchangle_bank_(\w+)\s*\[[^\]]*\]\s*=\s*\{(.*?)\n\};",
    re.S,
)
# { switchangle_bank_<sym>, <num>, <m_min_q>U, <m_max_q>U[, switchangle_name_<sym>] }
_BANK_ENTRY_RE = re.compile(
    r"\{\s*switchangle_bank_(\w+)\s*,\s*(\d+)\s*,\s*(\d+)[uU]?\s*,\s*(\d+)[uU]?"
    r"\s*(?:,\s*(\w+)\s*)?\}",
    re.S,
)
# const char switchangle_name_<sym>[] = "<display name>";
_NAME_STR_RE = re.compile(
    r'const\s+char\s+switchangle_name_(\w+)\s*\[\s*\]\s*=\s*"([^"]*)"'
)

_BANK_TABLE_RE = re.compile(
    r"const\s+SwitchAngleBank_t\s+switchangle_banks\s*\[[^\]]*\]\s*=\s*\{(.*?)\};",
    re.S,
)

_Q16_ONE = 65536.0


def _fl(text: str) -> float:
    try:
        return float(text)
    except (TypeError, ValueError):
        return 0.0


def find_project_root(start: str | None = None) -> str | None:
    """Walk upwards from *start* (default: this file's directory) looking for
    ``Core/Src/poly_model.c``.  The PC normally lives in ``<project>/PC``."""
    path = os.path.abspath(start or os.path.dirname(os.path.abspath(__file__)))
    for _ in range(6):
        candidate = os.path.join(path, "Core", "Src", "poly_model.c")
        if os.path.isfile(candidate):
            return path
        parent = os.path.dirname(path)
        if parent == path:
            break
        path = parent
    return None


def _parse_models(code: str) -> dict[str, dict]:
    """Return ``{model_symbol: {a_num, seg_num, q_shift, m_min, m_max}}``.

    Tries the current (Q16) layout first, then the legacy float layout.  They are
    unambiguous: the legacy initialiser starts with a float literal, the current
    one with three plain integers.
    """
    models: dict[str, dict] = {}

    for match in _MODEL_NEW_RE.finditer(code):
        models[match.group(1)] = {
            "a_num": int(match.group(2)),
            "seg_num": int(match.group(3)),
            "q_shift": int(match.group(4)),
            "m_min": None,
            "m_max": None,
        }

    if not models:
        for match in _MODEL_OLD_RE.finditer(code):
            models[match.group(1)] = {
                "a_num": int(match.group(4)),
                "seg_num": int(match.group(5)),
                "q_shift": int(match.group(6)),
                "m_min": _fl(match.group(2)),
                "m_max": _fl(match.group(3)),
            }

    return models


def _parse_global_range(code: str) -> tuple[float, float]:
    """Global modulation-ratio range: Q16 integers first, legacy float second."""
    q16 = {kind: int(value) for kind, value in _RANGE_Q16_RE.findall(code)}
    if q16:
        return (q16.get("min", 0) / _Q16_ONE, q16.get("max", 0) / _Q16_ONE)
    floats = {kind: _fl(value) for kind, value in _RANGE_FLOAT_RE.findall(code)}
    return floats.get("min", 0.0), floats.get("max", 0.0)


def _parse_bank_layout(code: str):
    """Return (bank symbol -> first model symbol, bank symbol -> m range, order)."""
    bank_model: dict[str, str] = {}
    for match in _BANK_DEF_RE.finditer(code):
        first = _REGION_RE.search(match.group(2))
        if first:
            bank_model[match.group(1)] = first.group(1)

    ranges: dict[str, dict] = {}
    order: list[str] = []
    table = _BANK_TABLE_RE.search(code)
    if table:
        for match in _BANK_ENTRY_RE.finditer(table.group(1)):
            symbol = match.group(1)
            ranges[symbol] = {
                "m_min": int(match.group(3)) / _Q16_ONE,
                "m_max": int(match.group(4)) / _Q16_ONE,
            }
            order.append(symbol)

    if not order:
        order = list(bank_model.keys())

    return bank_model, ranges, order


def load_switchangle_banks(root: str | None = None):
    """Return ``[{id, name, a_num, seg_num, q_shift, m_min, m_max}, ...]``.

    ``a_num`` is the number of switching angles in the first quadrant (0..90
    degrees); the rest of the electrical cycle is built by mirroring it, so it
    is the single number that defines the modulation shape.
    """
    root = root or find_project_root()
    if not root:
        return []
    source = os.path.join(root, "Core", "Src", "poly_model.c")
    header = os.path.join(root, "Core", "Inc", "poly_model.h")
    try:
        with open(source, encoding="utf-8", errors="ignore") as handle:
            code = handle.read()
        with open(header, encoding="utf-8", errors="ignore") as handle:
            decls = handle.read()
    except OSError:
        return []

    models = _parse_models(code)
    if not models:
        return []

    global_min, global_max = _parse_global_range(code)
    explicit_names = {
        symbol: text for symbol, text in _NAME_STR_RE.findall(code)
    }
    bank_model, ranges, order = _parse_bank_layout(code)

    enum_names: list[tuple[str, int]] = []
    enum_block = _ENUM_RE.search(decls)
    if enum_block:
        enum_names = [
            (name, int(value))
            for name, value in _ENUM_ITEM_RE.findall(enum_block.group(1))
        ]

    banks: list[dict] = []
    used: set[str] = set()

    def add(bank_id: int, symbol: str) -> None:
        if symbol in used:
            return
        model_symbol = bank_model.get(symbol) or (symbol if symbol in models else None)
        model = models.get(model_symbol) if model_symbol else None
        if model is None:
            return
        m_range = ranges.get(symbol, {})
        m_min = m_range.get("m_min", model.get("m_min"))
        m_max = m_range.get("m_max", model.get("m_max"))
        if m_min is None:
            m_min = global_min
        if m_max is None:
            m_max = global_max
        banks.append({
            "id": bank_id,
            "name": explicit_names.get(symbol) or symbol,
            "a_num": int(model["a_num"]),
            "seg_num": int(model["seg_num"]),
            "q_shift": int(model["q_shift"]),
            "m_min": float(m_min),
            "m_max": float(m_max),
        })
        used.add(symbol)

    if enum_names:
        # Bank IDs come from the generated enum and must stay stable: the
        # firmware reports those IDs on the wire.
        for symbol, bank_id in sorted(enum_names, key=lambda item: item[1]):
            add(bank_id, symbol)
    else:
        for bank_id, symbol in enumerate(order):
            add(bank_id, symbol)

    if not banks:
        # Last resort: a flat model_regions table (very old single-bank files).
        for bank_id, symbol in enumerate(_REGION_RE.findall(code)):
            add(bank_id, symbol)

    return banks


def describe_bank(bank: dict) -> str:
    """One-line description of the model dimensions read from poly_model.c.

    Reports only the fields actually present in the generated table. It does
    not derive any per-cycle pulse count or equivalent switching frequency:
    waveform acquisition records every real gate edge as it happens.
    """
    try:
        a_num = int(bank.get("a_num", 0))
    except (TypeError, ValueError):
        a_num = 0
    try:
        seg_num = int(bank.get("seg_num", 0))
    except (TypeError, ValueError):
        seg_num = 0
    return (
        f"{bank.get('name', '?')}: a_num={a_num}, seg_num={seg_num}"
        f"（来自 poly_model.c，仅作模型维度说明）"
    )
