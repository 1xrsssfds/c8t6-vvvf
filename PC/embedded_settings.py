#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Embedded operator settings for the standalone VVVF upper computer.

The former speed_model.json and ui_settings.json are represented as Python
literals here. ``save_settings`` updates this module atomically so the project
keeps a single source-controlled configuration file and never needs JSON
sidecars.
"""
from __future__ import annotations

import ast
import copy
import os
from pathlib import Path
import pprint
import stat
import tempfile
import threading

# BEGIN PERSISTED SETTINGS
SPEED_MODEL_SETTINGS = {'driven_gear_teeth': 96,
 'driving_gear_teeth': 16,
 'pole_count': 4,
 'slip_percent': 3.0,
 'wheel_diameter_m': 0.86}

UI_SETTINGS = {'android_bridge_host': '192.168.1.100',
 'auto_reconnect': True,
 'auto_retry': True,
 'bus_range_v': 50.0,
 'current_auto_range': True,
 'current_range_a': 5.0,
 'current_telemetry_ms': 1,
 'current_window_ms': 2000,
 'deadtime_us': 0.667,
 'gain': 1.0,
 'notch_frequency_rates': {'0': -100.0,
                           '1': -8.0,
                           '10': 0.0,
                           '11': 2.0,
                           '12': 4.0,
                           '13': 6.0,
                           '14': 8.0,
                           '15': 10.0,
                           '2': -7.0,
                           '3': -6.0,
                           '4': -5.0,
                           '5': -4.0,
                           '6': -3.0,
                           '7': -2.0,
                           '8': -1.0,
                           '9': 0.0},
 'port_autoscan': True,
 'ratio_down_rate': '0.500',
 'ratio_up_rate': '0.250',
 'retry_count': 3,
 'retry_interval_ms': 10,
 'vofa_interval_ms': 10,
 'wave_window_ms': 100}
# END PERSISTED SETTINGS

_SETTINGS_LOCK = threading.RLock()
_BEGIN_MARKER = "# BEGIN PERSISTED SETTINGS"
_END_MARKER = "# END PERSISTED SETTINGS"


def _literal_copy(value, name: str) -> dict:
    """Return an isolated dict containing only Python-literal values."""
    if not isinstance(value, dict):
        raise TypeError(f"{name} 必须是字典")
    cloned = copy.deepcopy(value)
    # Validate exactly what will be written: this prevents settings from
    # accidentally serializing Tk objects, callbacks, or other runtime values.
    rendered = pprint.pformat(cloned, sort_dicts=True, width=100)
    try:
        parsed = ast.literal_eval(rendered)
    except (SyntaxError, ValueError) as exc:
        raise TypeError(f"{name} 只能包含 Python 字面量数据") from exc
    if not isinstance(parsed, dict):
        raise TypeError(f"{name} 必须是字典")
    return parsed


def _render_settings_block(speed_model_settings: dict, ui_settings: dict) -> str:
    speed_text = pprint.pformat(speed_model_settings, sort_dicts=True, width=100)
    ui_text = pprint.pformat(ui_settings, sort_dicts=True, width=100)
    return (
        f"{_BEGIN_MARKER}\n"
        f"SPEED_MODEL_SETTINGS = {speed_text}\n\n"
        f"UI_SETTINGS = {ui_text}\n"
        f"{_END_MARKER}"
    )


def save_settings(*, ui_settings: dict | None = None,
                  speed_model_settings: dict | None = None) -> bool:
    """Persist one or both settings dictionaries into this Python module.

    A same-directory temporary file plus ``os.replace`` makes the update
    atomic. Module globals are updated only after the replacement succeeds.
    Raises OSError/TypeError for the caller to report; callers must not make a
    successful serial link depend on local settings storage being writable.
    """
    global SPEED_MODEL_SETTINGS, UI_SETTINGS

    with _SETTINGS_LOCK:
        next_speed = _literal_copy(
            SPEED_MODEL_SETTINGS if speed_model_settings is None else speed_model_settings,
            "SPEED_MODEL_SETTINGS",
        )
        next_ui = _literal_copy(
            UI_SETTINGS if ui_settings is None else ui_settings,
            "UI_SETTINGS",
        )

        target = Path(__file__).resolve()
        try:
            source = target.read_text(encoding="utf-8")
        except OSError as exc:
            raise OSError(f"无法读取配置模块 {target}: {exc}") from exc

        begin = source.find(_BEGIN_MARKER)
        end_start = source.find(_END_MARKER)
        if begin < 0 or end_start < 0 or end_start < begin:
            raise RuntimeError("embedded_settings.py 缺少持久化配置区标记，拒绝覆盖文件")
        end = end_start + len(_END_MARKER)
        replacement = _render_settings_block(next_speed, next_ui)
        updated_source = source[:begin] + replacement + source[end:]

        temp_path = None
        try:
            original_mode = stat.S_IMODE(target.stat().st_mode)
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                newline="\n",
                dir=str(target.parent),
                prefix=f".{target.name}.",
                suffix=".tmp",
                delete=False,
            ) as temp_file:
                temp_path = Path(temp_file.name)
                temp_file.write(updated_source)
                temp_file.flush()
                os.fsync(temp_file.fileno())
            os.chmod(temp_path, original_mode)
            os.replace(temp_path, target)
            temp_path = None
            # Python's timestamp-based .pyc cache can otherwise retain the
            # previous values when the file is rewritten within the same
            # timestamp second and happens to keep the same byte length.
            cache_dir = target.parent / "__pycache__"
            if cache_dir.is_dir():
                for cache_file in cache_dir.glob(f"{target.stem}.*.pyc"):
                    try:
                        cache_file.unlink()
                    except OSError:
                        pass
        except OSError as exc:
            raise OSError(f"无法保存上位机配置到 {target}: {exc}") from exc
        finally:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except OSError:
                    pass

        # Keep this already-imported module's values in sync with the file;
        # do not reload the module while the UI still holds references to it.
        SPEED_MODEL_SETTINGS = copy.deepcopy(next_speed)
        UI_SETTINGS = copy.deepcopy(next_ui)
        return True
