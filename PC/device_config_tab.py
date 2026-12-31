# -*- coding: utf-8 -*-
"""兼容入口：元件参数编辑面板已合并至 device_config.py。

保留本文件以兼容既有导入路径；实现唯一来源为 device_config，
包含电压/电流采样、NTC、采样模式与 CubeMX 风格引脚功能编辑及 CRC 校验。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from device_config import (
    DeviceConfigTab,
    CFG_MAGIC, CFG_VERSION, CFG_PIN_COUNT, CFG_SIZE,
    ROLE_NAMES, UNSUPPORTED_ROLE_NAME,
    CURRENT_MODE_NAMES, NTC_TOPOLOGY_NAMES,
    PIN_DEFS, FUNC_NAMES, MODE_NAMES, PULL_NAMES, LEVEL_NAMES,
    allowed_roles, allowed_functions, allowed_modes, allowed_pulls,
    allowed_levels, recommended_mode, role_auto_setup,
    default_config, validate_config, pack_config, unpack_config,
    read_config_via_send, write_config_via_send,
)

__all__ = ["DeviceConfigTab", "default_config", "validate_config",
           "pack_config", "unpack_config",
           "read_config_via_send", "write_config_via_send"]
