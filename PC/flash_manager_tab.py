# -*- coding: utf-8 -*-
"""兼容入口：固件更新与 Flash 开关角表面板已合并至 flash_manager.py。

保留本文件以兼容既有导入路径；实现唯一来源为 flash_manager，
包含真实 Flash 目录增删、一键同步、配置页保护与 ELF/BIN/HEX 更新。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flash_manager import (
    FlashManagerTab, SwaFlashManager, BootloaderLink, BootloaderError,
    load_firmware_image, parse_intel_hex,
    APP_BASE, APP_MAX_SIZE, PAGE_SIZE, CHUNK,
    FW_UPDATE_ID, FW_UPDATE_ACK,
    CMD_START, CMD_DATA, CMD_FINISH, CMD_JUMP, CMD_STATUS, CMD_ABORT,
    CMD_PROGRESS, CMD_SWA_INFO, CMD_SWA_READ, CMD_SWA_START,
    CMD_SWA_DATA, CMD_SWA_FINISH, CMD_SWA_CAT_SET, CMD_SWA_CAT_GET,
    CMD_SWA_ERASE_ALL,
)

__all__ = ["FlashManagerTab", "SwaFlashManager", "BootloaderLink",
           "BootloaderError", "load_firmware_image", "parse_intel_hex"]
