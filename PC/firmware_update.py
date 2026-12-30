#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""兼容入口：串口固件更新已合并至 flash_manager.py。

保留本文件以兼容既有命令行与导入路径；实现唯一来源为 flash_manager，
其中 BootloaderLink 仍支持 BOOT,UPDATE 进入、PROGRESS 断电续传与逐页写入。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flash_manager import (
    ROOT, OBJCOPY, serial, list_ports,
    FW_UPDATE_ID, FW_UPDATE_ACK,
    CMD_START, CMD_DATA, CMD_FINISH, CMD_JUMP, CMD_STATUS, CMD_ABORT,
    CMD_PROGRESS, APP_MAX_SIZE, PAGE_SIZE, CHUNK,
    BootloaderError, BootloaderLink, SwaFlashManager,
    pick_port, elf_to_bin, u32le, u32_from, main,
)

__all__ = [
    "BootloaderLink", "BootloaderError", "SwaFlashManager", "main",
    "pick_port", "elf_to_bin", "u32le", "u32_from",
    "FW_UPDATE_ID", "FW_UPDATE_ACK", "APP_MAX_SIZE",
]


if __name__ == "__main__":
    main()
