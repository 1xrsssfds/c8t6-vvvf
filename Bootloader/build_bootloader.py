#!/usr/bin/env python3
"""构建 bootloader 镜像并生成供 App ELF 链接的 .bootloader 嵌入对象。

唯一构建实现：build_bootloader.sh、CMake 与 VS Code 任务均调用本脚本。
生成物（不输出独立 ELF，确保工作区唯一可烧录 ELF 为内嵌 bootloader 的 App 镜像）：
  Bootloader/bin/c8t6_bootloader.bin / .hex
  --embed-out 指定时，额外生成节名为 .bootloader 的外部对象供 App 链接。
"""

import argparse
import glob
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOOT_DIR = os.path.join(ROOT, "Bootloader")
OUT_DIR = os.path.join(BOOT_DIR, "bin")
LIMIT_BYTES = 8192

SOURCES = [
    os.path.join(BOOT_DIR, "bootloader.c"),
    os.path.join(BOOT_DIR, "startup_stm32f103xb.s"),
    os.path.join(BOOT_DIR, "system_stm32f1xx.c"),
    os.path.join(ROOT, "Core", "Src", "boot_meta.c"),
    os.path.join(ROOT, "Core", "Src", "flash_program.c"),
    os.path.join(ROOT, "Core", "Src", "swa_catalog.c"),
    os.path.join(ROOT, "Drivers", "STM32F1xx_HAL_Driver", "Src", "stm32f1xx_hal_flash.c"),
    os.path.join(ROOT, "Drivers", "STM32F1xx_HAL_Driver", "Src", "stm32f1xx_hal_flash_ex.c"),
]

CFLAGS = [
    "-mcpu=cortex-m3", "-mthumb", "-Oz", "-flto",
    "-ffunction-sections", "-fdata-sections",
    "-fno-unwind-tables", "-fno-asynchronous-unwind-tables",
    "-fno-stack-protector", "-fomit-frame-pointer",
    "-falign-functions=1", "-falign-jumps=1",
    "-falign-loops=1", "-falign-labels=1",
    "-DSTM32F103xB", "-DUSE_HAL_DRIVER", "-DSWA_CATALOG_BOOTLOADER",
]

INCLUDE_DIRS = [
    os.path.join(ROOT, "Core", "Inc"),
    BOOT_DIR,
    os.path.join(ROOT, "Drivers", "STM32F1xx_HAL_Driver", "Inc"),
    os.path.join(ROOT, "Drivers", "STM32F1xx_HAL_Driver", "Inc", "Legacy"),
    os.path.join(ROOT, "Drivers", "CMSIS", "Device", "ST", "STM32F1xx", "Include"),
    os.path.join(ROOT, "Drivers", "CMSIS", "Include"),
]


def _find_exe(directory, name):
    """在指定目录中查找可执行文件（兼容 .exe 后缀）。"""
    for candidate in (name, name + ".exe"):
        path = os.path.join(directory, candidate)
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None


def find_toolchain():
    """定位 arm-none-eabi 工具链：环境变量 → CMakeCache → stm32cube bundle → PATH。"""
    candidates = []
    env = os.environ.get("ARM_TOOLCHAIN_BIN")
    if env:
        candidates.append(env)
    cache = os.path.join(ROOT, "build", "Debug", "CMakeCache.txt")
    if os.path.isfile(cache):
        with open(cache, "r", encoding="utf-8", errors="replace") as fp:
            for line in fp:
                if line.startswith("CMAKE_C_COMPILER:"):
                    gcc = line.split("=", 1)[1].strip().replace("\\", "/")
                    candidates.append(os.path.dirname(gcc))
                    break
    local = os.environ.get("LOCALAPPDATA")
    if local:
        pattern = os.path.join(local, "stm32cube", "bundles",
                               "gnu-tools-for-stm32", "*", "bin")
        candidates.extend(sorted(glob.glob(pattern), reverse=True))
    which = shutil.which("arm-none-eabi-gcc")
    if which:
        candidates.append(os.path.dirname(which))

    for directory in candidates:
        gcc = _find_exe(directory, "arm-none-eabi-gcc")
        size = _find_exe(directory, "arm-none-eabi-size")
        objcopy = _find_exe(directory, "arm-none-eabi-objcopy")
        if gcc and size and objcopy:
            return gcc, size, objcopy
    raise RuntimeError("找不到 arm-none-eabi 工具链，请设置 ARM_TOOLCHAIN_BIN")


def build(gcc, size_tool, objcopy, embed_out=None):
    """编译链接 bootloader，检查分区上限并生成镜像与嵌入对象。"""
    os.makedirs(OUT_DIR, exist_ok=True)
    bin_out = os.path.join(OUT_DIR, "c8t6_bootloader.bin")
    hex_out = os.path.join(OUT_DIR, "c8t6_bootloader.hex")

    with tempfile.TemporaryDirectory() as tmp:
        tmp_elf = os.path.join(tmp, "c8t6_bootloader.elf")
        cmd = [gcc] + CFLAGS
        for inc in INCLUDE_DIRS:
            cmd += ["-I", inc]
        cmd += SOURCES
        cmd += ["-T", os.path.join(BOOT_DIR, "bootloader.ld"),
                "-nostartfiles", "-flto", "-Wl,--gc-sections", "-o", tmp_elf]
        subprocess.run(cmd, check=True)
        size_out = subprocess.check_output([size_tool, tmp_elf], text=True)
        fields = size_out.strip().splitlines()[-1].split()
        used = int(fields[0]) + int(fields[1])
        if used > LIMIT_BYTES:
            raise RuntimeError(
                f"bootloader 超出 8 KiB 分区：{used} B > {LIMIT_BYTES} B")
        subprocess.run([objcopy, "-O", "binary", tmp_elf, bin_out], check=True)
        subprocess.run([objcopy, "-O", "ihex", tmp_elf, hex_out], check=True)

    if embed_out:
        os.makedirs(os.path.dirname(os.path.abspath(embed_out)), exist_ok=True)
        subprocess.run([
            objcopy, "-I", "binary", "-O", "elf32-littlearm", "-B", "arm",
            "--rename-section",
            ".data=.bootloader,alloc,load,readonly,data,contents",
            bin_out, embed_out,
        ], check=True)
    return used


def main():
    parser = argparse.ArgumentParser(
        description="构建 bootloader 镜像并生成 App 内嵌对象")
    parser.add_argument("--embed-out",
                        help="生成节名 .bootloader 的外部对象路径（供 App ELF 链接）")
    args = parser.parse_args()
    try:
        gcc, size_tool, objcopy = find_toolchain()
        used = build(gcc, size_tool, objcopy, args.embed_out)
    except (RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"bootloader 构建失败：{exc}", file=sys.stderr)
        return 1
    print(f"已生成 {OUT_DIR}/c8t6_bootloader.bin / .hex"
          f"（Flash 占用 {used} B / {LIMIT_BYTES} B）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
