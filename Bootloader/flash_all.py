"""按地址烧录 bootloader 与固件镜像。"""

import argparse
import glob
import os
import re
import socket
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOOT_HEX = os.path.join(ROOT, "Bootloader", "bin", "c8t6_bootloader.hex")
APP_ELF = os.path.join(ROOT, "build", "Debug", "c8t6_vvvf.elf")
APP_HEX = os.path.join(ROOT, "build", "Debug", "c8t6_vvvf.hex")
FLASH_BASE = 0x08000000
FLASH_END = 0x08020000


def hex_addresses(path):
    """读取 HEX 记录地址区间。"""
    addrs = []
    upper = 0
    with open(path, "r", encoding="ascii", errors="replace") as fp:
        for line in fp:
            line = line.strip()
            if not line.startswith(":"):
                continue
            count = int(line[1:3], 16)
            rtype = int(line[7:9], 16)
            if rtype == 4 and count == 2:
                upper = int(line[9:13], 16) << 16
            elif rtype == 2 and count == 2:
                upper = int(line[9:13], 16) << 4
            elif rtype == 0 and count > 0:
                addr = upper + int(line[3:7], 16)
                addrs.extend(range(addr, addr + count))
    return addrs


def app_base_from_main():
    """从 device_config.c 解析 App 起始地址。"""
    path = os.path.join(ROOT, "Core", "Src", "device_config.c")
    with open(path, "r", encoding="utf-8", errors="replace") as fp:
        text = fp.read()
    match = re.search(
        r"#define\s+APP_FLASH_BASE\s*\(\s*FLASH_BASE\s*\+\s*(0x[0-9A-Fa-f]+)[UL]*\s*\)",
        text,
    )
    if not match:
        raise RuntimeError("device_config.c 中未找到 APP_FLASH_BASE 定义")
    return FLASH_BASE + int(match.group(1), 16)


def check_images():
    """核对镜像地址与分区边界；App 镜像应已内嵌 bootloader。"""
    app_base = app_base_from_main()
    for path in (BOOT_HEX, APP_HEX, APP_ELF):
        if not os.path.isfile(path):
            raise RuntimeError(f"缺少镜像文件：{path}")
    boot = hex_addresses(BOOT_HEX)
    app = hex_addresses(APP_HEX)
    if not boot or not app:
        raise RuntimeError("HEX 镜像为空")
    if min(boot) < FLASH_BASE or max(boot) >= app_base:
        raise RuntimeError("bootloader 镜像超出 bootloader 区")
    if min(app) >= app_base:
        raise RuntimeError("App 镜像未内嵌 bootloader，请重新构建固件后再烧录")
    if min(app) != FLASH_BASE:
        raise RuntimeError("App 镜像内嵌 bootloader 的起始地址异常")
    if max(app) >= FLASH_END:
        raise RuntimeError("固件镜像超出 Flash")
    print(f"App 起始地址：0x{app_base:08X}（device_config.c）")
    print(f"bootloader: 0x{min(boot):08X}–0x{max(boot):08X}（{len(boot)} B）")
    print(f"固件:       0x{min(app):08X}–0x{max(app):08X}（{len(app)} B，含 bootloader）")


def find_tool(patterns, names):
    """查找工具链可执行文件。"""
    roots = [
        os.path.expandvars(r"%LOCALAPPDATA%\stm32cube"),
        r"C:\Users\114514\AppData\Local\stm32cube",
        r"D:\ST",
        r"C:\Program Files\SEGGER\JLink",
        r"D:\Program Files\SEGGER\JLink",
        r"C:\Program Files\STMicroelectronics",
        r"C:\Program Files (x86)\STMicroelectronics",
        os.path.join(os.path.expanduser("~"), ".vscode", "extensions"),
    ]
    for root in roots:
        if not os.path.isdir(root):
            continue
        for pat in patterns:
            for hit in sorted(glob.glob(os.path.join(root, pat), recursive=True)):
                if os.path.basename(hit).lower() in names:
                    return hit
    return None


def run(cmd, cwd=ROOT):
    """执行命令并检查返回码。"""
    print(">", " ".join(cmd))
    return subprocess.call(cmd, cwd=cwd)


def port_open(port):
    """检查本地端口是否可连接。"""
    with socket.socket() as sk:
        sk.settimeout(0.3)
        return sk.connect_ex(("127.0.0.1", port)) == 0


def flash_stlink():
    """ST-LINK 烧录：优先STM32_Programmer_CLI，回退gdbserver。"""
    cli = find_tool(
        ["**/STM32_Programmer_CLI.exe"],
        {"stm32_programmer_cli.exe"},
    )
    if cli:
        # App 镜像已内嵌 bootloader，一次下载覆盖 0x08000000 与 App 区。
        return run([cli, "-c", "port=SWD", "-d", APP_HEX, "-rst"])
    server = find_tool(
        ["**/ST-LINK_gdbserver.exe"],
        {"st-link_gdbserver.exe"},
    )
    gdb = find_tool(
        ["**/arm-none-eabi-gdb.exe"],
        {"arm-none-eabi-gdb.exe"},
    )
    if not server or not gdb:
        raise RuntimeError("未找到 ST-LINK_gdbserver 或 arm-none-eabi-gdb")
    port = 61234
    proc = None
    if not port_open(port):
        cp = os.path.dirname(cli) if cli else os.path.dirname(server)
        proc = subprocess.Popen(
            [server, "-p", str(port), "-e", "-d", "-cp", cp],
            cwd=os.path.dirname(server),
        )
        for _ in range(40):
            if port_open(port):
                break
            time.sleep(0.15)
        if not port_open(port):
            proc.terminate()
            raise RuntimeError("ST-LINK GDB Server 启动失败")
    cmds = [
        gdb, "-batch",
        "-ex", f"target remote localhost:{port}",
        "-ex", "monitor reset halt",
        "-ex", f"load {APP_ELF}",
        "-ex", "monitor reset",
        "-ex", "quit",
    ]
    try:
        return run(cmds)
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()


def reset_run():
    """SWD 连接后系统复位并运行应用，不写入镜像。

    用于调试会话终止后核心保持 halt、固件不再运行的场景：
    复位后设备立即恢复串口应答。
    """
    stlink = find_tool(["**/ST-LINK_CLI.exe"], {"st-link_cli.exe"})
    if stlink:
        return run([stlink, "-c", "SWD", "-Rst", "-Run"])
    cli = find_tool(
        ["**/STM32_Programmer_CLI.exe"],
        {"stm32_programmer_cli.exe"},
    )
    if cli:
        return run([cli, "-c", "port=SWD", "-rst"])
    raise RuntimeError("未找到 ST-LINK_CLI 或 STM32_Programmer_CLI")


def flash_jlink():
    """J-Link 烧录。"""
    exe = find_tool(
        ["**/JLink.exe"],
        {"jlink.exe"},
    )
    if not exe:
        raise RuntimeError("未找到 JLink.exe")
    script = os.path.join(ROOT, ".vscode", "jlink_program.jlink")
    return run([exe, "-CommanderScript", script])


def flash_openocd(interface):
    """OpenOCD 烧录。"""
    exe = find_tool(
        ["**/openocd.exe"],
        {"openocd.exe"},
    )
    if not exe:
        raise RuntimeError("未找到 openocd.exe")
    scripts = os.path.join(os.path.dirname(exe), "scripts")
    if not os.path.isdir(scripts):
        scripts = os.path.join(
            os.path.expanduser("~"), ".vscode", "extensions",
            "undefined_publisher.at32-vscode-ide-0.0.5",
            "tools", "openocd", "scripts",
        )
    if not os.path.isdir(scripts):
        raise RuntimeError("未找到 OpenOCD scripts 目录")
    commands = (
        f"program {APP_HEX} verify; "
        "reset; exit"
    )
    return run([
        exe,
        "-f", os.path.join(scripts, "interface", interface + ".cfg"),
        "-f", os.path.join(scripts, "target", "stm32f1x.cfg"),
        "-c", commands,
    ])


def main():
    parser = argparse.ArgumentParser(description="按地址烧录 bootloader 与固件")
    parser.add_argument("--tool", choices=("auto", "stlink", "jlink", "openocd"),
                        default="auto")
    parser.add_argument("--interface", default="stlink",
                        help="OpenOCD 接口：stlink、jlink 等")
    parser.add_argument("--reset-run", action="store_true",
                        help="不写镜像，仅 SWD 复位并运行（调试会话结束后恢复运行）")
    args = parser.parse_args()
    if args.reset_run:
        return reset_run()
    check_images()
    if args.tool == "auto":
        for name, fn in (("stlink", flash_stlink), ("jlink", flash_jlink),
                         ("openocd", lambda: flash_openocd(args.interface))):
            try:
                print(f"使用烧录器：{name}")
                return fn()
            except RuntimeError as exc:
                print(f"{name} 不可用：{exc}")
        raise RuntimeError("未找到可用烧录器")
    print(f"使用烧录器：{args.tool}")
    if args.tool == "stlink":
        return flash_stlink()
    if args.tool == "jlink":
        return flash_jlink()
    return flash_openocd(args.interface)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except RuntimeError as exc:
        print(f"烧录失败：{exc}", file=sys.stderr)
        sys.exit(1)
