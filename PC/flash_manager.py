# -*- coding: utf-8 -*-
# Bootloader 串口协议、固件镜像解析、Flash 开关角表管理与面板

import argparse
import os
import re
import struct
import subprocess
import sys
import threading
import time
import tkinter as tk
import zlib
from tkinter import Canvas, filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

from protocol_utils import (
    CSV_FLASH_TAG, VESC_COMM_PRINT, VescStreamParser, vesc_frame,
    set_flash_table_catalog,
)
import poly_model_generator as generator


APP_BASE = 0x08002000
SWA_NAME_LEN = 16
SWA_CAT_MAX = 31
SWA_TBL_HEADER_SIZE = 92
SWA_TBL_HEADER_FMT = "<I8H14I16s"
SWA_TBL_MAGIC = 0x53415754
SWA_TBL_VERSION = 1

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OBJCOPY = (r"C:\Users\114514\AppData\Local\stm32cube\bundles"
           r"\gnu-tools-for-stm32\14.3.1+st.2\bin\arm-none-eabi-objcopy.exe")

FW_UPDATE_ID = 0x51
FW_UPDATE_ACK = 0x81
CMD_START = 0x01
CMD_DATA = 0x02
CMD_FINISH = 0x03
CMD_JUMP = 0x04
CMD_STATUS = 0x05
CMD_ABORT = 0x06
CMD_PROGRESS = 0x07
CMD_SWA_INFO = 0x08
CMD_SWA_READ = 0x09
CMD_SWA_START = 0x0A
CMD_SWA_DATA = 0x0B
CMD_SWA_FINISH = 0x0C
CMD_SWA_CAT_SET = 0x0D
CMD_SWA_CAT_GET = 0x0E
CMD_SWA_ERASE_ALL = 0x0F
# 固件大小上限；以设备 CMD_SWA_INFO 回报的 app_limit 为准。
APP_MAX_SIZE = 114 * 1024
PAGE_SIZE = 1024
CHUNK = 240          # VESC 载荷不超过 250：1(id)+1(sub)+4(offset)+240 = 246
WRITE_RETRIES = 3    # 单页写入失败后的重试上限，限制重复擦写次数
MODFLASH_MAGIC = 0x56444F4D   # 'M','O','D','V'，与固件 modifiy_flash.h 一致
MODFLASH_HEADER_SIZE = 32
# 策略区固定预留字节数，与固件 boot_meta.h 的 BOOT_STRATEGY_RESERVE_BYTES 一致。
STRATEGY_RESERVE_BYTES = 1024
# 一键烧录预置的四份开关角表（switchangle 目录下的 Alt1 系列）。
DEFAULT_SWA_TABLES = ("L2Chm9Alt1", "L2Chm7Alt1", "L2Chm5Alt1", "L2Chm3Alt1")

# Flash 占用条配色：bootloader / APP / 调制策略与参数 / 开关角表 / 剩余空间 / 系统页。
FLASH_SEG_COLORS = ("#3b82f6", "#22c55e", "#f59e0b", "#a855f7", "#334155", "#64748b")
FLASH_SEG_LABELS = ("bootloader", "APP", "调制策略与参数", "开关角表", "剩余空间", "系统页")
# 开关角表逐张配色：在紫色系内按序号轮换，便于一眼区分每张表。
FLASH_TABLE_COLORS = ("#a855f7", "#c084fc", "#d8b4fe", "#9333ea", "#7e22ce")
FLASH_BASE_ADDR = 0x08000000


def pick_port(explicit=None):
    if explicit:
        return explicit
    if list_ports is None:
        raise RuntimeError("pyserial 未安装，请通过 --port 指定串口")
    ports = [p.device for p in list_ports.comports()]
    if not ports:
        raise RuntimeError("未发现可用串口")
    for p in ports:
        if p.upper() != "COM1":
            return p
    return ports[0]


def elf_to_bin(elf_path, bin_path):
    """导出 App 区镜像（0x08002000 起）。"""
    image, _base = parse_elf32(elf_path)
    with open(bin_path, "wb") as f:
        f.write(image)


def u32le(value):
    return bytes((value & 0xFF, (value >> 8) & 0xFF,
                  (value >> 16) & 0xFF, (value >> 24) & 0xFF))


def u32_from(data, offset):
    return int.from_bytes(data[offset:offset + 4], "little")


class BootloaderError(RuntimeError):
    """bootloader 拒绝应答，携带状态、错误码与完整应答帧。"""

    def __init__(self, status, info, ack=b"", subcmd=0):
        super().__init__(
            f"bootloader 拒绝子命令 0x{subcmd:02X}：status={status} info={info}")
        self.status = status
        self.info = info
        self.ack = ack
        self.subcmd = subcmd


class BootloaderLink:
    def __init__(self, port, baud=115200):
        self.port = port
        self.baud = baud
        self.ser = None
        self.parser = VescStreamParser()

    def open(self):
        self.close()
        # 不传 exclusive：pyserial 在 Windows 上只接受 exclusive=None/True，
        # 显式传 False 会直接抛 “win32 only supports exclusive access (not False)”，
        # 导致“读取 Flash 目录/一键烧录”必然失败。默认值在 Win32 为独占句柄，
        # POSIX 走 flock，两端行为一致。
        last_error = None
        for _ in range(12):
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.05,
                                         write_timeout=2.0)
                break
            except Exception as exc:
                # App 刚释放端口或 USB-UART 重新枚举时，系统可能短暂占用句柄。
                last_error = exc
                self.ser = None
                time.sleep(0.15)
        if self.ser is None:
            raise RuntimeError(f"无法打开 {self.port}：{last_error}")
        self.parser = VescStreamParser()
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def send_raw(self, payload):
        self.ser.write(vesc_frame(payload))
        # 限时排空等待替代 flush()：flush（FlushFileBuffers/tcdrain）没有超时，
        # 链路卡死时会把写线程无限期停放，bootloader 会话及其抑制的看门狗
        # 随之永久卡住。out_waiting 轮询有确定终点；即使未排空完也不影响送达，
        # 蓝牙模块独立缓存转发，MCU 复位不会吞掉已写入驱动的数据。
        deadline = time.monotonic() + 0.3
        while self.ser.out_waiting > 0 and time.monotonic() < deadline:
            time.sleep(0.01)

    def recv_ack(self, subcmd, timeout=1.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                data = self.ser.read(256)
            except Exception:
                return None
            if data:
                for frame in self.parser.feed(data):
                    if len(frame) >= 4 and frame[0] == FW_UPDATE_ID \
                            and frame[1] == FW_UPDATE_ACK:
                        return frame
        return None

    def probe_hello(self, timeout=0.35):
        """发送 HELLO 并读取 PRINT 行，用于确认已处于 Bootloader。"""
        try:
            self.send_raw(bytes([20]) + b"HELLO")
        except Exception:
            return None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                data = self.ser.read(128)
            except Exception:
                return None
            if data:
                for frame in self.parser.feed(data):
                    if len(frame) >= 2 and frame[0] == VESC_COMM_PRINT:
                        return frame[1:].decode("ascii", "ignore")
        return None

    def command(self, payload, timeout=1.0, retries=3, allow_error=False):
        """发送命令并等待 ACK；超时重发，非零状态按 allow_error 决定是否抛出。"""
        for _ in range(retries + 1):
            self.send_raw(payload)
            ack = self.recv_ack(payload[1], timeout=timeout)
            if ack is not None:
                if ack[2] != 0 and not allow_error:
                    raise BootloaderError(ack[2], ack[3], ack, payload[1])
                return ack
        raise TimeoutError(f"子命令 0x{payload[1]:02X} 无应答（重试 {retries} 次）")

    def enter_bootloader(self):
        """发 BOOT,UPDATE 使 App 复位进 bootloader；必要时重开串口。"""
        self.send_raw(bytes([20]) + b"BOOT,UPDATE")
        time.sleep(0.6)
        for _ in range(8):
            try:
                if self.ser is None or not self.ser.is_open:
                    self.open()
                return self.command(bytes([FW_UPDATE_ID, CMD_STATUS]),
                                    timeout=0.6, retries=1)
            except (OSError, TimeoutError, RuntimeError):
                self.close()
                time.sleep(0.35)
        raise RuntimeError("无法进入 bootloader：未收到 STATUS 应答")

    def progress(self):
        """读取断点续传进度：返回 (resume_offset, size, crc32) 或 None。"""
        ack = self.command(bytes([FW_UPDATE_ID, CMD_PROGRESS]), timeout=1.0)
        if len(ack) < 16 or ack[3] == 0:
            return None
        return (u32_from(ack, 4), u32_from(ack, 8), u32_from(ack, 12))

    def _abort_write(self):
        """停止当前写入会话，已提交页保留供下次续传。"""
        try:
            self.command(bytes([FW_UPDATE_ID, CMD_ABORT]), timeout=1.0, retries=0)
        except Exception:
            pass


def build_table_specs(names):
    """按名称从 switchangle/*.csv 生成开关角表 spec 列表。"""
    csv_paths = {b["name"]: b["path"] for b in generator.list_csv_banks()}
    specs = []
    for name in names:
        path = csv_paths.get(name)
        if path is None:
            raise SystemExit(f"switchangle 目录中找不到 {name} 的 CSV")
        print(f"生成表镜像：{name} <- {os.path.basename(path)}")
        spec = generator.build_table_blob(path)
        if spec.get("name") != name:
            raise SystemExit(f"{name}: CSV 生成的表名 {spec.get('name')!r} 与请求不一致")
        specs.append(spec)
    return specs


def report_sync_plan(plan):
    written = plan.get("written", [])
    print(f"同步完成：目录 {len(plan.get('entries', []))} 张，"
          f"写入 {len(written)} 张" + (f"：{', '.join(written)}" if written else ""))


def sync_tables_cli(args):
    """开关角表同步 CLI：按 switchangle/*.csv 生成并经 bootloader 写入，随后跳转 App。"""
    if serial is None:
        raise SystemExit("需要 pyserial：pip install pyserial")
    names = [n.strip() for n in args.sync_tables.split(",") if n.strip()]
    if not names:
        raise SystemExit("--sync-tables 需要至少一个表名")
    specs = build_table_specs(names)
    port = pick_port(args.port)
    link = SwaFlashManager(port, args.baud)
    print(f"串口：{port} @ {args.baud}")
    try:
        link.open()
        print("发送 BOOT,UPDATE 进入 bootloader ...")
        link.enter_bootloader()
        print("已进入 bootloader，开始同步开关角表 ...")

        def _progress(done, total, stage):
            print(f"  [{stage}] {done}/{total} B")

        plan = link.sync_tables(specs, progress_cb=_progress)
        report_sync_plan(plan)
        link.command(bytes([FW_UPDATE_ID, CMD_JUMP]), timeout=2.0)
        print("已跳转 App")
    finally:
        link.close()
    return 0


def main():
    ap = argparse.ArgumentParser(description="STM32F103C8T6 串口固件热更新（断电续传）")
    ap.add_argument("--port", help="串口号，如 COM4；省略时自动选择")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sync-tables",
                    help="逗号分隔的开关角表名，按 switchangle/*.csv 生成并同步；"
                         "指定后跳过固件写入流程")
    ap.add_argument("--tables",
                    help="固件写入完成后在同一 bootloader 会话内同步的开关角表名"
                         "（逗号分隔），复用磨损均衡后的目录分配管线")
    ap.add_argument("--elf", default=os.path.join(ROOT, "build", "Debug", "c8t6_vvvf.elf"))
    ap.add_argument("--bin", help="App 区二进制镜像；省略时直接解析 --elf")
    ap.add_argument("--version", type=int, default=1, help="写入元数据的版本号")
    ap.add_argument("--restart", action="store_true", help="忽略已有断点，从 0 开始重写")
    args = ap.parse_args()

    if args.sync_tables is not None:
        return sync_tables_cli(args)

    if serial is None:
        raise SystemExit("需要 pyserial：pip install pyserial")

    bin_path = args.bin or args.elf
    if not os.path.exists(bin_path):
        raise SystemExit(f"找不到镜像：{bin_path}")
    image, base, size = load_firmware_image(bin_path)
    if base != APP_BASE:
        raise SystemExit(
            f"镜像基地址 0x{base:08X} 与 App 起始地址 0x{APP_BASE:08X} 不一致")
    crc = zlib.crc32(image) & 0xFFFFFFFF
    if size == 0 or size > APP_MAX_SIZE:
        raise SystemExit(f"镜像大小 {size} 超出 App 分区上限 {APP_MAX_SIZE}")
    print(f"镜像：{bin_path}  {size} B  CRC32=0x{crc:08X}")

    port = pick_port(args.port)
    link = SwaFlashManager(port, args.baud)
    print(f"串口：{port} @ {args.baud}")
    try:
        link.open()
        print("发送 BOOT,UPDATE 进入 bootloader ...")
        ack = link.enter_bootloader()
        print(f"已进入 bootloader（当前 App 有效：{ack[3] == 1}）")
        info = link.info()
        page_size = info["page_size"]
        layout = link.prepare_firmware_layout(
            info, size,
            progress_cb=lambda d, t, s: print(f"  [{s}] {d}/{t} B"))
        if layout["moved_tables"]:
            print(f"已自动搬运 {layout['moved_tables']} 张与新固件冲突的开关角表")
        if layout["moved_strategy"]:
            print(f"已自动搬运调制策略镜像（{layout['moved_strategy']} B）")

        prog = None if args.restart else link.progress()
        if prog is not None and prog[1] == size and prog[2] == crc:
            resume = prog[0]
            print(f"检测到未完成会话，从 {resume} B 断电续传")
        else:
            resume = 0
            print("开始新会话，从 0 B 写入")

        ack = link.command(bytes([FW_UPDATE_ID, CMD_START]) +
                           u32le(size) + u32le(crc) + u32le(args.version),
                           timeout=2.0)
        # info=1 且游标已到 size：续传已完成，跳过数据传输
        skip_data = (len(ack) >= 8 and ack[3] == 1 and u32_from(ack, 4) == size)
        if resume > 0 and ack[3] != 1:
            raise RuntimeError("bootloader 未沿用续传会话")
        if resume > 0 and not skip_data and len(ack) >= 8 and u32_from(ack, 4) != resume:
            raise RuntimeError("bootloader 续传偏移与本地不一致")

        if resume < size and not skip_data:
            print("逐块写入（按 Flash 页边界提交，相同内容免擦写）...")
            t0 = time.monotonic()
            cursor = resume
            fails = 0
            while cursor < size:
                # 按 Flash 页边界切分 VESC 子帧。
                page_end = min(size, (cursor // page_size + 1) * page_size)
                chunk = image[cursor:min(cursor + CHUNK, page_end)]
                ack = link.command(bytes([FW_UPDATE_ID, CMD_DATA]) +
                                   u32le(cursor) + chunk, timeout=4.0,
                                   allow_error=True)
                new_cursor = u32_from(ack, 4) if len(ack) >= 8 else cursor
                if ack[2] != 0 and new_cursor > size:
                    raise BootloaderError(ack[2], ack[3], ack, CMD_DATA)
                if new_cursor <= cursor:
                    fails += 1
                    if fails > WRITE_RETRIES:
                        link._abort_write()
                        raise RuntimeError("固件写入重试超限，已停止以免反复擦写 Flash")
                cursor = new_cursor
                if (cursor // page_size) % 8 == 0 or cursor >= size:
                    print(f"  {cursor}/{size} B ({cursor * 100 // size}%)",
                          end="\r", flush=True)
            print(f"\n写入完成，用时 {time.monotonic() - t0:.1f} s")

        ack = link.command(bytes([FW_UPDATE_ID, CMD_FINISH]), timeout=5.0)
        actual = u32_from(ack, 4) if len(ack) >= 8 else 0
        if actual != crc:
            raise RuntimeError(f"FINISH 返回 CRC32 与本地不一致：0x{actual:08X}")
        print(f"FINISH 成功，整镜像 CRC32 校验通过：0x{crc:08X}")
        # 同一会话内同步开关角表：FINISH 已更新 meta，table_start 随新固件
        # 上移，sync_tables 按新布局分配写入，无需二次进入 bootloader。
        if args.tables:
            names = [n.strip() for n in args.tables.split(",") if n.strip()]
            if names:
                specs = build_table_specs(names)

                def _table_progress(done, total, stage):
                    print(f"  [{stage}] {done}/{total} B")

                plan = link.sync_tables(specs, progress_cb=_table_progress)
                report_sync_plan(plan)
        link.command(bytes([FW_UPDATE_ID, CMD_JUMP]), timeout=2.0)
        print("已跳转运行新固件")
    finally:
        link.close()


def parse_intel_hex(path):
    # 解析 Intel HEX 的 00/01/02/04 记录，返回连续镜像与起始地址。
    data = {}
    seg_base = 0
    upper = 0
    with open(path, "r", encoding="ascii") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if line[0] != ":":
                raise ValueError(f"HEX 行缺少起始冒号: {line[:32]}")
            count = int(line[1:3], 16)
            addr = int(line[3:7], 16)
            rtype = int(line[7:9], 16)
            body = bytes.fromhex(line[9:9 + count * 2])
            if len(body) != count:
                raise ValueError("HEX 记录长度不符")
            if rtype == 0x00:
                base = (seg_base << 4) + upper
                for i, b in enumerate(body):
                    data[base + addr + i] = b
            elif rtype == 0x01:
                break
            elif rtype == 0x02:
                seg_base = (body[0] << 8) | body[1]
                upper = 0
            elif rtype == 0x04:
                upper = ((body[0] << 8) | body[1]) << 16
                seg_base = 0
            elif rtype == 0x05:
                continue
            else:
                raise ValueError(f"不支持的 HEX 记录类型 0x{rtype:02X}")
    if not data:
        raise ValueError("HEX 文件无有效数据")
    # 取 App 区记录。
    data = {a: b for a, b in data.items() if a >= APP_BASE}
    if not data:
        raise ValueError(f"HEX 缺少 0x{APP_BASE:08X} 及以上的 App 区数据")
    lo, hi = min(data), max(data)
    # 段间空洞按 Flash 擦除态 0xFF 填充
    blob = bytearray(b"\xFF" * (hi - lo + 1))
    for addr, b in data.items():
        blob[addr - lo] = b
    return bytes(blob), lo


def parse_elf32(path):
    # 按 ELF32 PT_LOAD 的 LMA 拼接 App 区镜像。
    with open(path, "rb") as f:
        raw = f.read()
    if raw[:4] != b"\x7fELF" or raw[4] != 1 or raw[5] != 1:
        raise ValueError("仅支持小端 32 位 ELF 文件")
    e_phoff = struct.unpack_from("<I", raw, 28)[0]
    e_phentsize, e_phnum = struct.unpack_from("<HH", raw, 42)
    segments = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz = struct.unpack_from(
            "<IIIII", raw, off)
        if p_type == 1 and p_filesz > 0 and p_paddr < 0x08080000:
            if p_paddr < APP_BASE:
                continue
            segments.append((p_paddr, raw[p_offset:p_offset + p_filesz]))
    if not segments:
        raise ValueError("ELF 中无可加载 Flash 段")
    lo = min(a for a, _ in segments)
    hi = max(a + len(p) for a, p in segments)
    blob = bytearray(b"\xFF" * (hi - lo))
    for addr, payload in segments:
        blob[addr - lo:addr - lo + len(payload)] = payload
    return bytes(blob), lo


def load_firmware_image(path):
    # 根据扩展名读取 elf/bin/hex，返回 (镜像字节, 基地址, 占用字节数)。
    ext = os.path.splitext(path)[1].lower()
    if ext == ".elf":
        image, base = parse_elf32(path)
    elif ext == ".hex":
        image, base = parse_intel_hex(path)
    elif ext == ".bin":
        raw = open(path, "rb").read()
        # 合并镜像含前 8 KiB bootloader 时剥离。
        boot_off = APP_BASE - 0x08000000
        if len(raw) > boot_off + 8:
            boot_reset = u32_from(raw, 4)
            app_msp = u32_from(raw, boot_off)
            app_reset = u32_from(raw, boot_off + 4)
            if ((boot_reset & 1) and (boot_reset & ~1) < APP_BASE
                    and (app_msp & 0x2FFE0000) == 0x20000000
                    and (app_reset & 1)
                    and APP_BASE <= (app_reset & ~1) < 0x08020000):
                raw = raw[boot_off:]
        image = raw
        base = APP_BASE
    else:
        raise ValueError(f"不支持的固件格式: {ext}")
    if not image:
        raise ValueError("固件镜像为空")
    if base < APP_BASE:
        raise ValueError(f"固件基地址 0x{base:08X} 低于 App 起始地址 0x{APP_BASE:08X}")
    return image, base, len(image)


def parse_table_header(blob):
    """解析并校验开关角表镜像自身的 92 字节表头与 CRC。"""
    if len(blob) < SWA_TBL_HEADER_SIZE:
        raise ValueError("开关角表镜像短于表头")
    fields = struct.unpack_from(SWA_TBL_HEADER_FMT, blob, 0)
    header = {
        "magic": fields[0], "version": fields[1], "a_num": fields[2],
        "seg_num": fields[3], "q_shift": fields[4], "region_num": fields[5],
        "name_len": fields[6], "coeff_bits": fields[7], "reserved": fields[8],
        "m_min_q": fields[9], "m_max_q": fields[10], "crc32": fields[11],
        "data_size": fields[12], "off_b": fields[13], "off_c": fields[14],
        "off_lv": fields[15], "off_seg_lut": fields[16], "off_lut_off": fields[17],
        "off_lut_n": fields[18], "off_lut_m": fields[19], "off_lut_a": fields[20],
        "n_lut": fields[21], "total_lut_pts": fields[22],
        "name": fields[23].split(b"\0", 1)[0].decode("ascii", "ignore"),
    }
    if header["magic"] != SWA_TBL_MAGIC or header["version"] != SWA_TBL_VERSION:
        raise ValueError("开关角表镜像 magic/version 错误")
    raw = bytearray(blob[:SWA_TBL_HEADER_SIZE + header["data_size"]])
    if len(raw) != SWA_TBL_HEADER_SIZE + header["data_size"]:
        raise ValueError("开关角表镜像数据长度不足")
    raw[28:32] = b"\0\0\0\0"
    if (zlib.crc32(bytes(raw)) & 0xFFFFFFFF) != header["crc32"]:
        raise ValueError(f"开关角表 {header['name']} 镜像 CRC32 校验失败")
    return header


class SwaFlashManager(BootloaderLink):
    # 查询 bootloader 分区信息。
    def info(self):
        ack = self.command(bytes([FW_UPDATE_ID, CMD_SWA_INFO]), timeout=1.5)
        # CMD_SWA_INFO 应答头 4 字节，随后 44 字节信息尾（旧固件可能仅 36）。
        tail = ack[4:4 + 44]
        if len(tail) < 32:
            raise RuntimeError("CMD_SWA_INFO 应答长度不足")
        info = {
            "flash_size": u32_from(tail, 0),
            "page_size": u32_from(tail, 4),
            "app_base": u32_from(tail, 8),
            "app_limit": u32_from(tail, 12),
            "meta_size": u32_from(tail, 16),
            "program_end": u32_from(tail, 20),
            "table_high": u32_from(tail, 24),
            "cat_count": struct.unpack_from("<H", tail, 28)[0],
            "cat_valid": tail[30],
            "cat_max": tail[31],
        }
        # tail[32] 为表区起始（表区下界）；tail[36..44) 为策略镜像地址与字节数。
        info["table_start"] = u32_from(tail, 32) if len(tail) >= 36 else info["table_high"]
        info["strategy_addr"] = u32_from(tail, 36) if len(tail) >= 44 else 0
        info["strategy_size"] = u32_from(tail, 40) if len(tail) >= 44 else 0
        return info

    @staticmethod
    def _data_end(info):
        """数据区末端＝App 基址＋app_limit，即表区上界；系统页在其上方。"""
        return info["app_base"] + info["app_limit"]

    # 读取目录中的一项；idx 越界时返回 count 与实际条目数。
    def catalog_get(self, idx):
        ack = self.command(bytes([FW_UPDATE_ID, CMD_SWA_CAT_GET]) +
                           struct.pack("<H", idx), timeout=1.5)
        tail = ack[4:4 + 44]
        if len(tail) < 44:
            raise RuntimeError("CMD_SWA_CAT_GET 应答长度不足")
        count, a_num, seg_num = struct.unpack_from("<HHH", tail, 0)
        return {
            "count": count,
            "a_num": a_num,
            "seg_num": seg_num,
            "program_size": u32_from(tail, 6),
            "addr": u32_from(tail, 10),
            "size": u32_from(tail, 14),
            "crc32": u32_from(tail, 18),
            "name": tail[22:22 + SWA_NAME_LEN].rstrip(b"\0").decode("ascii", "ignore"),
        }

    def catalog_entries(self):
        count = self.info()["cat_count"]
        entries = []
        for idx in range(count):
            e = self.catalog_get(idx)
            if e["name"]:
                entries.append(e)
        return entries

    # 从 Flash 读取指定地址数据。
    def read_flash(self, addr, size):
        out = bytearray()
        while len(out) < size:
            n = min(160, size - len(out))
            ack = self.command(bytes([FW_UPDATE_ID, CMD_SWA_READ]) +
                               u32le(addr + len(out)) + struct.pack("<H", n),
                               timeout=1.5)
            if len(ack) < 4 + n:
                raise RuntimeError("CMD_SWA_READ 应答长度不足")
            out.extend(ack[4:4 + n])
        return bytes(out)

    # 用通用写入管线（CMD_START 携带目标地址）把数据写到指定 Flash 地址。
    # 目标地址区别于固件基址时，bootloader 视为策略镜像搬移并更新策略记录。
    def write_blob(self, base, blob, crc32, progress_cb=None):
        size = len(blob)
        page_size = self.info()["page_size"]
        if size == 0:
            raise ValueError("写入数据为空")
        ack = self.command(bytes([FW_UPDATE_ID, CMD_START]) +
                           u32le(size) + u32le(crc32) + u32le(0) + u32le(base),
                           timeout=2.0)
        resume = u32_from(ack, 4) if len(ack) >= 8 else 0
        if resume > size:
            raise RuntimeError("bootloader 续传偏移越界")
        cursor = resume
        fails = 0
        while cursor < size:
            # 按目标绝对地址的页边界切分，起始地址无需页对齐。
            page_room = page_size - ((base + cursor) % page_size)
            chunk = blob[cursor:min(cursor + CHUNK, cursor + page_room)]
            new_cursor = self._data_ack(CMD_DATA, cursor, chunk, size)
            if new_cursor > size:
                raise RuntimeError("bootloader 返回的写入游标越界")
            if new_cursor <= cursor:
                fails += 1
                if fails > WRITE_RETRIES:
                    self._abort_write()
                    raise RuntimeError("数据写入重试超限，已停止以免反复擦写 Flash")
                cursor = new_cursor
                continue
            cursor = new_cursor
            if progress_cb:
                progress_cb(cursor, size)
        ack = self.command(bytes([FW_UPDATE_ID, CMD_FINISH]), timeout=5.0)
        actual = u32_from(ack, 4) if len(ack) >= 8 else 0
        if actual != crc32:
            raise RuntimeError(f"FINISH 返回 CRC32 不一致：0x{actual:08X}")

    def _data_ack(self, subcmd, offset, chunk, size, timeout=4.0):
        """发送 DATA 并返回已确认游标；重复包或超时后按固件游标续传。"""
        ack = self.command(
            bytes([FW_UPDATE_ID, subcmd]) + u32le(offset) + chunk,
            timeout=timeout, allow_error=True)
        cursor = u32_from(ack, 4) if len(ack) >= 8 else offset
        if ack[2] == 0:
            return cursor
        # 失败应答携带可续传偏移：页起始或固件当前游标，交由调用方限次重试。
        if 0 <= cursor <= size:
            return cursor
        raise BootloaderError(ack[2], ack[3], ack, subcmd)

    def verify_table_header(self, addr, expect):
        raw = self.read_flash(addr, SWA_TBL_HEADER_SIZE)
        fields = struct.unpack_from(SWA_TBL_HEADER_FMT, raw, 0)
        if fields[0] != SWA_TBL_MAGIC or fields[1] != SWA_TBL_VERSION:
            raise RuntimeError(f"表 {expect['name']} 写入后表头 magic 无效")
        if fields[11] != expect["crc32"]:
            raise RuntimeError(f"表 {expect['name']} 表头 CRC32 与预期不一致")
        if fields[2] != expect["a_num"] or fields[3] != expect["seg_num"]:
            raise RuntimeError(f"表 {expect['name']} 表头维度与预期不一致")
        name = fields[23].split(b"\0", 1)[0].decode("ascii", "ignore")
        if name != expect["name"]:
            raise RuntimeError(f"表名回读不一致：{name!r} != {expect['name']!r}")
        return True

    # 按绝对页边界分块写入开关角表，并沿用断电续传会话。
    def write_table(self, addr, blob, crc32, name, progress_cb=None):
        size = len(blob)
        page_size = self.info()["page_size"]
        if size == 0:
            raise ValueError("开关角表镜像为空")
        name_b = str(name).encode("ascii", "ignore")[:SWA_NAME_LEN - 1].ljust(SWA_NAME_LEN, b"\0")
        ack = self.command(bytes([FW_UPDATE_ID, CMD_SWA_START]) +
                           u32le(addr) + u32le(size) + u32le(crc32) + name_b,
                           timeout=2.0)
        resume = u32_from(ack, 4) if len(ack) >= 8 else 0
        if resume > size:
            raise RuntimeError("bootloader 续传偏移越界")
        cursor = resume
        fails = 0
        while cursor < size:
            page_room = page_size - ((addr + cursor) % page_size)
            chunk = blob[cursor:min(cursor + CHUNK, cursor + page_room)]
            new_cursor = self._data_ack(CMD_SWA_DATA, cursor, chunk, size)
            if new_cursor > size:
                raise RuntimeError("bootloader 返回的写入游标越界")
            if new_cursor <= cursor:
                fails += 1
                if fails > WRITE_RETRIES:
                    self._abort_write()
                    raise RuntimeError("开关角表写入重试超限，已停止以免反复擦写 Flash")
                cursor = new_cursor
                continue
            cursor = new_cursor
            if progress_cb:
                progress_cb(cursor, size)
        self.command(bytes([FW_UPDATE_ID, CMD_SWA_FINISH]), timeout=5.0)
        self.verify_table_header(addr, {
            "name": name, "a_num": self._blob_dims(blob)[0],
            "seg_num": self._blob_dims(blob)[1], "crc32": crc32,
        })
        # 写后整表回读比对，内容有差异立即报错。
        if self.read_flash(addr, size) != blob:
            raise RuntimeError(f"开关角表 {name} 回读内容与源数据有差异")

    @staticmethod
    def _blob_dims(blob):
        fields = struct.unpack_from(SWA_TBL_HEADER_FMT, blob, 0)
        return fields[2], fields[3]

    # 写入目录项；idx=0xFFFF 清空目录。
    def catalog_set(self, idx, name, addr, size, crc32, a_num, seg_num):
        name_b = name.encode("ascii", "ignore")[:SWA_NAME_LEN - 1].ljust(SWA_NAME_LEN, b"\0")
        payload = (bytes([FW_UPDATE_ID, CMD_SWA_CAT_SET]) +
                   struct.pack("<H", idx) + u32le(addr) + u32le(size) +
                   u32le(crc32) + struct.pack("<HH", a_num, seg_num) + name_b)
        self.command(payload, timeout=2.0)

    def erase_all_tables(self):
        self.command(bytes([FW_UPDATE_ID, CMD_SWA_ERASE_ALL]) +
                     u32le(0x53415745), timeout=8.0)

    @staticmethod
    def _first_fit(cand, size, occupied, data_end, page, label):
        """从 cand 起按页粒度冲突检查寻找空闲地址（起始地址按 4 字节对齐）。

        occupied 为 [(addr, size), ...]；区间覆盖的 Flash 页互斥（页是擦除单位）。
        """
        cand = (cand + 3) & ~3
        while True:
            cand_last = ((cand + size + page - 1) // page) * page
            clash_end = None
            for addr, sz in occupied:
                if sz <= 0:
                    continue
                o_first = (int(addr) // page) * page
                o_last = ((int(addr) + int(sz) + page - 1) // page) * page
                if cand < o_last and o_first < cand_last:
                    if clash_end is None or o_last > clash_end:
                        clash_end = o_last
            if clash_end is None:
                if cand + size > data_end:
                    raise RuntimeError(f"{label} 搬运失败：数据区空闲空间不足")
                return cand
            cand = clash_end

    def _strategy_image_info(self, info):
        """读取策略记录指向的镜像头并校验 magic；无有效镜像返回 None。"""
        base = int(info.get("strategy_addr") or 0)
        if base <= 0:
            return None
        header = self.read_flash(base, MODFLASH_HEADER_SIZE)
        if len(header) < MODFLASH_HEADER_SIZE:
            return None
        magic, crc32 = struct.unpack_from("<II", header, 0)
        size = struct.unpack_from("<I", header, 24)[0]
        if magic != MODFLASH_MAGIC or size < MODFLASH_HEADER_SIZE or \
                base + size > self._data_end(info):
            return None
        return {"addr": base, "size": int(size), "crc32": crc32}

    # 固件写入前的布局重排：固件 | 策略预留区 | 开关角表区。
    # 策略镜像被新固件覆盖时搬到固件末端（不低于旧固件占用末端）；
    # 低于新表区下界的表项搬到空闲页。返回搬移摘要，目录与策略记录同步更新。
    def prepare_firmware_layout(self, info, size, progress_cb=None):
        page = int(info["page_size"])
        app_base = int(info["app_base"])
        data_end = self._data_end(info)
        fw_end = app_base + ((int(size) + page - 1) // page) * page
        # bootloader 要求策略镜像位于旧固件占用末端之后，取两者较大值。
        strat_dst = max(fw_end, int(info.get("program_end") or 0))
        strat = self._strategy_image_info(info)
        if strat is None:
            new_table_low = fw_end + STRATEGY_RESERVE_BYTES
        else:
            span = max(int(strat["size"]), STRATEGY_RESERVE_BYTES)
            base = strat_dst if strat["addr"] < fw_end else strat["addr"]
            new_table_low = ((base + span + page - 1) // page) * page
        if new_table_low > data_end:
            raise RuntimeError("Flash 空间不足：固件与策略预留区超出数据区")
        write_floor = max(new_table_low, int(info["table_start"]))

        entries = []
        for idx in range(int(info["cat_count"])):
            e = self.catalog_get(idx)
            if e["size"]:
                entries.append([idx, e])
        # 跨过新表区下界的表需迁移；迁移目标页不得与其它表或原地策略相交。
        moves = [[idx, e] for idx, e in entries if e["addr"] < new_table_low]
        strat_busy = [(strat["addr"], strat["size"])] \
            if strat is not None and strat["addr"] >= fw_end else []
        placed = []
        moved_tables = 0
        for idx, e in moves:
            avoid = [(o["addr"], o["size"]) for oi, o in entries if oi != idx]
            blob = self.read_flash(e["addr"], e["size"])
            cand = self._first_fit(write_floor, e["size"],
                                   avoid + strat_busy + placed, data_end,
                                   page, f"开关角表 {e['name']}")
            self.write_table(cand, blob, e["crc32"], e["name"],
                             progress_cb=(lambda c, s, _n=e["name"]:
                                          progress_cb(c, s, f"搬运开关角表 {_n}"))
                             if progress_cb else None)
            self.catalog_set(idx, e["name"], cand, e["size"], e["crc32"],
                             e["a_num"], e["seg_num"])
            e["addr"] = cand
            placed.append((cand, e["size"]))
            moved_tables += 1
        moved_strategy = 0
        if strat is not None and strat["addr"] < fw_end:
            blob = self.read_flash(strat["addr"], strat["size"])
            if progress_cb:
                progress_cb(0, strat["size"], "搬运调制策略镜像")
            self.write_blob(strat_dst, blob, strat["crc32"],
                            progress_cb=(lambda c, s: progress_cb(c, s, "搬运调制策略镜像"))
                            if progress_cb else None)
            moved_strategy = strat["size"]
        return {"moved_tables": moved_tables, "moved_strategy": moved_strategy,
                "fw_end": fw_end, "table_low": new_table_low}

    def _build_spec_entries(self, specs, old_entries, info):
        """把待烧录清单换算为最终目录项与需要写入的项。"""
        page = info["page_size"]
        data_end = self._data_end(info)
        old_by_name = {e["name"]: e for e in old_entries}
        keep_entries = []
        write_items = []
        for spec in specs:
            name = str(spec.get("name", "")).strip()
            if not name:
                raise ValueError("待烧录开关角表缺少名称")
            if "," in name or len(name) > SWA_NAME_LEN - 1:
                raise ValueError(f"开关角表名非法：{name!r}")
            blob = spec.get("blob")
            old = old_by_name.get(name)
            if blob is None:
                # 只保留设备上已有表，不重写其内容
                if old is None:
                    raise RuntimeError(f"本地无 {name} 的表数据，无法新建该表")
                keep_entries.append(dict(old, name=name))
                continue
            header = parse_table_header(blob)
            if header["name"] != name:
                raise ValueError(f"表头名称 {header['name']!r} 与请求名称 {name!r} 不一致")
            crc = header["crc32"]
            size = len(blob)
            spec_entry = {
                "name": name, "addr": 0, "size": size, "crc32": crc,
                "a_num": header["a_num"], "seg_num": header["seg_num"],
            }
            # 保留判定：内容一致且原区间完整落在表区 [table_start, data_end) 内；
            # 落在表区之下的旧表按重写处理。地址不要求页对齐。
            table_start = min(int(info["table_start"]), data_end)
            unchanged = (
                old is not None and old["size"] == size and old["crc32"] == crc and
                old["a_num"] == header["a_num"] and old["seg_num"] == header["seg_num"] and
                old["addr"] >= table_start and old["addr"] + size <= data_end)
            if unchanged:
                keep_entries.append(dict(old, name=name))
            else:
                write_items.append({"entry": spec_entry, "blob": blob, "old": old})
        return keep_entries, write_items

    # 以目标清单同步 Flash 开关角表：保留未变表、写入新增/变化表、删除未列出的表。
    def sync_tables(self, specs, progress_cb=None):
        info = self.info()
        page = info["page_size"]
        data_end = self._data_end(info)
        # 表区为 [table_start, data_end)，表自表区底向上分配。
        bottom = info["table_start"]
        old_entries = self.catalog_entries()
        if len(specs) > min(SWA_CAT_MAX, info["cat_max"]):
            raise RuntimeError(f"目录最多容纳 {min(SWA_CAT_MAX, info['cat_max'])} 张表")

        keep_entries, write_items = self._build_spec_entries(specs, old_entries, info)

        # 已保留表与其它旧表所在页不可覆盖；新增/更新表自表区底向上分配并
        # 依次避让，同名表原区间可复用（写表擦除页不得与现存表共享页）。
        placed = []
        placed_ranges = []
        for item in write_items:
            entry = item["entry"]
            size = entry["size"]
            old_other = [(e["addr"], e["size"]) for e in old_entries
                         if e["name"] != entry["name"] and e["size"]]
            candidate = self._first_fit(bottom, size, old_other + placed_ranges,
                                        data_end, page, f"开关角表 {entry['name']}")
            entry["addr"] = candidate
            placed_ranges.append((candidate, size))
            placed.append(item)

        # 整批进度按累计字节统计，避免每张表都从 0 重新计数。
        total_bytes = sum(item["entry"]["size"] for item in placed)
        done_bytes = 0
        if progress_cb:
            progress_cb(0, total_bytes, "准备写入开关角表")

        written = []
        for item in placed:
            entry = item["entry"]
            name = entry["name"]
            base_bytes = done_bytes

            def _table_progress(done, size, _base=base_bytes,
                                _name=name, _total=total_bytes):
                if progress_cb:
                    progress_cb(_base + done, _total, f"写入 {_name}")

            self.write_table(entry["addr"], item["blob"], entry["crc32"],
                             name, progress_cb=_table_progress if progress_cb else None)
            done_bytes += entry["size"]
            written.append(name)

        if progress_cb:
            progress_cb(done_bytes, total_bytes, "写入目录")
        # 目录顺序：保留原有条目顺序以稳定动态表 ID，新表追加到末尾。
        desired_by_name = {}
        for e in keep_entries:
            desired_by_name[e["name"]] = {
                "name": e["name"], "addr": e["addr"], "size": e["size"],
                "crc32": e["crc32"], "a_num": e["a_num"], "seg_num": e["seg_num"],
            }
        for item in placed:
            e = item["entry"]
            desired_by_name[e["name"]] = e
        desired = [desired_by_name[e["name"]] for e in old_entries
                   if e["name"] in desired_by_name]
        for spec in specs:
            name = str(spec.get("name", "")).strip()
            if name in desired_by_name and all(e["name"] != name for e in desired):
                desired.append(desired_by_name[name])

        def entry_tuple(e):
            return (e["name"], e["addr"], e["size"], e["crc32"], e["a_num"], e["seg_num"])

        old_count = len(old_entries)
        prefix_same = (len(desired) >= old_count and
                       all(entry_tuple(desired[i]) == entry_tuple(old_entries[i])
                           for i in range(old_count)))
        if prefix_same:
            # 未变化前缀原位保留，仅追加新增项，保持动态表 ID 稳定。
            for idx in range(old_count, len(desired)):
                e = desired[idx]
                self.catalog_set(idx, e["name"], e["addr"], e["size"],
                                 e["crc32"], e["a_num"], e["seg_num"])
        else:
            # 删除、重排或替换时先清空目录再逐项重建，避免中间态出现
            # 重名或区间重叠项，保证 bootloader 的目录校验始终通过。
            self.catalog_set(0xFFFF, "", 0, 0, 0, 0, 0)
            for idx, e in enumerate(desired):
                self.catalog_set(idx, e["name"], e["addr"], e["size"],
                                 e["crc32"], e["a_num"], e["seg_num"])

        # 回读目录逐项确认，不能只凭写入命令成功就认为完成。
        verify = self.catalog_entries()
        if len(verify) != len(desired) or any(
                entry_tuple(a) != entry_tuple(b) for a, b in zip(verify, desired)):
            raise RuntimeError("开关角表目录回读与目标清单不一致")

        deleted = [e["name"] for e in old_entries
                   if all(d["name"] != e["name"] for d in desired)]
        if progress_cb:
            progress_cb(done_bytes or 1, total_bytes or 1, "烧录完成")
        return {
            "entries": desired,
            "written": written,
            "deleted": deleted,
            "size": sum(e["size"] for e in desired),
        }

    # 更新 App 镜像，自动校验程序占用与开关角表余量。
    def update_firmware(self, image_path, progress_cb=None):
        image, base, size = load_firmware_image(image_path)
        info = self.info()
        crc = zlib.crc32(image) & 0xFFFFFFFF
        if base != info["app_base"]:
            raise RuntimeError(
                f"镜像基地址 0x{base:08X} 与 App 起始地址 0x{info['app_base']:08X} 不一致")
        if size > info["app_limit"] or size > APP_MAX_SIZE:
            raise RuntimeError(
                f"镜像大小 {size} B 超出 App 分区 {info['app_limit']} B"
                f"（bootloader 报告 flash={info['flash_size']} B）")
        # 固件增长与已登记表冲突时自动搬运表数据；策略镜像落入新固件区间时
        # 经通用管线搬往新固件末端之上。表与策略依次分配，均先于固件写入，
        # 避免旧区被覆盖。
        layout = self.prepare_firmware_layout(info, size, progress_cb=progress_cb)
        if layout["moved_tables"] and progress_cb:
            progress_cb(0, 0, f"已自动搬运 {layout['moved_tables']} 张开关角表")
        if layout["moved_strategy"] and progress_cb:
            progress_cb(0, 0, "已自动搬运调制策略镜像")
        ack = self.command(bytes([FW_UPDATE_ID, CMD_PROGRESS]), timeout=1.0)
        resume = 0
        if len(ack) >= 16 and ack[3]:
            r_off, r_size, r_crc = u32_from(ack, 4), u32_from(ack, 8), u32_from(ack, 12)
            if r_off <= size and r_size == size and r_crc == crc:
                resume = r_off
        ack = self.command(bytes([FW_UPDATE_ID, CMD_START]) +
                           u32le(size) + u32le(crc) + u32le(1), timeout=2.0)
        if len(ack) < 8 or ack[3] != (1 if resume > 0 else 0) or \
                (resume > 0 and u32_from(ack, 4) != resume):
            # 固件未沿用会话时从头写入
            resume = 0
        cursor = resume
        fails = 0
        while cursor < size:
            page_end = (cursor // info["page_size"] + 1) * info["page_size"]
            chunk = image[cursor:min(cursor + CHUNK, page_end)]
            new_cursor = self._data_ack(CMD_DATA, cursor, chunk, size)
            if new_cursor > size:
                raise RuntimeError("bootloader 返回的写入游标越界")
            if new_cursor <= cursor:
                fails += 1
                if fails > WRITE_RETRIES:
                    self._abort_write()
                    raise RuntimeError("固件写入重试超限，已停止以免反复擦写 Flash")
                cursor = new_cursor
                continue
            cursor = new_cursor
            if progress_cb:
                progress_cb(cursor, size, "写入 App 固件")
        if progress_cb:
            progress_cb(size, size, "校验固件 CRC32")
        ack = self.command(bytes([FW_UPDATE_ID, CMD_FINISH]), timeout=5.0)
        actual = u32_from(ack, 4) if len(ack) >= 8 else 0
        if actual != crc:
            raise RuntimeError(f"FINISH 返回镜像 CRC32 不一致：0x{actual:08X}")
        if progress_cb:
            progress_cb(size, size, "固件更新完成")
        return {"size": size, "crc32": crc, "base": base}


class FlashManagerTab(ttk.Frame):
    def __init__(self, master, app):
        super().__init__(master, padding=8)
        self.app = app
        self.flash_names = []
        self.draft = []            # 待烧录目录：[{name,addr,size,crc32,a_num,seg_num,origin}]
        self._model_cache = {}
        self._draft_dirty = False
        self._busy = False
        self._layout_info = None   # 最近一次 bootloader 会话的分区信息
        self._layout_entries = []  # 最近一次会话读回的开关角表目录

        # 占用数据以设备回报为准，不写死容量。
        layout = ttk.Frame(self)
        layout.pack(fill="x", pady=(0, 6))
        ttk.Label(layout, text="Flash 占用（连接读取后实测）",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        # 磁盘碎片式横向占用条：色块按地址顺序排布，图例在下方。
        self.layout_canvas = Canvas(layout, height=34, highlightthickness=0,
                                    background="#0f172a")
        self.layout_canvas.pack(fill="x", pady=(2, 0))
        self.layout_legend = tk.Frame(layout)
        self.layout_legend.pack(fill="x", pady=(4, 0))
        self.layout_summary = tk.StringVar(
            value="连接设备后此处按地址显示 bootloader、APP、调制策略与开关角表的实测占比")
        ttk.Label(layout, textvariable=self.layout_summary,
                  foreground="#475569").pack(anchor="w", pady=(4, 0))

        top = ttk.Frame(self)
        top.pack(fill="x", pady=(0, 6))
        ttk.Label(top, text="固件更新（ELF / BIN / HEX）",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        row = ttk.Frame(top)
        row.pack(fill="x", pady=(4, 0))
        self.fw_path = tk.StringVar()
        ttk.Entry(row, textvariable=self.fw_path).pack(side="left", fill="x", expand=True, padx=(0, 4))
        ttk.Button(row, text="浏览...", command=self._browse_firmware).pack(side="left", padx=(0, 4))
        ttk.Button(row, text="解析占用", command=self._inspect_firmware).pack(side="left", padx=(0, 4))
        ttk.Button(row, text="更新固件", command=self._start_firmware_update).pack(side="left")
        self.fw_info = tk.StringVar(value="选择 ELF / BIN / HEX 文件以查看程序占用字节")
        ttk.Label(top, textvariable=self.fw_info, foreground="#475569").pack(anchor="w", pady=(4, 0))

        ttk.Separator(self, orient="horizontal").pack(fill="x", pady=8)

        mid = ttk.Frame(self)
        mid.pack(fill="x", pady=(0, 6))
        ttk.Label(mid, text="开关角表目录（设备 Flash → 增删 → 一键烧录）",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        btns = ttk.Frame(mid)
        btns.pack(fill="x", pady=(4, 0))
        ttk.Button(btns, text="读取 Flash 目录", command=self._start_read_catalog).pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="添加本地表...", command=self._open_add_dialog).pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="删除所选", command=self._delete_selected).pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="一键烧录", command=self._start_flash).pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="全选", command=lambda: self._select_all(True)).pack(side="left", padx=(0, 4))
        ttk.Button(btns, text="取消全选", command=lambda: self._select_all(False)).pack(side="left")
        self.table_summary = tk.StringVar(value="尚未读取设备 Flash 目录")
        ttk.Label(mid, textvariable=self.table_summary, foreground="#475569").pack(anchor="w", pady=(4, 0))

        # 表格与纵向滚动条放在独立容器里，避免 expand 的表格把底部进度条挤到侧边；
        # 给定最小高度，避免外层标签页高度不足时表格被压成空白。
        # Treeview 与滚动条的 master 必须直接是 table_frame，不能用 pack(in_=...)
        # 跨父容器打包，否则 Tk 窗口层级与几何管理不一致，表头和行会完全不绘制。
        table_frame = ttk.Frame(self, height=240)
        table_frame.pack(fill="both", expand=True)
        table_frame.pack_propagate(False)
        cols = ("name", "dims", "payload", "write", "crc", "addr")
        self.tree = ttk.Treeview(table_frame, columns=cols, show="headings",
                                 selectmode="extended", height=11)
        for col, text, width in (
                ("name", "表名", 170), ("dims", "a_num/seg_num", 105),
                ("payload", "拟合数据(B)", 92), ("write", "写入块(B)", 88),
                ("crc", "CRC32", 105), ("addr", "Flash 地址", 105)):
            self.tree.heading(col, text=text)
            self.tree.column(col, width=width, anchor="center" if col != "name" else "w",
                             stretch=False)
        scroll = ttk.Scrollbar(table_frame, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")

        bottom = ttk.Frame(self)
        bottom.pack(fill="x", pady=(6, 0))
        self.progress = ttk.Progressbar(bottom, mode="determinate", maximum=100)
        self.progress.pack(fill="x", pady=(0, 4))
        self.status_var = tk.StringVar(value="就绪")
        ttk.Label(bottom, textvariable=self.status_var, foreground="#475569").pack(anchor="w")

        self._update_rows()

    # ---------- Flash 占用（磁盘碎片式横向条） ----------
    # 分区自低向高：bootloader、APP、调制策略、开关角表、末端系统页；
    # 剩余空间为各分区之间的空隙。一切以设备回报地址与实测大小计算。
    def _flash_segments(self, segs, flash_base, flash_end):
        """把四分区与剩余空间汇总为占用条分段（地址序，含空隙）。"""
        total = flash_end - flash_base
        rows = []
        prev_end = flash_base
        for label, color, start, size in segs:
            if start > prev_end:
                rows.append(("剩余空间", FLASH_SEG_COLORS[4], prev_end,
                             start - prev_end))
            rows.append((label, color, start, size))
            prev_end = start + size
        if prev_end < flash_end:
            rows.append(("剩余空间", FLASH_SEG_COLORS[4], prev_end,
                         flash_end - prev_end))
        return rows, total

    def _flash_table_segments(self, tables, table_low, table_limit,
                              flash_base, flash_end):
        """把开关角表逐张拆成独立分段（按地址序，空隙记为剩余空间）。

        分段宽度取固件实测写入块字节数，与地址标注和图例尺寸一致。
        """
        items = sorted(((str(name), int(addr), int(size))
                        for (name, addr, size) in tables), key=lambda t: t[1])
        segs = []
        cursor = max(flash_base, table_low)
        for idx, (name, addr, size) in enumerate(items):
            color = FLASH_TABLE_COLORS[idx % len(FLASH_TABLE_COLORS)]
            if addr > cursor:
                segs.append(("剩余空间", FLASH_SEG_COLORS[4], cursor,
                             addr - cursor))
            segs.append((f"表 {name}", color, addr, size))
            cursor = max(cursor, addr + size)
        if cursor < table_limit:
            segs.append(("剩余空间", FLASH_SEG_COLORS[4], cursor,
                         table_limit - cursor))
        return segs

    def _draw_flash_bar(self, rows, total):
        """按地址顺序绘制横向占用条；每块标注起止地址，图例含名称/大小/占比。"""
        canvas = self.layout_canvas
        canvas.delete("all")
        for child in self.layout_legend.winfo_children():
            child.destroy()
        width = max(int(canvas.winfo_width()), 720)
        if width <= 1:
            width = 720
        bar_h = 30
        addr_h = 26
        canvas.configure(height=bar_h + addr_h + 4)
        cursor = 0
        narrow_index = 0
        for label, color, start, size in rows:
            if size <= 0:
                continue
            x0 = int(cursor * width / total) if total else 0
            x1 = int((cursor + size) * width / total) if total else 0
            if x1 <= x0:
                x1 = x0 + 1
            canvas.create_rectangle(x0, 2, x1, 2 + bar_h, fill=color, outline="")
            # 块内标注起止地址；过窄的块在色块下方按奇偶两行错位，避免重叠。
            text = f"{start:08X}-{start + size:08X}"
            mid = (x0 + x1) // 2
            if x1 - x0 >= 78:
                canvas.create_text(mid, 2 + bar_h // 2, text=text,
                                   fill="#0f172a", font=("Consolas", 7))
            else:
                row_y = 2 + bar_h + 5 + (narrow_index % 2) * 11
                canvas.create_text(mid, row_y, text=text,
                                   fill="#94a3b8", font=("Consolas", 6))
                narrow_index += 1
            cursor += size
        for label, color, start, size in rows:
            cell = tk.Frame(self.layout_legend)
            cell.pack(side="left", padx=(0, 8))
            tk.Frame(cell, width=12, height=12, background=color).pack(
                side="left", padx=(0, 4))
            pct = (size * 100.0 / total) if total else 0.0
            tk.Label(cell, text=f"{label} {size / 1024:.1f}K {pct:.1f}%").pack(
                side="left")

    def refresh_layout(self, snapshot=None):
        if snapshot:
            self._layout_info = snapshot.get("info")
            self._layout_entries = snapshot.get("entries") or []
        info = self._layout_info
        if not info:
            return
        try:
            page = int(info["page_size"])
            app_base = int(info["app_base"])
            app_limit = int(info["app_limit"])
            flash_size = int(info["flash_size"])
            data_end = app_base + app_limit
            # 表区为 [table_start, data_end)；策略区在固件页对齐末端与表区之间。
            table_start = min(int(info["table_start"]), data_end)
            program_end = int(info["program_end"])
            entries = sorted(
                (e for e in self._layout_entries if e.get("size")),
                key=lambda e: int(e["addr"]))
            fw_size = int(info["meta_size"])
            # 开关角表占据空间按固件实测写入块合计，与占用条分段同源。
            table_bytes = sum(int(e["size"]) for e in entries)
            # 系统页固定为数据区末端以上 4 页（cfg/cat/meta/session 各一页）。
            sys_bytes = 4 * page
            flash_end = data_end + sys_bytes
            flash_base = flash_end - flash_size
            strategy_span = max(0, table_start - program_end)
            strategy_bytes = min(int(info.get("strategy_size") or 0),
                                 strategy_span)
            # 开关角表逐张单独成段；空隙由 _flash_segments 记为剩余空间。
            table_tuples = [(e.get("name", ""), int(e["addr"]), int(e["size"]))
                            for e in entries]
            table_segs = self._flash_table_segments(table_tuples, table_start,
                                                    data_end, flash_base,
                                                    flash_end)
            segs = (
                [("bootloader", FLASH_SEG_COLORS[0], flash_base,
                  app_base - flash_base),
                 ("APP", FLASH_SEG_COLORS[1], app_base, fw_size)]
            )
            if strategy_bytes > 0:
                segs.append(("调制策略与参数", FLASH_SEG_COLORS[2],
                             program_end, strategy_bytes))
            segs += table_segs
            segs.append(("系统页", FLASH_SEG_COLORS[5], data_end, sys_bytes))
            rows, total = self._flash_segments(segs, flash_base, flash_end)
            self._draw_flash_bar(rows, total)
            free = sum(s for (label, _c, _s, s) in rows if label == "剩余空间")
            self.layout_summary.set(
                f"实测 {total / 1024:.0f} KB：bootloader "
                f"{(app_base - flash_base) / 1024:.1f}K，APP {fw_size / 1024:.1f}K，"
                f"调制策略 {strategy_bytes / 1024:.1f}K，"
                f"开关角表 {table_bytes / 1024:.1f}K（{len(entries)} 张），"
                f"系统页 {sys_bytes / 1024:.1f}K，剩余 {free / 1024:.1f}K")
        except Exception as exc:
            self.layout_summary.set(f"占用解析失败：{exc}")

    def _merge_runtime_tables(self, tables):
        """把固件实测的表地址与字节数补入待烧录清单的显示字段。"""
        draft = getattr(self, "draft", None)
        if not tables or not draft:
            return
        by_name = {str(row.get("name", "")): row for row in draft}
        changed = False
        for name, addr, size in tables:
            row = by_name.get(str(name))
            if row is None:
                continue
            if not row.get("addr"):
                row["addr"] = int(addr)
                changed = True
            # 固件实测的表区字节数即烧录写入块大小，供清单「写入块」列回显。
            if row.get("fw_size") is None:
                row["fw_size"] = int(size)
                changed = True
            if row.get("size") is None:
                row["size"] = int(size)
                changed = True
        if changed:
            self._update_rows()

    # ---------- 运行时实测占用 ----------
    # 数据来自固件 FLASH,LAYOUT 单应答（含每张表项），与 bootloader 会话的
    # refresh_layout 相互独立。
    def refresh_runtime_layout(self, layout, tables):
        try:
            self._merge_runtime_tables(tables)
            flash_base = 0x08000000
            app_base = APP_BASE
            fw = int(layout["fw"])
            # 固件上报：table_low 为固件页对齐末端（策略区起点），
            # table_limit 为表区起点；两者相等表示未放置策略。
            program_end = int(layout["table_low"])
            table_start = int(layout["table_limit"])
            # 固件上报分区末端地址；完整 Flash 空间 = 末端 - 基址。
            flash_end = int(layout["flash_end"])
            total = max(0, flash_end - flash_base)
            # 系统页固定为数据区末端以上 4 页（cfg/cat/meta/session 各一页）。
            sys_bytes = 4 * PAGE_SIZE
            data_end = flash_end - sys_bytes
            strategy_span = max(0, table_start - program_end)
            strategy_bytes = min(int(layout.get("strategy") or 0),
                                 strategy_span)
            # 开关角表逐张单独成段；空隙由 _flash_segments 记为剩余空间。
            table_segs = self._flash_table_segments(tables, table_start,
                                                    data_end, flash_base,
                                                    flash_end)
            segs = (
                [("bootloader", FLASH_SEG_COLORS[0], flash_base,
                  app_base - flash_base),
                 ("APP", FLASH_SEG_COLORS[1], app_base, fw)]
            )
            if strategy_bytes > 0:
                segs.append(("调制策略与参数", FLASH_SEG_COLORS[2],
                             program_end, strategy_bytes))
            segs += table_segs
            segs.append(("系统页", FLASH_SEG_COLORS[5], data_end, sys_bytes))
            rows, _total = self._flash_segments(segs, flash_base, flash_end)
            self._draw_flash_bar(rows, total)
            # 开关角表占据空间按固件实测写入块合计，与占用条分段同源。
            table_data = sum(int(size) for (_name, _addr, size) in tables)
            free = sum(s for (label, _c, _s, s) in rows if label == "剩余空间")
            self.layout_summary.set(
                f"实测 {total / 1024:.0f} KB：bootloader "
                f"{(app_base - flash_base) / 1024:.1f}K，APP {fw / 1024:.1f}K，"
                f"调制策略 {strategy_bytes / 1024:.1f}K，"
                f"开关角表 {table_data / 1024:.1f}K（{len(tables)} 张），"
                f"系统页 {sys_bytes / 1024:.1f}K，剩余 {free / 1024:.1f}K")
        except Exception as exc:
            self.layout_summary.set(f"实测占用解析失败：{exc}")

    # ---------- 公共状态 ----------
    def _set_status(self, text):
        self.status_var.set(text)
        try:
            self.app.log(f"[FLASH] {text}")
        except Exception:
            pass

    def _progress(self, done, total, label=None):
        """显示整批烧录进度（done/total 为累计字节，label 为当前阶段/表名）。"""
        try:
            total = int(total or 0)
            done = int(done or 0)
            pct = min(100, max(0, int(done * 100 / total))) if total else 0
            text = (f"{label or '烧录中'}：{done}/{total} B（{pct}%）" if total
                    else (label or "烧录中"))

            def _apply():
                self.progress.configure(value=pct)
                self.status_var.set(text)

            self.app._ui_on_main(_apply)
        except Exception:
            # 界面刷新失败不得中断正在进行的串口烧录。
            pass

    def _csv_banks(self):
        """扫描 switchangle 目录中的本地 CSV 表源（添加本地表的来源）。"""
        try:
            return {b["name"]: b["path"] for b in generator.list_csv_banks()}
        except Exception as exc:
            self._set_status(f"读取 switchangle 目录失败：{exc}")
            return {}

    def _csv_spec(self, name):
        """按开关角表格式从本地 CSV 拟合生成可烧录数据块。"""
        key = ("csv", name)
        if key in self._model_cache:
            return self._model_cache[key]
        path = self._csv_banks().get(name)
        if path is None:
            return None
        spec = generator.build_table_blob(path)
        self._model_cache[key] = spec
        return spec

    def _fitted_payload_size(self, row):
        """多项式拟合后数据在 Flash 中占据的字节数（不含表头与页对齐填充）。

        取本地 CSV 拟合数据块去掉表头后的尺寸；本地没有 CSV 时返回 None。
        """
        spec = self._csv_spec(row.get("name"))
        if spec is None:
            return None
        return max(0, int(spec.get("data_size", 0)) - SWA_TBL_HEADER_SIZE)

    def _write_block_size(self, row):
        """烧录时实际写入 Flash 的数据块字节数（表头+紧凑载荷）。"""
        spec = self._csv_spec(row.get("name"))
        if spec is not None and spec.get("size"):
            return int(spec["size"])
        size = row.get("fw_size")
        return int(size) if size else None

    # ---------- 列表展示 ----------
    def _update_rows(self):
        self.tree.delete(*self.tree.get_children())
        total_payload = 0
        total_write = 0
        for idx, row in enumerate(self.draft):
            dims = (f"{row.get('a_num', '—')}/{row.get('seg_num', '—')}"
                    if row.get("a_num") is not None else "—")
            payload = self._fitted_payload_size(row)
            write = self._write_block_size(row)
            total_payload += int(payload or 0)
            total_write += int(write or 0)
            crc = row.get("crc32")
            self.tree.insert("", "end", iid=str(idx), values=(
                row["name"], dims,
                payload if payload is not None else "—",
                write if write is not None else "—",
                f"0x{crc:08X}" if crc is not None else "—",
                f"0x{row['addr']:08X}" if row.get("addr") else "—",
            ))
        self.table_summary.set(
            f"共 {len(self.draft)} 张开关角表，拟合数据合计 {total_payload} B，"
            f"写入块合计 {total_write} B（烧录前请确认输出已关断）")

    def set_flash_names(self, names):
        """应用层上报的 Flash 动态表名（顺序即固件动态 ID 顺序）。

        只更新尚未编辑的草案；已做增删的草案保留用户操作。
        """
        self.flash_names = [str(n).strip() for n in names or [] if str(n).strip()]
        set_flash_table_catalog(self.flash_names)
        if self._draft_dirty:
            return
        # 已有完整目录信息时只做名称同步；否则用设备表名建立草案，
        # 维度/大小/CRC 等待烧录清单或目录读取时补齐。
        existing = {row["name"]: row for row in self.draft}
        new_draft = []
        for name in self.flash_names:
            if name in existing:
                new_draft.append(existing[name])
            else:
                new_draft.append({"name": name, "exists": True, "origin": "flash"})
        self.draft = new_draft
        self._refresh_local_diff()
        self._update_rows()

    def set_catalog_entries(self, entries):
        """复用「调制策略选择」读回的固件目录生成待烧录清单。

        entries 为 (bank_id, name[, a_num, seg_num[, addr]])：
        - 动态表：来自 STRATEGY,DYNAMIC，按名称列入；
        - CP/EP 等计算型策略不占用 Flash 表，维度全 0，不列入烧录清单。
        addr 为固件上报的数据块地址，0 表示该目录未携带地址。
        不修改 self.flash_names，避免破坏策略选择的动态 bank ID 映射。
        """
        dynamic_names = set(self.flash_names or [])
        rows = []
        for entry in entries or []:
            if len(entry) < 2:
                continue
            name = str(entry[1]).strip()
            base_name = name[:-len(CSV_FLASH_TAG)] if CSV_FLASH_TAG and name.endswith(CSV_FLASH_TAG) else name
            if base_name not in dynamic_names:
                continue
            row = {"name": base_name, "exists": True, "origin": "flash"}
            if len(entry) >= 4:
                row.update({"a_num": int(entry[2]), "seg_num": int(entry[3])})
            if len(entry) >= 5 and int(entry[4]) > 0:
                row["addr"] = int(entry[4])
            rows.append(row)
        rows.sort(key=lambda r: generator.bank_sort_key(r["name"]))
        self.draft = rows
        self._draft_dirty = False
        self._refresh_local_diff()
        self._update_rows()

    def _refresh_local_diff(self):
        for row in self.draft:
            if row.get("crc32") is not None:
                # 已有动态表带 Flash CRC 时，与 switchangle 同名 CSV 对比。
                spec = self._csv_spec(row["name"])
            else:
                spec = None
            row["local_differs"] = bool(
                spec is not None and row.get("crc32") is not None and
                (spec["crc32"] != row.get("crc32") or spec["size"] != row.get("size")))

    def _apply_catalog_entries(self, entries):
        self.draft = []
        for e in entries:
            self.draft.append({
                "name": e["name"], "addr": e["addr"], "size": e["size"],
                "crc32": e["crc32"], "a_num": e["a_num"], "seg_num": e["seg_num"],
                "exists": True, "origin": "flash",
            })
        self._refresh_local_diff()
        self.draft.sort(key=lambda r: generator.bank_sort_key(r["name"]))
        self.flash_names = [row["name"] for row in self.draft]
        set_flash_table_catalog(self.flash_names)
        self._draft_dirty = False
        self._update_rows()

    def _select_all(self, selected):
        children = self.tree.get_children()
        if selected:
            self.tree.selection_set(children)
        else:
            self.tree.selection_remove(children)

    # ---------- 固件更新 ----------
    def _browse_firmware(self):
        path = filedialog.askopenfilename(
            parent=self, title="选择固件镜像",
            filetypes=[("固件镜像", "*.elf *.bin *.hex"), ("全部文件", "*.*")])
        if path:
            self.fw_path.set(path)
            self._inspect_firmware()

    def _inspect_firmware(self):
        path = self.fw_path.get().strip()
        if not path or not os.path.isfile(path):
            self.fw_info.set("文件不存在")
            return
        try:
            image, base, size = load_firmware_image(path)
            crc = zlib.crc32(image) & 0xFFFFFFFF
            self.fw_info.set(
                f"基地址 0x{base:08X}  程序占用 {size} B  CRC32=0x{crc:08X}")
        except Exception as exc:
            self.fw_info.set(f"解析失败：{exc}")

    def _start_firmware_update(self):
        path = self.fw_path.get().strip()
        if not path or not os.path.isfile(path):
            self._set_status("请先选择有效的 ELF / BIN / HEX 文件")
            return
        try:
            load_firmware_image(path)
        except Exception as exc:
            self._set_status(f"固件解析失败：{exc}")
            return
        self.progress.configure(value=0)
        self._set_status("准备更新固件...")
        self.app._run_bootloader_session(
            self._firmware_worker, path,
            on_done=lambda r, snap=None: self._after_bootloader(
                None, "固件更新完成", snap),
            on_error=lambda exc: (self._set_status(f"固件更新失败：{exc}"),
                                  self.progress.configure(value=0)))

    def _firmware_worker(self, manager, path):
        self.app._ui_on_main(lambda: self._set_status(f"开始更新固件：{os.path.basename(path)}"))
        result = manager.update_firmware(path, progress_cb=self._progress)
        self.app._ui_on_main(lambda: self._set_status(
            f"固件写入完成：{result['size']} B，CRC32=0x{result['crc32']:08X}"))
        return result

    # ---------- 开关角表目录编辑 ----------
    def _start_read_catalog(self):
        app = self.app
        ser = getattr(app, "ser", None)
        online = (ser is not None and getattr(ser, "is_open", False)
                  and getattr(app, "_protocol_confirmed", False)
                  and not getattr(app, "_bootloader_detected", False))
        if online and hasattr(app, "_refresh_strategy_catalog"):
            # 直接复用「调制策略选择」的目录读取：STRATEGY,DYNAMIC +
            # STRATEGY,CATALOG 一次读回，同时回填策略下拉框与本页待烧录清单。
            # 只读、不重启 MCU，避免蓝牙 SPP 因复位断连。
            self._busy = True

            def _worker():
                try:
                    ok = app._refresh_strategy_catalog()
                    app._ui_on_main(lambda: self._set_status(
                        f"已读取 Flash 目录：{len(self.draft)} 张表" if ok
                        else "读取 Flash 目录失败"))
                except Exception as exc:
                    app._ui_on_main(lambda e=exc: self._set_status(
                        f"读取 Flash 目录失败：{e}"))
                finally:
                    app._ui_on_main(lambda: setattr(self, "_busy", False))

            threading.Thread(target=_worker, daemon=True,
                             name="swa-catalog-refresh").start()
            return
        self._run_table_session(self._read_catalog_worker, on_done=self._on_catalog_read)

    def _read_catalog_worker(self, manager):
        return manager.catalog_entries()

    def _on_catalog_read(self, entries, snapshot=None):
        if entries is not None:
            self._apply_catalog_entries(entries)
            self._set_status(f"已读取 Flash 目录：{len(entries)} 张表")
        else:
            self._set_status("读取 Flash 目录失败")
        self.progress.configure(value=0)
        self.refresh_layout(snapshot)

    def _open_add_dialog(self):
        csv_banks = self._csv_banks()
        if not csv_banks:
            messagebox.showinfo("添加开关角表", "switchangle 目录中未找到可用的 CSV 表文件",
                                   parent=self)
            return
        existing = {row["name"] for row in self.draft}
        names = sorted(csv_banks, key=generator.bank_sort_key)
        dlg = tk.Toplevel(self)
        dlg.title("添加本地开关角表（来自 switchangle/*.csv）")
        dlg.transient(self)
        dlg.grab_set()
        dlg.minsize(460, 380)
        dlg.geometry("480x420")
        dlg.columnconfigure(0, weight=1)
        dlg.rowconfigure(2, weight=1)
        ttk.Label(dlg, text="选择要加入待烧录清单的 CSV 表：",
                  padding=(8, 6, 8, 2)).grid(row=0, column=0, sticky="w")
        search_var = tk.StringVar()
        search = ttk.Entry(dlg, textvariable=search_var)
        search.grid(row=1, column=0, sticky="ew", padx=8, pady=(0, 4))
        search.focus_set()
        frame = ttk.Frame(dlg, padding=(8, 0))
        frame.grid(row=2, column=0, sticky="nsew")
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)
        listbox = tk.Listbox(frame, selectmode="extended", exportselection=False)
        listbox.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(frame, orient="vertical", command=listbox.yview)
        sb.grid(row=0, column=1, sticky="ns")
        listbox.configure(yscrollcommand=sb.set)
        shown = []

        def _fill(*_):
            keyword = search_var.get().strip().lower()
            listbox.delete(0, "end")
            shown.clear()
            for name in names:
                if keyword and keyword not in name.lower():
                    continue
                tag = "  覆盖" if name in existing else ""
                listbox.insert("end", f"{name}{tag}")
                shown.append(name)

        search_var.trace_add("write", _fill)
        _fill()
        buttons = ttk.Frame(dlg, padding=8)
        buttons.grid(row=3, column=0, sticky="ew")

        def confirm():
            picked = [shown[i] for i in listbox.curselection()]
            dlg.destroy()
            if not picked:
                return
            self._busy = True
            self._set_status(f"正在从 switchangle 解析 {len(picked)} 张 CSV 表 ...")

            def _worker():
                added, failed = [], []
                for name in picked:
                    try:
                        spec = self._csv_spec(name)
                        if spec is None:
                            raise RuntimeError("找不到对应 CSV")
                        added.append((name, spec))
                    except Exception as exc:
                        failed.append(f"{name}: {exc}")

                def _apply():
                    by_name = {row["name"]: row for row in self.draft}
                    for name, spec in added:
                        row = {
                            "name": name, "size": spec["size"], "crc32": spec["crc32"],
                            "a_num": spec["a_num"], "seg_num": spec["seg_num"],
                            "exists": name in existing, "origin": "csv",
                            "csv_path": csv_banks[name],
                        }
                        if name in by_name:
                            by_name[name].update(row)
                        else:
                            self.draft.append(row)
                            by_name[name] = row
                    self.draft.sort(key=lambda r: generator.bank_sort_key(r["name"]))
                    self._draft_dirty = True
                    self._update_rows()
                    msg = f"已添加 {len(added)} 张本地 CSV 表，点击“一键烧录”写入 Flash"
                    if failed:
                        msg += f"；{len(failed)} 张解析失败：{'; '.join(failed[:3])}"
                    self._set_status(msg)
                    self._busy = False

                self.app._ui_on_main(_apply)

            threading.Thread(target=_worker, daemon=True,
                             name="csv-table-build").start()

        listbox.bind("<Double-Button-1>", lambda _e: confirm())
        ttk.Button(buttons, text="确定", command=confirm).pack(side="right", padx=(4, 0))
        ttk.Button(buttons, text="取消", command=dlg.destroy).pack(side="right")

    def _delete_selected(self):
        selection = self.tree.selection()
        if not selection:
            self._set_status("请先选择要从目录中删除的开关角表")
            return
        indexes = sorted((int(iid) for iid in selection), reverse=True)
        removed = []
        for idx in indexes:
            if 0 <= idx < len(self.draft):
                removed.append(self.draft.pop(idx)["name"])
        self._draft_dirty = True
        self._update_rows()
        self._set_status(f"已从待烧录清单移除 {len(removed)} 张表：{', '.join(removed)}")

    def _build_desired_specs(self):
        specs = []
        for row in self.draft:
            name = row["name"]
            # Flash 已有动态表且本地无差异：保留原表，不重写同一内容。
            if row.get("origin") == "flash" and not row.get("local_differs"):
                specs.append({"name": name})
                continue
            # 全部表按 switchangle/*.csv 拟合生成。
            spec = self._csv_spec(name)
            if spec is None:
                if row.get("exists"):
                    specs.append({"name": name})
                else:
                    raise RuntimeError(f"switchangle 目录中找不到表 {name} 的数据")
                continue
            specs.append(spec)
        return specs

    def _start_flash(self):
        try:
            specs = self._build_desired_specs()
        except Exception as exc:
            self._set_status(f"烧录准备失败：{exc}")
            return
        self.progress.configure(value=0)
        self._set_status("准备烧录开关角表...")
        self._run_table_session(self._flash_worker, specs, on_done=self._on_flash_done)

    def _flash_worker(self, manager, specs):
        self.app._ui_on_main(lambda: self._set_status(
            f"开始同步开关角表：目标 {len(specs)} 张 ..."))
        if not specs:
            manager.erase_all_tables()
            self._progress(1, 1, "已清空动态表目录")
            return {"entries": [], "written": [], "deleted": [], "erased": True}
        plan = manager.sync_tables(specs, progress_cb=self._progress)
        return plan

    def _on_flash_done(self, plan, snapshot=None):
        if plan is None:
            self._set_status("开关角表烧录失败")
            self.progress.configure(value=0)
            return
        self._apply_catalog_entries(plan.get("entries", []))
        msg = (f"烧录完成：目录 {len(plan.get('entries', []))} 张，"
               f"写入 {len(plan.get('written', []))} 张")
        if plan.get("deleted"):
            msg += f"，删除 {len(plan['deleted'])} 张"
        self._set_status(msg)
        self.progress.configure(value=0)
        self.refresh_layout(snapshot)
        # 重连握手会读回目录并刷新策略下拉框；此刻设备仍在启动，不并发发送查询。

    def _run_table_session(self, worker, *args, on_done=None):
        if self._busy:
            self._set_status("已有 bootloader 任务正在执行")
            return
        self._busy = True
        def wrapped(manager, *wargs):
            try:
                return worker(manager, *wargs)
            finally:
                pass
        def done(result, snapshot=None):
            self._busy = False
            if on_done is not None:
                on_done(result, snapshot)
        try:
            handle = self.app._run_bootloader_session(
                wrapped, *args, on_done=done,
                on_error=lambda exc: (setattr(self, "_busy", False),
                                      self._set_status(f"操作失败：{exc}")))
            if handle is None:
                self._busy = False
                self._set_status("已有 bootloader 任务正在执行")
        except Exception as exc:
            self._busy = False
            self._set_status(f"启动 bootloader 会话失败：{exc}")

    def _after_bootloader(self, result, message, snapshot=None):
        self.progress.configure(value=0)
        self.refresh_layout(snapshot)
        # CMD_JUMP 后 App 尚在启动，此时抢发查询会失败；自动重连握手时
        # 会调用 _refresh_strategy_catalog() 从固件读回新表并刷新策略选择。
        self._set_status(message + "，等待重新连接后从固件读取开关角表")

    def _query_flash_names(self, silent=False):
        """复用调制策略选择目录读取，从固件重新同步动态表与待烧录清单。"""
        try:
            ok = self.app._refresh_strategy_catalog()
            if not silent:
                self._set_status(
                    f"设备动态表：{len(self.flash_names)} 张" if ok
                    else "读取设备表目录失败")
            return bool(ok)
        except Exception as exc:
            if not silent:
                self._set_status(f"读取设备表目录失败：{exc}")
            return False


if __name__ == "__main__":
    sys.exit(main())
