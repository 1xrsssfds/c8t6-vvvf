#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TCP bridge that lets a second host (the Android app) share the MCU link.

Only the PC process owns the COM port. The bridge exposes the SAME ASCII
protocol over TCP so a phone on the LAN can issue commands and receive every
firmware line. Nothing received from a client is fed back into the serial RX
parser as a reply - clients only submit commands; all replies come from the
MCU and are broadcast to every client by ``broadcast()``.

Lines originated by the PC are mirrored to clients with an ``@PC,`` prefix so
the phone can show what the operator typed without mistaking it for a firmware
reply. VOFA forwarding stays in the main application; this bridge does not
duplicate it.

Dialect note: client frames are forwarded **verbatim**, never compacted. The
firmware answers a full-name frame with full-name acknowledgements and a
compact frame with the one-byte dialect, so the PC (compact) and the phone
(verbose) can share the port without either side losing its replies.
"""

from __future__ import annotations

import base64
import queue
import socket
import struct
import threading
import time


# VESC 二进制协议（单向 TCP 端点），原生 VESC Tool 在同一链路上请求数值并发送控制命令。
# 此端点仅从 PC 上位机已解析的遥测中本地应答读取与握手命令，
# 丢弃所有会改变电机状态的命令；不经此路径向串口写入任何内容，
# 硬件仍只由原 PC 上位机控制。
_VESC_START_SHORT = 0x02
_VESC_START_LONG = 0x03
_VESC_END = 0x03
_VESC_COMM_FW_VERSION = 0
_VESC_COMM_GET_VALUES = 4
_VESC_COMM_GET_VALUES_SETUP = 45
_VESC_COMM_GET_VALUES_SELECTIVE = 50
_VESC_FW_MAJOR = 6
_VESC_FW_MINOR = 5
_VESC_HW_NAME = "C8T6_VVVF"
_VESC_FW_NAME = "C8T6_VVVF 6.05"
_VESC_FUNDAMENTAL_MAX_HZ = 20000.0

# 与 MCU 真实 96 位 UID 不同。VESC Tool 6.06 的 reconnectLastCan
# 会把已知 UUID 映射到已保存的 CAN 设备并劫持连接；
# 固定合成 UUID 使其保持在此 TCP 链路。
_VESC_TCP_UUID = bytes((0x56, 0x45, 0x53, 0x43, 0x54, 0x43,
                        0x50, 0x00, 0x00, 0x00, 0x00, 0x01))


def _vesc_crc16(data: bytes) -> int:
    """CRC-16/XMODEM, poly 0x1021, init 0 (same as the firmware)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _vesc_frame(payload: bytes) -> bytes:
    crc = _vesc_crc16(payload)
    if len(payload) <= 255:
        return (bytes((_VESC_START_SHORT, len(payload))) + payload
                + bytes((crc >> 8, crc & 0xFF, _VESC_END)))
    return (bytes((_VESC_START_LONG, len(payload) >> 8, len(payload) & 0xFF))
            + payload + bytes((crc >> 8, crc & 0xFF, _VESC_END)))


class _VescRx:
    """Byte-wise VESC frame decoder: tolerates split/coalesced TCP segments."""

    MAX_LENGTH = 4096

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = 0  # 0=起始 1=短长度 2=长长度高字节 3=长长度低字节 # 4=载荷 5=CRC高字节 6=CRC低字节 7=结束
                        # 4=payload 5=crc-hi 6=crc-lo 7=stop
        self.length = 0
        self.length_hi = 0
        self.buf = bytearray()
        self.crc = 0

    def feed(self, data: bytes) -> list[bytes]:
        out: list[bytes] = []
        for byte in data:
            if self.state == 0:
                if byte == _VESC_START_SHORT:
                    self.length = 0
                    self.state = 1
                elif byte == _VESC_START_LONG:
                    self.state = 2
            elif self.state == 1:
                self.length = byte
                self.buf = bytearray()
                self.state = 4 if byte else 5
            elif self.state == 2:
                self.length_hi = byte
                self.state = 3
            elif self.state == 3:
                self.length = (self.length_hi << 8) | byte
                if self.length > self.MAX_LENGTH:
                    self.reset()
                    continue
                self.buf = bytearray()
                self.state = 4 if self.length else 5
            elif self.state == 4:
                self.buf.append(byte)
                if len(self.buf) >= self.length:
                    self.state = 5
            elif self.state == 5:
                self.crc = byte << 8
                self.state = 6
            elif self.state == 6:
                self.crc |= byte
                self.state = 7
            elif self.state == 7:
                if byte == _VESC_END and _vesc_crc16(bytes(self.buf)) == self.crc:
                    out.append(bytes(self.buf))
                self.state = 0
        return out


class HostBridge:
    def __init__(self, app, port: int = 1348):
        self.app = app
        self.port = int(port)
        self._server: socket.socket | None = None
        self._clients: set[socket.socket] = set()
        # 每个客户端一条有界发送队列 + 独立写线程：broadcast() 在串口读线程里
        # 调用，绝不能因为某个手机端 TCP 接收慢而在 sendall() 上阻塞读线程，
        # 否则命令应答会整段延迟直至上位机误判断连。
        self._send_queues: dict[socket.socket, queue.Queue] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # 新客户端一接入就能拿到最近一次完整遥测（10 个字段），不必等下一条
        # 固件行。安卓侧的握手会重新查询参数，这份快照只是让界面立即有数。
        self._telemetry_snapshot: str | None = None
        self._last_telemetry_log = 0.0
        self._binary_log_count = 0
        # 客户端下发命令后的短时间内，把固件应答同时写进 PC 日志，
        # 这样在 PC 上位机上也能看到安卓查询到的参数。
        self._reply_window_until = 0.0
        # 安卓反复开关 VOFA 时不要在 PC 日志里刷屏。
        self._vofa_hint_after = 0.0

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive():
            return True
        try:
            server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind(("0.0.0.0", self.port))
            server.listen(4)
            server.settimeout(0.5)
        except OSError as exc:
            self.app.log(f"[WARN] 第二上位机桥接端口 {self.port} 启动失败：{exc}"
                         "（本机可能已有另一个上位机实例占用该端口）")
            return False
        self._server = server
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._accept_loop, daemon=True, name="host-bridge-accept")
        self._thread.start()
        addresses = self._lan_addresses()
        shown = "、".join(addresses) if addresses else "本机所有网卡"
        self.app.log(f"[INFO] 第二上位机桥接已启动：TCP 端口 {self.port}，可用地址 {shown}"
                     "（安卓选「连接 PC 桥接」，填电脑 IP 与端口 1348）")
        return True

    @staticmethod
    def _lan_addresses() -> list[str]:
        """Best-effort IPv4 list, default-route address first."""
        found: list[str] = []
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.connect(("8.8.8.8", 80))
            found.append(probe.getsockname()[0])
        except OSError:
            pass
        finally:
            probe.close()
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                ip = info[4][0]
                if not ip.startswith("127.") and ip not in found:
                    found.append(ip)
        except OSError:
            pass
        return found

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            clients = list(self._clients)
            self._clients.clear()
            self._send_queues.clear()
        for conn in clients:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.close()
            except OSError:
                pass
        server, self._server = self._server, None
        if server is not None:
            try:
                server.close()
            except OSError:
                pass

    def client_count(self) -> int:
        with self._lock:
            return len(self._clients)

    def broadcast(self, line: str, exclude: socket.socket | None = None) -> None:
        """Mirror one firmware line to every connected client.

        ``exclude`` drops the socket that originated the line, so a host never
        sees its own command echoed back as a peer command.
        """
        now = time.monotonic()
        is_telemetry = self.app._is_numeric_telemetry_line(line)
        if is_telemetry:
            # 保留最近一条完整的 10 字段行，
            # 不保留示波器在同一链路上发出的分片帧。
            self._telemetry_snapshot = line.rstrip("\r\n")
            if now < self._reply_window_until and now - self._last_telemetry_log >= 0.5:
                self._last_telemetry_log = now
                self.app.log(f"<< [第二上位机遥测] {line}")
        if (not line.startswith("@")
                and now < self._reply_window_until
                and not is_telemetry
                and not line.startswith("ERR,UNKNOWN_COMMAND")):
            self.app.log(f"<< [第二上位机] {line}")
            # 参数表一次读回是几十行、可能超过 1.5 s：只要还在连续回话就顺延
            # 窗口，读到 PARAM,END 后停顿即自动收口，不会永久记录遥测轮询。
            self._reply_window_until = now + 1.5
        with self._lock:
            targets = [(conn, self._send_queues.get(conn)) for conn in self._clients]
        if not targets:
            return
        payload = (line.rstrip("\r\n") + "\n").encode("ascii", errors="ignore")
        for target_conn, target_q in targets:
            if target_conn is exclude or target_q is None:
                continue
            try:
                target_q.put_nowait(payload)
            except queue.Full:
                # 客户端积压不反压串口：丢最旧一条，给最新应答/遥测腾位置。
                try:
                    target_q.get_nowait()
                    target_q.put_nowait(payload)
                except (queue.Empty, queue.Full):
                    pass

    def _client_writer_loop(self, conn: socket.socket, out_q: queue.Queue) -> None:
        """逐客户端异步写线程：唯一的 sendall 调用点，慢客户端只拖慢自己。"""
        try:
            while not self._stop.is_set():
                try:
                    payload = out_q.get(timeout=0.2)
                except queue.Empty:
                    continue
                if payload is None:
                    return
                try:
                    conn.sendall(payload)
                except OSError:
                    return
        finally:
            self._drop_client(conn)

    def _drop_client(self, conn: socket.socket) -> None:
        with self._lock:
            self._clients.discard(conn)
            self._send_queues.pop(conn, None)
        try:
            conn.close()
        except OSError:
            pass

    def broadcast_binary(self, packet: bytes) -> None:
        """Forward one binary waveform frame to every bridge client.

        The wire protocol interleaves ASCII replies with A5-5A framed binary
        packets. A TCP line can only carry text, so frames are base64 wrapped
        in ``@BIN,<payload>\\n``. The Android side decodes them back to raw
        bytes before feeding its stream decoder; PC-side consumers keep using
        the original frame from the serial reader.
        """
        if not packet:
            return
        # 调用方须传入原始帧字节（magic..CRC），不得传入解码后的元组
        if not isinstance(packet, (bytes, bytearray)):
            self.app.log(f"[WARN] 波形帧桥接转发类型错误：{type(packet).__name__}")
            return
        if len(packet) < 2 or packet[0] != 0xA5 or packet[1] != 0x5A:
            self.app.log("[WARN] 波形帧桥接转发拒绝：非 A5-5A 帧")
            return
        if self._binary_log_count < 3:
            self.app.log(f"[INFO] 波形帧开始经桥接转发（首帧 {len(packet)} B）")
            self._binary_log_count += 1
        encoded = base64.b64encode(bytes(packet)).decode("ascii")
        self.broadcast("@BIN," + encoded)

    def broadcast_pc_command(self, wire: str) -> None:
        self.broadcast("@PC," + wire.strip())

    def _accept_loop(self) -> None:
        server = self._server
        if server is None:
            return
        while not self._stop.is_set():
            try:
                conn, addr = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            # 不对连接设短超时：socket 超时同时作用于 sendall，参数表回读或
            # 波形帧突发时 0.5 s 发包超时会被误判为断线而踢掉客户端。
            # 读写线程退出由对端关闭/stop() 的 shutdown+close 唤醒；关闭
            # Nagle 避免遥测与 base64 波形小包被延迟确认拖慢。
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            out_q: queue.Queue = queue.Queue(maxsize=256)
            with self._lock:
                self._clients.add(conn)
                self._send_queues[conn] = out_q
            self.app.log(f"[INFO] 第二上位机已接入：{addr[0]}:{addr[1]}")
            snapshot = self._telemetry_snapshot
            if snapshot:
                try:
                    out_q.put_nowait((snapshot + "\n").encode("ascii", errors="ignore"))
                except queue.Full:
                    pass
            threading.Thread(
                target=self._client_writer_loop, args=(conn, out_q),
                daemon=True, name="host-bridge-writer").start()
            threading.Thread(
                target=self._client_loop, args=(conn, addr),
                daemon=True, name="host-bridge-client").start()

    def _client_loop(self, conn: socket.socket, addr) -> None:
        buffer = b""
        try:
            while not self._stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                buffer += data
                if len(buffer) > 8192 and b"\n" not in buffer:
                    # 非法客户端只发无换行数据时防止缓存无限增长。
                    buffer = b""
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    command = raw.decode("ascii", errors="ignore").strip().strip("\r")
                    if command:
                        self._submit(command, conn)
        finally:
            self._drop_client(conn)
            self.app.log(f"[INFO] 第二上位机已断开：{addr[0]}:{addr[1]}")

    def _submit(self, command: str, origin: socket.socket | None = None) -> None:
        """Write a client command to the MCU without consuming its reply.

        Replies are delivered to every client through the normal serial RX
        dispatch, so the phone and the PC see exactly the same response.
        """
        command = command.strip()
        if not command or "\n" in command or "\r" in command:
            return
        if len(command) > 240 or not command.isprintable():
            self.app.log(f"[WARN] 第二上位机命令格式无效：{command!r}")
            return
        wire = command
        serial_port = getattr(self.app, "ser", None)
        if serial_port is None or not getattr(serial_port, "is_open", False):
            self.broadcast("ERR,NO_SERIAL")
            return
        # 第二上位机属最低优先级：本机指令事务忙时直接拒绝，不排队、不等待。
        if not self.app._serial_transaction_lock.acquire(blocking=False):
            self.broadcast("ERR,BUSY")
            return
        try:
            # 与主上位机共用同一 VESC 终端帧写路径。不在运行期改写 write_timeout
            # （pyserial 的 setter 会 _reconfigure_port()->SetCommState，打断 SPP
            # 正在进行的接收），也不调用 flush()（while out_waiting 忙等，链路
            # 异常时连同事务锁一起卡死）。写超时沿用打开端口时固定的 0.35 s。
            self.app._write_terminal(wire)
            self.app._last_tx_command_time = time.monotonic()
        except Exception as exc:
            self.app.log(f"[WARN] 第二上位机命令写入失败：{exc}")
            self.broadcast("ERR,SERIAL_WRITE")
            return
        finally:
            self.app._serial_transaction_lock.release()
        self.app.log(f">> [第二上位机] {wire}")
        self._reply_window_until = time.monotonic() + 1.5
        self._note_client_vofa(wire)
        # 让其它客户端也看到这条命令，但不污染固件回复流；发命令的一方不用
        # 看自己的回放（它本地已经记录过 TX）。
        self.broadcast("@PEER," + wire, exclude=origin)

    def _note_client_vofa(self, wire: str) -> None:
        """Tell the operator how to watch a phone-initiated VOFA stream."""
        upper = wire.upper()
        if not upper.startswith("VOFA,"):
            return
        fields = upper.split(",")
        enabled = len(fields) > 1 and fields[1] not in ("0", "")
        now = time.monotonic()
        if now < self._vofa_hint_after:
            return
        self._vofa_hint_after = now + 10.0
        if enabled:
            interval = fields[2] if len(fields) > 2 else "?"
            self.app.log(f"[INFO] 第二上位机已开启 VOFA 遥测流（间隔 {interval} ms）。"
                         "若要在 VOFA+ 里同时观察，请在本机点「VOFA+ 启动」开启 UDP 1347 转发。")
        else:
            self.app.log("[INFO] 第二上位机已关闭 VOFA 遥测流")


class VescTcpBridge:
    """Read-only VESC endpoint for a stock VESC Tool over TCP.

    The PC host still owns COM and is the ONLY writer to the MCU. This bridge
    answers the handshake and telemetry requests locally from the values the
    PC host already parsed; every command that could change the motor is
    dropped with a rate-limited log. Nothing here ever calls serial.write().
    """

    ALL_VALUES_MASK = 0x3FFFFF  # bits 0..21（VESC 6.x MC_VALUES）

    def __init__(self, app, port: int = 1349):
        self.app = app
        self.port = int(port)
        self._server: socket.socket | None = None
        self._clients: set[socket.socket] = set()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # 控制命令被丢弃时的限频日志，避免 VESC Tool 50 ms 轮询刷屏。
        self._last_drop_log = 0.0
        self._drop_count = 0

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive():
            return True
        try:
            server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind(("127.0.0.1", self.port))
            server.listen(2)
            server.settimeout(0.5)
        except OSError as exc:
            self.app.log(f"[WARN] VESC TCP 端口 {self.port} 启动失败：{exc}")
            return False
        self._server = server
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._accept_loop, daemon=True, name="vesc-tcp-accept")
        self._thread.start()
        self.app.log(f"[INFO] VESC 只读桥已启动：TCP 127.0.0.1:{self.port}。"
                     "VESC Tool 选 Connection → TCP 连接；只读，控制命令不下发串口。")
        return True

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            clients = list(self._clients)
            self._clients.clear()
        for conn in clients:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.close()
            except OSError:
                pass
        server, self._server = self._server, None
        if server is not None:
            try:
                server.close()
            except OSError:
                pass

    def client_count(self) -> int:
        with self._lock:
            return len(self._clients)

    def _accept_loop(self) -> None:
        server = self._server
        if server is None:
            return
        while not self._stop.is_set():
            try:
                conn, addr = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                self._clients.add(conn)
            self.app.log(f"[INFO] VESC Tool 已接入：{addr[0]}:{addr[1]}（只读）")
            threading.Thread(
                target=self._client_loop, args=(conn, addr),
                daemon=True, name="vesc-tcp-client").start()

    def _client_loop(self, conn: socket.socket, addr) -> None:
        decoder = _VescRx()
        try:
            while not self._stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                for payload in decoder.feed(data):
                    try:
                        self._handle_payload(conn, payload)
                    except Exception as exc:
                        self.app.log(f"[WARN] VESC 帧处理失败：{exc}")
        finally:
            with self._lock:
                self._clients.discard(conn)
            try:
                conn.close()
            except OSError:
                pass
            self.app.log(f"[INFO] VESC Tool 已断开：{addr[0]}:{addr[1]}")

    @staticmethod
    def _send(conn: socket.socket, payload: bytes) -> None:
        conn.sendall(_vesc_frame(payload))

    def _handle_payload(self, conn: socket.socket, payload: bytes) -> None:
        if not payload:
            return
        command = payload[0]
        if command == _VESC_COMM_FW_VERSION:
            self._send(conn, self._firmware_version_payload())
        elif command == _VESC_COMM_GET_VALUES:
            mask = self.ALL_VALUES_MASK
            self._send(conn, self._values_payload(_VESC_COMM_GET_VALUES, mask))
        elif command == _VESC_COMM_GET_VALUES_SELECTIVE:
            mask = (int.from_bytes(payload[1:5], "big")
                    if len(payload) >= 5 else self.ALL_VALUES_MASK)
            self._send(conn, self._values_payload(
                _VESC_COMM_GET_VALUES_SELECTIVE, mask))
        elif command == _VESC_COMM_GET_VALUES_SETUP:
            mask = (int.from_bytes(payload[1:5], "big")
                    if len(payload) >= 5 else self.ALL_VALUES_MASK)
            self._send(conn, self._values_payload(
                _VESC_COMM_GET_VALUES_SETUP, mask))
        else:
            self._drop(command)

    def _drop(self, command: int) -> None:
        """Every non-read command is discarded; the MCU never sees it."""
        self._drop_count += 1
        now = time.monotonic()
        if now - self._last_drop_log >= 5.0:
            self._last_drop_log = now
            self.app.log(f"[INFO] VESC 只读桥已忽略命令 0x{command:02X}"
                         f"（累计 {self._drop_count} 条，未下发串口）")

    @staticmethod
    def _firmware_version_payload() -> bytes:
        hw = _VESC_HW_NAME.encode("ascii") + b"\x00"
        fw = _VESC_FW_NAME.encode("ascii") + b"\x00"
        payload = bytearray()
        payload.append(_VESC_COMM_FW_VERSION)
        payload.extend((_VESC_FW_MAJOR, _VESC_FW_MINOR))
        payload.extend(hw)
        payload.extend(_VESC_TCP_UUID)
        # 配对、测试、硬件类型、自定义配置、相电流滤波、
        # QML 硬件、QML 应用、NRF 标志
        payload.extend(bytes(8))
        payload.extend(fw)
        return bytes(payload)

    def _telemetry(self):
        """Return (f_hz, current_a, vbus_v, temp_c) or None when stale."""
        snapshot = getattr(self.app, "_latest_telemetry", None)
        if not snapshot:
            return None
        values, timestamp = snapshot
        if len(values) < 10 or time.monotonic() - timestamp > 2.0:
            return None
        try:
            f_hz = float(values[0])
            currents = [abs(float(values[i])) for i in (5, 6, 7)]
            vbus = float(values[8])
            temp = float(values[9])
        except (TypeError, ValueError):
            return None
        return f_hz, max(currents), vbus, temp

    def _values_payload(self, packet_id: int, mask: int) -> bytes:
        tel = self._telemetry()
        if tel is None:
            f_hz, current_a, vbus, temp = 0.0, 0.0, 0.0, 0.0
        else:
            f_hz, current_a, vbus, temp = tel

        def scaled16(value: float, scale: float) -> bytes:
            code = int(round(value * scale))
            return struct.pack(">h", max(-32768, min(32767, code)))

        def scaled32(value: float, scale: float) -> bytes:
            code = int(round(value * scale))
            return struct.pack(">i", max(-2147483648, min(2147483647, code)))

        duty = (int(round(f_hz / _VESC_FUNDAMENTAL_MAX_HZ * 1000.0))
                if f_hz > 0.0 else 0)
        erpm = int(round(f_hz * 60.0))
        current_ma100 = int(round(current_a * 100.0))

        fields: list[bytes] = []
        if mask & (1 << 0):  # 功率管温度，本板无 MOS 传感器
            fields.append(scaled16(0.0, 10.0))
        if mask & (1 << 1):  # 电机温度，NTC 输入
            fields.append(scaled16(temp, 10.0))
        if mask & (1 << 2):  # 电机电流，A×100
            fields.append(scaled32(current_ma100, 1.0))
        if mask & (1 << 3):  # 输入电流，无直流母线传感器
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 4):  # id
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 5):  # iq
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 6):  # 占空比，-1..1，1e-3
            fields.append(scaled16(duty, 1.0))
        if mask & (1 << 7):  # ERPM（本控制器无极对数模型）
            fields.append(scaled32(erpm, 1.0))
        if mask & (1 << 8):  # 母线电压，V×10
            fields.append(scaled16(vbus, 10.0))
        if mask & (1 << 9):  # 安时
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 10):
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 11):  # 瓦时
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 12):
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 13):  # 转速计
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 14):  # 转速计绝对值
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 15):  # 故障码 0 对应 FAULT_NONE
            fields.append(b"\x00")
        if mask & (1 << 16):  # 位置
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 17):  # 控制器 ID
            fields.append(b"\x00")
        if mask & (1 << 18):  # 功率管温度 1/2/3
            fields.append(scaled16(0.0, 10.0) * 3)
        if mask & (1 << 19):  # vd
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 20):  # vq
            fields.append(scaled32(0.0, 1.0))
        if mask & (1 << 21):  # 状态：无超时、无急停开关
            fields.append(b"\x00")

        payload = bytearray((packet_id,))
        if packet_id == _VESC_COMM_GET_VALUES_SELECTIVE:
            payload.extend(struct.pack(">I", mask & 0xFFFFFFFF))
        for field in fields:
            payload.extend(field)
        return bytes(payload)
