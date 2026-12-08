#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pyserial-compatible adapter over the Android reverse bridge.

When the phone owns the MCU serial (Bluetooth/USB) and exposes the raw byte
stream on TCP, the PC upper computer can use this adapter as ``app.ser``. Every
existing code path - handshake, parameter dump, telemetry, binary waveform
frames, link watchdog - keeps working unchanged because the adapter implements
the small pyserial surface the application actually uses.
"""

from __future__ import annotations

import socket
import threading
import time


class BridgeSerial:
    """A socket that quacks like ``serial.Serial``."""

    def __init__(self, host: str, port: int, timeout: float = 0.15,
                 write_timeout: float = 1.0, connect_timeout: float = 5.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.baudrate = 0  # remote host owns the physical baud rate
        self.is_open = False
        self._sock: socket.socket | None = None
        self._rx = bytearray()
        self._lock = threading.Lock()
        self._closed = threading.Event()

        sock = socket.create_connection((host, port), timeout=connect_timeout)
        sock.settimeout(0.1)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock = sock
        self.is_open = True
        threading.Thread(target=self._reader, daemon=True,
                         name=f"bridge-serial-rx-{host}:{port}").start()

    # ---- pyserial surface used by upper_computer -----------------------
    @property
    def in_waiting(self) -> int:
        with self._lock:
            return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        deadline = time.monotonic() + max(0.0, self.timeout or 0.0)
        while True:
            with self._lock:
                if self._rx:
                    chunk = bytes(self._rx[:size])
                    del self._rx[:size]
                    return chunk
            if self._closed.is_set() or not self.is_open:
                return b""
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return b""
            time.sleep(min(0.005, remaining))

    def write(self, data: bytes) -> int:
        if self._sock is None or not self.is_open:
            raise OSError("桥接串口未连接")
        self._sock.sendall(bytes(data))
        return len(data)

    def flush(self) -> None:
        return None

    def reset_input_buffer(self) -> None:
        with self._lock:
            self._rx.clear()

    def reset_output_buffer(self) -> None:
        return None

    def close(self) -> None:
        if not self.is_open:
            return
        self.is_open = False
        self._closed.set()
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    # ---- internals -----------------------------------------------------
    def _reader(self) -> None:
        sock = self._sock
        if sock is None:
            return
        try:
            while not self._closed.is_set() and self.is_open:
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                with self._lock:
                    self._rx.extend(data)
        finally:
            # A remote close must surface as a dead link to the watchdog.
            self.is_open = False
            self._closed.set()
