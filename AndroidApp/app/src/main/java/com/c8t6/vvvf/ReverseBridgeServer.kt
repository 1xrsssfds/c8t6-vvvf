package com.c8t6.vvvf

import java.io.IOException
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.SocketException
import java.net.SocketTimeoutException
import java.util.Collections
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Reverse direction of the PC host bridge. This device owns the firmware
 * serial link (Bluetooth SPP or USB OTG) and serves raw bytes over TCP.
 * The PC wraps the socket as a pyserial-compatible port, so its existing
 * parser sees the same interleaved ASCII and A5 5A binary traffic.
 *
 * Raw bytes are forwarded verbatim: line framing would corrupt the binary
 * waveform stream.
 */
class ReverseBridgeServer(
    private val port: Int,
    private val log: (String) -> Unit,
    private val writeSerial: (ByteArray) -> Unit,
    private val isSerialLive: () -> Boolean
) {
    private val running = AtomicBoolean(false)
    private var serverSocket: ServerSocket? = null
    private val clients = CopyOnWriteArrayList<Socket>()
    private val outputs = Collections.synchronizedMap(mutableMapOf<Socket, OutputStream>())

    val isRunning: Boolean get() = running.get()
    val clientCount: Int get() = clients.size

    fun start(): Boolean {
        if (!running.compareAndSet(false, true)) return true
        Thread({ acceptLoop() }, "C8T6-ReverseBridge-Accept").start()
        return true
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        runCatching { serverSocket?.close() }
        serverSocket = null
        clients.toList().forEach { runCatching { it.close() } }
        clients.clear()
        outputs.clear()
        log("[反向桥接] 服务已停止")
    }

    /** Broadcast bytes received from the physical serial link to every PC client. */
    fun broadcast(data: ByteArray) {
        if (data.isEmpty()) return
        clients.toList().forEach { client ->
            val out = outputs[client] ?: return@forEach
            try {
                synchronized(out) { out.write(data); out.flush() }
            } catch (_: IOException) {
                dropClient(client)
            }
        }
    }

    private fun acceptLoop() {
        try {
            val server = ServerSocket().apply {
                reuseAddress = true
                bind(InetSocketAddress(port))
                soTimeout = 500
            }
            serverSocket = server
            log("[反向桥接] 已监听 TCP $port，等待 PC 连接")

            while (running.get()) {
                try {
                    val client = server.accept().apply {
                        tcpNoDelay = true
                        soTimeout = 500
                    }
                    clients.add(client)
                    outputs[client] = client.getOutputStream()
                    log("[反向桥接] PC 已接入：${client.inetAddress.hostAddress}:${client.port}")
                    Thread({ clientLoop(client) }, "C8T6-ReverseBridge-Client").start()
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: SocketException) {
                    if (!running.get()) break
                } catch (e: Exception) {
                    if (running.get()) log("[反向桥接] 接入失败：${e.message}")
                }
            }
        } catch (e: Exception) {
            if (running.get()) log("[反向桥接] 无法监听端口 $port：${e.message}")
        } finally {
            running.set(false)
        }
    }

    private fun clientLoop(client: Socket) {
        val buffer = ByteArray(4096)
        try {
            val input = client.getInputStream()
            while (running.get() && !client.isClosed) {
                val count = try {
                    input.read(buffer)
                } catch (_: SocketTimeoutException) {
                    continue
                } catch (_: SocketException) {
                    break
                }
                if (count < 0) break
                if (count == 0) continue
                if (!isSerialLive()) {
                    log("[反向桥接] 本机串口未连接，丢弃 PC 命令")
                    continue
                }
                try {
                    writeSerial(buffer.copyOfRange(0, count))
                } catch (e: Exception) {
                    log("[反向桥接] 写串口失败：${e.message}")
                }
            }
        } catch (_: Exception) {
            // A closed or reset connection is handled by dropClient below.
        } finally {
            dropClient(client)
        }
    }

    private fun dropClient(client: Socket) {
        if (clients.remove(client)) {
            outputs.remove(client)
            runCatching { client.close() }
            log("[反向桥接] PC 已断开：${client.inetAddress.hostAddress}:${client.port}")
        }
    }
}
