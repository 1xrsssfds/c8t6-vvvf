package com.c8t6.vvvf

import java.io.IOException
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.SocketException
import java.util.Collections
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Reverse direction of the host bridge: this Android device owns the MCU
 * serial link (Bluetooth SPP or USB-OTG) and serves the raw byte stream over
 * TCP to a PC client. The PC wraps that socket as a pyserial-compatible port,
 * so its existing parser - including binary A5-5A waveform frames and ASCII
 * replies - sees exactly the bytes the firmware emitted.
 *
 * Raw bytes are forwarded verbatim, not line-framed: the PC reader already
 * demultiplexes interleaved text/binary traffic from the wire.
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
        for (client in clients.toList()) runCatching { client.close() }
        clients.clear()
        outputs.clear()
        log("[反向桥接] 服务已停止")
    }

    /** Broadcast raw bytes from the physical serial to every connected PC client. */
    fun broadcast(data: ByteArray) {
        if (data.isEmpty()) return
        val snapshot = clients.toList()
        for (client in snapshot) {
            val out = outputs[client] ?: continue
            try {
                synchronized(out) { out.write(data); out.flush() }
            } catch (_: IOException) {
                dropClient(client)
            }
        }
    }

    val isRunning: Boolean get() = running.get()

    private fun acceptLoop() {
        try {
            val server = ServerSocket()
            server.reuseAddress = true
            server.bind(InetSocketAddress(port))
            server.soTimeout = 500
            serverSocket = server
            log("[反向桥接] 已监听 TCP $port，等待 PC 连接")
            while (running.get()) {
                try {
                    val client = server.accept()
                    client.tcpNoDelay = true
                    client.soTimeout = 500
                    clients.add(client)
                    outputs[client] = client.getOutputStream()
                    log("[反向桥接] PC 已接入：${client.inetAddress.hostAddress}:${client.port}")
                    Thread({ clientLoop(client) }, "C8T6-ReverseBridge-Client").start()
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
                val n: Int
                try {
                    n = input.read(buffer)
                } catch (_: SocketException) {
                    break
                }
                if (n < 0) break
                if (n <= 0) continue
                if (!isSerialLive()) {
                    log("[反向桥接] 本机串口未连接，丢弃 PC 命令")
                    continue
                }
                val command = buffer.copyOfRange(0, n)
                try {
                    writeSerial(command)
                } catch (e: Exception) {
                    log("[反向桥接] 写串口失败：${e.message}")
                }
            }
        } catch (_: Exception) {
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
