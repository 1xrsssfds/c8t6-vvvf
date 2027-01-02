package com.c8t6.vvvf

import java.io.ByteArrayOutputStream
import kotlin.math.ceil
import kotlin.math.sqrt

/**
 * Wire protocol shared with the STM32F103C8T6 firmware.
 *
 * 所有命令与文本应答封装在 VESC 帧内（COMM_TERMINAL_CMD 0x14 / COMM_PRINT 0x15），
 * 波形数据流为 A5 5A 二进制帧，二者共用一条 UART。
 * 频率以 0.1 Hz、调制比以 1e-6 定标传输，解析过程保持整数安全。
 */
object C8Protocol {

    const val HELLO = "HELLO,C8T6_VVVF,READY"
    const val HELLO_VESC = "HELLO,VESC_VVVF,READY"
    const val HELLO_BOOTLOADER = "HELLO,VESC_VVVF,BOOTLOADER"

    /** 应用就绪应答以 HELLO, 开头，排除 Bootloader 状态行。 */
    fun isBootloaderHello(line: String): Boolean = line == HELLO_BOOTLOADER
    fun isHello(line: String): Boolean = line.startsWith("HELLO,") && !isBootloaderHello(line)
    val BAUD_RATES = listOf(9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
    const val DEFAULT_BAUD = 115200

    const val SCALE_FREQ = 10
    const val SCALE_RATIO = 1_000_000
    const val SCALE_EXP = 1_000

    /** Firmware SRAM budget: each segment is stored three times on the MCU. */
    const val MAX_SEGMENTS = 16
    const val MAX_CASCADE_TIERS = 8

    /** Operating modes reported by MODE,GET / telemetry field 3. */
    const val MODE_ASYNC = 0
    const val MODE_SYNC = 1
    const val MODE_CHM = 2
    const val MODE_SQUARE = 3
    const val MODE_CASCADE = 4
    const val MODE_DTC = 5

    /** Reference waveform IDs, matching ModulationWaveform_t in modifiy.h. */
    const val WAVE_SPWM = 0
    const val WAVE_DPWM0 = 1
    const val WAVE_DPWM1 = 2
    const val WAVE_DPWM2 = 3
    const val WAVE_DPWM_MIN = 4
    const val WAVE_DPWM_MAX = 5
    const val WAVE_THI_SINE = 6
    const val WAVE_THI_TRIANGLE = 7
    const val WAVE_DPWM3 = 8
    const val WAVE_COUNT = 9

    /** 线协议波形名，索引与固件 s_waveform_names 一致。 */
    val WAVE_WIRE_NAMES = listOf(
        "SPWM", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
        "THI_SIN", "THI_TRI", "DPWM3"
    )

    /** 波形 ID 转线协议名。 */
    fun waveformWireName(waveformId: Int): String =
        WAVE_WIRE_NAMES.getOrNull(waveformId) ?: "SPWM"

    /** 线协议波形名转波形 ID；未知名字返回 null。 */
    fun waveformIdFromWire(name: String): Int? =
        WAVE_WIRE_NAMES.indexOf(name.trim()).takeIf { it >= 0 }

    /** 方波续流线协议名集合，与固件 s_square_pwm_names 一致。 */
    val SQUARE_PWM_WIRE_NAMES = setOf("DIODE", "SYNC_RECT", "THREE_PHASE")
    const val SQUARE_PWM_WIRE_DEFAULT = "DIODE"

    const val WAVE_STREAM_MAGIC_0 = 0xA5
    const val WAVE_STREAM_MAGIC_1 = 0x5A
    const val WAVE_STREAM_TYPE_PWM = 1
    const val WAVE_STREAM_TYPE_EVENT = 2
    const val WAVE_STREAM_TYPE_CURRENT = 4
    const val WAVE_STREAM_TYPE_RESET = 0x7F

    /** Wire sizes in bytes. */
    private const val FRAME_HEADER_SIZE = 8
    private const val FRAME_CRC_SIZE = 2
    private const val PWM_RECORD_SIZE = 5
    private const val EVENT_RECORD_SIZE = 2
    private const val CURRENT_RECORD_SIZE = 8
    private const val MAX_PWM_COUNT = 32
    private const val MAX_EVENT_COUNT = 64
    private const val MAX_CURRENT_COUNT = 16
    private const val MAX_PENDING_BYTES = 8192
    private const val KEEP_BYTES = 4096
    private const val MAX_ASCII_BYTES = 4096
    const val VESC_MAX_PAYLOAD = 4096

    data class WavePacket(
        val type: Int,
        val sequence: Int,
        val count: Int,
        val dropped: Int,
        val payload: ByteArray
    )

    /** CRC-16/XMODEM, initial 0xFFFF, polynomial 0x1021, no reflection. */
    fun crc16(data: ByteArray, start: Int = 0, endExclusive: Int = data.size): Int {
        var crc = 0xFFFF
        for (index in start until endExclusive) {
            crc = crc xor ((data[index].toInt() and 0xFF) shl 8)
            repeat(8) {
                crc = if ((crc and 0x8000) != 0) ((crc shl 1) xor 0x1021) and 0xFFFF
                else (crc shl 1) and 0xFFFF
            }
        }
        return crc
    }

    /** CRC-16/XMODEM，初始值 0，与固件 Vesc_Crc16 一致。 */
    fun vescCrc16(data: ByteArray, offset: Int = 0, length: Int = data.size - offset): Int {
        var crc = 0
        for (index in offset until offset + length) {
            crc = crc xor ((data[index].toInt() and 0xFF) shl 8)
            repeat(8) {
                crc = if ((crc and 0x8000) != 0) ((crc shl 1) xor 0x1021) and 0xFFFF
                else (crc shl 1) and 0xFFFF
            }
        }
        return crc
    }

    /** 固件只接受 VESC COMM_TERMINAL_CMD(0x14) 文本帧；桥接路径仍发文本行由 PC 封装。 */
    fun vescTerminalFrame(command: String): ByteArray {
        val body = command.toByteArray(Charsets.US_ASCII)
        require(body.size in 1 until VESC_MAX_PAYLOAD) { "VESC 终端命令长度超出范围" }
        val payload = ByteArray(body.size + 1)
        payload[0] = 0x14
        System.arraycopy(body, 0, payload, 1, body.size)
        val crc = vescCrc16(payload)
        val headerSize = if (payload.size <= 255) 2 else 3
        val frame = ByteArray(headerSize + payload.size + 3)
        if (headerSize == 2) {
            frame[0] = 0x02
            frame[1] = payload.size.toByte()
        } else {
            frame[0] = 0x03
            frame[1] = (payload.size shr 8).toByte()
            frame[2] = payload.size.toByte()
        }
        System.arraycopy(payload, 0, frame, headerSize, payload.size)
        val crcOffset = headerSize + payload.size
        frame[crcOffset] = ((crc shr 8) and 0xFF).toByte()
        frame[crcOffset + 1] = (crc and 0xFF).toByte()
        frame[crcOffset + 2] = 0x03
        return frame
    }

    /** 数值遥测行判别：波形字段为名字，SWAngle 模式载波字段为 bank 名。 */
    fun isTelemetryLine(line: String): Boolean {
        val fields = line.split(',').map { it.trim() }
        if (fields.size !in 10..12 || fields.any { it.isEmpty() }) return false
        if (waveformIdFromWire(fields[3]) == null) return false
        val numeric = ArrayList<String>(fields.size + 1)
        numeric.addAll(fields.subList(0, 3))
        if (fields[2] != "2") numeric.add(fields[4])
        numeric.addAll(fields.subList(5, fields.size))
        return numeric.all { it.toDoubleOrNull()?.isFinite() == true }
    }

    /** 只读/幂等命令允许在同一应答窗口内补发一次。 */
    fun isRetryableCommand(command: String): Boolean {
        val text = command.trim().uppercase()
        if (text.startsWith("CFG,GET,") || text.startsWith("MOD,FLASH,GET,") ||
            text.startsWith("STRATEGY,START,")
        ) return true
        return text in setOf(
            "HELLO", "INIT", "STATE,GET", "FREQ,GET", "DIR,GET", "MOD,GET",
            "RATIO,GET", "GAIN,GET", "VOFA,GET", "DEADTIME,GET", "ENC,INFO",
            "FAULT,INFO", "CURRENT,GET", "CSENSE,GET",
            "STRATEGY,CATALOG", "STRATEGY,DYNAMIC", "CAPTURE,STATUS"
        )
    }

    /** Incremental mixed ASCII/binary decoder with byte-level resynchronisation. */
    class StreamDecoder {
        private val pending = ByteArrayOutputStream()
        private val asciiLine = ByteArrayOutputStream()

        /** CRC failures observed on the link; useful for link-quality diagnosis. */
        @Volatile
        var crcFailures: Int = 0
            private set

        @Synchronized
        fun reset() {
            pending.reset()
            asciiLine.reset()
            crcFailures = 0
        }

        @Synchronized
        fun feed(data: ByteArray, length: Int, onLine: (String) -> Unit, onWave: (WavePacket) -> Unit) {
            pending.write(data, 0, length)
            var bytes = pending.toByteArray()
            var pos = 0

            while (pos < bytes.size) {
                val current = bytes[pos].toInt() and 0xFF
                if (current == WAVE_STREAM_MAGIC_0) {
                    val next = if (pos + 1 < bytes.size) bytes[pos + 1].toInt() and 0xFF else -1
                    when {
                        consumeFrame(bytes, pos, onWave) -> {
                            pos += consumeFrameSize(bytes, pos) ?: 1
                            continue
                        }
                        // A5 5A with a bad frame is dropped byte by byte; it must
                        // never be mistaken for part of an ASCII command.
                        next == WAVE_STREAM_MAGIC_1 -> pos++
                        else -> { asciiLine.write(current); pos++ }
                    }
                    continue
                }
                if (current == 0x02) {
                    val frameSize = parseVescFrame(bytes, pos, onLine, onWave)
                    if (frameSize == 0) {
                        // VESC 帧尚未收齐：保留剩余字节到下一次 feed。
                        break
                    }
                    if (frameSize > 0) {
                        if (asciiLine.size() > 0) asciiLine.reset()
                        pos += frameSize
                        continue
                    }
                    // 非法帧头：丢弃该字节继续重同步。
                    pos++
                    continue
                }
                if (current == '\n'.toInt() || current == '\r'.toInt()) {
                    val line = asciiLine.toByteArray().toString(Charsets.US_ASCII).trim()
                    asciiLine.reset()
                    if (line.isNotEmpty()) onLine(line)
                    pos++
                    continue
                }
                if (current in 32..126) asciiLine.write(current)
                pos++
            }

            bytes = bytes.copyOfRange(pos, bytes.size)
            if (bytes.size > MAX_PENDING_BYTES) bytes = resynchronise(bytes)
            pending.reset()
            pending.write(bytes)
            if (asciiLine.size() > MAX_ASCII_BYTES) asciiLine.reset()
        }

        /** Returns the validated frame length, or null when no frame starts here. */
        private fun consumeFrameSize(bytes: ByteArray, pos: Int): Int? {
            if (pos + 1 >= bytes.size ||
                (bytes[pos + 1].toInt() and 0xFF) != WAVE_STREAM_MAGIC_1 ||
                bytes.size - pos < FRAME_HEADER_SIZE
            ) return null

            val type = bytes[pos + 2].toInt() and 0xFF
            val count = bytes[pos + 5].toInt() and 0xFF
            val payloadSize = payloadSize(bytes, pos, type, count) ?: return null
            return FRAME_HEADER_SIZE + payloadSize + FRAME_CRC_SIZE
        }

        /** Validates and dispatches one frame. Returns false to fall back to ASCII parsing. */
        private fun consumeFrame(
            bytes: ByteArray,
            pos: Int,
            onWave: (WavePacket) -> Unit
        ): Boolean {
            val frameSize = consumeFrameSize(bytes, pos) ?: return false
            val type = bytes[pos + 2].toInt() and 0xFF
            val count = bytes[pos + 5].toInt() and 0xFF
            val payloadSize = frameSize - FRAME_HEADER_SIZE - FRAME_CRC_SIZE
            val crcOffset = pos + FRAME_HEADER_SIZE + payloadSize
            val expected = (bytes[crcOffset].toInt() and 0xFF) or
                ((bytes[crcOffset + 1].toInt() and 0xFF) shl 8)
            if (crc16(bytes, pos + 2, crcOffset) != expected) {
                crcFailures++
                return false
            }
            if (asciiLine.size() > 0) {
                // A binary frame must never be concatenated with an ASCII reply.
                asciiLine.reset()
            }
            val sequence = u16(bytes, pos + 3)
            val dropped = u16(bytes, pos + 6)
            onWave(WavePacket(type, sequence, count, dropped,
                bytes.copyOfRange(pos + FRAME_HEADER_SIZE, crcOffset)))
            return true
        }

        /** 解析一条 VESC 帧；返回帧总长，0 表示数据不足，-1 表示非法。 */
        private fun parseVescFrame(bytes: ByteArray, pos: Int,
                                   onLine: (String) -> Unit,
                                   onWave: (WavePacket) -> Unit): Int {
            if (pos + 2 > bytes.size) return 0
            val headerSize = 2
            val payloadSize = bytes[pos + 1].toInt() and 0xFF
            if (payloadSize == 0) return -1
            val total = headerSize + payloadSize + 3
            if (pos + total > bytes.size) return 0
            val crcOffset = pos + headerSize + payloadSize
            val expected = ((bytes[crcOffset].toInt() and 0xFF) shl 8) or
                (bytes[crcOffset + 1].toInt() and 0xFF)
            if (vescCrc16(bytes, pos + headerSize, payloadSize) != expected) return -1
            if ((bytes[crcOffset + 2].toInt() and 0xFF) != 0x03) return -1
            val command = bytes[pos + headerSize].toInt() and 0xFF
            if (command == 0x15) {
                // COMM_PRINT：载荷为 ASCII 文本，可能一次携带多行。
                val text = String(bytes, pos + headerSize + 1, payloadSize - 1,
                    Charsets.US_ASCII)
                for (raw in text.split('\n', '\r')) {
                    val line = raw.trim()
                    if (line.isNotEmpty()) onLine(line)
                }
            } else if (command == 0x24 && payloadSize > 1) {
                // COMM_CUSTOM_APP_DATA：内层为 A5 5A 波形帧，复用现有解析。
                val inner = bytes.copyOfRange(pos + headerSize + 1, crcOffset)
                var innerPos = 0
                while (innerPos + 2 <= inner.size) {
                    if ((inner[innerPos].toInt() and 0xFF) == WAVE_STREAM_MAGIC_0 &&
                        (inner[innerPos + 1].toInt() and 0xFF) == WAVE_STREAM_MAGIC_1) {
                        val size = consumeFrameSize(inner, innerPos)
                        if (size != null && innerPos + size <= inner.size) {
                            consumeFrame(inner, innerPos, onWave)
                            innerPos += size
                            continue
                        }
                    }
                    innerPos++
                }
            }
            return total
        }

        private fun u16(data: ByteArray, offset: Int): Int =
            (data[offset].toInt() and 0xFF) or ((data[offset + 1].toInt() and 0xFF) shl 8)

        /** Variable-length records need their whole payload present before acceptance. */
        private fun payloadSize(bytes: ByteArray, pos: Int, type: Int, count: Int): Int? = when (type) {
            WAVE_STREAM_TYPE_PWM -> if (count in 1..MAX_PWM_COUNT) count * PWM_RECORD_SIZE else null
            WAVE_STREAM_TYPE_EVENT -> if (count in 1..MAX_EVENT_COUNT) count * EVENT_RECORD_SIZE else null
            WAVE_STREAM_TYPE_CURRENT -> if (count in 1..MAX_CURRENT_COUNT) count * CURRENT_RECORD_SIZE else null
            WAVE_STREAM_TYPE_RESET -> if (count == 1) 1 else null
            else -> null
        }

        /** Keep the last 4 KiB and re-anchor on the newest plausible frame magic. */
        private fun resynchronise(bytes: ByteArray): ByteArray {
            var start = bytes.size - KEEP_BYTES
            for (i in bytes.size - 2 downTo start) {
                if ((bytes[i].toInt() and 0xFF) == WAVE_STREAM_MAGIC_0 &&
                    (bytes[i + 1].toInt() and 0xFF) == WAVE_STREAM_MAGIC_1
                ) {
                    start = i
                    break
                }
            }
            asciiLine.reset()
            return bytes.copyOfRange(start, bytes.size)
        }
    }

    private fun u16(data: ByteArray, offset: Int): Int =
        (data[offset].toInt() and 0xFF) or ((data[offset + 1].toInt() and 0xFF) shl 8)

    /** A current-stream record: Iu/Iv/Iw in mA plus the raw DC-bus code. */
    data class CurrentRecord(val iuMa: Int, val ivMa: Int, val iwMa: Int, val vbusRaw: Int)

    fun decodeCurrentRecords(payload: ByteArray, count: Int): List<CurrentRecord> {
        require(count >= 0 && count * CURRENT_RECORD_SIZE == payload.size) {
            "Current payload size mismatch"
        }
        val records = ArrayList<CurrentRecord>(count)
        var offset = 0
        repeat(count) {
            records.add(CurrentRecord(
                u16(payload, offset), u16(payload, offset + 2),
                u16(payload, offset + 4), u16(payload, offset + 6)
            ))
            offset += CURRENT_RECORD_SIZE
        }
        return records
    }

    /**
     * Displayed voltage ratio. The wire carries only raw m, mode and waveform;
     * the THI gains are applied locally, matching PC/protocol_utils.py.
     */
    fun displayVoltageRatio(modeId: Int, rawModulationRatio: Double, waveformId: Int): Double {
        val m = if (rawModulationRatio.isFinite()) rawModulationRatio.coerceAtLeast(0.0) else 0.0
        return when {
            // Square: m is the chopping duty itself.
            modeId == MODE_SQUARE -> m
            // CHM / DTC: expose the commanded modulation index.
            modeId == MODE_CHM || modeId == MODE_DTC -> m
            waveformId == WAVE_THI_SINE -> m * (2.0 / sqrt(3.0))
            waveformId == WAVE_THI_TRIANGLE -> m * (6.0 / 7.0)
            // SPWM and the complete DPWM family, including DPWM3.
            else -> m
        }
    }

    /** 遥测行解析结果；carrierField 保留原文（SWAngle 模式为 bank 策略名）。 */
    data class TelemetryFrame(
        val frequencyHz: Double, val ratio: Double, val modeId: Int, val waveformId: Int,
        val carrierField: String,
        val iu: Double, val iv: Double, val iw: Double,
        val busV: Double, val tempRaw: Double,
        val chopAsync: Int?, val topology: Int?
    )

    /** 解析固件遥测行（10～12 字段，波形/bank 字段为名字字符串）。 */
    fun telemetry(line: String): TelemetryFrame? {
        val fields = line.split(',').map { it.trim() }
        if (fields.size != 10 && fields.size != 11 && fields.size != 12) return null
        val waveformId = waveformIdFromWire(fields.getOrNull(3) ?: return null) ?: return null
        fun num(index: Int): Double? =
            fields.getOrNull(index)?.toDoubleOrNull()?.takeIf { it.isFinite() }
        val f0 = num(0) ?: return null
        val f1 = num(1) ?: return null
        val f2 = num(2)?.toInt() ?: return null
        val f5 = num(5) ?: return null
        val f6 = num(6) ?: return null
        val f7 = num(7) ?: return null
        val f8 = num(8) ?: return null
        val f9 = num(9) ?: return null
        return TelemetryFrame(
            frequencyHz = f0, ratio = f1, modeId = f2,
            waveformId = waveformId, carrierField = fields[4],
            iu = f5, iv = f6, iw = f7, busV = f8, tempRaw = f9,
            chopAsync = fields.getOrNull(10)?.toIntOrNull(),
            topology = fields.getOrNull(11)?.toIntOrNull()
        )
    }

    fun deadtimeNsToUs(ns: Long): Double = ns / 1000.0

    /** Convert microseconds to a TIM1 BDTR.DTG encoding and the resulting dead time. */
    fun usToDtg(microseconds: Double, timerHz: Long = 72_000_000L): Pair<Int, Double> {
        require(microseconds.isFinite() && microseconds >= 0.0)
        val exactTicks = microseconds * timerHz / 1_000_000.0
        val ticks = ceil(exactTicks - timerHz / 2_000_000_000.0 - 1e-12).toInt()
        val code = when {
            ticks <= 127 -> ticks.coerceAtLeast(0)
            ticks <= 254 -> 0x80 or (((ticks + 1) / 2).coerceIn(64, 127) - 64)
            ticks <= 504 -> 0xC0 or (((ticks + 7) / 8).coerceIn(32, 63) - 32)
            ticks <= 1008 -> 0xE0 or (((ticks + 15) / 16).coerceIn(32, 63) - 32)
            else -> throw IllegalArgumentException("死区超过 TIM1 硬件范围")
        }
        val actualTicks = when {
            (code and 0x80) == 0 -> code and 0x7F
            (code and 0xC0) == 0x80 -> (64 + (code and 0x3F)) * 2
            (code and 0xE0) == 0xC0 -> (32 + (code and 0x1F)) * 8
            else -> (32 + (code and 0x1F)) * 16
        }
        return code to (actualTicks * 1_000_000.0 / timerHz)
    }

    fun estimateTrainSpeedKmh(
        frequencyHz: Double,
        poleCount: Int,
        slipPercent: Double,
        driveTeeth: Int,
        drivenTeeth: Int,
        wheelDiameterM: Double
    ): Double {
        require(frequencyHz.isFinite() && frequencyHz >= 0.0)
        require(poleCount in 2..48 && poleCount % 2 == 0)
        require(slipPercent.isFinite() && slipPercent in 0.0..20.0)
        require(driveTeeth in 1..1000 && drivenTeeth in 1..1000)
        require(wheelDiameterM.isFinite() && wheelDiameterM in 0.2..2.0)
        val motorRpm = 120.0 * frequencyHz / poleCount * (1.0 - slipPercent / 100.0)
        val wheelRpm = motorRpm * driveTeeth / drivenTeeth
        return wheelRpm * Math.PI * wheelDiameterM * 60.0 / 1000.0
    }
}
