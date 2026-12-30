package com.c8t6.vvvf

import java.io.ByteArrayOutputStream
import kotlin.math.ceil
import kotlin.math.sqrt

/**
 * Wire protocol shared with the STM32F103C8T6 firmware.
 *
 * Two transports share one UART:
 *  - ASCII lines for commands, replies and parameter transactions;
 *  - A5 5A frames for PWM records, switching events, flux data and currents.
 *
 * Scaling constants and frame layouts mirror PC/protocol_utils.py and
 * Core/Src/uart_wave_stream.c. Values here are deliberately integer-safe:
 * the firmware stores frequencies in 0.1 Hz and ratios in 1e-6 units.
 */
object C8Protocol {

    const val HELLO = "HELLO,C8T6_VVVF,READY"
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
    const val WAVE_STREAM_TYPE_DTC_COMPACT = 3
    const val WAVE_STREAM_TYPE_CURRENT = 4
    const val WAVE_STREAM_TYPE_RESET = 0x7F

    /** Wire sizes in bytes; the DTC compact frame is variable length. */
    private const val FRAME_HEADER_SIZE = 8
    private const val FRAME_CRC_SIZE = 2
    private const val PWM_RECORD_SIZE = 5
    private const val EVENT_RECORD_SIZE = 2
    private const val CURRENT_RECORD_SIZE = 8
    private const val MAX_PWM_COUNT = 32
    private const val MAX_EVENT_COUNT = 64
    private const val MAX_COMPACT_COUNT = 64
    private const val MAX_CURRENT_COUNT = 16
    private const val MAX_PENDING_BYTES = 8192
    private const val KEEP_BYTES = 4096
    private const val MAX_ASCII_BYTES = 4096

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

        private fun u16(data: ByteArray, offset: Int): Int =
            (data[offset].toInt() and 0xFF) or ((data[offset + 1].toInt() and 0xFF) shl 8)

        /** Variable-length records need their whole payload present before acceptance. */
        private fun payloadSize(bytes: ByteArray, pos: Int, type: Int, count: Int): Int? = when (type) {
            WAVE_STREAM_TYPE_PWM -> if (count in 1..MAX_PWM_COUNT) count * PWM_RECORD_SIZE else null
            WAVE_STREAM_TYPE_EVENT -> if (count in 1..MAX_EVENT_COUNT) count * EVENT_RECORD_SIZE else null
            WAVE_STREAM_TYPE_CURRENT -> if (count in 1..MAX_CURRENT_COUNT) count * CURRENT_RECORD_SIZE else null
            WAVE_STREAM_TYPE_RESET -> if (count == 1) 1 else null
            WAVE_STREAM_TYPE_DTC_COMPACT -> compactPayloadSize(bytes, pos, count)
            else -> null
        }

        private fun compactPayloadSize(bytes: ByteArray, pos: Int, count: Int): Int? {
            if (count !in 1..MAX_COMPACT_COUNT) return null
            var cursor = pos + FRAME_HEADER_SIZE
            repeat(count) {
                if (cursor >= bytes.size) return null
                val deltaCode = (bytes[cursor].toInt() ushr 3) and 0x1F
                val size = if (deltaCode == 31) 3 else 1
                if (cursor + size > bytes.size) return null
                cursor += size
            }
            return cursor - (pos + FRAME_HEADER_SIZE)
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

    /**
     * Compact type-3 DTC record: 5-bit delta in 8 µs units plus a 3-bit gate
     * state; code 31 escapes to a little-endian uint16 delta. The PC host
     * decodes the same record format.
     */
    data class DtcCompactRecord(val deltaTicks8us: Int, val state: Int)

    fun decodeDtcCompactRecords(payload: ByteArray, count: Int): List<DtcCompactRecord> {
        val records = ArrayList<DtcCompactRecord>(count)
        var offset = 0
        repeat(count) {
            if (offset >= payload.size) throw IllegalArgumentException("DTC compact payload truncated")
            val header = payload[offset].toInt() and 0xFF
            offset++
            val deltaCode = (header ushr 3) and 0x1F
            val state = header and 0x07
            val delta = if (deltaCode == 31) {
                if (offset + 2 > payload.size) throw IllegalArgumentException("DTC extended record truncated")
                val value = u16(payload, offset)
                offset += 2
                value
            } else deltaCode
            records.add(DtcCompactRecord(delta, state))
        }
        require(offset == payload.size) { "DTC compact payload has trailing bytes" }
        return records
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
