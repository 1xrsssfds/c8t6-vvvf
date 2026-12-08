package com.c8t6.vvvf

import java.io.ByteArrayOutputStream
import kotlin.math.roundToInt

object C8Protocol {
    const val HELLO = "HELLO,C8T6_VVVF,READY"
    val BAUD_RATES = listOf(9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
    const val SCALE_FREQ = 10
    const val SCALE_RATIO = 1_000_000
    const val SCALE_EXP = 1_000
    // Must stay equal to MODIFIY_PARAMETER_CAPACITY / MODIFIY_CASCADE_TIER_CAPACITY
    // in Core/Inc/modifiy.h; the firmware stores every segment three times
    // (acceleration set + deceleration set + UART staging buffer).
    const val MAX_SEGMENTS = 16
    const val MAX_CASCADE_TIERS = 8

    // Binary waveform stream frame types (must match Core/Src/usart2_io.c / protocol_utils.py).
    const val WAVE_STREAM_MAGIC_0 = 0xA5
    const val WAVE_STREAM_MAGIC_1 = 0x5A
    const val WAVE_STREAM_TYPE_PWM = 1
    const val WAVE_STREAM_TYPE_EVENT = 2
    const val WAVE_STREAM_TYPE_DTC_COMPACT = 3
    const val WAVE_STREAM_TYPE_RESET = 0x7F

    data class WavePacket(val type: Int, val sequence: Int, val count: Int, val dropped: Int, val payload: ByteArray)

    fun crc16(data: ByteArray, start: Int = 0, endExclusive: Int = data.size): Int {
        var crc = 0xFFFF
        for (i in start until endExclusive) {
            crc = crc xor ((data[i].toInt() and 0xFF) shl 8)
            repeat(8) { crc = if ((crc and 0x8000) != 0) ((crc shl 1) xor 0x1021) and 0xFFFF else (crc shl 1) and 0xFFFF }
        }
        return crc
    }

    /** Incremental mixed ASCII/binary decoder. Unknown or corrupt frames are resynchronized byte by byte. */
    class StreamDecoder {
        private val pending = ByteArrayOutputStream()
        private val asciiLine = ByteArrayOutputStream()
        /** Diagnostic counter for corrupt frames (link-quality troubleshooting). */
        @Volatile var crcFailures = 0L
            private set
        @Synchronized fun reset() { pending.reset(); asciiLine.reset(); crcFailures = 0L }
        @Synchronized fun feed(data: ByteArray, length: Int, onLine: (String) -> Unit, onWave: (WavePacket) -> Unit) {
            pending.write(data, 0, length)
            var bytes = pending.toByteArray()
            var pos = 0
            while (pos < bytes.size) {
                val current = bytes[pos].toInt() and 0xFF
                if (current == WAVE_STREAM_MAGIC_0) {
                    if (pos + 1 >= bytes.size) break
                    if ((bytes[pos + 1].toInt() and 0xFF) == WAVE_STREAM_MAGIC_1) {
                        if (bytes.size - pos < 8) break
                        val type = bytes[pos + 2].toInt() and 0xFF
                        val count = bytes[pos + 5].toInt() and 0xFF
                        var incompleteCompactFrame = false
                        val payloadSize = when (type) {
                            WAVE_STREAM_TYPE_PWM -> if (count in 1..32) count * 5 else -1
                            WAVE_STREAM_TYPE_EVENT -> if (count in 1..64) count * 2 else -1
                            WAVE_STREAM_TYPE_DTC_COMPACT -> if (count in 1..64) {
                                var cursor = pos + 8
                                repeat(count) {
                                    if (cursor >= bytes.size) {
                                        incompleteCompactFrame = true
                                    } else if (!incompleteCompactFrame) {
                                        val deltaCode = (bytes[cursor].toInt() ushr 3) and 0x1F
                                        val recordSize = if (deltaCode == 31) 3 else 1
                                        if (cursor + recordSize > bytes.size) incompleteCompactFrame = true
                                        else cursor += recordSize
                                    }
                                }
                                if (incompleteCompactFrame) -1 else cursor - (pos + 8)
                            } else -1
                            WAVE_STREAM_TYPE_RESET -> if (count == 1) 1 else -1
                            else -> -1
                        }
                        if (incompleteCompactFrame) break
                        if (payloadSize < 0) { pos++; continue }
                        val frameSize = 10 + payloadSize
                        if (bytes.size - pos < frameSize) break
                        val crcOffset = pos + 8 + payloadSize
                        val expected = (bytes[crcOffset].toInt() and 0xFF) or ((bytes[crcOffset + 1].toInt() and 0xFF) shl 8)
                        val actual = crc16(bytes, pos + 2, crcOffset)
                        if (actual != expected) { crcFailures++; pos++; continue }
                        val seq = (bytes[pos + 3].toInt() and 0xFF) or ((bytes[pos + 4].toInt() and 0xFF) shl 8)
                        val dropped = (bytes[pos + 6].toInt() and 0xFF) or ((bytes[pos + 7].toInt() and 0xFF) shl 8)
                        if (asciiLine.size() > 0) {
                            // A binary frame must never be concatenated with an ASCII reply.
                            asciiLine.reset()
                        }
                        onWave(WavePacket(type, seq, count, dropped, bytes.copyOfRange(pos + 8, crcOffset)))
                        pos += frameSize
                        continue
                    }
                    asciiLine.write(current)
                    pos++
                    continue
                }
                if (current == 10 || current == 13) {
                    val line = asciiLine.toByteArray().toString(Charsets.US_ASCII).trim()
                    asciiLine.reset()
                    if (line.isNotEmpty()) onLine(line)
                    pos++
                    continue
                }
                if (current in 32..126) asciiLine.write(current)
                // Non-printable UART noise outside a frame is discarded.
                pos++
            }
            if (pos > 0) bytes = bytes.copyOfRange(pos, bytes.size)
            if (bytes.size > 8192) {
                // A single corrupt frame can stall parsing until the buffer
                // overflows. Keep 4 KiB and re-anchor on the last plausible
                // magic instead of discarding 7 KiB wholesale - an abrupt
                // truncation used to throw away several intact frames and turn
                // one CRC error into a long acquisition gap.
                var sync = bytes.size - 4096
                var i = bytes.size - 2
                while (i >= sync) {
                    if ((bytes[i].toInt() and 0xFF) == WAVE_STREAM_MAGIC_0 &&
                        (bytes[i + 1].toInt() and 0xFF) == WAVE_STREAM_MAGIC_1) {
                        sync = i
                        break
                    }
                    i--
                }
                bytes = bytes.copyOfRange(sync, bytes.size)
                asciiLine.reset()
            }
            pending.reset()
            pending.write(bytes)
            if (asciiLine.size() > 4096) asciiLine.reset()
        }
    }

    /**
     * One DTC compact waveform record: an 8 µs delta and the U/V/W gate state.
     *
     * Legacy type-3 frames (older DTC firmware; current DTC uses type-2 EVENT)
     * pack each switching edge as a single byte whose high 5 bits are the 8 µs
     * delta-code and low 3 bits are the three-phase gate state. A delta-code of
     * 31 escapes to a following little-endian uint16 delta (also in 8 µs units).
     * This mirrors [SignalViews.processDtcCompact] and the PC host's
     * `_iter_dtc_compact_records`, and is exposed here so the decode is
     * unit-testable independently of the scope view.
     */
    data class DtcCompactRecord(val deltaTicks8us: Int, val state: Int)

    fun decodeDtcCompactRecords(payload: ByteArray, count: Int): List<DtcCompactRecord> {
        val out = mutableListOf<DtcCompactRecord>()
        var offset = 0
        repeat(count) {
            if (offset >= payload.size) throw IllegalArgumentException("DTC compact payload truncated")
            val header = payload[offset].toInt() and 0xFF
            offset += 1
            val deltaCode = (header ushr 3) and 0x1F
            val state = header and 0x07
            val deltaTicks = if (deltaCode == 31) {
                if (offset + 2 > payload.size) throw IllegalArgumentException("DTC extended record truncated")
                val value = (payload[offset].toInt() and 0xFF) or
                    ((payload[offset + 1].toInt() and 0xFF) shl 8)
                offset += 2
                value
            } else deltaCode
            out.add(DtcCompactRecord(deltaTicks, state))
        }
        if (offset != payload.size) throw IllegalArgumentException("DTC compact payload has trailing bytes")
        return out
    }

    /**
     * Calculate the displayed voltage ratio locally on Android.
     *
     * The STM32 protocol deliberately carries only the raw modulation ratio
     * (m), mode ID and waveform ID. It never sends a voltage percentage.
     * SPWM sine is the 1.000 (100%) reference; SVPWM-equivalent THI_SINE,
     * square-wave and CHM rules are applied by this Android client.
     */
    fun displayVoltageRatio(modeId: Int, rawModulationRatio: Double, waveformId: Int): Double {
        val m = if (rawModulationRatio.isFinite()) rawModulationRatio.coerceAtLeast(0.0) else 0.0
        return when {
            modeId == 3 -> m                             // Square: modulation ratio is the chopping duty itself (m = D; m = 1 with N = 1 is pure six-step).
            modeId == 2 || modeId == 5 -> m              // CHM / DTC: expose commanded m.
            waveformId == 6 -> m * (2.0 / kotlin.math.sqrt(3.0)) // THI_SINE / SVPWM-equivalent.
            waveformId == 7 -> m * (6.0 / 7.0)          // THI_TRIANGLE reference gain.
            else -> m                                    // SPWM and DPWM variants.
        }
    }

    fun telemetry(line: String): DoubleArray? {
        val fields = line.split(',')
        if (fields.size != 10) return null
        val values = fields.map { it.trim().toDoubleOrNull() ?: return null }
        if (values.any { !it.isFinite() }) return null
        return values.toDoubleArray()
    }

    fun deadtimeNsToUs(ns: Long): Double = ns / 1000.0

    fun usToDtg(microseconds: Double, timerHz: Long = 72_000_000L): Pair<Int, Double> {
        require(microseconds.isFinite() && microseconds >= 0.0)
        val exactTicks = microseconds * timerHz / 1_000_000.0
        val ticks = kotlin.math.ceil(exactTicks - timerHz / 2_000_000_000.0 - 1e-12).toInt()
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

    fun estimateTrainSpeedKmh(frequencyHz: Double, poleCount: Int, slipPercent: Double,
                              driveTeeth: Int, drivenTeeth: Int, wheelDiameterM: Double): Double {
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
