package com.c8t6.vvvf

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class StrategyModelsTest {
    private fun close(a: Double, b: Double, eps: Double = 1e-6) =
        assertTrue("期望 $b，实际 $a", kotlin.math.abs(a - b) < eps)

    @Test
    fun ratioLimitDefaultsMatchFirmwarePhysicalCeilings() {
        close(ratioLimitDefault("ASYNC", 0), 1.0)
        close(ratioLimitDefault("ASYNC", 2), 1.0)              // DPWM1
        close(ratioLimitDefault("ASYNC", 6), THI_SINE_GAIN)
        close(ratioLimitDefault("ASYNC", 7), THI_TRIANGLE_GAIN)
        close(ratioLimitDefault("ASYNC", 8), 1.0)          // DPWM3
        close(ratioLimitDefault("CHM"), 4.0 / kotlin.math.PI)
        close(ratioLimitDefault("DTC"), 1.2)
        close(ratioLimitDefault("SQUARE"), 1.0)
    }

    @Test
    fun thiLimitRoundTripsBetweenUiAndWire() {
        for (wf in listOf(6, 7)) {
            val ui = ratioLimitDefault("ASYNC", wf)
            val wire = ratioLimitToWire(ui, "ASYNC", wf)
            close(wire, 1.0)                                  // 固件原始 m 满调
            close(ratioLimitFromWire(wire, "ASYNC", wf), ui)
        }
        val chm = ratioLimitDefault("CHM")
        close(ratioLimitFromWire(ratioLimitToWire(chm, "CHM"), "CHM"), chm)
    }

    @Test
    fun waveformWireNamesRoundTrip() {
        assertEquals("THI_SIN", C8Protocol.waveformWireName(6))
        assertEquals("THI_TRI", C8Protocol.waveformWireName(7))
        assertEquals(6, C8Protocol.waveformIdFromWire("THI_SIN"))
        assertEquals(null, C8Protocol.waveformIdFromWire("未知"))
    }

    @Test
    fun bankWireNamesRoundTrip() {
        val banks = listOf(ChmBank(id = 40, name = "L2Chm9Alt1", anglesPerQuadrant = 9, segmentsPerHalf = 4))
        assertEquals("AUTO", bankWireName(65535, banks))
        assertEquals("L2Chm9Alt1", bankWireName(40, banks))
        assertEquals(40, bankIdFromWireName("L2Chm9Alt1", banks))
        assertEquals(65535, bankIdFromWireName("AUTO", banks))
        assertEquals(null, bankIdFromWireName("不存在", banks))
        assertEquals("CP15", bankWireName(COMPUTED_BANK_BASE, banks))
    }

    @Test
    fun protocolLineCarriesRealLimitInsteadOfSerializationCeiling() {
        val seg = StrategySegment(
            mode = "ASYNC", frequencyStartHz = 0.0, frequencyEndHz = 50.0,
            ratioStart = 0.0, ratioEnd = 1.0, waveformId = 0,
            ratioLimit = ratioLimitDefault("ASYNC", 0))
        val fields = seg.toProtocolLine("ASEG", 0, emptyList()).split(',')
        // ASYNC/AUTO: tag,index,mode,fs,fe,carrier,cs,ce,exp,wave,AUTO,start,end,rexp,limit,comp,random
        assertEquals("SPWM", fields[9])
        close(fields[14].toDouble() / 1_000_000.0, 1.0)

        val thi = seg.copy(waveformId = 6, ratioLimit = THI_SINE_GAIN)
        val thiFields = thi.toProtocolLine("ASEG", 0, emptyList()).split(',')
        assertEquals("THI_SIN", thiFields[9])
        close(thiFields[14].toDouble() / 1_000_000.0, 1.0)
        close(StrategySegment.parseProtocolLine(thiFields.joinToString(","), emptyList()).ratioLimit, THI_SINE_GAIN)
    }

    @Test
    fun squareChopBlockSurvivesParseAndSerialize() {
        // 固件回显：频率字段后是续流方式名 + 斩波块 + 调制比块
        // （同步斩波 N 为每步脉冲数，纯六步 = SYNC,1；调制比就是占空比 D = m）。
        val line = "ASEG,3,SQUARE,750,6000,DIODE,SYNC,1,FIXED,1000000,1000000,0,HFI,0,3500,200000,0,0"
        val seg = StrategySegment.parseProtocolLine(line, emptyList())
        assertEquals("DIODE", seg.squarePwmWire)
        assertEquals(listOf("SYNC", "1"), seg.squareChopFields)
        close(seg.ratioFixed, 1.0)
        assertEquals(line, seg.toProtocolLine("ASEG", 3, emptyList()))

        // 异步斩波两种形式：恒定频率只有一段，随基波变化带三个参数。
        val fixedLine = "ASEG,3,SQUARE,750,6000,SYNC_RECT,ASYNC,240000,FIXED,1000000,1000000,0,0,HFI,0,3500,200000,0,0"
        val fixedSeg = StrategySegment.parseProtocolLine(fixedLine, emptyList())
        assertEquals("SYNC_RECT", fixedSeg.squarePwmWire)
        assertEquals(listOf("ASYNC", "240000"), fixedSeg.squareChopFields)
        assertEquals(fixedLine, fixedSeg.toProtocolLine("ASEG", 3, emptyList()))

        val slopeLine = "ASEG,3,SQUARE,750,6000,THREE_PHASE,ASYNC,120000,240000,1000,FIXED,1000000,1000000,0,1,5000,100000,HFI,0,3500,200000,0,0"
        val slopeSeg = StrategySegment.parseProtocolLine(slopeLine, emptyList())
        assertEquals("THREE_PHASE", slopeSeg.squarePwmWire)
        assertEquals(listOf("ASYNC", "120000", "240000", "1000"), slopeSeg.squareChopFields)
        assertEquals(slopeLine, slopeSeg.toProtocolLine("ASEG", 3, emptyList()))

        // 无斩波块布局：出线带默认续流名。
        val legacyLine = "ASEG,3,SQUARE,750,6000,HFI,0,3500,200000,0,0"
        val legacy = StrategySegment.parseProtocolLine(legacyLine, emptyList())
        assertTrue(legacy.squareChopFields.isEmpty())
        assertEquals("ASEG,3,SQUARE,750,6000,DIODE,HFI,0,3500,200000,0,0",
            legacy.toProtocolLine("ASEG", 3, emptyList()))

        // 无斩波块 + 调制比块：不能把 FIXED 误当成斩波频率。
        val legacyRatio = StrategySegment.parseProtocolLine(
            "ASEG,3,SQUARE,750,6000,DIODE,FIXED,800000,1000000,0,HFI,0,3500,200000,0,0", emptyList())
        assertTrue(legacyRatio.squareChopFields.isEmpty())
        close(legacyRatio.ratioFixed, 0.8)
    }

    @Test
    fun dtcCurvesFollowFirmwareShapeFormula() {
        close(dtcFrequencyLoopWidthUs(0.0, 1.0, 3.0, 1.0, 3.0, 1.0), 1.0)
        close(dtcFrequencyLoopWidthUs(2.0, 1.0, 3.0, 1.0, 3.0, 1.0), 2.0)
        close(dtcFrequencyLoopWidthUs(3.0, 1.0, 3.0, 1.0, 3.0, 1.0), 3.0)
        close(dtcFrequencyLoopWidthUs(5.0, 1.0, 3.0, 1.0, 3.0, 1.0), 3.0)  // 上限钳位

        close(dtcRatioGain(0.0, 0.0, 1.2, 1.0, 1.0, 2.0), 1.0)
        close(dtcRatioGain(1.2, 0.0, 1.2, 1.0, 1.0, 2.0), 2.0)
        close(dtcRatioGain(2.0, 0.0, 1.2, 1.0, 1.0, 2.0), 2.0)
    }

    @Test
    fun dtcBandLimitMatches44100HzClockBudget() {
        val seg = StrategySegment(mode = "DTC", frequencyStartHz = 0.0,
            frequencyEndHz = DTC_MAX_FUNDAMENTAL_HZ)
        assertTrue(seg.runCatching {
            toProtocolLine("ASEG", 0, emptyList())
        }.isSuccess)
        val tooHigh = StrategySegment(mode = "DTC", frequencyStartHz = 0.0,
            frequencyEndHz = DTC_MAX_FUNDAMENTAL_HZ + 1.0)
        assertTrue(tooHigh.runCatching {
            toProtocolLine("ASEG", 0, emptyList())
        }.isFailure)
    }
}