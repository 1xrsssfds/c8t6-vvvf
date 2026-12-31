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
    fun dtcProtocolRoundTripsFiveColumnConfig() {
        val seg = StrategySegment(mode = "DTC", frequencyStartHz = 0.0, frequencyEndHz = 100.0)
        val line = seg.toProtocolLine("ASEG", 0, emptyList())
        val fields = line.split(',')
        val dtcIndex = fields.indexOf("DTCFG")
        assertTrue(dtcIndex > 0)
        assertEquals(
            listOf("DTCFG", "0", "18", "5000", "0", "1000"),
            fields.subList(dtcIndex, dtcIndex + 6)
        )
        val parsed = StrategySegment.parseProtocolLine(line, emptyList())
        assertEquals(0, parsed.dtcModel)
        assertEquals(18, parsed.dtcEdges)
        close(parsed.dtcBandHz, 500.0)
        assertEquals(0, parsed.dtcClassicMod)
        close(parsed.dtcJitter, 1.0)
        assertEquals(line, parsed.toProtocolLine("ASEG", 0, emptyList()))

        val custom = seg.copy(
            dtcModel = DTC_MODEL_TIGHT, dtcEdges = DTC_EDGES_6,
            dtcBandHz = 750.0, dtcClassicMod = DTC_CLASSIC_MOD_CLASSIC, dtcJitter = 0.25
        )
        val customLine = custom.toProtocolLine("ASEG", 0, emptyList())
        // 经典调制比模式的行在 DTCFG 后附加调制比块（默认 AUTO 曲线）。
        assertTrue(customLine.substringAfter("DTCFG").contains(",AUTO,"))
        assertEquals(customLine, StrategySegment.parseProtocolLine(customLine, emptyList())
            .toProtocolLine("ASEG", 0, emptyList()))

        // 旧版固件行：第 3 列整数 Hz、第 4 列满调制基频×10，按 V/f 自动兼容。
        val legacy = StrategySegment.parseProtocolLine(
            "ASEG,0,DTC,0,1000,DTCFG,0,18,500,680,1000", emptyList())
        close(legacy.dtcBandHz, 500.0)
        assertEquals(DTC_CLASSIC_MOD_AUTO, legacy.dtcClassicMod)
    }

    @Test
    fun dtcRangeValidationRejectsInvalidParameters() {
        fun fails(segment: StrategySegment): Boolean =
            segment.copy(mode = "DTC", frequencyStartHz = 0.0, frequencyEndHz = 100.0)
                .runCatching { toProtocolLine("ASEG", 0, emptyList()) }.isFailure
        val base = StrategySegment()
        assertTrue(fails(base.copy(dtcModel = 2)))
        assertTrue(fails(base.copy(dtcEdges = 12)))
        assertTrue(fails(base.copy(dtcBandHz = 0.0)))
        assertTrue(fails(base.copy(dtcBandHz = 5000.1)))
        assertTrue(fails(base.copy(dtcClassicMod = 2)))
        assertTrue(fails(base.copy(dtcJitter = 1.8)))
        // 放宽后的边界值可用：0.1 Hz 与 5000.0 Hz。
        assertTrue(!fails(base.copy(dtcBandHz = 0.1)))
        assertTrue(!fails(base.copy(dtcBandHz = 5000.0)))
    }

    @Test
    fun dscBoundaryTrajectoryMatchesFirmwareEntryPartition() {
        val v18 = DscGeometry.buildTrajectory(DTC_EDGES_18)
        assertEquals(18, v18.size)
        val range18 = DscGeometry.radiusRange(DTC_EDGES_18)
        close(range18.first, 0.9584, 1e-3)
        close(range18.second, 1.0680, 1e-3)

        val v6 = DscGeometry.buildTrajectory(DTC_EDGES_6)
        assertEquals(6, v6.size)
        val range6 = DscGeometry.radiusRange(DTC_EDGES_6)
        close(range6.first, 1.0, 1e-4)
        close(range6.second, 2.0 / kotlin.math.sqrt(3.0), 1e-4)
    }

    @Test
    fun dtcFrequencyLimitFollowsGlobalFundamentalLimit() {
        val seg = StrategySegment(mode = "DTC", frequencyStartHz = 0.0,
            frequencyEndHz = 20_000.0)
        assertTrue(seg.runCatching {
            toProtocolLine("ASEG", 0, emptyList())
        }.isSuccess)
        val tooHigh = StrategySegment(mode = "DTC", frequencyStartHz = 0.0,
            frequencyEndHz = 20_000.1)
        assertTrue(tooHigh.runCatching {
            toProtocolLine("ASEG", 0, emptyList())
        }.isFailure)
    }
}