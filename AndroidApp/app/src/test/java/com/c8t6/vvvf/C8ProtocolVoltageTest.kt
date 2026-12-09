package com.c8t6.vvvf

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.sqrt

class C8ProtocolVoltageTest {
    @Test fun spwmSineIsThe100PercentReference() {
        assertEquals(1.0, C8Protocol.displayVoltageRatio(0, 1.0, 0), 1e-9)
    }

    @Test fun thiSineShowsSvpwmEquivalentGain() {
        assertEquals(2.0 / sqrt(3.0), C8Protocol.displayVoltageRatio(0, 1.0, 6), 1e-9)
    }

    @Test fun squareFollowsReportedModulationRatio() {
        // 方波上报的调制比就是斩波占空比本身：m = D；m=1 且 N=1 为纯六步。
        assertEquals(1.273, C8Protocol.displayVoltageRatio(3, 1.273, 0), 1e-9)
        assertEquals(0.6365, C8Protocol.displayVoltageRatio(3, 0.6365, 0), 1e-9)
        assertEquals(0.0, C8Protocol.displayVoltageRatio(3, -1.0, 0), 1e-9)
    }

    @Test fun switchAngleShowsActualModulationRatio() {
        assertEquals(1.2, C8Protocol.displayVoltageRatio(2, 1.2, 0), 1e-9)
    }

    @Test fun dpwmVariantsKeepFundamentalRatio() {
        for (waveform in listOf(1, 2, 3, 4, 5, 8)) {
            assertEquals(1.0, C8Protocol.displayVoltageRatio(0, 1.0, waveform), 1e-9)
        }
    }

    @Test fun nonFiniteInputIsSafe() {
        assertEquals(0.0, C8Protocol.displayVoltageRatio(0, Double.NaN, 0), 0.0)
    }
}
