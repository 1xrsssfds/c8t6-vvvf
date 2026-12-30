package com.c8t6.vvvf

import kotlin.math.PI
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sqrt

/**
 * Strategy models and the ASCII parameter codec shared with the PC host.
 *
 * Wire fields are signed 32-bit integers scaled by 1e6. The UI always shows
 * an equivalent voltage ratio; the firmware stores the raw modulation index.
 * Conversion between the two is confined to ratioLimitToWire/FromWire.
 */
const val MODULATION_RATIO_WIRE_MAX_SCALED = 2_147_483_000
const val MODULATION_RATIO_WIRE_MAX = MODULATION_RATIO_WIRE_MAX_SCALED / 1_000_000.0

val THI_SINE_GAIN = 2.0 / sqrt(3.0)
val THI_TRIANGLE_GAIN = 74099.0 / 32768.0
val SWITCHANGLE_RATIO_LIMIT = 4.0 / PI
const val DTC_RATIO_LIMIT = 1.2

fun ratioLimitDefault(mode: String, waveformId: Int = C8Protocol.WAVE_SPWM): Double = when (mode) {
    "ASYNC", "SYNC" -> when (waveformId) {
        C8Protocol.WAVE_THI_SINE -> THI_SINE_GAIN
        C8Protocol.WAVE_THI_TRIANGLE -> THI_TRIANGLE_GAIN
        else -> 1.0
    }
    "CHM", "CASCADE" -> SWITCHANGLE_RATIO_LIMIT
    "DTC" -> DTC_RATIO_LIMIT
    "SQUARE" -> 1.0
    else -> 1.0
}

fun ratioLimitToWire(limit: Double, mode: String, waveformId: Int = C8Protocol.WAVE_SPWM): Double =
    if (mode == "ASYNC" || mode == "SYNC") {
        when (waveformId) {
            C8Protocol.WAVE_THI_SINE -> limit / THI_SINE_GAIN
            C8Protocol.WAVE_THI_TRIANGLE -> limit / THI_TRIANGLE_GAIN
            else -> limit
        }
    } else limit

fun ratioLimitFromWire(raw: Double, mode: String, waveformId: Int = C8Protocol.WAVE_SPWM): Double =
    if (mode == "ASYNC" || mode == "SYNC") {
        when (waveformId) {
            C8Protocol.WAVE_THI_SINE -> raw * THI_SINE_GAIN
            C8Protocol.WAVE_THI_TRIANGLE -> raw * THI_TRIANGLE_GAIN
            else -> raw
        }
    } else raw

// ----- DTC scheduling and curves -----

const val DTC_CONTROL_HZ = 44_100
const val DTC_MAX_FUNDAMENTAL_HZ = 400.0
const val DTC_LOOP_WIDTH_DEFAULT_US = 1.1
const val DTC_MPOW_X2_DEFAULT = 1.2

/** Firmware shape_q15(t, a): exponent is supplied x1000. */
fun dtcShapeGain(t: Double, exponent: Double): Double =
    t.coerceIn(0.0, 1.0).pow(exponent.coerceIn(0.05, 8.0))

/** W(f) = Y1 + (Y2 - Y1) * ((f - fs)/(fe - fs))^exp, in microseconds. */
fun dtcFrequencyLoopWidthUs(
    freqHz: Double, segStartHz: Double, segEndHz: Double,
    y1: Double, y2: Double, exp: Double
): Double {
    val t = if (segEndHz > segStartHz)
        ((freqHz - segStartHz) / (segEndHz - segStartHz)).coerceIn(0.0, 1.0)
    else 0.0
    return y1 + (y2 - y1) * dtcShapeGain(t, exp)
}

/** G(m) = Y1 + (Y2 - Y1) * ((m - X1)/(X2 - X1))^A; final width = W * G. */
fun dtcRatioGain(m: Double, x1: Double, x2: Double, a: Double, y1: Double, y2: Double): Double {
    val t = if (x2 > x1) (m - x1) / (x2 - x1) else 0.0
    return y1 + (y2 - y1) * dtcShapeGain(t, a)
}

// ----- Computed switching-angle strategies (CP / EP) -----

const val COMPUTED_BANK_BASE = 4
val COMPUTED_BANK_NAMES = listOf(
    "CP15", "CP13", "CP11", "CP9", "CP7", "CP5", "CP3",
    "EP9", "EP7", "EP5", "EP3"
)
const val BANK_FAMILY_LOOKUP = "查表策略 (L2CHM)"
const val BANK_FAMILY_CP = "CP"
const val BANK_FAMILY_EP = "EP"
val BANK_FAMILIES = listOf(BANK_FAMILY_LOOKUP, BANK_FAMILY_CP, BANK_FAMILY_EP)

fun computedBankName(bankId: Int): String? = COMPUTED_BANK_NAMES.getOrNull(bankId - COMPUTED_BANK_BASE)

fun bankFamilyOf(bankId: Int): String = when {
    computedBankName(bankId) == null -> BANK_FAMILY_LOOKUP
    bankId - COMPUTED_BANK_BASE < 7 -> BANK_FAMILY_CP
    else -> BANK_FAMILY_EP
}

/** bank ID 转线协议名：65535 为 AUTO，计算型用固定名，其余查目录。 */
fun bankWireName(bankId: Int, banks: List<ChmBank>): String {
    if (bankId == 65535) return "AUTO"
    computedBankName(bankId)?.let { return it }
    return banks.firstOrNull { it.id == bankId }?.name ?: bankId.toString()
}

/** 线协议 bank 名转 ID：AUTO 为 65535，计算型与目录名反查；未知返回 null。 */
fun bankIdFromWireName(name: String, banks: List<ChmBank>): Int? {
    val text = name.trim()
    if (text == "AUTO" || text == "65535") return 65535
    COMPUTED_BANK_NAMES.forEachIndexed { index, computed ->
        if (computed.equals(text, ignoreCase = true)) return COMPUTED_BANK_BASE + index
    }
    return banks.firstOrNull { it.name.equals(text, ignoreCase = true) }?.id
}

// ----- DTC 磁链轨迹：对外开放六边形/十八边形/圆形，内核保留 12c+6 通用构造 -----

const val DTC_EDGES_AUTO = 0
const val DTC_EDGES_CIRCLE = 1          // 圆形轨迹的线协议边数编码
val DTC_EDGES_CHOICES = listOf(6, 18, DTC_EDGES_CIRCLE)
val DTC_GEOMETRY_MODE_LABELS = listOf("固定边数")

fun dtcEdgesValid(edges: Int): Boolean =
    edges == DTC_EDGES_CIRCLE || edges == 6 || edges == 18

fun dtcEdgesText(edges: Int): String = if (edges == DTC_EDGES_CIRCLE) "圆" else edges.toString()

fun dtcEdgesFromText(text: String?): Int = when (text?.trim()) {
    "6" -> 6
    "圆", "圆形", DTC_EDGES_CIRCLE.toString() -> DTC_EDGES_CIRCLE
    else -> 18
}

// DTCGEONORM 第 4 字段：shape = edges * 2 + (1/f 钳位 ? 1 : 0)
fun dtcShapeEncode(edges: Int, ratioLimit1F: Boolean): Int =
    edges * 2 + if (ratioLimit1F) 1 else 0

fun dtcShapeDecode(shape: Int): Pair<Int, Boolean> = (shape shr 1) to (shape and 1 != 0)

/** 线协议模式令牌归一化：SWAngle 与 CHM 表示同一调制模式。 */
fun normalizeModeToken(token: String): String = if (token == "SWAngle") "CHM" else token

data class ChmBank(
    val id: Int,
    val name: String,
    val anglesPerQuadrant: Int,
    val segmentsPerHalf: Int,
    val modulationMin: Double = 0.0,
    val modulationMax: Double = 1.0
)

data class CascadeTier(
    var ratioMin: Double = 0.0,
    var ratioMax: Double = 0.507,
    var mode: String = "ASYNC",
    var carrierMode: String = "FIXED",
    var carrierFixed: Double = 450.0,
    var carrierStart: Double = 100.0,
    var carrierEnd: Double = 450.0,
    var carrierExponent: Double = 1.0,
    var waveformId: Int = C8Protocol.WAVE_SPWM,
    var syncRatio: Int = 15,
    var bankId: Int = 65535,
    var randomEnabled: Boolean = false,
    var randomRangeHz: Double = 20.0,
    var randomIntervalMs: Double = 100.0,
    var hfiEnabled: Boolean = false,
    var hfiFrequencyHz: Double = 350.0,
    var hfiAmplitude: Double = 0.2,
    var hfiHarmonic: Boolean = false,
    var hfiAmplitudeProportional: Boolean = false
) {
    fun toProtocol(
        group: String,
        globalIndex: Int,
        parentIndex: Int,
        localIndex: Int,
        banks: List<ChmBank>
    ): String {
        require(group == "A" || group == "D")
        require(ratioMin >= 0.0 && ratioMin.isFinite() && ratioMin < ratioMax &&
            ratioMax.isFinite() && ratioMax <= MODULATION_RATIO_WIRE_MAX) {
            "级联调制比区间必须满足 0 ≤ 下限 < 上限且在通信数值范围内"
        }
        val cm = if (carrierMode == "FIXED") "FIXED" else "AUTO"
        val (carrierStartX10, carrierEndX10, carrierExpX1000) = if (mode == "ASYNC") {
            if (cm == "FIXED") {
                val value = scale(carrierFixed, 10, "固定载波")
                Triple(value, value, 1000)
            } else {
                Triple(
                    scale(carrierStart, 10, "载波起点"),
                    scale(carrierEnd, 10, "载波终点"),
                    scale(carrierExponent, 1000, "载波指数")
                )
            }
        } else {
            val value = scale(carrierFixed, 10, "载波")
            Triple(value, value, 1000)
        }
        require(carrierStartX10 in 1..1_000_000 && carrierEndX10 in 1..1_000_000 &&
            carrierExpX1000 in 1..100_000) { "载波参数超出范围" }
        require(mode != "SYNC" || syncRatio in 2..65535) { "同步载波比必须在 2～65535" }
        require(mode != "CHM" || bankId == 65535 || bankId in banks.map { it.id }.toSet()) {
            "开关角策略 ID 不在当前 poly_model 策略表中"
        }

        val randomOn = mode == "ASYNC" && randomEnabled
        val randomAmp = if (randomOn) scale(randomRangeHz, 10, "随机幅度") else 0
        val randomInterval = if (randomOn) scale(randomIntervalMs, 1000, "随机间隔") else 100000
        require(!randomOn || (randomAmp in 0..199999 && randomInterval in 50..65_535_000)) {
            "随机载波参数超出范围"
        }

        val fields = mutableListOf(
            "PARAM", "CASCADE", group, globalIndex.toString(), parentIndex.toString(),
            localIndex.toString(),
            scale(ratioMin, 1_000_000, "级联调制比下限").toString(),
            scale(ratioMax, 1_000_000, "级联调制比上限").toString(),
            mode,
            if (mode == "ASYNC" || mode == "SYNC") C8Protocol.waveformWireName(waveformId) else "SPWM",
            cm, carrierStartX10.toString(), carrierEndX10.toString(), carrierExpX1000.toString(),
            syncRatio.toString(), bankWireName(bankId, banks), if (randomOn) "1" else "0",
            randomAmp.toString(), randomInterval.toString()
        )
        fields += hfiFields(
            hfiEnabled && mode == "ASYNC", hfiFrequencyHz, hfiAmplitude,
            hfiHarmonic, hfiAmplitudeProportional
        )
        return fields.joinToString(",")
    }

    companion object {
        fun fromProtocol(fields: List<String>, banks: List<ChmBank>): CascadeTier {
            require(fields.size == 19 || fields.size == 25)
            require(fields[0] == "PARAM" && fields[1] == "CASCADE")
            val tier = CascadeTier(
                ratioMin = fields[6].toDouble() / 1_000_000.0,
                ratioMax = fields[7].toDouble() / 1_000_000.0,
                mode = normalizeModeToken(fields[8]),
                waveformId = C8Protocol.waveformIdFromWire(fields[9]) ?: C8Protocol.WAVE_SPWM,
                carrierMode = fields[10],
                carrierStart = fields[11].toDouble() / 10.0,
                carrierEnd = fields[12].toDouble() / 10.0,
                carrierExponent = fields[13].toDouble() / 1000.0,
                carrierFixed = fields[11].toDouble() / 10.0,
                syncRatio = fields[14].toInt(),
                bankId = bankIdFromWireName(fields[15], banks) ?: 65535,
                randomEnabled = fields[16] == "1",
                randomRangeHz = fields[17].toDouble() / 10.0,
                randomIntervalMs = fields[18].toDouble() / 1000.0
            )
            if (fields.size == 25) {
                require(fields[19] == "HFI")
                tier.hfiEnabled = fields[20] == "1"
                tier.hfiFrequencyHz = fields[21].toDouble() / 10.0
                tier.hfiAmplitude = fields[22].toDouble() / 1_000_000.0
                tier.hfiHarmonic = fields[23] == "1"
                tier.hfiAmplitudeProportional = fields[24] == "1"
            }
            return tier
        }
    }
}

data class StrategySegment(
    var mode: String = "ASYNC",
    var frequencyStartHz: Double = 0.0,
    var frequencyEndHz: Double = 1.5,
    var carrierMode: String = "AUTO",
    var carrierFixedHz: Double = 100.0,
    var carrierStartHz: Double = 100.0,
    var carrierEndHz: Double = 100.0,
    var carrierExponent: Double = 1.0,
    var waveformId: Int = C8Protocol.WAVE_SPWM,
    var ratioMode: String = "AUTO",
    var ratioFixed: Double = 0.0,
    var ratioStart: Double = 0.0,
    var ratioEnd: Double = 0.024532,
    var ratioExponent: Double = 1.0,
    var ratioLimit: Double = ratioLimitDefault("ASYNC", C8Protocol.WAVE_SPWM),
    var compensation: Double = 0.0,
    var randomEnabled: Boolean = false,
    var randomRangeHz: Double = 20.0,
    var randomIntervalMs: Double = 100.0,
    var hfiEnabled: Boolean = false,
    var hfiFrequencyHz: Double = 350.0,
    var hfiAmplitude: Double = 0.2,
    var hfiHarmonic: Boolean = false,
    var hfiAmplitudeProportional: Boolean = false,
    var syncRatio: Int = 15,
    var bankId: Int = 65535,
    val cascadeTiers: MutableList<CascadeTier> = mutableListOf(),

    var dtcLoopWidthSource: String = "FIXED_LOOP_WIDTH_MICROSECONDS",
    var dtcLoopWidthMicroseconds: Double = DTC_LOOP_WIDTH_DEFAULT_US,
    var dtcLoopWidthSmoothingEnabled: Boolean = false,
    var dtcLoopWidthLowPassEnabled: Boolean = true,
    var dtcLoopWidthSampleHoldEnabled: Boolean = true,
    var dtcLoopWidthVariableDelayEnabled: Boolean = false,
    var dtcLoopWidthDelayMode: String = "MODULATION",
    var dtcLoopWidthDelaySeconds: Double = 0.1,
    var dtcLoopWidthLowPassSeconds: Double = 0.3,
    var dtcLoopWidthUpdatesPerSecond: Int = 4,
    var dtcGeometryMode: Int = 0,
    var useDtcLoopWidthCurve: Boolean = false,
    var dtcLoopWidthCurveY1: Double = 1.1,
    var dtcLoopWidthCurveY2: Double = 1.1,
    var dtcLoopWidthCurveExponent: Double = 1.0,
    var useDTCLoopWidthMPow: Boolean = false,
    var dtcLoopWidthMPowA: Double = 1.0,
    var dtcLoopWidthMPowX1: Double = 0.0,
    var dtcLoopWidthMPowX2: Double = DTC_MPOW_X2_DEFAULT,
    var dtcLoopWidthMPowY1: Double = 1.0,
    var dtcLoopWidthMPowY2: Double = 1.0,
    var dtcPrewarmEnabled: Boolean = false,
    var dtcFoldAngleDeg: Double = 10.0,
    var dtcFluxRadiusNorm: Double = 1.0,
    var dtcEdges: Int = 18,
    var dtcRatioLimit1F: Boolean = false,
    var dtcFluxTrackLimit: Int = 633300,

    var chmBankFamily: String = BANK_FAMILY_LOOKUP,
    var chmEpEdgeDeg: Int = 12,

    var squarePwmWire: String = C8Protocol.SQUARE_PWM_WIRE_DEFAULT,
    var squareChopFields: MutableList<String> = mutableListOf(),
    var squareRandomFields: MutableList<String> = mutableListOf()
) {
    fun ratioAt(frequency: Double): Double {
        if (mode == "SQUARE") return 1.0
        val raw = if (ratioMode == "FIXED") ratioFixed else curve(
            ratioStart, ratioEnd, ratioExponent,
            if (frequencyEndHz <= frequencyStartHz) 0.0
            else (frequency - frequencyStartHz) / (frequencyEndHz - frequencyStartHz)
        )
        return max(0.0, raw + compensation)
    }

    fun carrierAt(frequency: Double, banks: List<ChmBank>): Double {
        val t = if (frequencyEndHz <= frequencyStartHz) 0.0
        else ((frequency - frequencyStartHz) / (frequencyEndHz - frequencyStartHz)).coerceIn(0.0, 1.0)
        return when (mode) {
            "ASYNC" -> if (carrierMode == "FIXED") carrierFixedHz
            else curve(carrierStartHz, carrierEndHz, carrierExponent, t)
            "SYNC" -> frequency * syncRatio
            "CHM" -> chmCarrier(frequency, bankId, banks)
            "DTC" -> 0.0
            "SQUARE" -> {
                val chop = squareChopFields
                when (chop.firstOrNull()) {
                    "ASYNC" -> {
                        val startX10 = chop.getOrNull(1)?.toDoubleOrNull() ?: 0.0
                        if (chop.size >= 4) {
                            val endX10 = chop[2].toDoubleOrNull() ?: startX10
                            val exponent = (chop[3].toDoubleOrNull() ?: 1000.0) / 1000.0
                            curve(startX10 / 10.0, endX10 / 10.0, exponent, t)
                        } else {
                            startX10 / 10.0
                        }
                    }
                    "SYNC" -> frequency * 6.0 * (chop.getOrNull(1)?.toDoubleOrNull() ?: 1.0)
                    else -> frequency * 6.0
                }
            }
            "CASCADE" -> {
                val ratio = ratioAt(frequency)
                val tier = cascadeTiers.firstOrNull { ratio >= it.ratioMin && ratio < it.ratioMax }
                    ?: cascadeTiers.lastOrNull()
                when (tier?.mode) {
                    "SYNC" -> frequency * tier.syncRatio
                    "CHM" -> chmCarrier(frequency, tier.bankId, banks)
                    "ASYNC" -> if (tier.carrierMode == "FIXED") tier.carrierFixed
                    else curve(tier.carrierStart, tier.carrierEnd, tier.carrierExponent, t)
                    else -> frequency
                }
            }
            else -> frequency
        }
    }

    fun toProtocolLine(tag: String, index: Int, banks: List<ChmBank>): String {
        require(tag == "ASEG" || tag == "DSEG")
        require(frequencyStartHz >= 0.0 && frequencyEndHz > frequencyStartHz && frequencyEndHz <= 20_000.0) {
            "频段 ${index + 1} 必须满足 0 ≤ 起点 < 终点 ≤ 20000 Hz"
        }
        require(mode != "DTC" || frequencyEndHz <= DTC_MAX_FUNDAMENTAL_HZ) {
            "DTC 控制周期为 44.1 kHz，18 边几何可支撑到约 408 Hz，上限取 ${DTC_MAX_FUNDAMENTAL_HZ.toInt()} Hz"
        }
        val fields = mutableListOf(
            tag, index.toString(), mode,
            scale(frequencyStartHz, 10, "频段起点").toString(),
            scale(frequencyEndHz, 10, "频段终点").toString()
        )
        when (mode) {
            "ASYNC" -> {
                fields += carrierMode
                if (carrierMode == "FIXED") {
                    val cf = scale(carrierFixedHz, 10, "固定载波")
                    require(cf in 1..1_000_000)
                    fields += cf.toString()
                } else {
                    val cs = scale(carrierStartHz, 10, "载波起点")
                    val ce = scale(carrierEndHz, 10, "载波终点")
                    val exp = scale(carrierExponent, 1000, "载波指数")
                    require(cs in 1..1_000_000 && ce in 1..1_000_000 && exp in 1..100_000)
                    fields += listOf(cs.toString(), ce.toString(), exp.toString())
                }
                fields += C8Protocol.waveformWireName(waveformId)
                fields += ratioFields()
                val randomOn = randomEnabled
                fields += if (randomOn) "1" else "0"
                if (randomOn) {
                    val amp = scale(randomRangeHz, 10, "随机载波范围")
                    val interval = scale(randomIntervalMs, 1000, "随机载波间隔")
                    require(amp in 0..199_999 && interval in 50..65_535_000)
                    fields += listOf(amp.toString(), interval.toString())
                }
            }
            "SYNC" -> {
                require(syncRatio in 2..65535)
                fields += listOf(syncRatio.toString(), C8Protocol.waveformWireName(waveformId))
                fields += ratioFields()
            }
            "CHM" -> {
                require(bankId == 65535 || bankId in banks.map { it.id }.toSet()) {
                    "开关角策略 ID $bankId 不存在于 poly_model 模型中"
                }
                fields += bankWireName(bankId, banks)
                fields += ratioFields()
                if (computedBankName(bankId) != null) {
                    require(chmEpEdgeDeg in 0..30) { "EP 边缘角 EDGE 必须为 0～30°" }
                    fields += "EDGE=$chmEpEdgeDeg"
                }
            }
            "DTC" -> {
                val requestedRatios = if (ratioMode == "FIXED") listOf(ratioFixed)
                else listOf(ratioStart, ratioEnd)
                require(requestedRatios.all { it + compensation in 0.0..2.0 }) {
                    "DTC 调制比（含补偿）必须在 0～2.0 之间"
                }
                fields += ratioFields()
                fields += dtcFields()
            }
            "CASCADE" -> {
                fields += ratioFields()
                require(cascadeTiers.isNotEmpty()) { "级联频段至少需要一条级联策略" }
                require(cascadeTiers.size <= C8Protocol.MAX_CASCADE_TIERS)
                var previousHigh = -1.0
                cascadeTiers.forEachIndexed { tierIndex, tier ->
                    require(tier.ratioMin >= previousHigh) { "级联策略区间重叠或顺序错误" }
                    require(tier.mode != "CHM" || tier.bankId == 65535 || tier.bankId in banks.map { it.id }.toSet())
                    previousHigh = tier.ratioMax
                }
            }
            "SQUARE" -> {
                // 续流方式名固定跟随模式名；载波块可省略。
                fields += squarePwmWire
                if (squareChopFields.isNotEmpty()) {
                    fields += squareChopFields
                    fields += ratioFields()
                    fields += squareRandomFields
                }
            }
            else -> throw IllegalArgumentException("未知调制模式：$mode")
        }
        fields += hfiFields(
            hfiEnabled && mode == "ASYNC", hfiFrequencyHz, hfiAmplitude,
            hfiHarmonic, hfiAmplitudeProportional
        )
        return fields.joinToString(",")
    }

    private fun dtcFields(): List<String> {
        require(dtcLoopWidthSource in listOf("FIXED_LOOP_WIDTH_MICROSECONDS", "MODULATION")) {
            "DTC 环宽来源无效"
        }
        val delayCode = when (dtcLoopWidthDelayMode) {
            "OFF" -> 0
            "FREQUENCY" -> 1
            "MODULATION" -> 2
            "BOTH" -> 3
            "FIXED_DELAY" -> if (dtcLoopWidthVariableDelayEnabled) 3 else 0
            else -> throw IllegalArgumentException("DTC 延迟模式无效")
        }
        val width = scale(dtcLoopWidthMicroseconds, 1000, "DTC 环宽微秒")
        val delay = scale(dtcLoopWidthDelaySeconds, 1000, "DTC 延迟时间")
        val cy1 = scale(dtcLoopWidthCurveY1, 1000, "DTC 频率曲线 Y1")
        val cy2 = scale(dtcLoopWidthCurveY2, 1000, "DTC 频率曲线 Y2")
        val ce = scale(dtcLoopWidthCurveExponent, 1000, "DTC 频率曲线指数")
        val ma = scale(dtcLoopWidthMPowA, 1000, "DTC 调制比幂指数 A")
        val mx1 = scale(dtcLoopWidthMPowX1, 1000, "DTC 调制比 X1")
        val mx2 = scale(dtcLoopWidthMPowX2, 1000, "DTC 调制比 X2")
        val my1 = scale(dtcLoopWidthMPowY1, 1000, "DTC 输出 Y1")
        val my2 = scale(dtcLoopWidthMPowY2, 1000, "DTC 输出 Y2")
        require(width in 1..100_000_000 && delay in 0..600) { "DTC 微秒环宽或延迟时间超出范围" }
        require(cy1 in 0..10_000_000 && cy2 in 0..10_000_000 && ce in 50..8000) {
            "DTC 频率曲线参数超出范围"
        }
        require(ma in 50..8000 && mx1 in 0..2000 && mx2 in 1..2000 && mx2 > mx1 &&
            my1 in 0..10_000_000 && my2 in 0..10_000_000) { "DTC 调制比幂函数参数超出范围" }
        val foldMilliDeg = scale(dtcFoldAngleDeg, 1000, "DTC 折角 FOLD")
        val radiusX1000 = scale(dtcFluxRadiusNorm, 1000, "DTC 无量纲轨迹基准半径")
        require(foldMilliDeg in 1000..20000 && radiusX1000 in 1..4000) {
            "DTC 几何参数超出范围：FOLD 需为 1～20°，无量纲基准半径需为 0.001～4.000（默认1.000）"
        }
        require(dtcEdges == DTC_EDGES_AUTO || dtcEdgesValid(dtcEdges)) {
            "DTC 轨迹须为 6 / 18 / 圆"
        }
        val lowpassMs = scale(dtcLoopWidthLowPassSeconds, 1000, "DTC 环宽低通时间")
        require(lowpassMs in 0..600) { "DTC 环宽低通时间超出范围（0～0.600 s）" }
        require(dtcLoopWidthUpdatesPerSecond in 1..100) { "DTC 环宽刷新频率超出范围（1～100 Hz）" }
        require(dtcGeometryMode in 0..2) { "DTC 几何模式无效" }
        val variableDelay = if (delayCode != 0) "1" else "0"

        return listOf(
            "DTCFG",
            if (dtcLoopWidthSource == "FIXED_LOOP_WIDTH_MICROSECONDS") "0" else "1",
            width.toString(),
            if (dtcLoopWidthSmoothingEnabled) "1" else "0",
            if (dtcLoopWidthLowPassEnabled) "1" else "0",
            if (dtcLoopWidthSampleHoldEnabled) "1" else "0",
            variableDelay, delayCode.toString(), delay.toString(),
            if (useDtcLoopWidthCurve) "1" else "0",
            cy1.toString(), cy2.toString(), ce.toString(),
            if (useDTCLoopWidthMPow) "1" else "0",
            ma.toString(), mx1.toString(), mx2.toString(), my1.toString(), my2.toString(),
            if (dtcPrewarmEnabled) "1" else "0"
        ) + listOf(
            "DTCGEONORM", foldMilliDeg.toString(), radiusX1000.toString(),
            dtcShapeEncode(dtcEdges, dtcRatioLimit1F).toString(),
            dtcFluxTrackLimit.toString(), lowpassMs.toString(),
            dtcLoopWidthUpdatesPerSecond.toString(), dtcGeometryMode.toString()
        )
    }

    private fun parseDtcFields(t: List<String>, position: Int): Int {
        if (position >= t.size || t[position] != "DTCFG") return position
        require(t.size - position >= 20) { "DTC 参数字段不完整" }
        val v = t.subList(position + 1, position + 20).map { it.toInt() }
        require(v[0] in 0..1 && v[2] in 0..1 && v[3] in 0..1 && v[4] in 0..1 && v[5] in 0..1 &&
            v[6] in 0..3 && v[8] in 0..1 && v[12] in 0..1 && v[18] in 0..1) {
            "DTC 布尔或枚举字段无效"
        }
        require(v[1] in 1..100_000_000 && v[7] in 0..600 &&
            v[9] in 0..10_000_000 && v[10] in 0..10_000_000 && v[11] in 50..8000 &&
            v[13] in 50..8000 && v[14] in 0 until v[15] && v[15] in 1..2000 &&
            v[16] in 0..10_000_000 && v[17] in 0..10_000_000) { "DTC 参数超出范围" }
        dtcLoopWidthSource = if (v[0] == 0) "FIXED_LOOP_WIDTH_MICROSECONDS" else "MODULATION"
        dtcLoopWidthMicroseconds = v[1] / 1000.0
        dtcLoopWidthSmoothingEnabled = v[2] == 1
        dtcLoopWidthLowPassEnabled = v[3] == 1
        dtcLoopWidthSampleHoldEnabled = v[4] == 1
        dtcLoopWidthVariableDelayEnabled = false
        val delayCode = if (v[5] == 1 && v[6] == 0) 3 else v[6]
        dtcLoopWidthDelayMode = listOf("OFF", "FREQUENCY", "MODULATION", "BOTH")[delayCode]
        dtcLoopWidthDelaySeconds = v[7] / 1000.0
        useDtcLoopWidthCurve = v[8] == 1
        dtcLoopWidthCurveY1 = v[9] / 1000.0
        dtcLoopWidthCurveY2 = v[10] / 1000.0
        dtcLoopWidthCurveExponent = v[11] / 1000.0
        useDTCLoopWidthMPow = v[12] == 1
        dtcLoopWidthMPowA = v[13] / 1000.0
        dtcLoopWidthMPowX1 = v[14] / 1000.0
        dtcLoopWidthMPowX2 = v[15] / 1000.0
        dtcLoopWidthMPowY1 = v[16] / 1000.0
        dtcLoopWidthMPowY2 = v[17] / 1000.0
        dtcPrewarmEnabled = v[18] == 1
        var next = position + 20

        dtcFluxTrackLimit = 633300
        dtcLoopWidthLowPassSeconds = 0.3
        dtcLoopWidthUpdatesPerSecond = 4
        dtcGeometryMode = 0
        if (next < t.size && t[next] in listOf("DTCGEONORM", "DTCGEO")) {
            require(t.size - next >= 3) { "DTC 几何参数字段不完整" }
            val legacyGeometry = t[next] == "DTCGEO"
            val geometry = t.subList(next + 1, next + 3).map { it.toInt() }
            val radiusNormX1000 = if (legacyGeometry) {
                require(geometry[1] in 1..3000) { "DTCGEO 几何半径超出范围" }
                (geometry[1] * 1000 + 400) / 800
            } else geometry[1]
            require(geometry[0] in 1000..20000 && radiusNormX1000 in 1..4000) {
                "DTC 几何参数超出范围"
            }
            dtcFoldAngleDeg = geometry[0] / 1000.0
            dtcFluxRadiusNorm = radiusNormX1000 / 1000.0
            next += 3

            var edges = 18
            var ratioLimit1F = false
            if (next < t.size && t[next].isNotEmpty() && t[next].all { it in '0'..'9' }) {
                val decoded = dtcShapeDecode(t[next].toInt())
                edges = decoded.first
                ratioLimit1F = decoded.second
                next++
            }
            dtcEdges = if (dtcEdgesValid(edges)) edges else 18
            dtcRatioLimit1F = ratioLimit1F

            if (next < t.size && t[next].isNotEmpty() && t[next].all { it in '0'..'9' }) {
                val fluxLimit = t[next].toIntOrNull()
                if (fluxLimit != null && fluxLimit in 1..100_000_000) {
                    dtcFluxTrackLimit = fluxLimit
                    next++
                }
            }
            fun numericAt(p: Int): Int? =
                if (p < t.size && t[p].isNotEmpty() && t[p].all { it in '0'..'9' }) t[p].toIntOrNull()
                else null
            val tail = arrayOf<(Int) -> Boolean>(
                { x -> if (x in 0..600) { dtcLoopWidthLowPassSeconds = x / 1000.0; true } else false },
                { x -> if (x in 1..100) { dtcLoopWidthUpdatesPerSecond = x; true } else false },
                { x -> if (x in 0..2) { dtcGeometryMode = x; true } else false }
            )
            for (accept in tail) {
                val value = numericAt(next) ?: break
                if (!accept(value)) break
                next++
            }
        } else {
            dtcFoldAngleDeg = 10.0
            dtcFluxRadiusNorm = 1.0
            dtcEdges = 18
            dtcRatioLimit1F = false
        }
        return next
    }

    private fun ratioFields(): List<String> {
        val fields = mutableListOf<String>()
        val limit = scale(ratioLimitToWire(ratioLimit, mode, waveformId), 1_000_000, "调制比上限")
        require(limit in 0..MODULATION_RATIO_WIRE_MAX_SCALED) { "调制比上限超出通信数值范围" }
        if (ratioMode == "FIXED") {
            val value = scale(ratioFixed, 1_000_000, "固定调制比")
            require(value in 0..MODULATION_RATIO_WIRE_MAX_SCALED) {
                "调制比必须大于等于 0，且在通信数值范围内"
            }
            fields += listOf("FIXED", value.toString(), limit.toString())
        } else {
            val start = scale(ratioStart, 1_000_000, "调制比起点")
            val end = scale(ratioEnd, 1_000_000, "调制比终点")
            val exponent = scale(ratioExponent, 1000, "调制比指数")
            require(start in 0..MODULATION_RATIO_WIRE_MAX_SCALED &&
                end in 0..MODULATION_RATIO_WIRE_MAX_SCALED && exponent in 1..100_000) {
                "调制比必须大于等于 0，且在通信数值范围内"
            }
            fields += listOf("AUTO", start.toString(), end.toString(), exponent.toString(), limit.toString())
        }
        val compensationScaled = scale(compensation, 1_000_000, "调制比补偿")
        require(compensationScaled in -MODULATION_RATIO_WIRE_MAX_SCALED..MODULATION_RATIO_WIRE_MAX_SCALED)
        fields += compensationScaled.toString()
        return fields
    }

    companion object {
        fun defaults(banks: List<ChmBank>): MutableList<StrategySegment> {
            val out = mutableListOf(
                StrategySegment(
                    mode = "ASYNC", frequencyStartHz = 0.0, frequencyEndHz = 1.5,
                    carrierMode = "AUTO", carrierStartHz = 100.0, carrierEndHz = 100.0,
                    ratioStart = 0.0, ratioEnd = 0.024532,
                    ratioLimit = ratioLimitDefault("ASYNC", C8Protocol.WAVE_SPWM)
                ),
                StrategySegment(
                    mode = "ASYNC", frequencyStartHz = 1.5, frequencyEndHz = 12.5,
                    carrierMode = "AUTO", carrierStartHz = 100.0, carrierEndHz = 450.0,
                    ratioStart = 0.024532, ratioEnd = 0.204436,
                    ratioLimit = ratioLimitDefault("ASYNC", C8Protocol.WAVE_SPWM)
                ),
                StrategySegment(
                    mode = "ASYNC", frequencyStartHz = 12.5, frequencyEndHz = 31.0,
                    carrierMode = "FIXED", carrierFixedHz = 450.0,
                    ratioStart = 0.204436, ratioEnd = 0.507,
                    ratioLimit = ratioLimitDefault("ASYNC", C8Protocol.WAVE_SPWM)
                )
            )
            val sortedBanks = banks.sortedWith(compareByDescending<ChmBank> { it.anglesPerQuadrant }.thenBy { it.id })
            val total = sortedBanks.size.coerceAtLeast(1)
            sortedBanks.forEachIndexed { index, bank ->
                val fs = 31.0 + 44.0 * index / total
                val fe = 31.0 + 44.0 * (index + 1) / total
                val rs = 0.507 + (1.0 - 0.507) * index / total
                val re = 0.507 + (1.0 - 0.507) * (index + 1) / total
                out += StrategySegment(
                    mode = "CHM", frequencyStartHz = fs, frequencyEndHz = fe,
                    bankId = bank.id, ratioStart = rs, ratioEnd = re,
                    ratioLimit = ratioLimitDefault("CHM")
                )
            }
            out += StrategySegment(mode = "SQUARE", frequencyStartHz = 75.0, frequencyEndHz = 600.0)
            return out
        }

        fun parseProtocolLine(line: String, banks: List<ChmBank>): StrategySegment {
            val t = line.trim().split(',')
            require(t.size >= 5 && t[0] in listOf("ASEG", "DSEG", "SEG"))
            var p = 5
            val segment = StrategySegment(
                mode = normalizeModeToken(t[2]),
                frequencyStartHz = t[3].toDouble() / 10.0,
                frequencyEndHz = t[4].toDouble() / 10.0
            )

            fun parseRatio() {
                segment.ratioMode = t[p++]
                if (segment.ratioMode == "FIXED") {
                    segment.ratioFixed = t[p++].toDouble() / 1_000_000.0
                    segment.ratioLimit = ratioLimitFromWire(
                        t[p++].toDouble() / 1_000_000.0, segment.mode, segment.waveformId)
                } else {
                    segment.ratioStart = t[p++].toDouble() / 1_000_000.0
                    segment.ratioEnd = t[p++].toDouble() / 1_000_000.0
                    segment.ratioExponent = t[p++].toDouble() / 1000.0
                    segment.ratioLimit = ratioLimitFromWire(
                        t[p++].toDouble() / 1_000_000.0, segment.mode, segment.waveformId)
                }
                segment.compensation = t[p++].toDouble() / 1_000_000.0
            }

            when (segment.mode) {
                "ASYNC" -> {
                    segment.carrierMode = t[p++]
                    if (segment.carrierMode == "FIXED") {
                        segment.carrierFixedHz = t[p++].toDouble() / 10.0
                    } else {
                        segment.carrierStartHz = t[p++].toDouble() / 10.0
                        segment.carrierEndHz = t[p++].toDouble() / 10.0
                        segment.carrierExponent = t[p++].toDouble() / 1000.0
                    }
                    segment.waveformId = C8Protocol.waveformIdFromWire(t[p++]) ?: C8Protocol.WAVE_SPWM
                    parseRatio()
                    segment.randomEnabled = t[p++] == "1"
                    if (segment.randomEnabled) {
                        segment.randomRangeHz = t[p++].toDouble() / 10.0
                        segment.randomIntervalMs = t[p++].toDouble() / 1000.0
                    }
                }
                "SYNC" -> {
                    segment.syncRatio = t[p++].toInt()
                    segment.waveformId = C8Protocol.waveformIdFromWire(t[p++]) ?: C8Protocol.WAVE_SPWM
                    parseRatio()
                }
                "CHM" -> {
                    segment.bankId = bankIdFromWireName(t[p++], banks) ?: 65535
                    parseRatio()
                    if (p < t.size && t[p].startsWith("EDGE=")) {
                        val edge = t[p].removePrefix("EDGE=").toIntOrNull()
                            ?: error("EP 边缘角 EDGE 字段无效")
                        require(edge in 0..30) { "EP 边缘角 EDGE 必须为 0～30°" }
                        segment.chmEpEdgeDeg = edge
                        p++
                    } else segment.chmEpEdgeDeg = 12
                    segment.chmBankFamily = bankFamilyOf(segment.bankId)
                }
                "DTC" -> { parseRatio(); p = segment.parseDtcFields(t, p) }
                "CASCADE" -> parseRatio()
                "SQUARE" -> {
                    segment.squareChopFields = mutableListOf()
                    segment.squareRandomFields = mutableListOf()
                    // 续流方式名跟随模式名；行中没有该字段时按默认续流处理。
                    if (t.getOrNull(p) in C8Protocol.SQUARE_PWM_WIRE_NAMES) {
                        segment.squarePwmWire = t[p++]
                    }
                    when (t.getOrNull(p)) {
                        "SYNC" -> if (p + 1 < t.size) {
                            segment.squareChopFields = mutableListOf("SYNC", t[p + 1])
                            p += 2
                        }
                        "ASYNC" -> {
                            val slope = t.getOrNull(p + 2)?.toDoubleOrNull() != null
                            val count = if (slope) 4 else 2
                            if (p + count - 1 < t.size) {
                                segment.squareChopFields = MutableList(count) { t[p + it] }
                                p += count
                            }
                        }
                        else -> Unit
                    }
                    if (p < t.size && (t[p] == "FIXED" || t[p] == "AUTO")) parseRatio()
                    while (p < t.size && t[p] != "HFI") {
                        segment.squareRandomFields.add(t[p])
                        p++
                    }
                }
                else -> error("未知策略模式：${segment.mode}")
            }
            if (p < t.size) {
                require(t[p] == "HFI" && t.size == p + 6) { "HFI 字段不匹配" }
                segment.hfiEnabled = t[p + 1] == "1"
                segment.hfiFrequencyHz = t[p + 2].toDouble() / 10.0
                segment.hfiAmplitude = t[p + 3].toDouble() / 1_000_000.0
                segment.hfiHarmonic = t[p + 4] == "1"
                segment.hfiAmplitudeProportional = t[p + 5] == "1"
                p += 6
            }
            require(p == t.size) { "参数行多余字段：$line" }
            return segment
        }

        fun parseCascadeProtocol(fields: List<String>, banks: List<ChmBank>): Triple<Int, Int, CascadeTier> {
            require(fields.size == 19 || fields.size == 25)
            return Triple(fields[4].toInt(), fields[5].toInt(), CascadeTier.fromProtocol(fields, banks))
        }
    }
}

fun hfiFields(
    enabled: Boolean,
    frequencyHz: Double,
    amplitude: Double,
    harmonic: Boolean,
    amplitudeProportional: Boolean
): List<String> {
    val frequency = frequencyHz.coerceIn(1.0, 48_000.0)
    val amplitudeScaled = amplitude.coerceIn(0.0, 2.0)
    return listOf(
        "HFI", if (enabled) "1" else "0",
        scale(frequency, 10, "HFI 频率").toString(),
        scale(amplitudeScaled, 1_000_000, "HFI 幅度").toString(),
        if (harmonic) "1" else "0",
        if (amplitudeProportional) "1" else "0"
    )
}

fun scale(value: Double, multiplier: Int, label: String): Int {
    require(value.isFinite()) { "$label 必须是有限数值" }
    val scaled = kotlin.math.round(value * multiplier)
    require(scaled >= Int.MIN_VALUE && scaled <= Int.MAX_VALUE) { "$label 数值溢出" }
    return scaled.toInt()
}

fun curve(start: Double, end: Double, exponent: Double, t: Double): Double {
    val x = t.coerceIn(0.0, 1.0)
    return start + (end - start) * x.pow(exponent.coerceAtLeast(0.0001))
}

fun chmCarrier(frequencyHz: Double, bankId: Int, banks: List<ChmBank>): Double {
    val bank = banks.firstOrNull { it.id == bankId } ?: return frequencyHz
    return frequencyHz * 2.0 * bank.anglesPerQuadrant
}

fun validateStrategyRanges(
    segments: List<StrategySegment>,
    label: String,
    banks: List<ChmBank>
): Int {
    require(segments.isNotEmpty() && segments.size <= C8Protocol.MAX_SEGMENTS) {
        "$label 频段数量必须为 1～${C8Protocol.MAX_SEGMENTS}"
    }
    require(kotlin.math.abs(segments.first().frequencyStartHz) < 1e-9) { "$label 第一段必须从 0 Hz 开始" }
    var cascadeCount = 0
    segments.forEachIndexed { index, segment ->
        require(segment.frequencyStartHz >= 0.0 && segment.frequencyEndHz > segment.frequencyStartHz &&
            segment.frequencyEndHz <= 20_000.0)
        if (index > 0) {
            require(kotlin.math.abs(segment.frequencyStartHz - segments[index - 1].frequencyEndHz) < 1e-6) {
                "$label 第 $index 段与第 ${index + 1} 段频率不连续"
            }
        }
        segment.toProtocolLine(if (label == "加速") "ASEG" else "DSEG", index, banks)
        if (segment.mode == "CASCADE") cascadeCount += segment.cascadeTiers.size
    }
    require(cascadeCount <= C8Protocol.MAX_CASCADE_TIERS) {
        "$label 级联策略条数超过 ${C8Protocol.MAX_CASCADE_TIERS}"
    }
    return cascadeCount
}
