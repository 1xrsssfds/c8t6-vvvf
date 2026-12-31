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
fun ratioLimitDefault(mode: String, waveformId: Int = C8Protocol.WAVE_SPWM): Double = when (mode) {
    "ASYNC", "SYNC" -> when (waveformId) {
        C8Protocol.WAVE_THI_SINE -> THI_SINE_GAIN
        C8Protocol.WAVE_THI_TRIANGLE -> THI_TRIANGLE_GAIN
        else -> 1.0
    }
    "CHM", "CASCADE" -> SWITCHANGLE_RATIO_LIMIT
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

// ----- DTC（DSC 核心）调度常量 -----

const val DTC_CONTROL_HZ = 20_000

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

// ----- DTC（DSC 核心）参数：滞环模型、磁链状态数与线协议取值范围 -----

const val DTC_MODEL_WIDE = 0
const val DTC_MODEL_TIGHT = 1
val DTC_MODEL_LABELS = listOf("宽滞环", "紧滞环")
const val DTC_EDGES_18 = 18
const val DTC_EDGES_6 = 6
val DTC_EDGES_CHOICES = listOf(DTC_EDGES_18, DTC_EDGES_6)
/** 目标开关频率（Hz）：0.1～5000.0，线协议按 0.1 Hz 标度整数下发。 */
const val DTC_BAND_HZ_MIN = 0.1
const val DTC_BAND_HZ_MAX = 5000.0
const val DTC_BAND_HZ_X10_MIN = 1
const val DTC_BAND_HZ_X10_MAX = 50000
/** DTC 调制比模式：0=V/f 自动（固定 68 Hz 基频），1=经典调制比（用本段调制比参数）。 */
const val DTC_CLASSIC_MOD_AUTO = 0
const val DTC_CLASSIC_MOD_CLASSIC = 1
val DTC_CLASSIC_MOD_LABELS = listOf("V/f 自动", "经典调制比")
const val DTC_JITTER_MIN = 0.0
const val DTC_JITTER_MAX = 1.6

/** 调制比模式索引转界面标签；未知值退回 V/f 自动。 */
fun dtcClassicModLabel(mode: Int): String =
    DTC_CLASSIC_MOD_LABELS.getOrNull(mode) ?: DTC_CLASSIC_MOD_LABELS[0]

/** 滞环模型索引转界面标签；未知值退回宽滞环。 */
fun dtcModelLabel(model: Int): String = DTC_MODEL_LABELS.getOrNull(model) ?: DTC_MODEL_LABELS[0]

/** DSC 磁链状态数只允许 18（内折十八边形）与 6（正六边形）。 */
fun dtcEdgesValid(edges: Int): Boolean = edges == DTC_EDGES_18 || edges == DTC_EDGES_6

fun dtcEdgesText(edges: Int): String = if (dtcEdgesValid(edges)) edges.toString() else DTC_EDGES_18.toString()

fun dtcEdgesFromText(text: String?): Int = if (text?.trim() == "6") DTC_EDGES_6 else DTC_EDGES_18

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

    // DSC 核心的 5 个 DTCFG 参数（与 HTML / 固件 DTCConfig_t 一一对应）。
    var dtcModel: Int = DTC_MODEL_WIDE,
    var dtcEdges: Int = DTC_EDGES_18,
    var dtcBandHz: Double = 500.0,
    var dtcClassicMod: Int = DTC_CLASSIC_MOD_AUTO,
    var dtcJitter: Double = 1.0,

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
                fields += dtcFields()
                // 经典调制比模式附加本段调制比块；V/f 自动模式省略，固件按固定 68 Hz 基频计算。
                if (dtcClassicMod == DTC_CLASSIC_MOD_CLASSIC) fields += ratioFields()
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

    /** 序列化为线协议定长 5 列 DTCFG 块；范围与 HTML / PC / 固件一致。 */
    private fun dtcFields(): List<String> {
        require(dtcModel == DTC_MODEL_WIDE || dtcModel == DTC_MODEL_TIGHT) { "DTC 滞环模型无效" }
        require(dtcEdgesValid(dtcEdges)) { "DTC 磁链状态数只支持 18/6" }
        val bandX10 = scale(dtcBandHz, 10, "DTC 目标开关频率")
        require(bandX10 in DTC_BAND_HZ_X10_MIN..DTC_BAND_HZ_X10_MAX) {
            "DTC 目标开关频率超出允许范围（$DTC_BAND_HZ_MIN～$DTC_BAND_HZ_MAX Hz）"
        }
        require(dtcClassicMod == DTC_CLASSIC_MOD_AUTO || dtcClassicMod == DTC_CLASSIC_MOD_CLASSIC) {
            "DTC 调制比模式无效"
        }
        val jitterX1000 = scale(dtcJitter, 1000, "DTC 抖动强度")
        require(jitterX1000 in (DTC_JITTER_MIN * 1000).toInt()..(DTC_JITTER_MAX * 1000).toInt()) {
            "DTC 抖动强度超出允许范围（${DTC_JITTER_MIN.toInt()}～${DTC_JITTER_MAX.toInt()}）"
        }
        return listOf(
            "DTCFG",
            dtcModel.toString(),
            dtcEdges.toString(),
            bandX10.toString(),
            dtcClassicMod.toString(),
            jitterX1000.toString()
        )
    }

    /** 解析定长 5 列 DTCFG 块，返回下一个待解析字段下标；无 DTCFG 时原样返回。 */
    private fun parseDtcFields(t: List<String>, position: Int): Int {
        if (position >= t.size || t[position] != "DTCFG") return position
        require(t.size - position >= 6) { "DTC 参数字段不完整" }
        val v = t.subList(position + 1, position + 6).map { it.toInt() }
        require((v[0] == DTC_MODEL_WIDE || v[0] == DTC_MODEL_TIGHT) &&
            dtcEdgesValid(v[1])) { "DTC 枚举字段无效" }
        var bandX10 = v[2]
        var classic = v[3]
        if (classic > 1) {
            // 旧版固件行：第 4 列为满调制基频×10（48.0～85.0 Hz），第 3 列为整数 Hz；
            // 按 V/f 自动兼容，频率换算到 0.1 Hz 标度。
            require(classic in 480..850 && bandX10 in 250..750) { "DTC 参数超出范围" }
            bandX10 *= 10
            classic = DTC_CLASSIC_MOD_AUTO
        }
        require(bandX10 in DTC_BAND_HZ_X10_MIN..DTC_BAND_HZ_X10_MAX &&
            v[4] in (DTC_JITTER_MIN * 1000).toInt()..(DTC_JITTER_MAX * 1000).toInt()) {
            "DTC 参数超出范围"
        }
        dtcModel = v[0]
        dtcEdges = v[1]
        dtcBandHz = bandX10 / 10.0
        dtcClassicMod = classic
        dtcJitter = v[4] / 1000.0
        return position + 6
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
                "DTC" -> {
                    p = segment.parseDtcFields(t, p)
                    // 经典调制比模式的行在 DTCFG 后带调制比块；V/f 自动模式没有该块。
                    if (p < t.size && (t[p] == "FIXED" || t[p] == "AUTO") &&
                        segment.dtcClassicMod == DTC_CLASSIC_MOD_CLASSIC) parseRatio()
                }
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
