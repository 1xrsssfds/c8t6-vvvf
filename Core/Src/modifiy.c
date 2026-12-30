/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : modifiy.c
  * @brief          : Central modulation strategy and parameter configuration.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "modifiy.h"
#include "poly_model.h"
#include "app_switchangle.h"   /* 开关角策略总数与保留数量 */
#include <stddef.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>

/* 字 i 低半字为 ref[lo[i]]，高半字为 ref[hi[i]]；字 5 存更新率与几何模式。 */
static const uint8_t dtc_pair_lo[5] = {
    DTC_P_CURVE_Y1, DTC_P_MPOW_Y1, DTC_P_CURVE_EXP,
    DTC_P_MPOW_X1, DTC_P_DELAY_MS};
static const uint8_t dtc_pair_hi[5] = {
    DTC_P_CURVE_Y2, DTC_P_MPOW_Y2, DTC_P_MPOW_A,
    DTC_P_MPOW_X2, DTC_P_LOWPASS_MS};

enum
{
    MODIFIY_DEFAULT_PARAMETER_COUNT = 8U,
    MODIFIY_ASYNC_PARAMETER_COUNT = 3U,
    MODIFIY_SWITCHANGLE_PARAMETER_COUNT = 4U,
    MODIFIY_ASYNC_PARAMETER_INDEX = 0U
};

/* 载波上限与随机载波边界由 modifiy.h 统一给出。 */
#define MODIFIY_RANDOM_CARRIER_MAX_HZ_X10 MODIFIY_CARRIER_MAX_HZ_X10
#define MODIFIY_HFI_DEFAULT_FREQUENCY_X10 3500UL
#define MODIFIY_HFI_DEFAULT_AMPLITUDE_X1E6 200000UL
#define MODIFIY_HFI_MAX_FREQUENCY_X10     480000UL

/* USER CODE BEGIN PV */
static ModulationConfig_t s_config;
static ModifiyParameter_t s_acceleration_parameters[MODIFIY_PARAMETER_CAPACITY];
static ModifiyParameter_t s_deceleration_parameters[MODIFIY_PARAMETER_CAPACITY];
static ModifiyParameter_t *s_active_parameters = s_acceleration_parameters;
static ModifiyCascadeTier_t s_acceleration_cascade_tiers[MODIFIY_CASCADE_TIER_CAPACITY];
static ModifiyCascadeTier_t s_deceleration_cascade_tiers[MODIFIY_CASCADE_TIER_CAPACITY];
static uint16_t s_acceleration_cascade_tier_count;
static uint16_t s_deceleration_cascade_tier_count;
static ModifiyCascadeTier_t *s_active_cascade_tiers = s_acceleration_cascade_tiers;
static uint16_t s_active_cascade_tier_count;
static uint16_t s_active_cascade_tier_index = UINT16_MAX;
static uint16_t s_parameter_count;
static uint16_t s_acceleration_parameter_count;
static uint16_t s_deceleration_parameter_count;
static bool s_same_for_both_directions = true;
static bool s_is_decelerating;
static uint32_t s_last_selected_freq_x10;
static bool s_parameters_initialized;
static int32_t s_nominal_modulation_ratio_scaled;
static uint32_t s_async_carrier_base_x10;
static uint16_t s_active_parameter_index;
static uint32_t s_random_carrier_elapsed_us;
/* 当前随机载波偏移（×0.1 Hz），普通频率更新时保持。 */
static int32_t s_random_carrier_offset_x10;
static uint32_t s_random_state = 0xA341316CU;
static bool s_selected_cascade_random_enabled;
static uint32_t s_selected_cascade_random_amplitude_x10;
static uint32_t s_selected_cascade_random_interval_us;
/* 方波当前是否走异步斩波（FIXED/AUTO）：随机载波与频率更新都按此判定。 */
static bool s_square_async_chop;

/* 默认策略行以紧凑表保存，启动时展开为完整的 ModifiyParameter_t。
   完整行占 136 B，八行默认配置仅模式、频率范围、载波段、自动载波标志、
   调制比范围与补偿不同，其余字段统一置默认值。 */
typedef struct
{
    uint32_t freq_start_x10;
    uint32_t freq_end_x10;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    int32_t ratio_start_scaled;
    int32_t ratio_end_scaled;
    int32_t compensation_scaled;
    uint8_t mode;             /* 调制模式表 */
    uint8_t control;          /* 位 0：自动载波 */
} ModifiyDefaultRow_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModifiyDefaultRow_t) == 32U,
               "ModifiyDefaultRow_t padding regression");
#endif

#define MODIFIY_DEFAULT_AUTO_CARRIER 0x01U

static const ModifiyDefaultRow_t s_default_parameters[MODIFIY_DEFAULT_PARAMETER_COUNT] = {
    /* 0 */ {     0U,    15U,  1000U,  1000U,       0L,   50000L, 100000L, MOD_ASYN,         MODIFIY_DEFAULT_AUTO_CARRIER},
    /* 1 */ {    15U,   125U,  1000U,  4500U,   50000L,  150000L, 100000L, MOD_ASYN,         MODIFIY_DEFAULT_AUTO_CARRIER},
    /* 2 */ {   125U,   310U,  4500U,  4500U,  150000L,  500000L, 100000L, MOD_ASYN,         0U},
    /* 3 */ {   310U,   430U,     0U,     0U,  500000L,  700000L, 100000L, MOD_Switchangle, 0U},
    /* 4 */ {   430U,   610U,     0U,     0U,  700000L,  800000L,      0L, MOD_Switchangle, 0U},
    /* 5 */ {   610U,   720U,     0U,     0U,  800000L, 1000000L,      0L, MOD_Switchangle, 0U},
    /* 6 */ {   720U,   840U,     0U,     0U, 1000000L, 1273000L,      0L, MOD_Switchangle, 0U},
    /* 7 */ {   840U,  6000U,     0U,     0U, 1273000L, 1273000L,      0L, MOD_SQUARE,      0U},
};

static void Modifiy_ExpandDefaultRow(ModifiyParameter_t *dst,
                                     const ModifiyDefaultRow_t *src)
{
/* 同时清除 DTC 块、同步倍频比及全部 HFI 字段。 */
    memset(dst, 0, sizeof(*dst));

    dst->mode = (ModMode_t)src->mode;
    dst->freq_start_x10 = src->freq_start_x10;
    dst->freq_end_x10 = src->freq_end_x10;

/* 仅异步行拥有载波段，其频率范围与行本身相同。 */
    if (dst->mode == MOD_ASYN) {
        dst->carrier_seg_freq_start_x10 = src->freq_start_x10;
        dst->carrier_seg_freq_end_x10 = src->freq_end_x10;
        dst->random_amplitude_x10 = 100U;
        dst->random_interval_us = MODIFIY_RANDOM_INTERVAL_DEFAULT_US;
    }
    dst->carrier_seg_carrier_start_x10 = src->carrier_start_x10;
    dst->carrier_seg_carrier_end_x10 = src->carrier_end_x10;
    dst->carrier_auto_enabled =
        ((src->control & MODIFIY_DEFAULT_AUTO_CARRIER) != 0U);
    dst->carrier_slope_exp_x1000 = 1000U;

    dst->waveform = MOD_WAVEFORM_SPWM;
    dst->ratio_mode = (dst->mode == MOD_SQUARE) ? MOD_RATIO_FIXED : MOD_RATIO_AUTO;
    /* 方波占空比 D = m*pi/4。默认 m = 1.273 使占空比满量程，
       即开机默认保持纯六步。 */
    dst->modulation_ratio_scaled =
        (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_RATIO_SCALED : 0L;
    dst->modulation_ratio_start_scaled =
        (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_RATIO_SCALED : src->ratio_start_scaled;
    dst->modulation_ratio_end_scaled =
        (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_RATIO_SCALED : src->ratio_end_scaled;
    /* 默认方波：同步倍频载波、每步 1 个脉冲，180 度三桥臂同时斩波
       （square_pwm_mode = THREE_PHASE），无浮空相。 */
    if (dst->mode == MOD_SQUARE) {
        dst->square_chop_mode = (uint8_t)MOD_SQUARE_CHOP_SYNC;
        dst->square_pwm_mode = (uint8_t)MOD_SQUARE_PWM_THREE_PHASE;
        dst->sync_carrier_ratio = (uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
    }
    dst->modulation_ratio_exp_x1000 = 1000U;
    dst->modulation_ratio_compensation_scaled = src->compensation_scaled;
    dst->modulation_ratio_limit_scaled = MODIFIY_RATIO_WIRE_MAX_SCALED;
    dst->switchangle_bank = MODIFIY_SWITCHANGLE_AUTO_BANK;

    dst->high_frequency_injection_enabled = false;
    dst->hfi_frequency_x10 = MODIFIY_HFI_DEFAULT_FREQUENCY_X10;
    dst->hfi_amplitude_x1e6 = MODIFIY_HFI_DEFAULT_AMPLITUDE_X1E6;
    dst->hfi_harmonic_proportional = false;
    dst->hfi_amplitude_proportional = false;
}
/* USER CODE END PV */

/* USER CODE BEGIN 0 */
static void Modifiy_ActivateDirection(bool decelerating);

static uint16_t Modifiy_GetParameterCount(void)
{
    return s_parameter_count;
}

static bool Modifiy_IsEnabled(const ModifiyParameter_t *parameter)
{
    return parameter->freq_end_x10 > parameter->freq_start_x10;
}

static int32_t Modifiy_ClampI32(int32_t value, int32_t lo, int32_t hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

static uint32_t Modifiy_ClampU32(uint32_t value, uint32_t lo, uint32_t hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

static void Modifiy_NormalizeHfi(uint32_t *frequency_x10, uint32_t *amplitude_x1e6)
{
    if (frequency_x10 != NULL) {
        *frequency_x10 = Modifiy_ClampU32(*frequency_x10, 10U,
                                          MODIFIY_HFI_MAX_FREQUENCY_X10);
    }
    if (amplitude_x1e6 != NULL) {
        *amplitude_x1e6 = Modifiy_ClampU32(*amplitude_x1e6, 0U, 2000000U);
    }
}

static uint32_t Modifiy_NextRandomQ16(void)
{
    uint32_t value = s_random_state;
    value ^= value << 13U;
    value ^= value >> 17U;
    value ^= value << 5U;
    s_random_state = value;
    return value & 0xFFFFU; /* [0, 65535] */
}

/* 纯整数定点幂函数，以 Q16 极小极大多项式实现：
   log2(1+u) 用 5 阶，exp2(f) 用 4 阶；Horner 仅 Q16×Q16 项用 int64，
   Cortex-M3 编译为单条 SMULL，不调用 64 位除法辅助函数。 */
#define MODIFIY_LOG2_ONE_Q16     65536L
#define MODIFIY_EXP2_SHIFT       12

uint32_t Modifiy_FixedPowQ16(uint32_t t_q16, uint32_t exponent_x1000)
{
    int32_t k = 0;
    uint32_t v = t_q16;
    int32_t u_q16, p, log2_t_q16, ip, fp;
    int64_t y_q12;

    if (exponent_x1000 == 0U) return 65536U;
    if (t_q16 == 0U) return 0U;
    if (t_q16 >= 65536U) return 65536U;

/* log2(t)：归一化到 [0.5, 1) 得 t = m * 2^k，再求 log2(1 + u)。 */
    while (v < 32768U) { v <<= 1; k--; }
    u_q16 = (int32_t)(v << 1) - 65536;

/* log2(1 + u/65536) 的 5 阶 Q16 极小极大多项式。 */
    p = 2940L;
    p = (int32_t)(((int64_t)p * u_q16 + 32768LL) >> 16) - 12593L;
    p = (int32_t)(((int64_t)p * u_q16 + 32768LL) >> 16) + 27105L;
    p = (int32_t)(((int64_t)p * u_q16 + 32768LL) >> 16) - 46398L;
    p = (int32_t)(((int64_t)p * u_q16 + 32768LL) >> 16) + 94482L;
    p = (int32_t)(((int64_t)p * u_q16 + 32768LL) >> 16) + 1L;
    log2_t_q16 = (k << 16) + p - MODIFIY_LOG2_ONE_Q16;

/* y = exponent * log2(t) 为 Q12；x/16000 用 Q32 定点倒数乘移位实现
   （268436 ≈ 2^32/16000），避免在 DTC 44.1 kHz ISR 中触发 64 位软件除法。 */
    {
        int64_t prod = (int64_t)exponent_x1000 * (int64_t)log2_t_q16;
        y_q12 = (prod * 268436LL + (1LL << 31)) >> 32;
    }

/* exp2(y) = 2^ip * 2^fp，fp 为 Q12。 */
    ip = (int32_t)(y_q12 >> 12);
    fp = (int32_t)(y_q12 & 4095);
/* 仅负指数可达 */
    if (ip < -16) return 0U;

/* 2^(fp/4096) 的 4 阶 Q16 极小极大多项式。 */
    p = 898L;
    p = ((p * fp + 2048L) >> MODIFIY_EXP2_SHIFT) + 3387L;
    p = ((p * fp + 2048L) >> MODIFIY_EXP2_SHIFT) + 15836L;
    p = ((p * fp + 2048L) >> MODIFIY_EXP2_SHIFT) + 45414L;
    p = ((p * fp + 2048L) >> MODIFIY_EXP2_SHIFT) + 65536L;
    return (uint32_t)p >> (-ip);
}

/* 归一化曲线输入为 0.1 Hz，输出与调制比为 1e-6，指数为 1e-3。
   t 用 Q14 与 32 位除法计算，再扩至 Q16 供幂函数使用。 */
static int32_t Modifiy_CalculateCurveValue(uint32_t input_x10,
    uint32_t in_start_x10, uint32_t in_end_x10,
    int32_t out_start_scaled, int32_t out_end_scaled, uint32_t exp_x1000)
{
    uint32_t span, off, t_q16, pow_q16;
    int64_t delta;
    if (in_end_x10 <= in_start_x10 || input_x10 <= in_start_x10) return out_start_scaled;
    if (input_x10 >= in_end_x10) return out_end_scaled;
    span = in_end_x10 - in_start_x10;
    off = input_x10 - in_start_x10;
/* 20 kHz 上限下 off <= 200000，off*16384 落在 uint32 内。 */
    t_q16 = (off * 16384U / span) << 2;
    if (t_q16 > 65536U) t_q16 = 65536U;
    pow_q16 = Modifiy_FixedPowQ16(t_q16, exp_x1000);
    delta = (int64_t)out_end_scaled - (int64_t)out_start_scaled;
    return out_start_scaled + (int32_t)((delta * (int64_t)pow_q16 + 32768LL) >> 16);
}

static uint32_t Modifiy_CalculateAsyncCarrierX10(
    const ModifiyParameter_t *parameter, uint32_t freq_x10)
{
    return (uint32_t)Modifiy_CalculateCurveValue(freq_x10,
        parameter->carrier_seg_freq_start_x10,
        parameter->carrier_seg_freq_end_x10,
        (int32_t)parameter->carrier_seg_carrier_start_x10,
        (int32_t)parameter->carrier_seg_carrier_end_x10,
        parameter->carrier_slope_exp_x1000);
}

/* 默认开关角段 bank 名称：按名绑定 Flash 动态表；
   目录中不存在时保持默认行的 AUTO bank。 */
static const char *const s_default_switchangle_bank_names[MODIFIY_SWITCHANGLE_PARAMETER_COUNT] = {
    "L2Chm9Alt1", "L2Chm7Alt1", "L2Chm5Alt1", "L2Chm3Alt1"
};

static void Modifiy_InitializeParameters(void)
{
    memset(s_acceleration_parameters, 0, sizeof(s_acceleration_parameters));
    memset(s_deceleration_parameters, 0, sizeof(s_deceleration_parameters));

    for (uint16_t i = 0U; i < MODIFIY_DEFAULT_PARAMETER_COUNT; i++) {
        Modifiy_ExpandDefaultRow(&s_acceleration_parameters[i],
                                 &s_default_parameters[i]);
    }

    s_acceleration_parameter_count = MODIFIY_DEFAULT_PARAMETER_COUNT;
    s_deceleration_parameter_count = MODIFIY_DEFAULT_PARAMETER_COUNT;
    s_active_parameters = s_acceleration_parameters;
    s_parameter_count = s_acceleration_parameter_count;
    s_active_cascade_tiers = s_acceleration_cascade_tiers;
    s_active_cascade_tier_count = 0U;
    s_acceleration_cascade_tier_count = 0U;
    s_deceleration_cascade_tier_count = 0U;
    s_same_for_both_directions = true;
    s_is_decelerating = false;
    s_last_selected_freq_x10 = 0U;
    s_nominal_modulation_ratio_scaled = 0L;

    /* 开关角段 3..6 按名解析 bank：段 3..6 依次绑定
       L2Chm9Alt1 / L2Chm7Alt1 / L2Chm5Alt1 / L2Chm3Alt1。 */
    for (uint16_t segment = 0U; segment < MODIFIY_SWITCHANGLE_PARAMETER_COUNT; segment++) {
        uint16_t bank_id = 0U;
        if (SwitchAngle_BankByName(s_default_switchangle_bank_names[segment], &bank_id)) {
            s_acceleration_parameters[MODIFIY_ASYNC_PARAMETER_COUNT + segment].switchangle_bank = bank_id;
        }
    }

    memcpy(s_deceleration_parameters, s_acceleration_parameters,
           sizeof(s_acceleration_parameters));
    s_parameters_initialized = true;
}

static void Modifiy_EnsureParametersInitialized(void)
{
    if (!s_parameters_initialized) Modifiy_InitializeParameters();
}

static int32_t Modifiy_CalculateRatio(uint16_t parameter_index, uint32_t freq_x10)
{
    const ModifiyParameter_t *parameter = &s_active_parameters[parameter_index];
    int32_t ratio;
    if (parameter->ratio_mode == MOD_RATIO_FIXED) {
        ratio = parameter->modulation_ratio_scaled + parameter->modulation_ratio_compensation_scaled;
    } else {
        ratio = Modifiy_CalculateCurveValue(freq_x10,
            parameter->freq_start_x10, parameter->freq_end_x10,
            parameter->modulation_ratio_start_scaled,
            parameter->modulation_ratio_end_scaled,
            parameter->modulation_ratio_exp_x1000);
        ratio += parameter->modulation_ratio_compensation_scaled;
    }
/* SPWM/SVPWM/DPWM 允许过调制，仅负 m 非法；
   CCR 换算时钳位到 0..ARR。 */
    return (ratio > 0L) ? ratio : 0L;
}

static int32_t Modifiy_LimitSwitchAngleRatio(int32_t ratio_scaled, uint16_t bank_id)
{
    int32_t min_scaled, max_scaled;
    if (bank_id < SWITCHANGLE_TOTAL) {
        /* 计算型策略（CP / EP）调制比范围 [0, 1.274]。 */
        min_scaled = 0L;
        max_scaled = 1274000L;
    } else {
        uint32_t min_q, max_q;
        SwitchAngle_DynamicBankLimits((uint16_t)(bank_id - SWITCHANGLE_TOTAL),
                                      &min_q, &max_q);
        min_scaled = (int32_t)((((int64_t)min_q * 1000000LL) +
                                (POLY_M_ONE / 2)) / POLY_M_ONE);
        max_scaled = (int32_t)((((int64_t)max_q * 1000000LL) +
                                (POLY_M_ONE / 2)) / POLY_M_ONE);
    }
    ratio_scaled = Modifiy_ClampI32(ratio_scaled, min_scaled, max_scaled);
    /* 0.001 量化步长（舍入后再次钳位）。 */
    ratio_scaled = ((ratio_scaled + 500L) / 1000L) * 1000L;
    return Modifiy_ClampI32(ratio_scaled, min_scaled, max_scaled);
}

static int32_t Modifiy_LimitSquareRatio(int32_t ratio_scaled)
{
    /*
     * 方波占空比按 D = m*pi/4 线性映射，调制比限制在 [0, 1.273]，
     * m = 1.273（约 4/pi）对应满占空比。
     */
    if (ratio_scaled <= 0L) return 0L;
    return (ratio_scaled > MODIFIY_SQUARE_FULL_RATIO_SCALED) ?
           (int32_t)MODIFIY_SQUARE_FULL_RATIO_SCALED : ratio_scaled;
}

static void Modifiy_SetDefault(void)
{
    Modifiy_EnsureParametersInitialized();
    s_active_parameter_index = MODIFIY_ASYNC_PARAMETER_INDEX;
    s_config.mode = MOD_ASYN;
    s_config.modulation_ratio_scaled = 0L;
    s_config.modulation_ratio_limit_scaled = MODIFIY_RATIO_WIRE_MAX_SCALED;
    s_config.carrier_frequency_x10 = Modifiy_CalculateAsyncCarrierX10(
        &s_active_parameters[MODIFIY_ASYNC_PARAMETER_INDEX], 0U);
    s_config.sync_n = 1U;
    s_config.square_floating = false;
    s_config.square_freewheel_chopped = false;
    s_config.switchangle_bank = 0U;
    s_config.waveform = s_active_parameters[MODIFIY_ASYNC_PARAMETER_INDEX].waveform;
    s_config.high_frequency_injection_enabled = false;
    s_config.hfi_frequency_x10 = MODIFIY_HFI_DEFAULT_FREQUENCY_X10;
    s_config.hfi_amplitude_x1e6 = MODIFIY_HFI_DEFAULT_AMPLITUDE_X1E6;
    s_config.hfi_harmonic_proportional = false;
    s_config.hfi_amplitude_proportional = false;
    s_async_carrier_base_x10 = s_config.carrier_frequency_x10;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_x10 = 0L;
}

static bool Modifiy_IsValidCarrierSegment(uint32_t freq_start_x10, uint32_t freq_end_x10,
    uint32_t carrier_start_x10, uint32_t carrier_end_x10, uint32_t *max_carrier_x10)
{
    if (freq_end_x10 <= freq_start_x10 ||
        freq_end_x10 > MODIFIY_FUNDAMENTAL_MAX_HZ_X10 ||
        carrier_start_x10 > MODIFIY_CARRIER_MAX_HZ_X10 ||
        carrier_end_x10 > MODIFIY_CARRIER_MAX_HZ_X10) return false;

    if (max_carrier_x10 != NULL) {
        if (carrier_start_x10 > *max_carrier_x10) *max_carrier_x10 = carrier_start_x10;
        if (carrier_end_x10 > *max_carrier_x10) *max_carrier_x10 = carrier_end_x10;
    }
    return true;
}

static bool Modifiy_IsValidAsyncSegments(const ModifiyParameter_t *parameters, uint16_t count)
{
    for (uint16_t i = 0U; i < count; i++) {
        if (parameters[i].mode != MOD_ASYN) continue;
        if (parameters[i].freq_start_x10 != parameters[i].carrier_seg_freq_start_x10 ||
            parameters[i].freq_end_x10 != parameters[i].carrier_seg_freq_end_x10) return false;
    }
    return true;
}

static bool Modifiy_IsValidParameter(const ModifiyParameter_t *parameter)
{
    uint32_t max_carrier_x10 = 0U;
    if (parameter == NULL) return false;

    if (parameter->mode < MOD_ASYN || parameter->mode > MOD_DTC ||
        parameter->freq_end_x10 < parameter->freq_start_x10 ||
        parameter->freq_end_x10 > MODIFIY_FUNDAMENTAL_MAX_HZ_X10 ||
        parameter->carrier_slope_exp_x1000 == 0U ||
        parameter->random_amplitude_x10 > MODIFIY_RANDOM_AMPLITUDE_MAX_HZ_X10 ||
        parameter->hfi_frequency_x10 < 10U ||
        parameter->hfi_frequency_x10 > MODIFIY_HFI_MAX_FREQUENCY_X10 ||
        parameter->hfi_amplitude_x1e6 > 2000000U ||
        parameter->modulation_ratio_scaled < 0L ||
        parameter->modulation_ratio_start_scaled < 0L ||
        parameter->modulation_ratio_end_scaled < 0L ||
        parameter->modulation_ratio_exp_x1000 == 0U ||
        parameter->modulation_ratio_limit_scaled < 0L ||
        parameter->waveform > MOD_WAVEFORM_DPWM3 || parameter->ratio_mode > MOD_RATIO_FIXED) return false;

    if (parameter->mode == MOD_ASYN) {
        if (!Modifiy_IsValidCarrierSegment(parameter->carrier_seg_freq_start_x10,
                parameter->carrier_seg_freq_end_x10,
                parameter->carrier_seg_carrier_start_x10,
                parameter->carrier_seg_carrier_end_x10, &max_carrier_x10) ||
            parameter->carrier_seg_freq_start_x10 < parameter->freq_start_x10 ||
            parameter->carrier_seg_freq_end_x10 > parameter->freq_end_x10) return false;
    }

    if (parameter->mode == MOD_SQUARE) {
        if (parameter->square_chop_mode > (uint8_t)MOD_SQUARE_CHOP_ASYNC) return false;
        if (parameter->square_pwm_mode > (uint8_t)MOD_SQUARE_PWM_THREE_PHASE) return false;
        if (parameter->square_chop_mode != (uint8_t)MOD_SQUARE_CHOP_ASYNC) {
            /* 每一步（60°）固定脉冲数，至少 1 个；每电周期的载波更新次数
               是 6N，必须落在 sync_n 的 uint16 范围内，所以 N 的上限是
               65535/6。载波频率 = 6N*f，超过载波上限时由 SPWM 层按既有
               规则钳位，不在此拒绝。 */
            if (parameter->sync_carrier_ratio < 1U ||
                parameter->sync_carrier_ratio > MODIFIY_SQUARE_MAX_PULSES_PER_STEP) return false;
        } else {
            /* 异步斩波：恒定频率或随基波变化，起止频率都必须是有效正数，
               且位于载波上限之内；carrier_auto_enabled 只决定用哪一个。 */
            if (parameter->carrier_seg_carrier_start_x10 < 10U ||
                parameter->carrier_seg_carrier_end_x10 < 10U ||
                parameter->carrier_seg_carrier_start_x10 > MODIFIY_CARRIER_MAX_HZ_X10 ||
                parameter->carrier_seg_carrier_end_x10 > MODIFIY_CARRIER_MAX_HZ_X10) return false;
            if (parameter->carrier_seg_carrier_start_x10 > max_carrier_x10)
                max_carrier_x10 = parameter->carrier_seg_carrier_start_x10;
            if (parameter->carrier_seg_carrier_end_x10 > max_carrier_x10)
                max_carrier_x10 = parameter->carrier_seg_carrier_end_x10;
        }
    }

    if (parameter->random_carrier_enabled &&
        ((parameter->mode != MOD_ASYN &&
          !(parameter->mode == MOD_SQUARE &&
            parameter->square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_ASYNC)) ||
         parameter->random_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US ||
         parameter->random_interval_us > MODIFIY_RANDOM_INTERVAL_MAX_US ||
         (uint64_t)max_carrier_x10 + parameter->random_amplitude_x10 >
             MODIFIY_RANDOM_CARRIER_MAX_HZ_X10)) return false;

    if (parameter->mode != MOD_ASYN && parameter->mode != MOD_SYNC &&
        parameter->mode != MOD_Switchangle && parameter->mode != MOD_SQUARE &&
        parameter->mode != MOD_CASCADE && parameter->mode != MOD_DTC) return false;
    if (parameter->mode == MOD_SYNC && parameter->sync_carrier_ratio < 2U) return false;
    if (parameter->mode == MOD_Switchangle &&
        parameter->switchangle_bank != MODIFIY_SWITCHANGLE_AUTO_BANK &&
        parameter->switchangle_bank >= SWITCHANGLE_TOTAL + SwitchAngle_DynamicBankCount()) return false;
    if (parameter->mode == MOD_DTC &&
        (parameter->freq_end_x10 > MODIFIY_DTC_MAX_FREQUENCY_HZ_X10 ||
         parameter->modulation_ratio_start_scaled +
             parameter->modulation_ratio_compensation_scaled < 0L ||
         parameter->modulation_ratio_start_scaled +
             parameter->modulation_ratio_compensation_scaled > 2000000L ||
         parameter->modulation_ratio_end_scaled +
             parameter->modulation_ratio_compensation_scaled < 0L ||
         parameter->modulation_ratio_end_scaled +
             parameter->modulation_ratio_compensation_scaled > 2000000L ||
         parameter->dtc.loop_width_us_x1000 == 0U ||
         parameter->dtc.loop_width_us_x1000 > 100000000U ||
         parameter->dtc.flux_track_limit_milli_x10 == 0U ||
         parameter->dtc.flux_track_limit_milli_x10 > 100000000UL ||
         parameter->dtc.source > DTC_LOOP_SOURCE_MODULATION ||
         parameter->dtc.delay_mode > DTC_DELAY_BOTH ||
         parameter->dtc.geometry_mode > DTC_GEOM_MODE_MAX ||
         parameter->dtc.delay_ms > 600U ||
         parameter->dtc.lowpass_ms > 600U ||
         parameter->dtc.updates_per_second == 0U ||
         parameter->dtc.updates_per_second > 100U ||
         parameter->dtc.mpow_x2_x1000 <= parameter->dtc.mpow_x1_x1000 ||
         parameter->dtc.fold_angle_mdeg < 1000U ||
         parameter->dtc.fold_angle_mdeg > 20000U ||
         parameter->dtc.flux_radius_norm_x1000 < 1U ||
         parameter->dtc.flux_radius_norm_x1000 > 4000U)) return false;
    return true;
}

static bool Modifiy_IsValidParameterTable(const ModifiyParameter_t *parameters, uint16_t count)
{
    uint32_t first_start = UINT32_MAX, max_end = 0U;
    if (parameters == NULL || count == 0U || count > MODIFIY_PARAMETER_CAPACITY) return false;

    for (uint16_t i = 0U; i < count; i++) {
        if (!Modifiy_IsValidParameter(&parameters[i]) || !Modifiy_IsEnabled(&parameters[i])) return false;
        if (parameters[i].freq_start_x10 < first_start) first_start = parameters[i].freq_start_x10;
        if (parameters[i].freq_end_x10 > max_end) max_end = parameters[i].freq_end_x10;
    }
    if (!Modifiy_IsValidAsyncSegments(parameters, count)) return false;

    for (uint16_t i = 0U; i < count; i++) {
        for (uint16_t j = (uint16_t)(i + 1U); j < count; j++) {
            bool overlaps = parameters[i].freq_start_x10 < parameters[j].freq_end_x10 &&
                            parameters[j].freq_start_x10 < parameters[i].freq_end_x10;
            if (overlaps) return false;
        }
    }

    uint32_t cursor = first_start;
    for (uint16_t visited = 0U; visited < count; visited++) {
        uint32_t next_end = cursor;
        bool found = false;
        for (uint16_t i = 0U; i < count; i++) {
            if (parameters[i].freq_start_x10 == cursor) {
                if (found) return false;
                found = true;
                next_end = parameters[i].freq_end_x10;
            }
        }
        if (!found || next_end <= cursor) return false;
        cursor = next_end;
    }
    return cursor == max_end;
}

bool Modifiy_EncodePackedParameter(const ModifiyParameter_t *source, ModifiyPackedParameter_t *packed)
{
    ModifiyParameter_t normalized;
    if (source == NULL || packed == NULL) return false;
    normalized = *source;
    if (normalized.mode == MOD_DTC && normalized.dtc.loop_width_us_x1000 == 0U) {
        DTCConfig_t defaults; DTC_GetDefaultConfig(&defaults);
        normalized.dtc = defaults;
    }
    Modifiy_NormalizeHfi(&normalized.hfi_frequency_x10, &normalized.hfi_amplitude_x1e6);
    source = &normalized;
    if (!Modifiy_IsValidParameter(source)) return false;
    if (source->modulation_ratio_scaled > MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_start_scaled > MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_end_scaled > MODIFIY_RATIO_WIRE_MAX_SCALED ||
        (source->modulation_ratio_compensation_scaled < 0 ?
            -source->modulation_ratio_compensation_scaled : source->modulation_ratio_compensation_scaled) >
                MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_limit_scaled > MODIFIY_RATIO_WIRE_MAX_SCALED) return false;

    memset(packed, 0, sizeof(*packed));
    packed->ratio_start_scaled = (int32_t)((source->ratio_mode == MOD_RATIO_FIXED) ?
        source->modulation_ratio_scaled : source->modulation_ratio_start_scaled);
    packed->ratio_end_scaled = (int32_t)((source->ratio_mode == MOD_RATIO_FIXED) ?
        source->modulation_ratio_scaled : source->modulation_ratio_end_scaled);
    packed->ratio_exp_x1000 = source->modulation_ratio_exp_x1000;
    packed->compensation_scaled = source->modulation_ratio_compensation_scaled;
    packed->ratio_limit_scaled = source->modulation_ratio_limit_scaled;
    packed->carrier_slope_exp_x1000 = source->carrier_slope_exp_x1000;
    packed->freq_start_x10 = source->freq_start_x10;
    packed->freq_end_x10 = source->freq_end_x10;
    packed->carrier_start_x10 = source->carrier_seg_carrier_start_x10;
    packed->carrier_end_x10 = source->carrier_seg_carrier_end_x10;
    packed->random_amplitude_x10 = source->random_amplitude_x10;
    packed->random_interval_us = source->random_interval_us;
    packed->hfi_frequency_x10 = source->hfi_frequency_x10;
    packed->hfi_amplitude_x1e6 = source->hfi_amplitude_x1e6;
    packed->mode_specific_value = source->mode == MOD_SYNC ? source->sync_carrier_ratio :
        (source->mode == MOD_Switchangle ? source->switchangle_bank :
         (source->mode == MOD_SQUARE ?
          ((source->square_chop_mode != (uint8_t)MOD_SQUARE_CHOP_ASYNC) ?
           (source->sync_carrier_ratio != 0U ? source->sync_carrier_ratio :
            (uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP) : 0U) : 0U));
    packed->control = (uint8_t)(((uint8_t)source->mode & 0x07U) |
        (((uint8_t)source->waveform & 0x0FU) << 3U) |
        (((uint8_t)source->ratio_mode & 0x01U) << 7U));
    /* flags bit5 = 载波来源为独立频率（ASYNC）、bit6 = 回流桥臂同步斩波
       （PWM_SYNC）、bit7 = 180° 三桥臂同时斩波（THREE_PHASE）。 */
    uint8_t square_flags = 0U;
    if (source->mode == MOD_SQUARE) {
        if (source->square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_ASYNC) {
            square_flags |= 0x20U;
        }
        if (source->square_pwm_mode == (uint8_t)MOD_SQUARE_PWM_SYNC) {
            square_flags |= 0x40U;
        } else if (source->square_pwm_mode == (uint8_t)MOD_SQUARE_PWM_THREE_PHASE) {
            square_flags |= 0x80U;
        }
    }
    packed->flags = (uint8_t)((source->carrier_auto_enabled ? 0x01U : 0U) |
        (source->random_carrier_enabled ? 0x02U : 0U) |
        (source->high_frequency_injection_enabled ? 0x04U : 0U) |
        (source->hfi_harmonic_proportional ? 0x08U : 0U) |
        (source->hfi_amplitude_proportional ? 0x10U : 0U) |
        square_flags);
/* REF 自适应列存于原保留线协议槽位，每 uint32 列打包两个 uint16。 */
    packed->dtc_loop_width_us_x1000 = source->dtc.loop_width_us_x1000;
    packed->dtc_flux_track_limit_milli_x10 = source->dtc.flux_track_limit_milli_x10;
    for (uint8_t i = 0U; i < 5U; ++i) {
        packed->dtc_ref_words[i] = DTC_PACK16(source->dtc.ref[dtc_pair_lo[i]],
                                              source->dtc.ref[dtc_pair_hi[i]]);
    }
    packed->dtc_ref_words[5] = DTC_PACK16(source->dtc.ref[DTC_P_UPDATES],
                                          source->dtc.geometry_mode);
    packed->dtc_source = (uint8_t)source->dtc.source;
    packed->dtc_delay_mode = source->dtc.delay_mode;
    packed->dtc_flags = source->dtc.flags;
    packed->dtc_fold_angle_mdeg = source->dtc.fold_angle_mdeg;
    packed->dtc_geometry_version = DTC_GEOM_VALID(source->dtc.geometry_version) ?
        source->dtc.geometry_version : DTC_GEOM_CODE(1U);
    packed->dtc_flux_radius_norm_x1000 = source->dtc.flux_radius_norm_x1000;
    return true;
}

static bool Modifiy_DecodePackedParameter(const ModifiyPackedParameter_t *packed, ModifiyParameter_t *parameter)
{
    if (packed == NULL || parameter == NULL) return false;
    memset(parameter, 0, sizeof(*parameter));
    parameter->mode = (ModMode_t)(packed->control & 0x07U);
    parameter->waveform = (ModulationWaveform_t)((packed->control >> 3U) & 0x0FU);
    parameter->ratio_mode = (ModulationRatioMode_t)((packed->control >> 7U) & 0x01U);
    parameter->carrier_auto_enabled = (packed->flags & 0x01U) != 0U;
    parameter->random_carrier_enabled = (packed->flags & 0x02U) != 0U;
    parameter->high_frequency_injection_enabled = (packed->flags & 0x04U) != 0U;
    parameter->hfi_harmonic_proportional = (packed->flags & 0x08U) != 0U;
    parameter->hfi_amplitude_proportional = (packed->flags & 0x10U) != 0U;
    parameter->hfi_frequency_x10 = packed->hfi_frequency_x10 != 0U ?
        packed->hfi_frequency_x10 : MODIFIY_HFI_DEFAULT_FREQUENCY_X10;
    parameter->hfi_amplitude_x1e6 = packed->hfi_amplitude_x1e6;
    parameter->freq_start_x10 = packed->freq_start_x10;
    parameter->freq_end_x10 = packed->freq_end_x10;
    parameter->carrier_seg_freq_start_x10 = parameter->freq_start_x10;
    parameter->carrier_seg_freq_end_x10 = parameter->freq_end_x10;
    parameter->carrier_seg_carrier_start_x10 = packed->carrier_start_x10;
    parameter->carrier_seg_carrier_end_x10 = packed->carrier_end_x10;
    parameter->carrier_slope_exp_x1000 = packed->carrier_slope_exp_x1000;
    parameter->random_amplitude_x10 = packed->random_amplitude_x10;
    parameter->random_interval_us = packed->random_interval_us;
    parameter->modulation_ratio_start_scaled = packed->ratio_start_scaled;
    parameter->modulation_ratio_end_scaled = packed->ratio_end_scaled;
    parameter->modulation_ratio_scaled = packed->ratio_start_scaled;
    parameter->modulation_ratio_exp_x1000 = packed->ratio_exp_x1000;
    parameter->modulation_ratio_compensation_scaled = packed->compensation_scaled;
    parameter->modulation_ratio_limit_scaled = packed->ratio_limit_scaled;
    parameter->sync_carrier_ratio = (parameter->mode == MOD_SYNC ||
                                     parameter->mode == MOD_SQUARE) ?
        packed->mode_specific_value : 1U;
    parameter->switchangle_bank = parameter->mode == MOD_Switchangle ?
        packed->mode_specific_value : MODIFIY_SWITCHANGLE_AUTO_BANK;
    if (parameter->mode == MOD_SQUARE) {
        parameter->square_chop_mode = ((packed->flags & 0x20U) != 0U) ?
            (uint8_t)MOD_SQUARE_CHOP_ASYNC : (uint8_t)MOD_SQUARE_CHOP_SYNC;
        if ((packed->flags & 0x80U) != 0U) {
            parameter->square_pwm_mode = (uint8_t)MOD_SQUARE_PWM_THREE_PHASE;
        } else {
            parameter->square_pwm_mode = ((packed->flags & 0x40U) != 0U) ?
                (uint8_t)MOD_SQUARE_PWM_SYNC : (uint8_t)MOD_SQUARE_PWM_ASYNC;
        }
        if (parameter->square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_SYNC &&
            parameter->sync_carrier_ratio == 0U) {
            parameter->sync_carrier_ratio = (uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
        }
    }
    {
        DTCConfig_t defaults; DTC_GetDefaultConfig(&defaults);
        parameter->dtc = defaults;
    }
    if (packed->dtc_loop_width_us_x1000 != 0U)
        parameter->dtc.loop_width_us_x1000 = packed->dtc_loop_width_us_x1000;
    if (packed->dtc_flux_track_limit_milli_x10 != 0U)
        parameter->dtc.flux_track_limit_milli_x10 = packed->dtc_flux_track_limit_milli_x10;
    for (uint8_t i = 0U; i < 5U; ++i) {
        uint32_t word = packed->dtc_ref_words[i];
        if (word != 0U) {
            parameter->dtc.ref[dtc_pair_lo[i]] = DTC_UNPACK16_LO(word);
            parameter->dtc.ref[dtc_pair_hi[i]] = DTC_UNPACK16_HI(word);
        }
    }
    if (packed->dtc_ref_words[5] != 0U) {
        parameter->dtc.ref[DTC_P_UPDATES] =
            DTC_UNPACK16_LO(packed->dtc_ref_words[5]);
        parameter->dtc.geometry_mode = (uint8_t)
            DTC_UNPACK16_HI(packed->dtc_ref_words[5]);
    }
    parameter->dtc.source = packed->dtc_source;
    parameter->dtc.delay_mode = packed->dtc_delay_mode;
    parameter->dtc.flags = packed->dtc_flags;
    parameter->dtc.geometry_version = DTC_GEOM_VALID(packed->dtc_geometry_version) ?
        packed->dtc_geometry_version : DTC_GEOM_CODE(1U);
    parameter->dtc.fold_angle_mdeg = packed->dtc_fold_angle_mdeg != 0U ?
        packed->dtc_fold_angle_mdeg : DTC_FOLD_MDEG;
    if ((packed->dtc_geometry_version & DTC_GEOM_VERSION_MASK) ==
        DTC_GEOM_VERSION_VALUE) {
        parameter->dtc.flux_radius_norm_x1000 =
            packed->dtc_flux_radius_norm_x1000 != 0U ?
            packed->dtc_flux_radius_norm_x1000 : 1000U;
    } else {
        uint16_t old_radius = packed->dtc_flux_radius_norm_x1000;
        parameter->dtc.flux_radius_norm_x1000 = old_radius != 0U ?
            (uint16_t)(((uint32_t)old_radius * 1000U + 400U) / 800U) : 1000U;
    }
    return Modifiy_IsValidParameter(parameter) && Modifiy_IsEnabled(parameter);
}

bool Modifiy_EncodePackedCascadeTier(const ModifiyCascadeTier_t *source, ModifiyPackedCascadeTier_t *packed)
{
    ModifiyCascadeTier_t normalized;
    if (source == NULL || packed == NULL) return false;
    normalized = *source;
    Modifiy_NormalizeHfi(&normalized.hfi_frequency_x10, &normalized.hfi_amplitude_x1e6);
    source = &normalized;
    if (source->mode > MOD_Switchangle || source->waveform > MOD_WAVEFORM_DPWM3 ||
        source->ratio_min_scaled < 0L || source->ratio_max_scaled <= source->ratio_min_scaled ||
        source->ratio_max_scaled > MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->carrier_slope_exp_x1000 == 0U ||
        source->random_amplitude_x10 > MODIFIY_RANDOM_AMPLITUDE_MAX_HZ_X10 ||
        source->hfi_frequency_x10 < 10U ||
        source->hfi_frequency_x10 > MODIFIY_HFI_MAX_FREQUENCY_X10 ||
        source->hfi_amplitude_x1e6 > 2000000U ||
        source->carrier_start_x10 < 1U || source->carrier_start_x10 > MODIFIY_CARRIER_MAX_HZ_X10 ||
        source->carrier_end_x10 < 1U || source->carrier_end_x10 > MODIFIY_CARRIER_MAX_HZ_X10 ||
        (source->random_carrier_enabled &&
         (source->mode != MOD_ASYN ||
          source->random_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US ||
          source->random_interval_us > MODIFIY_RANDOM_INTERVAL_MAX_US ||
          (uint64_t)((source->carrier_start_x10 > source->carrier_end_x10) ?
           source->carrier_start_x10 : source->carrier_end_x10) +
              source->random_amplitude_x10 > MODIFIY_RANDOM_CARRIER_MAX_HZ_X10)) ||
        (source->mode == MOD_SYNC && source->sync_carrier_ratio < 2U) ||
        (source->mode == MOD_Switchangle &&
         source->switchangle_bank != MODIFIY_SWITCHANGLE_AUTO_BANK &&
         source->switchangle_bank >= SWITCHANGLE_TOTAL + SwitchAngle_DynamicBankCount())) return false;

    memset(packed, 0, sizeof(*packed));
    packed->parent_index = source->parent_index;
    packed->ratio_min_scaled = source->ratio_min_scaled;
    packed->ratio_max_scaled = source->ratio_max_scaled;
    packed->carrier_start_x10 = source->carrier_start_x10;
    packed->carrier_end_x10 = source->carrier_end_x10;
    packed->carrier_slope_exp_x1000 = source->carrier_slope_exp_x1000;
    packed->random_amplitude_x10 = source->random_amplitude_x10;
    packed->random_interval_us = source->random_interval_us;
    packed->hfi_frequency_x10 = source->hfi_frequency_x10;
    packed->hfi_amplitude_x1e6 = source->hfi_amplitude_x1e6;
    packed->sync_ratio = source->sync_carrier_ratio;
    packed->switchangle_bank = source->switchangle_bank;
    packed->control = (uint8_t)(((uint8_t)source->mode & 0x07U) |
                                (((uint8_t)source->waveform & 0x0FU) << 3U));
    packed->flags = (uint8_t)((source->carrier_auto_enabled ? 1U : 0U) |
        (source->random_carrier_enabled ? 2U : 0U) |
        (source->high_frequency_injection_enabled ? 4U : 0U) |
        (source->hfi_harmonic_proportional ? 8U : 0U) |
        (source->hfi_amplitude_proportional ? 16U : 0U));
    return true;
}

static bool Modifiy_DecodePackedCascadeTier(const ModifiyPackedCascadeTier_t *packed, ModifiyCascadeTier_t *tier)
{
    if (packed == NULL || tier == NULL) return false;
    memset(tier, 0, sizeof(*tier));
    tier->parent_index = packed->parent_index;
    tier->ratio_min_scaled = packed->ratio_min_scaled;
    tier->ratio_max_scaled = packed->ratio_max_scaled;
    tier->mode = (ModMode_t)(packed->control & 7U);
    tier->waveform = (ModulationWaveform_t)((packed->control >> 3U) & 0x0FU);
    tier->carrier_auto_enabled = (packed->flags & 1U) != 0U;
    tier->random_carrier_enabled = (packed->flags & 2U) != 0U;
    tier->high_frequency_injection_enabled = (packed->flags & 4U) != 0U;
    tier->hfi_harmonic_proportional = (packed->flags & 8U) != 0U;
    tier->hfi_amplitude_proportional = (packed->flags & 16U) != 0U;
    tier->hfi_frequency_x10 = packed->hfi_frequency_x10 != 0U ?
        packed->hfi_frequency_x10 : MODIFIY_HFI_DEFAULT_FREQUENCY_X10;
    tier->hfi_amplitude_x1e6 = packed->hfi_amplitude_x1e6;
    tier->carrier_start_x10 = packed->carrier_start_x10;
    tier->carrier_end_x10 = packed->carrier_end_x10;
    tier->carrier_slope_exp_x1000 = packed->carrier_slope_exp_x1000;
    tier->random_amplitude_x10 = packed->random_amplitude_x10;
    tier->random_interval_us = packed->random_interval_us;
    tier->sync_carrier_ratio = packed->sync_ratio;
    tier->switchangle_bank = packed->switchangle_bank;
    ModifiyPackedCascadeTier_t check;
    return Modifiy_EncodePackedCascadeTier(tier, &check);
}

static bool Modifiy_IsValidPackedParameterTable(const ModifiyPackedParameter_t *parameters,
    uint16_t count, uint32_t *minimum_x10, uint32_t *maximum_x10)
{
    ModifiyParameter_t decoded;
    uint32_t minimum = UINT32_MAX, maximum = 0U;
    if (parameters == NULL || count == 0U || count > MODIFIY_PARAMETER_CAPACITY) return false;

    for (uint16_t i = 0U; i < count; ++i) {
        if (!Modifiy_DecodePackedParameter(&parameters[i], &decoded) ||
            parameters[i].freq_end_x10 <= parameters[i].freq_start_x10) return false;
        if (parameters[i].freq_start_x10 < minimum) minimum = parameters[i].freq_start_x10;
        if (parameters[i].freq_end_x10 > maximum) maximum = parameters[i].freq_end_x10;
    }

    for (uint16_t i = 0U; i < count; ++i) {
        for (uint16_t j = (uint16_t)(i + 1U); j < count; ++j) {
            if (parameters[i].freq_start_x10 < parameters[j].freq_end_x10 &&
                parameters[j].freq_start_x10 < parameters[i].freq_end_x10) return false;
        }
    }

    uint32_t cursor = minimum;
    for (uint16_t visited = 0U; visited < count; ++visited) {
        bool found = false;
        uint32_t next_end = cursor;
        for (uint16_t i = 0U; i < count; ++i) {
            if (parameters[i].freq_start_x10 == cursor) {
                if (found) return false;
                found = true;
                next_end = parameters[i].freq_end_x10;
            }
        }
        if (!found || next_end <= cursor) return false;
        cursor = next_end;
    }
    if (cursor != maximum) return false;
    if (minimum_x10 != NULL) *minimum_x10 = minimum;
    if (maximum_x10 != NULL) *maximum_x10 = maximum;
    return true;
}

static bool Modifiy_ValidateCascadeTable(const ModifiyPackedCascadeTier_t *tiers,
    uint16_t tier_count, const ModifiyPackedParameter_t *parents, uint16_t parent_count)
{
    if (tier_count > MODIFIY_CASCADE_TIER_CAPACITY || (tier_count != 0U && tiers == NULL)) return false;
    uint16_t counts[MODIFIY_PARAMETER_CAPACITY] = {0};
    ModifiyCascadeTier_t decoded;
    for (uint16_t i = 0U; i < tier_count; i++) {
        if (!Modifiy_DecodePackedCascadeTier(&tiers[i], &decoded) || decoded.parent_index >= parent_count) return false;
        if ((parents[decoded.parent_index].control & 0x07U) != MOD_CASCADE ||
            counts[decoded.parent_index] >= MODIFIY_CASCADE_TIER_CAPACITY) return false;
        counts[decoded.parent_index]++;
    }
    for (uint16_t pidx = 0U; pidx < parent_count; pidx++) {
        bool is_cascade = (parents[pidx].control & 0x07U) == MOD_CASCADE;
        if (is_cascade != (counts[pidx] != 0U)) return false;
        int32_t last_max = -1;
        for (uint16_t t = 0U; t < tier_count; t++) {
            if (tiers[t].parent_index != pidx) continue;
            if (last_max >= 0 && tiers[t].ratio_min_scaled < last_max) return false;
            last_max = tiers[t].ratio_max_scaled;
        }
    }
    return true;
}

bool Modifiy_SetDualPackedParametersWithCascade(
    const ModifiyPackedParameter_t *acceleration, uint16_t acceleration_count,
    const ModifiyPackedCascadeTier_t *acceleration_tiers, uint16_t acceleration_tier_count,
    const ModifiyPackedParameter_t *deceleration, uint16_t deceleration_count,
    const ModifiyPackedCascadeTier_t *deceleration_tiers, uint16_t deceleration_tier_count,
    bool same_for_both_directions)
{
    uint32_t accel_min = 0U, accel_max = 0U, decel_min = 0U, decel_max = 0U;
    Modifiy_EnsureParametersInitialized();
    if (!Modifiy_IsValidPackedParameterTable(acceleration, acceleration_count, &accel_min, &accel_max) ||
        !Modifiy_ValidateCascadeTable(acceleration_tiers, acceleration_tier_count, acceleration, acceleration_count)) return false;

    if (same_for_both_directions) {
        deceleration = acceleration;
        deceleration_count = acceleration_count;
        deceleration_tiers = acceleration_tiers;
        deceleration_tier_count = acceleration_tier_count;
    } else if (!Modifiy_IsValidPackedParameterTable(deceleration, deceleration_count, &decel_min, &decel_max) ||
        accel_min != decel_min || accel_max != decel_max ||
        !Modifiy_ValidateCascadeTable(deceleration_tiers, deceleration_tier_count, deceleration, deceleration_count)) return false;

    memset(s_acceleration_parameters, 0, sizeof(s_acceleration_parameters));
    memset(s_deceleration_parameters, 0, sizeof(s_deceleration_parameters));
    memset(s_acceleration_cascade_tiers, 0, sizeof(s_acceleration_cascade_tiers));
    memset(s_deceleration_cascade_tiers, 0, sizeof(s_deceleration_cascade_tiers));

    for (uint16_t i = 0U; i < acceleration_count; i++) {
        if (!Modifiy_DecodePackedParameter(&acceleration[i], &s_acceleration_parameters[i])) return false;
    }
    for (uint16_t i = 0U; i < deceleration_count; i++) {
        if (!Modifiy_DecodePackedParameter(&deceleration[i], &s_deceleration_parameters[i])) return false;
    }
    for (uint16_t i = 0U; i < acceleration_tier_count; i++) {
        if (!Modifiy_DecodePackedCascadeTier(&acceleration_tiers[i], &s_acceleration_cascade_tiers[i])) return false;
    }
    for (uint16_t i = 0U; i < deceleration_tier_count; i++) {
        if (!Modifiy_DecodePackedCascadeTier(&deceleration_tiers[i], &s_deceleration_cascade_tiers[i])) return false;
    }

    s_acceleration_parameter_count = acceleration_count;
    s_deceleration_parameter_count = deceleration_count;
    s_acceleration_cascade_tier_count = acceleration_tier_count;
    s_deceleration_cascade_tier_count = deceleration_tier_count;
    s_same_for_both_directions = same_for_both_directions;
    s_is_decelerating = false;
    s_last_selected_freq_x10 = 0U;
    s_active_parameters = s_acceleration_parameters;
    s_parameter_count = acceleration_count;
    s_active_cascade_tiers = s_acceleration_cascade_tiers;
    s_active_cascade_tier_count = acceleration_tier_count;
    Modifiy_ActivateDirection(false);

    s_active_parameter_index = 0U;
    s_active_cascade_tier_index = UINT16_MAX;
    s_nominal_modulation_ratio_scaled = 0L;
    s_async_carrier_base_x10 = 0U;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_x10 = 0L;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio_scaled = 0L;
        s_config.modulation_ratio_limit_scaled = s_active_parameters[0].modulation_ratio_limit_scaled;
        s_config.carrier_frequency_x10 = 0U;
        s_config.sync_n = 1U;
        s_config.switchangle_bank = s_active_parameters[0].switchangle_bank;
        s_config.waveform = s_active_parameters[0].waveform;
        s_config.high_frequency_injection_enabled = false;
        s_config.hfi_frequency_x10 = MODIFIY_HFI_DEFAULT_FREQUENCY_X10;
        s_config.hfi_amplitude_x1e6 = MODIFIY_HFI_DEFAULT_AMPLITUDE_X1E6;
        s_config.hfi_harmonic_proportional = false;
        s_config.hfi_amplitude_proportional = false;
    }
    return true;
}

bool Modifiy_StagePackedDirectionWithCascade(bool deceleration,
    const ModifiyPackedParameter_t *parameters, uint16_t parameter_count,
    const ModifiyPackedCascadeTier_t *tiers, uint16_t tier_count,
    bool same_for_both_directions)
{
    uint32_t min_x10 = 0U, max_x10 = 0U;
    ModifiyParameter_t *dest_parameters;
    ModifiyCascadeTier_t *dest_tiers;
    uint16_t *dest_parameter_count;
    uint16_t *dest_tier_count;

    Modifiy_EnsureParametersInitialized();
    if (deceleration && same_for_both_directions) return false;
    if (!Modifiy_IsValidPackedParameterTable(parameters, parameter_count, &min_x10, &max_x10) ||
        !Modifiy_ValidateCascadeTable(tiers, tier_count, parameters, parameter_count)) return false;

    if (deceleration) {
        uint32_t a_min = UINT32_MAX, a_max = 0U;
        for (uint16_t i = 0U; i < s_acceleration_parameter_count; i++) {
            if (s_acceleration_parameters[i].freq_start_x10 < a_min) a_min = s_acceleration_parameters[i].freq_start_x10;
            if (s_acceleration_parameters[i].freq_end_x10 > a_max) a_max = s_acceleration_parameters[i].freq_end_x10;
        }
        if (min_x10 != a_min || max_x10 != a_max) return false;
    }

    dest_parameters = deceleration ? s_deceleration_parameters : s_acceleration_parameters;
    dest_tiers = deceleration ? s_deceleration_cascade_tiers : s_acceleration_cascade_tiers;
    dest_parameter_count = deceleration ? &s_deceleration_parameter_count : &s_acceleration_parameter_count;
    dest_tier_count = deceleration ? &s_deceleration_cascade_tier_count : &s_acceleration_cascade_tier_count;

    memset(dest_parameters, 0, sizeof(s_acceleration_parameters));
    memset(dest_tiers, 0, sizeof(s_acceleration_cascade_tiers));
    for (uint16_t i = 0U; i < parameter_count; i++) {
        if (!Modifiy_DecodePackedParameter(&parameters[i], &dest_parameters[i])) return false;
    }
    for (uint16_t i = 0U; i < tier_count; i++) {
        if (!Modifiy_DecodePackedCascadeTier(&tiers[i], &dest_tiers[i])) return false;
    }
    *dest_parameter_count = parameter_count;
    *dest_tier_count = tier_count;

    if (!deceleration && same_for_both_directions) {
        memcpy(s_deceleration_parameters, s_acceleration_parameters, sizeof(s_acceleration_parameters));
        memcpy(s_deceleration_cascade_tiers, s_acceleration_cascade_tiers, sizeof(s_acceleration_cascade_tiers));
        s_deceleration_parameter_count = s_acceleration_parameter_count;
        s_deceleration_cascade_tier_count = s_acceleration_cascade_tier_count;
    }
    return true;
}

bool Modifiy_FinalizeStagedConfiguration(bool same_for_both_directions)
{
    uint32_t amin = UINT32_MAX, amax = 0U, dmin = UINT32_MAX, dmax = 0U;
    if (s_acceleration_parameter_count == 0U || s_deceleration_parameter_count == 0U ||
        s_acceleration_parameter_count > MODIFIY_PARAMETER_CAPACITY ||
        s_deceleration_parameter_count > MODIFIY_PARAMETER_CAPACITY ||
        s_acceleration_cascade_tier_count > MODIFIY_CASCADE_TIER_CAPACITY ||
        s_deceleration_cascade_tier_count > MODIFIY_CASCADE_TIER_CAPACITY) return false;

    if (same_for_both_directions) {
        if (s_acceleration_parameter_count != s_deceleration_parameter_count ||
            s_acceleration_cascade_tier_count != s_deceleration_cascade_tier_count) return false;
    } else {
        for (uint16_t i = 0U; i < s_acceleration_parameter_count; i++) {
            if (s_acceleration_parameters[i].freq_start_x10 < amin) amin = s_acceleration_parameters[i].freq_start_x10;
            if (s_acceleration_parameters[i].freq_end_x10 > amax) amax = s_acceleration_parameters[i].freq_end_x10;
        }
        for (uint16_t i = 0U; i < s_deceleration_parameter_count; i++) {
            if (s_deceleration_parameters[i].freq_start_x10 < dmin) dmin = s_deceleration_parameters[i].freq_start_x10;
            if (s_deceleration_parameters[i].freq_end_x10 > dmax) dmax = s_deceleration_parameters[i].freq_end_x10;
        }
        if (amin != dmin || amax != dmax) return false;
    }

    s_same_for_both_directions = same_for_both_directions;
    s_is_decelerating = false;
    s_last_selected_freq_x10 = 0U;
    s_active_parameters = s_acceleration_parameters;
    s_parameter_count = s_acceleration_parameter_count;
    s_active_cascade_tiers = s_acceleration_cascade_tiers;
    s_active_cascade_tier_count = s_acceleration_cascade_tier_count;
    s_active_parameter_index = 0U;
    s_active_cascade_tier_index = UINT16_MAX;
    s_nominal_modulation_ratio_scaled = 0L;
    s_async_carrier_base_x10 = 0U;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_x10 = 0L;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio_scaled = 0L;
        s_config.modulation_ratio_limit_scaled = s_active_parameters[0].modulation_ratio_limit_scaled;
        s_config.carrier_frequency_x10 = 0U;
        s_config.sync_n = 1U;
        s_config.switchangle_bank = s_active_parameters[0].switchangle_bank;
        s_config.waveform = s_active_parameters[0].waveform;
    }
    return true;
}

bool Modifiy_SetDualPackedParameters(const ModifiyPackedParameter_t *acceleration,
    uint16_t acceleration_count, const ModifiyPackedParameter_t *deceleration,
    uint16_t deceleration_count, bool same_for_both_directions)
{
    return Modifiy_SetDualPackedParametersWithCascade(acceleration, acceleration_count, NULL, 0U,
        deceleration, deceleration_count, NULL, 0U, same_for_both_directions);
}

bool Modifiy_SetPackedParameters(const ModifiyPackedParameter_t *parameters, uint16_t count)
{
    return Modifiy_SetDualPackedParameters(parameters, count, parameters, count, true);
}

/* 流式固化状态：逐条解码到已有策略表。 */
static uint16_t s_flash_load_acc_count;
static uint16_t s_flash_load_acc_tier_count;
static uint16_t s_flash_load_dec_count;
static uint16_t s_flash_load_dec_tier_count;
static uint16_t s_flash_load_received;
static bool s_flash_load_same;

bool Modifiy_BeginPackedFlashLoad(uint16_t acc_count, uint16_t acc_tier_count,
                                  uint16_t dec_count, uint16_t dec_tier_count,
                                  bool same_for_both_directions)
{
    if (acc_count == 0U || acc_count > MODIFIY_PARAMETER_CAPACITY ||
        dec_count == 0U || dec_count > MODIFIY_PARAMETER_CAPACITY ||
        acc_tier_count > MODIFIY_CASCADE_TIER_CAPACITY ||
        dec_tier_count > MODIFIY_CASCADE_TIER_CAPACITY) return false;
    if (same_for_both_directions &&
        (acc_count != dec_count || acc_tier_count != dec_tier_count)) return false;
    Modifiy_EnsureParametersInitialized();
    memset(s_acceleration_parameters, 0, sizeof(s_acceleration_parameters));
    memset(s_deceleration_parameters, 0, sizeof(s_deceleration_parameters));
    memset(s_acceleration_cascade_tiers, 0, sizeof(s_acceleration_cascade_tiers));
    memset(s_deceleration_cascade_tiers, 0, sizeof(s_deceleration_cascade_tiers));
    s_flash_load_acc_count = acc_count;
    s_flash_load_acc_tier_count = acc_tier_count;
    s_flash_load_dec_count = same_for_both_directions ? 0U : dec_count;
    s_flash_load_dec_tier_count = same_for_both_directions ? 0U : dec_tier_count;
    s_flash_load_received = 0U;
    s_flash_load_same = same_for_both_directions;
    return true;
}

bool Modifiy_PushPackedFlashRecord(bool deceleration, bool tier,
                                   uint16_t index, const void *packed)
{
    uint16_t count = deceleration ? s_flash_load_dec_count : s_flash_load_acc_count;
    uint16_t tier_count = deceleration ? s_flash_load_dec_tier_count : s_flash_load_acc_tier_count;
    ModifiyParameter_t *parameters = deceleration ? s_deceleration_parameters : s_acceleration_parameters;
    ModifiyCascadeTier_t *tiers = deceleration ? s_deceleration_cascade_tiers : s_acceleration_cascade_tiers;

    uint16_t prefix = deceleration ? (uint16_t)(s_flash_load_acc_count +
                                                 s_flash_load_acc_tier_count +
                                                 s_flash_load_dec_count)
                                   : 0U;
    if (packed == NULL) return false;
    if (tier) {
        if (!deceleration) prefix = s_flash_load_acc_count;
        if (index >= tier_count || s_flash_load_received != (uint16_t)(prefix + index)) return false;
        if (!Modifiy_DecodePackedCascadeTier((const ModifiyPackedCascadeTier_t *)packed,
                                              &tiers[index])) return false;
    } else {
        if (index >= count || s_flash_load_received != (uint16_t)(prefix + index)) return false;
        if (!Modifiy_DecodePackedParameter((const ModifiyPackedParameter_t *)packed,
                                            &parameters[index])) return false;
    }
    s_flash_load_received++;
    return true;
}

bool Modifiy_EndPackedFlashLoad(void)
{
    uint16_t expected = (uint16_t)(s_flash_load_acc_count + s_flash_load_acc_tier_count +
                                   s_flash_load_dec_count + s_flash_load_dec_tier_count);
    if (s_flash_load_received != expected) return false;
    if (!Modifiy_IsValidParameterTable(s_acceleration_parameters, s_flash_load_acc_count)) return false;
    if (s_flash_load_same) {
        memcpy(s_deceleration_parameters, s_acceleration_parameters, sizeof(s_acceleration_parameters));
        memcpy(s_deceleration_cascade_tiers, s_acceleration_cascade_tiers, sizeof(s_acceleration_cascade_tiers));
        s_flash_load_dec_count = s_flash_load_acc_count;
        s_flash_load_dec_tier_count = s_flash_load_acc_tier_count;
    } else if (!Modifiy_IsValidParameterTable(s_deceleration_parameters, s_flash_load_dec_count)) {
        return false;
    }
    s_acceleration_parameter_count = s_flash_load_acc_count;
    s_acceleration_cascade_tier_count = s_flash_load_acc_tier_count;
    s_deceleration_parameter_count = s_flash_load_dec_count;
    s_deceleration_cascade_tier_count = s_flash_load_dec_tier_count;
    return Modifiy_FinalizeStagedConfiguration(s_flash_load_same);
}

bool Modifiy_ExportPackedRecord(bool deceleration, bool tier,
                                uint16_t index, void *out)
{
    const ModifiyParameter_t *parameters = deceleration ? s_deceleration_parameters : s_acceleration_parameters;
    const ModifiyCascadeTier_t *tiers = deceleration ? s_deceleration_cascade_tiers : s_acceleration_cascade_tiers;
    uint16_t count = deceleration ? s_deceleration_parameter_count : s_acceleration_parameter_count;
    uint16_t tier_count = deceleration ? s_deceleration_cascade_tier_count : s_acceleration_cascade_tier_count;
    if (out == NULL) return false;
    if (tier) {
        return index < tier_count &&
               Modifiy_EncodePackedCascadeTier(&tiers[index], (ModifiyPackedCascadeTier_t *)out);
    }
    return index < count &&
           Modifiy_EncodePackedParameter(&parameters[index], (ModifiyPackedParameter_t *)out);
}

static const ModifiyParameter_t *Modifiy_FindParameter(uint32_t freq_x10, uint16_t *index)
{
    uint16_t count = Modifiy_GetParameterCount();
    uint32_t max_freq_x10 = 0U;
    for (uint16_t i = 0U; i < count; i++) {
        if (Modifiy_IsEnabled(&s_active_parameters[i]) &&
            s_active_parameters[i].freq_end_x10 > max_freq_x10)
            max_freq_x10 = s_active_parameters[i].freq_end_x10;
    }
    if (max_freq_x10 == 0U) return NULL;
    if (freq_x10 > max_freq_x10) freq_x10 = max_freq_x10;

    for (uint16_t i = 0U; i < count; i++) {
        const ModifiyParameter_t *parameter = &s_active_parameters[i];
        if (!Modifiy_IsEnabled(parameter) || freq_x10 < parameter->freq_start_x10) continue;
        if (freq_x10 < parameter->freq_end_x10 ||
            (freq_x10 == max_freq_x10 && parameter->freq_end_x10 == max_freq_x10)) {
            *index = i;
            return parameter;
        }
    }
    return NULL;
}
/* USER CODE END 0 */

void Modifiy_Init(void)
{
    /* 全量重初始化：默认参数与开关角段 bank 按当前目录重新解析。 */
    Modifiy_InitializeParameters();
    Modifiy_SetDefault();
}

void Modifiy_Reset(void)
{
    Modifiy_SetDefault();
}

uint32_t Modifiy_Select(uint32_t freq_x10)
{
    uint16_t parameter_index = 0U;
    const ModifiyParameter_t *parameter;
    int32_t ratio_scaled;
    bool use_alternate = false;

/* 当前选中策略的随机载波配置 */
    bool selected_random_enabled = false;
    uint32_t selected_random_amplitude_x10 = 0U;
    uint32_t selected_random_interval_us = 0U;
    /* 方波斩波方式（见 ModSquareChop_t）与"是否走异步载波"判定。 */
    uint8_t square_chop_mode = (uint8_t)MOD_SQUARE_CHOP_SYNC;
    bool async_carrier_selected = false;

    Modifiy_EnsureParametersInitialized();

    if (freq_x10 == 0U) {
        Modifiy_ResetFrequencyDirection();
        Modifiy_Reset();
        return 0U;
    }

/* 按频率升降方向选择加速或减速表 */
    if (s_last_selected_freq_x10 == 0U) {
        s_is_decelerating = false;
    } else if (freq_x10 < s_last_selected_freq_x10) {
        s_is_decelerating = true;
    } else if (freq_x10 > s_last_selected_freq_x10) {
        s_is_decelerating = false;
    }
    Modifiy_ActivateDirection(s_is_decelerating);

    parameter = Modifiy_FindParameter(freq_x10, &parameter_index);
    if (parameter == NULL) return 0U;

    if (freq_x10 > parameter->freq_end_x10) {
        freq_x10 = parameter->freq_end_x10;
    }
    s_last_selected_freq_x10 = freq_x10;
    ratio_scaled = Modifiy_CalculateRatio(parameter_index, freq_x10);
    s_active_parameter_index = parameter_index;

/* 默认取父参数策略值 */
    ModMode_t selected_mode = parameter->mode;
    ModulationWaveform_t selected_waveform = parameter->waveform;
    uint32_t selected_async_carrier_x10 =
        Modifiy_CalculateAsyncCarrierX10(parameter, freq_x10);
    uint16_t selected_sync_ratio = parameter->sync_carrier_ratio;
    uint16_t selected_bank = parameter->switchangle_bank;

    bool selected_hfi_enabled = parameter->high_frequency_injection_enabled;
    uint32_t selected_hfi_frequency_x10 = parameter->hfi_frequency_x10;
    uint32_t selected_hfi_amplitude_x1e6 = parameter->hfi_amplitude_x1e6;
    bool selected_hfi_harmonic_proportional = parameter->hfi_harmonic_proportional;
    bool selected_hfi_amplitude_proportional = parameter->hfi_amplitude_proportional;

    s_active_cascade_tier_index = UINT16_MAX;
    s_selected_cascade_random_enabled = false;
    s_selected_cascade_random_amplitude_x10 = 0U;
    s_selected_cascade_random_interval_us = 0U;

/* CASCADE 父策略按调制比选择子策略 */
    if (parameter->mode == MOD_CASCADE) {
        int32_t scaled_ratio = ratio_scaled;
        int32_t best_distance = INT32_MAX;

        for (uint16_t ti = 0U; ti < s_active_cascade_tier_count; ++ti) {
            const ModifiyCascadeTier_t *tier = &s_active_cascade_tiers[ti];
            if (tier->parent_index != parameter_index) continue;

            int32_t lo = tier->ratio_min_scaled;
            int32_t hi = tier->ratio_max_scaled;
            int32_t distance = 0;

            if (scaled_ratio < lo) distance = lo - scaled_ratio;
            else if (scaled_ratio >= hi) distance = scaled_ratio - hi + 1;
            else {
                s_active_cascade_tier_index = ti;
                break;
            }

            if (distance < best_distance) {
                best_distance = distance;
                s_active_cascade_tier_index = ti;
            }
        }

        if (s_active_cascade_tier_index == UINT16_MAX) return 0U;

        const ModifiyCascadeTier_t *tier =
            &s_active_cascade_tiers[s_active_cascade_tier_index];
        selected_mode = tier->mode;
        selected_waveform = tier->waveform;
        selected_sync_ratio = tier->sync_carrier_ratio;
        selected_bank = tier->switchangle_bank;

        s_selected_cascade_random_enabled = tier->random_carrier_enabled;
        s_selected_cascade_random_amplitude_x10 = tier->random_amplitude_x10;
        s_selected_cascade_random_interval_us = tier->random_interval_us;

        selected_hfi_enabled = tier->high_frequency_injection_enabled;
        selected_hfi_frequency_x10 = tier->hfi_frequency_x10;
        selected_hfi_amplitude_x1e6 = tier->hfi_amplitude_x1e6;
        selected_hfi_harmonic_proportional = tier->hfi_harmonic_proportional;
        selected_hfi_amplitude_proportional = tier->hfi_amplitude_proportional;

        if (selected_mode == MOD_ASYN) {
            if (tier->carrier_auto_enabled) {
                selected_async_carrier_x10 = (uint32_t)Modifiy_CalculateCurveValue(
                    freq_x10, parameter->freq_start_x10, parameter->freq_end_x10,
                    (int32_t)tier->carrier_start_x10,
                    (int32_t)tier->carrier_end_x10,
                    tier->carrier_slope_exp_x1000);
            } else {
                selected_async_carrier_x10 = tier->carrier_start_x10;
            }
        }
        use_alternate = true;
    }

    /*
     * 方波有 SYNC / ASYNC 两种斩波方式：SYNC 载波由基波导出，ASYNC 复用
     * 异步载波机制。级联子策略不保存斩波字段，方波子策略按六步换向处理。
     */
    square_chop_mode = (selected_mode == MOD_SQUARE) ?
        (uint8_t)(use_alternate ? (uint8_t)MOD_SQUARE_CHOP_SYNC
                                : parameter->square_chop_mode) :
        (uint8_t)MOD_SQUARE_CHOP_SYNC;
    async_carrier_selected = (selected_mode == MOD_ASYN) ||
        ((selected_mode == MOD_SQUARE) &&
         (square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_ASYNC));
    s_square_async_chop = (selected_mode == MOD_SQUARE) && async_carrier_selected;

/* 从选中的 ASYNC 行或层解析随机载波设置 */
    if (async_carrier_selected) {
        if (parameter->mode == MOD_CASCADE) {
            selected_random_enabled = s_selected_cascade_random_enabled;
            selected_random_amplitude_x10 = s_selected_cascade_random_amplitude_x10;
            selected_random_interval_us = s_selected_cascade_random_interval_us;
        } else {
            selected_random_enabled = parameter->random_carrier_enabled;
            selected_random_amplitude_x10 = parameter->random_amplitude_x10;
            selected_random_interval_us = parameter->random_interval_us;
        }
    }

/* 仅所选策略不使用随机载波时清除随机状态；
   同一策略内普通频率变更保留定时器相位与随机偏移。 */
    if (!selected_random_enabled || selected_random_amplitude_x10 == 0U ||
        selected_random_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_x10 = 0L;
    } else {
        s_random_carrier_offset_x10 = Modifiy_ClampI32(
            s_random_carrier_offset_x10,
            -(int32_t)selected_random_amplitude_x10,
             (int32_t)selected_random_amplitude_x10);
    }

    s_config.mode = selected_mode;
    s_config.modulation_ratio_scaled = ratio_scaled;
    s_config.carrier_frequency_x10 = 0U;
    s_config.sync_n = 1U;
    s_config.square_floating = false;
    s_config.square_freewheel_chopped = false;
    s_config.switchangle_bank = 0U;
    s_config.waveform = selected_waveform;
    s_config.high_frequency_injection_enabled = selected_hfi_enabled &&
        (selected_mode == MOD_ASYN) &&
        (selected_waveform <= MOD_WAVEFORM_DPWM3);
    s_config.hfi_frequency_x10 = selected_hfi_frequency_x10;
    s_config.hfi_amplitude_x1e6 = selected_hfi_amplitude_x1e6;
    s_config.hfi_harmonic_proportional = selected_hfi_harmonic_proportional;
    s_config.hfi_amplitude_proportional = selected_hfi_amplitude_proportional;
    s_config.dtc = parameter->dtc;
/* 将 DTC 幂律环宽曲线归一化到当前频段 */
    s_config.dtc.curve_f_start_x10 = (uint16_t)parameter->freq_start_x10;
    s_config.dtc.curve_f_end_x10 = (uint16_t)parameter->freq_end_x10;
/* 0 表示无上限，上位机可将该字段留零 */
    s_config.modulation_ratio_limit_scaled =
        (parameter->modulation_ratio_limit_scaled > 0L) ?
        parameter->modulation_ratio_limit_scaled : MODIFIY_RATIO_WIRE_MAX_SCALED;

    switch (selected_mode) {
        case MOD_ASYN:
/* 按当前基波频率重算基础载波 */
            s_async_carrier_base_x10 = use_alternate ? selected_async_carrier_x10 :
                Modifiy_CalculateAsyncCarrierX10(parameter, freq_x10);

            if (selected_random_enabled && selected_random_amplitude_x10 > 0U &&
                selected_random_interval_us >= MODIFIY_RANDOM_INTERVAL_MIN_US) {
/* 基础曲线变化时保持当前随机偏移 */
                s_config.carrier_frequency_x10 = (uint32_t)Modifiy_ClampI32(
                    (int32_t)s_async_carrier_base_x10 + s_random_carrier_offset_x10,
                    1L, (int32_t)MODIFIY_RANDOM_CARRIER_MAX_HZ_X10);
            } else {
/* 本段禁用随机载波，恢复基础值 */
                s_random_carrier_elapsed_us = 0U;
                s_random_carrier_offset_x10 = 0L;
                s_config.carrier_frequency_x10 = s_async_carrier_base_x10;
            }
            break;

        case MOD_SYNC:
            s_config.sync_n = selected_sync_ratio;
            {
                uint64_t prod = (uint64_t)freq_x10 * (uint64_t)selected_sync_ratio;
                s_config.carrier_frequency_x10 = (prod > MODIFIY_CARRIER_MAX_HZ_X10) ?
                    MODIFIY_CARRIER_MAX_HZ_X10 : (uint32_t)prod;
            }
            break;

        case MOD_Switchangle:
            s_config.switchangle_bank = selected_bank;
            if (s_config.switchangle_bank == MODIFIY_SWITCHANGLE_AUTO_BANK) {
                /* AUTO：按频率位置在全部策略（计算型 + 目录动态表）中
                   反向映射，低频段对应高编号。 */
                uint32_t total = (uint32_t)SWITCHANGLE_TOTAL +
                                 (uint32_t)SwitchAngle_DynamicBankCount();
                uint32_t span = parameter->freq_end_x10 - parameter->freq_start_x10;
                uint32_t pos = (span > 0U) ? (freq_x10 - parameter->freq_start_x10) : 0U;
                uint32_t idx;
                if (total == 0U) {
                    s_config.switchangle_bank = 0U;
                } else {
                    idx = (span > 0U) ? ((pos * total) / span) : 0U;
                    if (idx >= total) idx = total - 1U;
                    s_config.switchangle_bank = (uint16_t)(total - 1U - idx);
                }
            }
            s_config.modulation_ratio_scaled = Modifiy_LimitSwitchAngleRatio(
                ratio_scaled, s_config.switchangle_bank);
            break;

        case MOD_SQUARE:
            s_config.modulation_ratio_scaled = Modifiy_LimitSquareRatio(ratio_scaled);
            s_config.square_floating =
                (parameter->square_pwm_mode != (uint8_t)MOD_SQUARE_PWM_THREE_PHASE);
            s_config.square_freewheel_chopped =
                (parameter->square_pwm_mode == (uint8_t)MOD_SQUARE_PWM_SYNC);
            if (square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_SYNC) {
                uint32_t pulses_per_step = (uint32_t)parameter->sync_carrier_ratio;
                if (pulses_per_step < 1U) {
                    pulses_per_step = MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
                }
                if (pulses_per_step > MODIFIY_SQUARE_MAX_PULSES_PER_STEP) {
                    pulses_per_step = MODIFIY_SQUARE_MAX_PULSES_PER_STEP;
                }
                {
                    uint32_t sync_n = pulses_per_step * 6U;
                    uint64_t prod = (uint64_t)freq_x10 * (uint64_t)sync_n;
                    /* 载波被硬件上限钳位时必须同步缩减 sync_n：
                       SPWM_SetFrequency 的同步相位步进按 2^32/sync_n 计算，
                       若只钳载波而保留原 sync_n，实际基波频率会成倍偏低，
                       且每次 TIM1 载波中断都要做一次 32 位软件除法，
                       高载波下挤占 USART2 接收/发送中断时间并诱发断连。 */
                    if (prod > MODIFIY_CARRIER_MAX_HZ_X10) {
                        sync_n = (uint32_t)(MODIFIY_CARRIER_MAX_HZ_X10 / freq_x10);
                        prod = (uint64_t)freq_x10 * (uint64_t)sync_n;
                    }
                    if (sync_n < 6U) sync_n = 6U;
                    if (sync_n > 65535U) sync_n = 65535U;
                    s_config.sync_n = (uint16_t)sync_n;
                    s_config.carrier_frequency_x10 = (prod > MODIFIY_CARRIER_MAX_HZ_X10) ?
                        MODIFIY_CARRIER_MAX_HZ_X10 : (uint32_t)prod;
                }
            } else {
                s_async_carrier_base_x10 = use_alternate ? selected_async_carrier_x10 :
                    Modifiy_CalculateAsyncCarrierX10(parameter, freq_x10);
                if (selected_random_enabled && selected_random_amplitude_x10 > 0U &&
                    selected_random_interval_us >= MODIFIY_RANDOM_INTERVAL_MIN_US) {
                    s_config.carrier_frequency_x10 = (uint32_t)Modifiy_ClampI32(
                        (int32_t)s_async_carrier_base_x10 + s_random_carrier_offset_x10,
                        1L, (int32_t)MODIFIY_RANDOM_CARRIER_MAX_HZ_X10);
                } else {
                    s_random_carrier_elapsed_us = 0U;
                    s_random_carrier_offset_x10 = 0L;
                    s_config.carrier_frequency_x10 = s_async_carrier_base_x10;
                }
                s_config.sync_n = 1U;
            }
            break;

        case MOD_DTC:
/* 直接电压矢量切换，无载波频率 */
            s_config.carrier_frequency_x10 = 0U;
            s_config.sync_n = 0U;
            s_config.high_frequency_injection_enabled = false;
            break;

        default:
            break;
    }

    s_nominal_modulation_ratio_scaled = s_config.modulation_ratio_scaled;
    return freq_x10;
}

static int32_t Modifiy_ApplyRatioLimitAndGeometry(int32_t ratio_scaled)
{
    if (s_config.mode == MOD_Switchangle) {
        ratio_scaled = Modifiy_LimitSwitchAngleRatio(ratio_scaled, s_config.switchangle_bank);
    } else if (s_config.mode == MOD_SQUARE) {
        ratio_scaled = Modifiy_LimitSquareRatio(ratio_scaled);
    }
/* 比例链末端钳位，在开关角几何限制之后生效。
   方波模式调制比上限为物理值 1.273，不受此用户配置比例限制。 */
    if (s_config.mode != MOD_SQUARE && s_config.modulation_ratio_limit_scaled > 0L &&
        ratio_scaled > s_config.modulation_ratio_limit_scaled) {
        ratio_scaled = s_config.modulation_ratio_limit_scaled;
    }
    return ratio_scaled;
}

void Modifiy_ApplyRatioMultiplier(uint32_t multiplier_x1000)
{
    int32_t ratio;
    if (multiplier_x1000 > 2000U) multiplier_x1000 = 2000U;
    if (s_active_parameter_index >= Modifiy_GetParameterCount()) return;
/* 收窄到 int32 前先饱和，防止高增益乘积回绕为负被误判为零。 */
    ratio = (int32_t)(((int64_t)s_nominal_modulation_ratio_scaled *
                       (int64_t)multiplier_x1000 + 500LL) / 1000LL);
    s_config.modulation_ratio_scaled = Modifiy_ApplyRatioLimitAndGeometry(ratio);
}

void Modifiy_ApplyOutputScale(uint32_t scale_x1000)
{
    int32_t ratio;
    if (scale_x1000 > 1000U) scale_x1000 = 1000U;
    ratio = (int32_t)(((int64_t)s_config.modulation_ratio_scaled *
                       (int64_t)scale_x1000 + 500LL) / 1000LL);
    if (ratio <= 0L) ratio = 0L;
    s_config.modulation_ratio_scaled = Modifiy_ApplyRatioLimitAndGeometry(ratio);
}

static bool Modifiy_AsyncCarrierActive(void)
{
    /* 异步调制的载波与方波的异步斩波共用同一套随机偏移/基频更新逻辑。 */
    return (s_config.mode == MOD_ASYN) ||
           ((s_config.mode == MOD_SQUARE) && s_square_async_chop);
}

bool Modifiy_UpdateRandomCarrier(uint32_t elapsed_us)
{
    const ModifiyParameter_t *parameter;
    uint32_t elapsed_total, interval;
    int32_t amplitude, offset;
    bool enabled;

    Modifiy_EnsureParametersInitialized();
    if (s_active_parameter_index >= Modifiy_GetParameterCount()) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_x10 = 0L;
        return false;
    }

    parameter = &s_active_parameters[s_active_parameter_index];
    enabled = parameter->random_carrier_enabled;
    amplitude = (int32_t)parameter->random_amplitude_x10;
    interval = parameter->random_interval_us;

    if (s_active_cascade_tier_index != UINT16_MAX &&
        s_active_cascade_tier_index < s_active_cascade_tier_count &&
        s_active_cascade_tiers[s_active_cascade_tier_index].parent_index ==
            s_active_parameter_index) {
        enabled = s_selected_cascade_random_enabled;
        amplitude = (int32_t)s_selected_cascade_random_amplitude_x10;
        interval = s_selected_cascade_random_interval_us;
    }

    if (!Modifiy_AsyncCarrierActive() || !enabled || amplitude <= 0 ||
        interval < MODIFIY_RANDOM_INTERVAL_MIN_US) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_x10 = 0L;
        if (Modifiy_AsyncCarrierActive()) s_config.carrier_frequency_x10 = s_async_carrier_base_x10;
        return false;
    }

    s_random_carrier_offset_x10 = Modifiy_ClampI32(
        s_random_carrier_offset_x10, -amplitude, amplitude);

/* 65.535 s 间隔上限下两项均小于 2^32，用 32 位取模避免 __udivmoddi4。 */
    elapsed_total = s_random_carrier_elapsed_us + elapsed_us;
    if (elapsed_total < interval) {
        s_random_carrier_elapsed_us = elapsed_total;
        return false;
    }

    s_random_carrier_elapsed_us = elapsed_total % interval;
/* 2*Q16 - 65536 映射为 [-1, 1) 定点，再按幅度缩放。 */
    offset = (int32_t)((((int64_t)(2L * (int32_t)Modifiy_NextRandomQ16() - 65536L) *
                         (int64_t)amplitude) + 32768LL) >> 16);
    s_random_carrier_offset_x10 = offset;
    s_config.carrier_frequency_x10 = (uint32_t)Modifiy_ClampI32(
        (int32_t)s_async_carrier_base_x10 + offset,
        1L, (int32_t)MODIFIY_RANDOM_CARRIER_MAX_HZ_X10);
    return true;
}

const ModulationConfig_t *Modifiy_GetConfig(void)
{
    return &s_config;
}

bool Modifiy_IsSquareAsyncChop(void)
{
    return s_square_async_chop;
}

/* 续流方式编码：0=非方波 1=二极管续流（120°，回流常通）
   2=同步整流（120°，回流斩波） 3=三相同步斩波（180°）。 */
uint8_t Modifiy_GetSquareTopology(void)
{
    if (s_config.mode != MOD_SQUARE) return 0U;
    if (!s_config.square_floating) return 3U;
    return s_config.square_freewheel_chopped ? 2U : 1U;
}

const ModifiyParameter_t *Modifiy_GetParameters(uint16_t *count)
{
    Modifiy_EnsureParametersInitialized();
    if (count != NULL) *count = Modifiy_GetParameterCount();
    return s_active_parameters;
}

bool Modifiy_SetParameter(uint16_t index, const ModifiyParameter_t *parameter)
{
    uint16_t count;
    ModifiyParameter_t previous;
    Modifiy_EnsureParametersInitialized();
    count = Modifiy_GetParameterCount();
    if (parameter == NULL || index >= count || !Modifiy_IsValidParameter(parameter)) return false;
    previous = s_active_parameters[index];
    s_active_parameters[index] = *parameter;
    if (!Modifiy_IsValidParameterTable(s_active_parameters, count)) {
        s_active_parameters[index] = previous;
        return false;
    }
    return true;
}

static void Modifiy_ActivateDirection(bool decelerating)
{
    ModifiyParameter_t *wanted;
    uint16_t wanted_count;
    if (decelerating && !s_same_for_both_directions) {
        wanted = s_deceleration_parameters;
        wanted_count = s_deceleration_parameter_count;
    } else {
        wanted = s_acceleration_parameters;
        wanted_count = s_acceleration_parameter_count;
    }

    if (s_active_parameters != wanted || s_parameter_count != wanted_count) {
        s_active_parameters = wanted;
        s_parameter_count = wanted_count;
        s_active_cascade_tiers = (decelerating && !s_same_for_both_directions) ?
            s_deceleration_cascade_tiers : s_acceleration_cascade_tiers;
        s_active_cascade_tier_count = (decelerating && !s_same_for_both_directions) ?
            s_deceleration_cascade_tier_count : s_acceleration_cascade_tier_count;
        s_active_parameter_index = 0U;
        s_active_cascade_tier_index = UINT16_MAX;
        s_nominal_modulation_ratio_scaled = 0L;
        s_async_carrier_base_x10 = 0U;
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_x10 = 0L;
        s_random_state = 0xA341316CU;
        s_square_async_chop = false;
    }
}

bool Modifiy_SetDualParameters(const ModifiyParameter_t *acceleration,
    uint16_t acceleration_count, const ModifiyParameter_t *deceleration,
    uint16_t deceleration_count, bool same_for_both_directions)
{
    uint32_t acceleration_min = UINT32_MAX, acceleration_max = 0U;
    uint32_t deceleration_min = UINT32_MAX, deceleration_max = 0U;
    Modifiy_EnsureParametersInitialized();
    if (!Modifiy_IsValidParameterTable(acceleration, acceleration_count)) return false;

    for (uint16_t i = 0U; i < acceleration_count; ++i) {
        if (acceleration[i].freq_start_x10 < acceleration_min) acceleration_min = acceleration[i].freq_start_x10;
        if (acceleration[i].freq_end_x10 > acceleration_max) acceleration_max = acceleration[i].freq_end_x10;
    }

    if (same_for_both_directions) {
        deceleration = acceleration;
        deceleration_count = acceleration_count;
    } else {
        if (!Modifiy_IsValidParameterTable(deceleration, deceleration_count)) return false;
        for (uint16_t i = 0U; i < deceleration_count; ++i) {
            if (deceleration[i].freq_start_x10 < deceleration_min) deceleration_min = deceleration[i].freq_start_x10;
            if (deceleration[i].freq_end_x10 > deceleration_max) deceleration_max = deceleration[i].freq_end_x10;
        }
        if (acceleration_min != deceleration_min ||
            acceleration_max != deceleration_max) return false;
    }

    memset(s_acceleration_parameters, 0, sizeof(s_acceleration_parameters));
    memset(s_deceleration_parameters, 0, sizeof(s_deceleration_parameters));
    memcpy(s_acceleration_parameters, acceleration,
           (size_t)acceleration_count * sizeof(s_acceleration_parameters[0]));
    memcpy(s_deceleration_parameters, deceleration,
           (size_t)deceleration_count * sizeof(s_deceleration_parameters[0]));

    s_acceleration_parameter_count = acceleration_count;
    s_deceleration_parameter_count = deceleration_count;
    s_same_for_both_directions = same_for_both_directions;
    s_is_decelerating = false;
    s_last_selected_freq_x10 = 0U;
    Modifiy_ActivateDirection(false);

    s_active_parameter_index = 0U;
    s_active_cascade_tier_index = UINT16_MAX;
    s_nominal_modulation_ratio_scaled = 0L;
    s_async_carrier_base_x10 = 0U;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_x10 = 0L;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio_scaled = 0L;
        s_config.modulation_ratio_limit_scaled = s_active_parameters[0].modulation_ratio_limit_scaled;
        s_config.carrier_frequency_x10 = 0U;
        s_config.sync_n = 1U;
        s_config.switchangle_bank = s_active_parameters[0].switchangle_bank;
        s_config.waveform = s_active_parameters[0].waveform;
    }
    return true;
}

bool Modifiy_SetParameters(const ModifiyParameter_t *parameters, uint16_t count)
{
    return Modifiy_SetDualParameters(parameters, count, parameters, count, true);
}

const ModifiyParameter_t *Modifiy_GetAccelerationParameters(uint16_t *count)
{
    Modifiy_EnsureParametersInitialized();
    if (count != NULL) *count = s_acceleration_parameter_count;
    return s_acceleration_parameters;
}

const ModifiyParameter_t *Modifiy_GetDecelerationParameters(uint16_t *count)
{
    Modifiy_EnsureParametersInitialized();
    if (count != NULL) *count = s_deceleration_parameter_count;
    return s_deceleration_parameters;
}

const ModifiyCascadeTier_t *Modifiy_GetAccelerationCascadeTiers(uint16_t *count)
{
    Modifiy_EnsureParametersInitialized();
    if (count != NULL) *count = s_acceleration_cascade_tier_count;
    return s_acceleration_cascade_tiers;
}

const ModifiyCascadeTier_t *Modifiy_GetDecelerationCascadeTiers(uint16_t *count)
{
    Modifiy_EnsureParametersInitialized();
    if (count != NULL) *count = s_deceleration_cascade_tier_count;
    return s_deceleration_cascade_tiers;
}

bool Modifiy_AreAccelerationDecelerationSame(void)
{
    Modifiy_EnsureParametersInitialized();
    return s_same_for_both_directions;
}

void Modifiy_ResetFrequencyDirection(void)
{
    Modifiy_EnsureParametersInitialized();
    s_last_selected_freq_x10 = 0U;
    s_is_decelerating = false;
    Modifiy_ActivateDirection(false);
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_x10 = 0L;
}

bool Modifiy_SetWaveform(ModulationWaveform_t waveform)
{
    Modifiy_EnsureParametersInitialized();
    if (waveform < MOD_WAVEFORM_SPWM || waveform > MOD_WAVEFORM_DPWM3) return false;
    s_config.waveform = waveform;
    for (uint16_t i = 0U; i < s_acceleration_parameter_count; i++) {
        if (s_acceleration_parameters[i].mode == MOD_ASYN) s_acceleration_parameters[i].waveform = waveform;
    }
    for (uint16_t i = 0U; i < s_deceleration_parameter_count; i++) {
        if (s_deceleration_parameters[i].mode == MOD_ASYN) s_deceleration_parameters[i].waveform = waveform;
    }
    return true;
}

ModulationWaveform_t Modifiy_GetWaveform(void)
{
    return s_config.waveform;
}
