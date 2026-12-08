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
#include "app_switchangle.h"   /* SWITCHANGLE_TOTAL / SWITCHANGLE_STRAT_NUM */
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>

/* Deliberately noinline under LTO: one 20-field initializer instead of five. */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
void Modifiy_GetDefaultDtcConfig(DTCConfig_t *out)
{
    static const DTCConfig_t defaults = DTC_CONFIG_DEFAULT;
    if (out != NULL) *out = defaults;
}

/* Packed word i holds ref[lo[i]] in its low half and ref[hi[i]] in its high
   half. Word 5 holds updates/s and the geometry mode instead. */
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

/* Carrier ceiling and random-carrier bounds now come from modifiy.h so the
   protocol parser, the validator and the SPWM driver cannot drift apart. */
#define MODIFIY_RANDOM_CARRIER_MAX_HZ MODIFIY_CARRIER_MAX_HZ
#define MODIFIY_HFI_DEFAULT_FREQUENCY_HZ 350.0f
#define MODIFIY_HFI_DEFAULT_AMPLITUDE    0.2f
#define MODIFIY_HFI_MAX_FREQUENCY_HZ     48000.0f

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
static float s_nominal_modulation_ratio;
static float s_async_carrier_base_hz;
static uint16_t s_active_parameter_index;
static uint32_t s_random_carrier_elapsed_us;
/* Current randomized carrier deviation. Kept across ordinary frequency updates. */
static float s_random_carrier_offset_hz;
static uint32_t s_random_state = 0xA341316CU;
static bool s_selected_cascade_random_enabled;
static float s_selected_cascade_random_amplitude_hz;
static uint32_t s_selected_cascade_random_interval_us;
/* 方波当前是否走异步斩波（FIXED/AUTO）：随机载波与频率更新都按此判定。 */
static bool s_square_async_chop;

/*
 * Default strategy rows are stored compactly, then expanded to a full
 * ModifiyParameter_t at start-up.
 *
 * A full row costs 136 B, but only nine fields actually differ between the
 * eight defaults (mode, frequency range, carrier segment, automatic-carrier
 * flag, modulation-ratio range and compensation). Every other field is either
 * constant across all rows (waveform, slope exponent, ratio exponent, ratio
 * limit, switch-angle bank) or unconditionally overwritten right after the copy
 * (the HFI block below, and the switch-angle bank of the CHM rows). Holding
 * only the varying part keeps the table at 8 x 32 B = 256 B instead of
 * 8 x 136 B = 1 088 B, which matters on a 64 KiB part that is within a few
 * hundred bytes of its flash limit.
 *
 * The expansion is bit-for-bit identical to the previous full-table literals:
 * fields omitted here are exactly the ones that were zero in the literals or
 * overwritten afterwards.
 */
typedef struct
{
    float   freq_start_hz;
    float   freq_end_hz;
    float   carrier_start_hz; /* carrier segment; 0 when the mode has none */
    float   carrier_end_hz;
    float   ratio_start;
    float   ratio_end;
    float   compensation;
    uint8_t mode;             /* ModMode_t */
    uint8_t control;          /* bit0: automatic carrier */
} ModifiyDefaultRow_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModifiyDefaultRow_t) == 32U,
               "ModifiyDefaultRow_t padding regression");
#endif

#define MODIFIY_DEFAULT_AUTO_CARRIER 0x01U

static const ModifiyDefaultRow_t s_default_parameters[MODIFIY_DEFAULT_PARAMETER_COUNT] = {
    /* 0 */ {  0.0f,   1.5f, 100.0f, 100.0f, 0.000f, 0.050f, 0.1f, MOD_ASYN,         MODIFIY_DEFAULT_AUTO_CARRIER},
    /* 1 */ {  1.5f,  12.5f, 100.0f, 450.0f, 0.050f, 0.150f, 0.1f, MOD_ASYN,         MODIFIY_DEFAULT_AUTO_CARRIER},
    /* 2 */ { 12.5f,  31.0f, 450.0f, 450.0f, 0.150f, 0.500f, 0.1f, MOD_ASYN,         0U},
    /* 3 */ { 31.0f,  43.0f,   0.0f,   0.0f, 0.500f, 0.700f, 0.1f, MOD_Switchangle, 0U},
    /* 4 */ { 43.0f,  61.0f,   0.0f,   0.0f, 0.700f, 0.800f, 0.0f, MOD_Switchangle, 0U},
    /* 5 */ { 61.0f,  72.0f,   0.0f,   0.0f, 0.800f, 1.000f, 0.0f, MOD_Switchangle, 0U},
    /* 6 */ { 72.0f,  84.0f,   0.0f,   0.0f, 1.000f, 1.273f, 0.0f, MOD_Switchangle, 0U},
    /* 7 */ { 84.0f, 600.0f,   0.0f,   0.0f, 1.273f, 1.273f, 0.0f, MOD_SQUARE,      0U},
};

static void Modifiy_ExpandDefaultRow(ModifiyParameter_t *dst,
                                     const ModifiyDefaultRow_t *src)
{
    /* Also clears the DTC block, the sync ratio and every HFI field. */
    memset(dst, 0, sizeof(*dst));

    dst->mode = (ModMode_t)src->mode;
    dst->freq_start_hz = src->freq_start_hz;
    dst->freq_end_hz = src->freq_end_hz;

    /* Only the asynchronous rows own a carrier segment, and it spans the same
       frequency range as the row itself. */
    if (dst->mode == MOD_ASYN) {
        dst->carrier_seg_freq_start_hz = src->freq_start_hz;
        dst->carrier_seg_freq_end_hz = src->freq_end_hz;
        dst->random_carrier_amplitude_hz = 10.0f;
        dst->random_carrier_interval_us = MODIFIY_RANDOM_INTERVAL_DEFAULT_US;
    }
    dst->carrier_seg_carrier_start_hz = src->carrier_start_hz;
    dst->carrier_seg_carrier_end_hz = src->carrier_end_hz;
    dst->carrier_auto_enabled =
        ((src->control & MODIFIY_DEFAULT_AUTO_CARRIER) != 0U);
    dst->carrier_slope_exponent = 1.0f;

    dst->waveform = MOD_WAVEFORM_SPWM;
    dst->ratio_mode = (dst->mode == MOD_SQUARE) ? MOD_RATIO_FIXED : MOD_RATIO_AUTO;
    /* 方波占空比 D = m*pi/4。默认 m = 1.273 使占空比满量程，
       即开机默认仍是纯六步（与旧固件一致）。 */
    dst->modulation_ratio = (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_DUTY_RATIO : 0.0f;
    dst->modulation_ratio_start = (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_DUTY_RATIO : src->ratio_start;
    dst->modulation_ratio_end = (dst->mode == MOD_SQUARE) ? MODIFIY_SQUARE_FULL_DUTY_RATIO : src->ratio_end;
    /* 默认方波：同步倍频载波、每步 1 个脉冲，回流桥臂常通（二极管续流），
       即经典六步单管斩波形态。 */
    if (dst->mode == MOD_SQUARE) {
        dst->square_chop_mode = (uint8_t)MOD_SQUARE_CHOP_SYNC;
        dst->square_pwm_mode = (uint8_t)MOD_SQUARE_PWM_ASYNC;
        dst->sync_carrier_ratio = (uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
    }
    dst->modulation_ratio_exponent = 1.0f;
    dst->modulation_ratio_compensation = src->compensation;
    dst->modulation_ratio_limit = MODIFIY_RATIO_WIRE_MAX;
    dst->switchangle_bank = MODIFIY_SWITCHANGLE_AUTO_BANK;

    dst->high_frequency_injection_enabled = false;
    dst->hfi_frequency_hz = MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
    dst->hfi_amplitude = MODIFIY_HFI_DEFAULT_AMPLITUDE;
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
    return parameter->freq_end_hz > parameter->freq_start_hz;
}

static float Modifiy_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static void Modifiy_NormalizeHfi(float *frequency_hz, float *amplitude)
{
    if (frequency_hz != NULL) {
        if (!isfinite(*frequency_hz)) *frequency_hz = MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
        else *frequency_hz = Modifiy_Clamp(fabsf(*frequency_hz), 1.0f,
                                           MODIFIY_HFI_MAX_FREQUENCY_HZ);
    }
    if (amplitude != NULL) {
        if (!isfinite(*amplitude)) *amplitude = MODIFIY_HFI_DEFAULT_AMPLITUDE;
        else *amplitude = Modifiy_Clamp(fabsf(*amplitude), 0.0f, 2.0f);
    }
}

static float Modifiy_NextRandomUnit(void)
{
    uint32_t value = s_random_state;
    value ^= value << 13U;
    value ^= value >> 17U;
    value ^= value << 5U;
    s_random_state = value;
    return (float)(value >> 8U) / 16777215.0f;
}

/* ---- fixed-point t^exponent (replaces libm powf, ~2.2 KB) ----------------
   The curve helpers only ever raise a normalised progress value t in [0, 1]
   to a positive exponent, so log2/exp2 with two 33-entry tables is enough.
   Relative error stays near 1e-3 worst case and 1e-4 for the exponents the
   V/f and carrier-slope curves normally use. */
static const uint16_t s_log2_1p_q12[33] = {
    0, 182, 358, 530, 696, 858, 1016, 1169,
    1319, 1465, 1607, 1746, 1882, 2015, 2145, 2272,
    2396, 2518, 2637, 2754, 2869, 2982, 3092, 3200,
    3307, 3412, 3514, 3615, 3715, 3812, 3908, 4003,
    4096,
};
static const uint16_t s_exp2m1_q16[33] = {
    0, 1435, 2902, 4400, 5932, 7496, 9096, 10730,
    12400, 14106, 15850, 17633, 19454, 21315, 23216, 25160,
    27146, 29175, 31249, 33369, 35534, 37747, 40009, 42320,
    44682, 47095, 49562, 52082, 54658, 57289, 59979, 62727,
    65535,
};

uint32_t Modifiy_FixedPowQ16(uint32_t t_q16, uint32_t exponent_x1000)
{
    int32_t k = 0;
    uint32_t v = t_q16;
    int32_t u_q16, log2_1p, log2_t_q12, ip, fp, mant;
    uint32_t idx, r_q16, fi, fr_q16, value_q16;
    int64_t y_q12;

    if (exponent_x1000 == 0U) return 65536U;
    if (t_q16 == 0U) return 0U;
    if (t_q16 >= 65536U) return 65536U;

    /* log2(t): normalise to [0.5, 1) -> t = m * 2^k, then log2(1 + u). */
    while (v < 32768U) { v <<= 1; k--; }
    u_q16 = (int32_t)(v << 1) - 65536;
    idx = ((uint32_t)u_q16 >> 11);
    if (idx > 31U) idx = 31U;
    r_q16 = (((uint32_t)u_q16 & 0x7FFU) << 5);
    log2_1p = (int32_t)s_log2_1p_q12[idx] +
              (int32_t)(((int32_t)((int32_t)s_log2_1p_q12[idx + 1U] -
                                   (int32_t)s_log2_1p_q12[idx]) * (int32_t)r_q16) >> 16);
    log2_t_q12 = (k << 12) + log2_1p - 4096;

    y_q12 = ((int64_t)exponent_x1000 * (int64_t)log2_t_q12) / 1000LL;

    /* exp2(y) = 2^ip * 2^fp with fp in [0, 1). */
    ip = (int32_t)(y_q12 >> 12);
    fp = (int32_t)(y_q12 & 4095);
    fi = ((uint32_t)fp >> 7);
    if (fi > 31U) fi = 31U;
    fr_q16 = (((uint32_t)fp & 0x7FU) << 9);
    mant = (int32_t)s_exp2m1_q16[fi] +
           (int32_t)(((int32_t)((int32_t)s_exp2m1_q16[fi + 1U] -
                                (int32_t)s_exp2m1_q16[fi]) * (int32_t)fr_q16) >> 16);
    value_q16 = 65536U + (uint32_t)mant;
    if (ip > 0) return 65536U;       /* only reachable for a negative exponent */
    if (ip < -16) return 0U;
    return value_q16 >> (-ip);
}

static float Modifiy_Pow(uint32_t t_q16, uint32_t exponent_x1000)
{
    return (float)Modifiy_FixedPowQ16(t_q16, exponent_x1000) * (1.0f / 65536.0f);
}

static float Modifiy_CalculateCurveValue(float input, float input_start,
                                         float input_end, float output_start,
                                         float output_end, float exponent)
{
    float t;
    if (input_end <= input_start || input <= input_start) return output_start;
    if (input >= input_end) return output_end;
    t = (input - input_start) / (input_end - input_start);
    return output_start + (output_end - output_start) *
           Modifiy_Pow((uint32_t)(t * 65536.0f), (uint32_t)(exponent * 1000.0f));
}

static float Modifiy_CalculateAsyncCarrierFrequency(
    const ModifiyParameter_t *parameter, float freq_hz)
{
    return Modifiy_CalculateCurveValue(
        freq_hz, parameter->carrier_seg_freq_start_hz,
        parameter->carrier_seg_freq_end_hz,
        parameter->carrier_seg_carrier_start_hz,
        parameter->carrier_seg_carrier_end_hz,
        parameter->carrier_slope_exponent);
}

static void Modifiy_InitializeParameters(void)
{
    uint16_t strategy_count = (uint16_t)SWITCHANGLE_STRAT_NUM;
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
    s_nominal_modulation_ratio = 0.0f;

    for (uint16_t segment = 0U; segment < MODIFIY_SWITCHANGLE_PARAMETER_COUNT; segment++) {
        uint16_t bank_id = 0U;
        if (strategy_count > 1U) {
            bank_id = (uint16_t)((((uint32_t)(MODIFIY_SWITCHANGLE_PARAMETER_COUNT - 1U - segment) *
                (strategy_count - 1U)) + (MODIFIY_SWITCHANGLE_PARAMETER_COUNT - 1U) / 2U) /
                (MODIFIY_SWITCHANGLE_PARAMETER_COUNT - 1U));
        }
        s_acceleration_parameters[MODIFIY_ASYNC_PARAMETER_COUNT + segment].switchangle_bank = bank_id;
    }

    memcpy(s_deceleration_parameters, s_acceleration_parameters,
           sizeof(s_acceleration_parameters));
    s_parameters_initialized = true;
}

static void Modifiy_EnsureParametersInitialized(void)
{
    if (!s_parameters_initialized) Modifiy_InitializeParameters();
}

static float Modifiy_CalculateRatio(uint16_t parameter_index, float freq_hz)
{
    const ModifiyParameter_t *parameter = &s_active_parameters[parameter_index];
    float ratio;
    if (parameter->ratio_mode == MOD_RATIO_FIXED) {
        ratio = parameter->modulation_ratio + parameter->modulation_ratio_compensation;
    } else {
        ratio = Modifiy_CalculateCurveValue(freq_hz,
            parameter->freq_start_hz, parameter->freq_end_hz,
            parameter->modulation_ratio_start, parameter->modulation_ratio_end,
            parameter->modulation_ratio_exponent);
        ratio += parameter->modulation_ratio_compensation;
    }
    /* SPWM/SVPWM/DPWM allow overmodulation. Only negative m is invalid;
       the timer compare conversion later limits the physical CCR to 0..ARR. */
    return (ratio > 0.0f) ? ratio : 0.0f;
}

static float Modifiy_LimitSwitchAngleRatio(float ratio, uint16_t bank_id)
{
    float min_ratio, max_ratio;
    if (bank_id < SWITCHANGLE_STRAT_NUM) {
        /* 模型中的调制比范围是 Q16 定点整数，取用时换算回浮点。 */
        min_ratio = (float)switchangle_banks[bank_id].m_min_q / (float)POLY_M_ONE;
        max_ratio = (float)switchangle_banks[bank_id].m_max_q / (float)POLY_M_ONE;
    } else if (bank_id < SWITCHANGLE_TOTAL) {
        /* 计算型策略（CP / EP）的调制比范围与查表策略一致。 */
        min_ratio = 0.0f;
        max_ratio = 1.274f;
    } else {
        return ratio;
    }
    ratio = Modifiy_Clamp(ratio, min_ratio, max_ratio);
    ratio = (float)(uint32_t)(ratio * 1000.0f + 0.5f) / 1000.0f;
    return Modifiy_Clamp(ratio, min_ratio, max_ratio);
}

static float Modifiy_LimitSquareRatio(float ratio)
{
    /*
     * 方波占空比按 D = m*pi/4 线性映射：m = 0 -> D = 0，
     * m = 1.273（约等于 4/pi）-> D = 1，即满占空比的六步方波。
     * 超过 1.273 的调制比不会再改变波形，只会让上报值与实际占空比脱节，
     * 所以这里按物理定义把调制比限制在 [0, 1.273]——这是取值域约束，
     * 不是对溢出的兜底。
     */
    if (!(ratio > 0.0f)) return 0.0f;
    return (ratio > MODIFIY_SQUARE_FULL_DUTY_RATIO) ? MODIFIY_SQUARE_FULL_DUTY_RATIO : ratio;
}

static void Modifiy_SetDefault(void)
{
    Modifiy_EnsureParametersInitialized();
    s_active_parameter_index = MODIFIY_ASYNC_PARAMETER_INDEX;
    s_config.mode = MOD_ASYN;
    s_config.modulation_ratio = 0.0f;
    s_config.modulation_ratio_limit = MODIFIY_RATIO_WIRE_MAX;
    s_config.carrier_frequency = Modifiy_CalculateAsyncCarrierFrequency(
        &s_active_parameters[MODIFIY_ASYNC_PARAMETER_INDEX], 0.0f);
    s_config.sync_n = 1U;
    s_config.square_floating = false;
    s_config.square_freewheel_chopped = false;
    s_config.switchangle_bank = 0U;
    s_config.waveform = s_active_parameters[MODIFIY_ASYNC_PARAMETER_INDEX].waveform;
    s_config.high_frequency_injection_enabled = false;
    s_config.hfi_frequency_hz = MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
    s_config.hfi_amplitude = MODIFIY_HFI_DEFAULT_AMPLITUDE;
    s_config.hfi_harmonic_proportional = false;
    s_config.hfi_amplitude_proportional = false;
    s_async_carrier_base_hz = s_config.carrier_frequency;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_hz = 0.0f;
}

static bool Modifiy_IsValidCarrierSegment(float freq_start_hz, float freq_end_hz,
    float carrier_start_hz, float carrier_end_hz, float *max_carrier_hz)
{
    if (!isfinite(freq_start_hz) || !isfinite(freq_end_hz) ||
        !isfinite(carrier_start_hz) || !isfinite(carrier_end_hz) ||
        freq_start_hz < 0.0f || freq_end_hz <= freq_start_hz ||
        freq_end_hz > MODIFIY_FUNDAMENTAL_MAX_HZ ||
        carrier_start_hz < 0.0f || carrier_end_hz < 0.0f ||
        carrier_start_hz > MODIFIY_CARRIER_MAX_HZ ||
        carrier_end_hz > MODIFIY_CARRIER_MAX_HZ) return false;

    if (max_carrier_hz != NULL) {
        if (carrier_start_hz > *max_carrier_hz) *max_carrier_hz = carrier_start_hz;
        if (carrier_end_hz > *max_carrier_hz) *max_carrier_hz = carrier_end_hz;
    }
    return true;
}

static bool Modifiy_IsValidAsyncSegments(const ModifiyParameter_t *parameters, uint16_t count)
{
    for (uint16_t i = 0U; i < count; i++) {
        if (parameters[i].mode != MOD_ASYN) continue;
        if (fabsf(parameters[i].freq_start_hz - parameters[i].carrier_seg_freq_start_hz) > 0.001f ||
            fabsf(parameters[i].freq_end_hz - parameters[i].carrier_seg_freq_end_hz) > 0.001f) return false;
    }
    return true;
}

static bool Modifiy_IsValidParameter(const ModifiyParameter_t *parameter)
{
    float max_carrier_hz = 0.0f;
    if (parameter == NULL) return false;

    if (parameter->mode < MOD_ASYN || parameter->mode > MOD_DTC ||
        !isfinite(parameter->freq_start_hz) || !isfinite(parameter->freq_end_hz) ||
        !isfinite(parameter->carrier_slope_exponent) ||
        !isfinite(parameter->random_carrier_amplitude_hz) ||
        !isfinite(parameter->hfi_frequency_hz) || !isfinite(parameter->hfi_amplitude) ||
        !isfinite(parameter->modulation_ratio) ||
        !isfinite(parameter->modulation_ratio_start) || !isfinite(parameter->modulation_ratio_end) ||
        !isfinite(parameter->modulation_ratio_exponent) ||
        !isfinite(parameter->modulation_ratio_compensation) ||
        !isfinite(parameter->modulation_ratio_limit) ||
        parameter->freq_start_hz < 0.0f || parameter->freq_end_hz < parameter->freq_start_hz ||
        parameter->freq_end_hz > MODIFIY_FUNDAMENTAL_MAX_HZ ||
        parameter->carrier_slope_exponent <= 0.0f || parameter->random_carrier_amplitude_hz < 0.0f ||
        parameter->random_carrier_amplitude_hz > MODIFIY_RANDOM_AMPLITUDE_MAX_HZ ||
        parameter->hfi_frequency_hz < 1.0f || parameter->hfi_frequency_hz > MODIFIY_HFI_MAX_FREQUENCY_HZ ||
        parameter->hfi_amplitude < 0.0f || parameter->hfi_amplitude > 2.0f ||
        parameter->modulation_ratio < 0.0f ||
        parameter->modulation_ratio_start < 0.0f ||
        parameter->modulation_ratio_end < 0.0f ||
        parameter->modulation_ratio_exponent <= 0.0f ||
        parameter->modulation_ratio_limit < 0.0f ||
        parameter->waveform > MOD_WAVEFORM_THI_TRIANGLE || parameter->ratio_mode > MOD_RATIO_FIXED) return false;

    if (parameter->mode == MOD_ASYN) {
        if (!Modifiy_IsValidCarrierSegment(parameter->carrier_seg_freq_start_hz,
                parameter->carrier_seg_freq_end_hz, parameter->carrier_seg_carrier_start_hz,
                parameter->carrier_seg_carrier_end_hz, &max_carrier_hz) ||
            parameter->carrier_seg_freq_start_hz < parameter->freq_start_hz ||
            parameter->carrier_seg_freq_end_hz > parameter->freq_end_hz) return false;
    }

    if (parameter->mode == MOD_SQUARE) {
        if (parameter->square_chop_mode > (uint8_t)MOD_SQUARE_CHOP_ASYNC) return false;
        if (parameter->square_pwm_mode > (uint8_t)MOD_SQUARE_PWM_THREE_PHASE) return false;
        if (parameter->square_chop_mode != (uint8_t)MOD_SQUARE_CHOP_ASYNC) {
            /* 每一步（60°）固定脉冲数，至少 1 个；每电周期的载波更新次数
               是 6N，必须落在 sync_n 的 uint16 范围内，所以 N 的上限是
               65535/6。载波频率 = 6N*f，超过载波上限时由 SPWM 层按既有
               规则钳位，不在此拒绝，否则高频段的老参数表会在回读-下发
               往返后被判为非法。 */
            if (parameter->sync_carrier_ratio < 1U ||
                parameter->sync_carrier_ratio > MODIFIY_SQUARE_MAX_PULSES_PER_STEP) return false;
        } else {
            /* 异步斩波：恒定频率或随基波变化，起止频率都必须是有效正数，
               且位于载波上限之内；carrier_auto_enabled 只决定用哪一个。 */
            if (!isfinite(parameter->carrier_seg_carrier_start_hz) ||
                !isfinite(parameter->carrier_seg_carrier_end_hz) ||
                parameter->carrier_seg_carrier_start_hz < 1.0f ||
                parameter->carrier_seg_carrier_end_hz < 1.0f ||
                parameter->carrier_seg_carrier_start_hz > MODIFIY_CARRIER_MAX_HZ ||
                parameter->carrier_seg_carrier_end_hz > MODIFIY_CARRIER_MAX_HZ) return false;
            if (parameter->carrier_seg_carrier_start_hz > max_carrier_hz)
                max_carrier_hz = parameter->carrier_seg_carrier_start_hz;
            if (parameter->carrier_seg_carrier_end_hz > max_carrier_hz)
                max_carrier_hz = parameter->carrier_seg_carrier_end_hz;
        }
    }

    if (parameter->random_carrier_enabled &&
        ((parameter->mode != MOD_ASYN &&
          !(parameter->mode == MOD_SQUARE &&
            parameter->square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_ASYNC)) ||
         parameter->random_carrier_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US ||
         parameter->random_carrier_interval_us > MODIFIY_RANDOM_INTERVAL_MAX_US ||
         max_carrier_hz + parameter->random_carrier_amplitude_hz > MODIFIY_RANDOM_CARRIER_MAX_HZ)) return false;

    if (parameter->mode != MOD_ASYN && parameter->mode != MOD_SYNC &&
        parameter->mode != MOD_Switchangle && parameter->mode != MOD_SQUARE &&
        parameter->mode != MOD_CASCADE && parameter->mode != MOD_DTC) return false;
    if (parameter->mode == MOD_SYNC && parameter->sync_carrier_ratio < 2U) return false;
    if (parameter->mode == MOD_Switchangle &&
        parameter->switchangle_bank != MODIFIY_SWITCHANGLE_AUTO_BANK &&
        parameter->switchangle_bank >= SWITCHANGLE_TOTAL) return false;
    if (parameter->mode == MOD_Switchangle && SWITCHANGLE_TOTAL == 0U) return false;
    if (parameter->mode == MOD_DTC &&
        (parameter->freq_end_hz > MODIFIY_DTC_MAX_FREQUENCY_HZ ||
         parameter->modulation_ratio_start + parameter->modulation_ratio_compensation < 0.0f ||
         parameter->modulation_ratio_start + parameter->modulation_ratio_compensation > 2.0f ||
         parameter->modulation_ratio_end + parameter->modulation_ratio_compensation < 0.0f ||
         parameter->modulation_ratio_end + parameter->modulation_ratio_compensation > 2.0f ||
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
    float first_start = 65535.0f, max_end = 0.0f;
    if (parameters == NULL || count == 0U || count > MODIFIY_PARAMETER_CAPACITY) return false;

    for (uint16_t i = 0U; i < count; i++) {
        if (!Modifiy_IsValidParameter(&parameters[i]) || !Modifiy_IsEnabled(&parameters[i])) return false;
        if (parameters[i].freq_start_hz < first_start) first_start = parameters[i].freq_start_hz;
        if (parameters[i].freq_end_hz > max_end) max_end = parameters[i].freq_end_hz;
    }
    if (!Modifiy_IsValidAsyncSegments(parameters, count)) return false;

    for (uint16_t i = 0U; i < count; i++) {
        for (uint16_t j = (uint16_t)(i + 1U); j < count; j++) {
            bool overlaps = parameters[i].freq_start_hz < parameters[j].freq_end_hz &&
                            parameters[j].freq_start_hz < parameters[i].freq_end_hz;
            if (overlaps) return false;
        }
    }

    float cursor = first_start;
    for (uint16_t visited = 0U; visited < count; visited++) {
        float next_end = cursor;
        bool found = false;
        for (uint16_t i = 0U; i < count; i++) {
            if (fabsf(parameters[i].freq_start_hz - cursor) <= 0.001f) {
                if (found) return false;
                found = true;
                next_end = parameters[i].freq_end_hz;
            }
        }
        if (!found || next_end <= cursor) return false;
        cursor = next_end;
    }
    return fabsf(cursor - max_end) <= 0.001f;
}

static int32_t Modifiy_ScaleSigned(float value, float scale)
{
    float scaled = value * scale;
    if (scaled >= 0.0f) scaled += 0.5f;
    else scaled -= 0.5f;
    if (scaled > 2147483000.0f) return INT32_MAX;
    if (scaled < -2147483000.0f) return INT32_MIN;
    return (int32_t)scaled;
}

static uint32_t Modifiy_ScaleUnsigned(float value, float scale)
{
    float scaled;
    if (!isfinite(value) || value < 0.0f) return 0U;
    scaled = value * scale + 0.5f;
    if (scaled >= 4294967040.0f) return UINT32_MAX;
    return (uint32_t)scaled;
}

bool Modifiy_EncodePackedParameter(const ModifiyParameter_t *source, ModifiyPackedParameter_t *packed)
{
    ModifiyParameter_t normalized;
    if (source == NULL || packed == NULL) return false;
    normalized = *source;
    if (normalized.mode == MOD_DTC && normalized.dtc.loop_width_us_x1000 == 0U) {
        DTCConfig_t defaults; Modifiy_GetDefaultDtcConfig(&defaults);
        normalized.dtc = defaults;
    }
    Modifiy_NormalizeHfi(&normalized.hfi_frequency_hz, &normalized.hfi_amplitude);
    source = &normalized;
    if (!Modifiy_IsValidParameter(source)) return false;
    if (source->freq_start_hz * 10.0f > 4294967040.0f || source->freq_end_hz * 10.0f > 4294967040.0f ||
        source->carrier_seg_carrier_start_hz * 10.0f > 4294967040.0f ||
        source->carrier_seg_carrier_end_hz * 10.0f > 4294967040.0f ||
        source->random_carrier_amplitude_hz * 10.0f > 4294967040.0f ||
        source->modulation_ratio * 1000000.0f > (float)MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_start * 1000000.0f > (float)MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_end * 1000000.0f > (float)MODIFIY_RATIO_WIRE_MAX_SCALED ||
        fabsf(source->modulation_ratio_compensation) * 1000000.0f > (float)MODIFIY_RATIO_WIRE_MAX_SCALED ||
        source->modulation_ratio_limit * 1000000.0f > (float)MODIFIY_RATIO_WIRE_MAX_SCALED) return false;

    memset(packed, 0, sizeof(*packed));
    packed->ratio_start_scaled = Modifiy_ScaleSigned(
        source->ratio_mode == MOD_RATIO_FIXED ? source->modulation_ratio : source->modulation_ratio_start, 1000000.0f);
    packed->ratio_end_scaled = Modifiy_ScaleSigned(
        source->ratio_mode == MOD_RATIO_FIXED ? source->modulation_ratio : source->modulation_ratio_end, 1000000.0f);
    packed->ratio_exp_x1000 = Modifiy_ScaleUnsigned(source->modulation_ratio_exponent, 1000.0f);
    packed->compensation_scaled = Modifiy_ScaleSigned(source->modulation_ratio_compensation, 1000000.0f);
    packed->ratio_limit_scaled = Modifiy_ScaleSigned(source->modulation_ratio_limit, 1000000.0f);
    packed->carrier_slope_exp_x1000 = Modifiy_ScaleUnsigned(source->carrier_slope_exponent, 1000.0f);
    packed->freq_start_x10 = Modifiy_ScaleUnsigned(source->freq_start_hz, 10.0f);
    packed->freq_end_x10 = Modifiy_ScaleUnsigned(source->freq_end_hz, 10.0f);
    packed->carrier_start_x10 = Modifiy_ScaleUnsigned(source->carrier_seg_carrier_start_hz, 10.0f);
    packed->carrier_end_x10 = Modifiy_ScaleUnsigned(source->carrier_seg_carrier_end_hz, 10.0f);
    packed->random_amplitude_x10 = Modifiy_ScaleUnsigned(source->random_carrier_amplitude_hz, 10.0f);
    packed->random_interval_us = source->random_carrier_interval_us;
    packed->hfi_frequency_x10 = Modifiy_ScaleUnsigned(source->hfi_frequency_hz, 10.0f);
    packed->hfi_amplitude_x1e6 = Modifiy_ScaleUnsigned(source->hfi_amplitude, 1000000.0f);
    packed->mode_specific_value = source->mode == MOD_SYNC ? source->sync_carrier_ratio :
        (source->mode == MOD_Switchangle ? source->switchangle_bank :
         (source->mode == MOD_SQUARE ?
          ((source->square_chop_mode != (uint8_t)MOD_SQUARE_CHOP_ASYNC) ?
           (source->sync_carrier_ratio != 0U ? source->sync_carrier_ratio :
            (uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP) : 0U) : 0U));
    packed->control = (uint8_t)(((uint8_t)source->mode & 0x07U) |
        (((uint8_t)source->waveform & 0x07U) << 3U) |
        (((uint8_t)source->ratio_mode & 0x01U) << 6U));
    /* flags bit5 = 载波来源为独立频率（ASYNC）、bit6 = 回流桥臂同步斩波
       （PWM_SYNC）、bit7 = 180° 三桥臂同时斩波（THREE_PHASE）。三者的关系：
         bit7 = 0 时拓扑是 120° 浮空，bit6 再区分续流方式；
         bit7 = 1 时拓扑是 180° 三桥臂，bit6 无意义、写 0。
       旧主机写出的方波行三位全 0，读回来是"同步倍频载波 + 二极管续流 +
       120° 浮空"，这是唯一能同时表达拓扑与续流且不破坏旧报文位布局的编码。 */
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
    /* Every REF adaptive column is persisted in the former reserved wire
       slots (two uint16 host values per uint32 column). */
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
    /* Carry the polygon code in the high nibble (see modifiy.h). Keep the
       low nibble at 1 so radius decoding still recognizes the x1000 unit. */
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
    parameter->waveform = (ModulationWaveform_t)((packed->control >> 3U) & 0x07U);
    parameter->ratio_mode = (ModulationRatioMode_t)((packed->control >> 6U) & 0x01U);
    parameter->carrier_auto_enabled = (packed->flags & 0x01U) != 0U;
    parameter->random_carrier_enabled = (packed->flags & 0x02U) != 0U;
    parameter->high_frequency_injection_enabled = (packed->flags & 0x04U) != 0U;
    parameter->hfi_harmonic_proportional = (packed->flags & 0x08U) != 0U;
    parameter->hfi_amplitude_proportional = (packed->flags & 0x10U) != 0U;
    parameter->hfi_frequency_hz = packed->hfi_frequency_x10 != 0U ?
        (float)packed->hfi_frequency_x10 / 10.0f : MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
    parameter->hfi_amplitude = (float)packed->hfi_amplitude_x1e6 / 1000000.0f;
    parameter->freq_start_hz = (float)packed->freq_start_x10 / 10.0f;
    parameter->freq_end_hz = (float)packed->freq_end_x10 / 10.0f;
    parameter->carrier_seg_freq_start_hz = parameter->freq_start_hz;
    parameter->carrier_seg_freq_end_hz = parameter->freq_end_hz;
    parameter->carrier_seg_carrier_start_hz = (float)packed->carrier_start_x10 / 10.0f;
    parameter->carrier_seg_carrier_end_hz = (float)packed->carrier_end_x10 / 10.0f;
    parameter->carrier_slope_exponent = (float)packed->carrier_slope_exp_x1000 / 1000.0f;
    parameter->random_carrier_amplitude_hz = (float)packed->random_amplitude_x10 / 10.0f;
    parameter->random_carrier_interval_us = packed->random_interval_us;
    parameter->modulation_ratio_start = (float)packed->ratio_start_scaled / 1000000.0f;
    parameter->modulation_ratio_end = (float)packed->ratio_end_scaled / 1000000.0f;
    parameter->modulation_ratio = parameter->modulation_ratio_start;
    parameter->modulation_ratio_exponent = (float)packed->ratio_exp_x1000 / 1000.0f;
    parameter->modulation_ratio_compensation = (float)packed->compensation_scaled / 1000000.0f;
    parameter->modulation_ratio_limit = (float)packed->ratio_limit_scaled / 1000000.0f;
    parameter->sync_carrier_ratio = (parameter->mode == MOD_SYNC ||
                                     parameter->mode == MOD_SQUARE) ?
        packed->mode_specific_value : 1U;
    parameter->switchangle_bank = parameter->mode == MOD_Switchangle ?
        packed->mode_specific_value : MODIFIY_SWITCHANGLE_AUTO_BANK;
    /* 方波：flags bit5 = 独立载波频率，bit6 = 回流桥臂同步斩波，bit7 =
       180° 三桥臂同时斩波。bit7 优先，它决定拓扑；拓扑是 120° 浮空时再用
       bit6 决定续流方式。三者全 0 就是"同步倍频 + 二极管续流 + 120° 浮空"。 */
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
    /* Start from the REF defaults, then overlay every non-zero wire column.
       Legacy records have all adaptive columns zero and therefore decode to
       the REF defaults instead of silently disabling the scheduler. */
    {
        DTCConfig_t defaults; Modifiy_GetDefaultDtcConfig(&defaults);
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
    /* The former alignment byte versions the geometry-radius representation
       and now also carries the polygon code in its high nibble. Version 0
       records stored 0.1-mWb ticks (800 == 1.0 n.u.); migrate them once. */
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
    Modifiy_NormalizeHfi(&normalized.hfi_frequency_hz, &normalized.hfi_amplitude);
    source = &normalized;
    if (source->mode > MOD_Switchangle || source->waveform > MOD_WAVEFORM_THI_TRIANGLE ||
        !isfinite(source->ratio_min) || !isfinite(source->ratio_max) ||
        source->ratio_min < 0.0f || source->ratio_max <= source->ratio_min ||
        source->ratio_max > MODIFIY_RATIO_WIRE_MAX || !isfinite(source->carrier_start_hz) ||
        !isfinite(source->carrier_end_hz) || !isfinite(source->carrier_slope_exponent) ||
        source->carrier_slope_exponent <= 0.0f || !isfinite(source->random_carrier_amplitude_hz) ||
        source->random_carrier_amplitude_hz < 0.0f || !isfinite(source->hfi_frequency_hz) ||
        !isfinite(source->hfi_amplitude) || source->hfi_frequency_hz < 1.0f ||
        source->hfi_frequency_hz > MODIFIY_HFI_MAX_FREQUENCY_HZ ||
        source->hfi_amplitude < 0.0f || source->hfi_amplitude > 2.0f ||
        source->random_carrier_amplitude_hz > MODIFIY_RANDOM_AMPLITUDE_MAX_HZ ||
        source->carrier_start_hz < 0.1f || source->carrier_start_hz > MODIFIY_CARRIER_MAX_HZ ||
        source->carrier_end_hz < 0.1f || source->carrier_end_hz > MODIFIY_CARRIER_MAX_HZ ||
        (source->random_carrier_enabled &&
         (source->mode != MOD_ASYN ||
          source->random_carrier_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US ||
          source->random_carrier_interval_us > MODIFIY_RANDOM_INTERVAL_MAX_US ||
          ((source->carrier_start_hz > source->carrier_end_hz) ?
           source->carrier_start_hz : source->carrier_end_hz) +
              source->random_carrier_amplitude_hz > MODIFIY_RANDOM_CARRIER_MAX_HZ)) ||
        (source->mode == MOD_SYNC && source->sync_carrier_ratio < 2U) ||
        (source->mode == MOD_Switchangle &&
         source->switchangle_bank != MODIFIY_SWITCHANGLE_AUTO_BANK &&
         source->switchangle_bank >= SWITCHANGLE_TOTAL)) return false;

    memset(packed, 0, sizeof(*packed));
    packed->parent_index = source->parent_index;
    packed->ratio_min_scaled = Modifiy_ScaleSigned(source->ratio_min, 1000000.0f);
    packed->ratio_max_scaled = Modifiy_ScaleSigned(source->ratio_max, 1000000.0f);
    packed->carrier_start_x10 = Modifiy_ScaleUnsigned(source->carrier_start_hz, 10.0f);
    packed->carrier_end_x10 = Modifiy_ScaleUnsigned(source->carrier_end_hz, 10.0f);
    packed->carrier_slope_exp_x1000 = Modifiy_ScaleUnsigned(source->carrier_slope_exponent, 1000.0f);
    packed->random_amplitude_x10 = Modifiy_ScaleUnsigned(source->random_carrier_amplitude_hz, 10.0f);
    packed->random_interval_us = source->random_carrier_interval_us;
    packed->hfi_frequency_x10 = Modifiy_ScaleUnsigned(source->hfi_frequency_hz, 10.0f);
    packed->hfi_amplitude_x1e6 = Modifiy_ScaleUnsigned(source->hfi_amplitude, 1000000.0f);
    packed->sync_ratio = source->sync_carrier_ratio;
    packed->switchangle_bank = source->switchangle_bank;
    packed->control = (uint8_t)(((uint8_t)source->mode & 0x07U) |
                                (((uint8_t)source->waveform & 0x07U) << 3U));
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
    tier->ratio_min = (float)packed->ratio_min_scaled / 1000000.0f;
    tier->ratio_max = (float)packed->ratio_max_scaled / 1000000.0f;
    tier->mode = (ModMode_t)(packed->control & 7U);
    tier->waveform = (ModulationWaveform_t)((packed->control >> 3U) & 7U);
    tier->carrier_auto_enabled = (packed->flags & 1U) != 0U;
    tier->random_carrier_enabled = (packed->flags & 2U) != 0U;
    tier->high_frequency_injection_enabled = (packed->flags & 4U) != 0U;
    tier->hfi_harmonic_proportional = (packed->flags & 8U) != 0U;
    tier->hfi_amplitude_proportional = (packed->flags & 16U) != 0U;
    tier->hfi_frequency_hz = packed->hfi_frequency_x10 != 0U ?
        (float)packed->hfi_frequency_x10 / 10.0f : MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
    tier->hfi_amplitude = (float)packed->hfi_amplitude_x1e6 / 1000000.0f;
    tier->carrier_start_hz = (float)packed->carrier_start_x10 / 10.0f;
    tier->carrier_end_hz = (float)packed->carrier_end_x10 / 10.0f;
    tier->carrier_slope_exponent = (float)packed->carrier_slope_exp_x1000 / 1000.0f;
    tier->random_carrier_amplitude_hz = (float)packed->random_amplitude_x10 / 10.0f;
    tier->random_carrier_interval_us = packed->random_interval_us;
    tier->sync_carrier_ratio = packed->sync_ratio;
    tier->switchangle_bank = packed->switchangle_bank;
    ModifiyPackedCascadeTier_t check;
    return Modifiy_EncodePackedCascadeTier(tier, &check);
}

static bool Modifiy_IsValidPackedParameterTable(const ModifiyPackedParameter_t *parameters,
    uint16_t count, float *minimum_hz, float *maximum_hz)
{
    ModifiyParameter_t decoded;
    uint16_t minimum_x10 = UINT16_MAX, maximum_x10 = 0U;
    if (parameters == NULL || count == 0U || count > MODIFIY_PARAMETER_CAPACITY) return false;

    for (uint16_t i = 0U; i < count; ++i) {
        if (!Modifiy_DecodePackedParameter(&parameters[i], &decoded) ||
            parameters[i].freq_end_x10 <= parameters[i].freq_start_x10) return false;
        if (parameters[i].freq_start_x10 < minimum_x10) minimum_x10 = parameters[i].freq_start_x10;
        if (parameters[i].freq_end_x10 > maximum_x10) maximum_x10 = parameters[i].freq_end_x10;
    }

    for (uint16_t i = 0U; i < count; ++i) {
        for (uint16_t j = (uint16_t)(i + 1U); j < count; ++j) {
            if (parameters[i].freq_start_x10 < parameters[j].freq_end_x10 &&
                parameters[j].freq_start_x10 < parameters[i].freq_end_x10) return false;
        }
    }

    uint16_t cursor_x10 = minimum_x10;
    for (uint16_t visited = 0U; visited < count; ++visited) {
        bool found = false;
        uint16_t next_end_x10 = cursor_x10;
        for (uint16_t i = 0U; i < count; ++i) {
            if (parameters[i].freq_start_x10 == cursor_x10) {
                if (found) return false;
                found = true;
                next_end_x10 = parameters[i].freq_end_x10;
            }
        }
        if (!found || next_end_x10 <= cursor_x10) return false;
        cursor_x10 = next_end_x10;
    }
    if (cursor_x10 != maximum_x10) return false;
    if (minimum_hz != NULL) *minimum_hz = (float)minimum_x10 / 10.0f;
    if (maximum_hz != NULL) *maximum_hz = (float)maximum_x10 / 10.0f;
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
    float accel_min, accel_max, decel_min = 0.0f, decel_max = 0.0f;
    Modifiy_EnsureParametersInitialized();
    if (!Modifiy_IsValidPackedParameterTable(acceleration, acceleration_count, &accel_min, &accel_max) ||
        !Modifiy_ValidateCascadeTable(acceleration_tiers, acceleration_tier_count, acceleration, acceleration_count)) return false;

    if (same_for_both_directions) {
        deceleration = acceleration;
        deceleration_count = acceleration_count;
        deceleration_tiers = acceleration_tiers;
        deceleration_tier_count = acceleration_tier_count;
    } else if (!Modifiy_IsValidPackedParameterTable(deceleration, deceleration_count, &decel_min, &decel_max) ||
        fabsf(accel_min - decel_min) > 0.001f || fabsf(accel_max - decel_max) > 0.001f ||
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
    s_nominal_modulation_ratio = 0.0f;
    s_async_carrier_base_hz = 0.0f;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_hz = 0.0f;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio = 0.0f;
        s_config.modulation_ratio_limit = s_active_parameters[0].modulation_ratio_limit;
        s_config.carrier_frequency = 0.0f;
        s_config.sync_n = 1U;
        s_config.switchangle_bank = s_active_parameters[0].switchangle_bank;
        s_config.waveform = s_active_parameters[0].waveform;
        s_config.high_frequency_injection_enabled = false;
        s_config.hfi_frequency_hz = MODIFIY_HFI_DEFAULT_FREQUENCY_HZ;
        s_config.hfi_amplitude = MODIFIY_HFI_DEFAULT_AMPLITUDE;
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
    float min_hz = 0.0f, max_hz = 0.0f;
    ModifiyParameter_t *dest_parameters;
    ModifiyCascadeTier_t *dest_tiers;
    uint16_t *dest_parameter_count;
    uint16_t *dest_tier_count;

    Modifiy_EnsureParametersInitialized();
    if (deceleration && same_for_both_directions) return false;
    if (!Modifiy_IsValidPackedParameterTable(parameters, parameter_count, &min_hz, &max_hz) ||
        !Modifiy_ValidateCascadeTable(tiers, tier_count, parameters, parameter_count)) return false;

    if (deceleration) {
        float a_min = 65535.0f, a_max = 0.0f;
        for (uint16_t i = 0U; i < s_acceleration_parameter_count; i++) {
            if (s_acceleration_parameters[i].freq_start_hz < a_min) a_min = s_acceleration_parameters[i].freq_start_hz;
            if (s_acceleration_parameters[i].freq_end_hz > a_max) a_max = s_acceleration_parameters[i].freq_end_hz;
        }
        if (fabsf(min_hz - a_min) > 0.001f || fabsf(max_hz - a_max) > 0.001f) return false;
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
    float amin = 65535.0f, amax = 0.0f, dmin = 65535.0f, dmax = 0.0f;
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
            if (s_acceleration_parameters[i].freq_start_hz < amin) amin = s_acceleration_parameters[i].freq_start_hz;
            if (s_acceleration_parameters[i].freq_end_hz > amax) amax = s_acceleration_parameters[i].freq_end_hz;
        }
        for (uint16_t i = 0U; i < s_deceleration_parameter_count; i++) {
            if (s_deceleration_parameters[i].freq_start_hz < dmin) dmin = s_deceleration_parameters[i].freq_start_hz;
            if (s_deceleration_parameters[i].freq_end_hz > dmax) dmax = s_deceleration_parameters[i].freq_end_hz;
        }
        if (fabsf(amin - dmin) > 0.001f || fabsf(amax - dmax) > 0.001f) return false;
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
    s_nominal_modulation_ratio = 0.0f;
    s_async_carrier_base_hz = 0.0f;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_hz = 0.0f;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio = 0.0f;
        s_config.modulation_ratio_limit = s_active_parameters[0].modulation_ratio_limit;
        s_config.carrier_frequency = 0.0f;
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

static const ModifiyParameter_t *Modifiy_FindParameter(float freq_hz, uint16_t *index)
{
    uint16_t count = Modifiy_GetParameterCount();
    float max_freq = 0.0f;
    for (uint16_t i = 0U; i < count; i++) {
        if (Modifiy_IsEnabled(&s_active_parameters[i]) && s_active_parameters[i].freq_end_hz > max_freq)
            max_freq = s_active_parameters[i].freq_end_hz;
    }
    if (max_freq == 0.0f) return NULL;
    if (freq_hz > max_freq) freq_hz = max_freq;

    for (uint16_t i = 0U; i < count; i++) {
        const ModifiyParameter_t *parameter = &s_active_parameters[i];
        if (!Modifiy_IsEnabled(parameter) || freq_hz < parameter->freq_start_hz) continue;
        if (freq_hz < parameter->freq_end_hz ||
            (freq_hz == max_freq && parameter->freq_end_hz == max_freq)) {
            *index = i;
            return parameter;
        }
    }
    return NULL;
}
/* USER CODE END 0 */

void Modifiy_Init(void)
{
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
    float freq_hz;
    float ratio;
    bool use_alternate = false;

    /* Current selected strategy's random-carrier configuration. */
    bool selected_random_enabled = false;
    float selected_random_amplitude_hz = 0.0f;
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

    /* Select acceleration/deceleration table from frequency direction. */
    if (s_last_selected_freq_x10 == 0U) {
        s_is_decelerating = false;
    } else if (freq_x10 < s_last_selected_freq_x10) {
        s_is_decelerating = true;
    } else if (freq_x10 > s_last_selected_freq_x10) {
        s_is_decelerating = false;
    }
    Modifiy_ActivateDirection(s_is_decelerating);

    freq_hz = (float)freq_x10 * 0.1f;
    parameter = Modifiy_FindParameter(freq_hz, &parameter_index);
    if (parameter == NULL) return 0U;

    if (freq_hz > parameter->freq_end_hz) {
        freq_hz = parameter->freq_end_hz;
        freq_x10 = (uint32_t)(freq_hz * 10.0f + 0.5f);
    }
    s_last_selected_freq_x10 = freq_x10;
    ratio = Modifiy_CalculateRatio(parameter_index, freq_hz);
    s_active_parameter_index = parameter_index;

    /* Default to the parent parameter's strategy values. */
    ModMode_t selected_mode = parameter->mode;
    ModulationWaveform_t selected_waveform = parameter->waveform;
    float selected_async_carrier_hz =
        Modifiy_CalculateAsyncCarrierFrequency(parameter, freq_hz);
    uint16_t selected_sync_ratio = parameter->sync_carrier_ratio;
    uint16_t selected_bank = parameter->switchangle_bank;

    bool selected_hfi_enabled = parameter->high_frequency_injection_enabled;
    float selected_hfi_frequency_hz = parameter->hfi_frequency_hz;
    float selected_hfi_amplitude = parameter->hfi_amplitude;
    bool selected_hfi_harmonic_proportional = parameter->hfi_harmonic_proportional;
    bool selected_hfi_amplitude_proportional = parameter->hfi_amplitude_proportional;

    s_active_cascade_tier_index = UINT16_MAX;
    s_selected_cascade_random_enabled = false;
    s_selected_cascade_random_amplitude_hz = 0.0f;
    s_selected_cascade_random_interval_us = 0U;

    /* A CASCADE parent selects a child strategy from the modulation ratio. */
    if (parameter->mode == MOD_CASCADE) {
        int32_t scaled_ratio = Modifiy_ScaleSigned(ratio, 1000000.0f);
        int32_t best_distance = INT32_MAX;

        for (uint16_t ti = 0U; ti < s_active_cascade_tier_count; ++ti) {
            const ModifiyCascadeTier_t *tier = &s_active_cascade_tiers[ti];
            if (tier->parent_index != parameter_index) continue;

            int32_t lo = Modifiy_ScaleSigned(tier->ratio_min, 1000000.0f);
            int32_t hi = Modifiy_ScaleSigned(tier->ratio_max, 1000000.0f);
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
        s_selected_cascade_random_amplitude_hz = tier->random_carrier_amplitude_hz;
        s_selected_cascade_random_interval_us = tier->random_carrier_interval_us;

        selected_hfi_enabled = tier->high_frequency_injection_enabled;
        selected_hfi_frequency_hz = tier->hfi_frequency_hz;
        selected_hfi_amplitude = tier->hfi_amplitude;
        selected_hfi_harmonic_proportional = tier->hfi_harmonic_proportional;
        selected_hfi_amplitude_proportional = tier->hfi_amplitude_proportional;

        if (selected_mode == MOD_ASYN) {
            if (tier->carrier_auto_enabled) {
                float t = (parameter->freq_end_hz > parameter->freq_start_hz) ?
                    (freq_hz - parameter->freq_start_hz) /
                    (parameter->freq_end_hz - parameter->freq_start_hz) : 0.0f;
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                selected_async_carrier_hz = tier->carrier_start_hz +
                    (tier->carrier_end_hz - tier->carrier_start_hz) *
                    Modifiy_Pow((uint32_t)(t * 65536.0f),
                                (uint32_t)(tier->carrier_slope_exponent * 1000.0f));
            } else {
                selected_async_carrier_hz = tier->carrier_start_hz;
            }
        }
        use_alternate = true;
    }

    /*
     * 方波只有两种斩波方式：SYNC 的载波由基波导出（N 倍频，不参与随机
     * 载波），ASYNC 复用整套异步载波机制（载波分段、斜率、随机偏移）。
     * 级联子策略不保存斩波字段，方波子策略一律按旧的六步换向处理。
     */
    square_chop_mode = (selected_mode == MOD_SQUARE) ?
        (uint8_t)(use_alternate ? (uint8_t)MOD_SQUARE_CHOP_SYNC
                                : parameter->square_chop_mode) :
        (uint8_t)MOD_SQUARE_CHOP_SYNC;
    async_carrier_selected = (selected_mode == MOD_ASYN) ||
        ((selected_mode == MOD_SQUARE) &&
         (square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_ASYNC));
    s_square_async_chop = (selected_mode == MOD_SQUARE) && async_carrier_selected;

    /* Resolve random-carrier settings from the selected ASYNC row/tier. */
    if (async_carrier_selected) {
        if (parameter->mode == MOD_CASCADE) {
            selected_random_enabled = s_selected_cascade_random_enabled;
            selected_random_amplitude_hz = s_selected_cascade_random_amplitude_hz;
            selected_random_interval_us = s_selected_cascade_random_interval_us;
        } else {
            selected_random_enabled = parameter->random_carrier_enabled;
            selected_random_amplitude_hz = parameter->random_carrier_amplitude_hz;
            selected_random_interval_us = parameter->random_carrier_interval_us;
        }
    }

    /*
     * Disable/reset random state only when the selected strategy does not use
     * random carrier. Ordinary frequency changes within an enabled strategy
     * retain both the timer phase and the latest random offset.
     */
    if (!selected_random_enabled || selected_random_amplitude_hz <= 0.0f ||
        selected_random_interval_us < MODIFIY_RANDOM_INTERVAL_MIN_US) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_hz = 0.0f;
    } else {
        s_random_carrier_offset_hz = Modifiy_Clamp(
            s_random_carrier_offset_hz,
            -selected_random_amplitude_hz,
             selected_random_amplitude_hz);
    }

    s_config.mode = selected_mode;
    s_config.modulation_ratio = ratio;
    s_config.carrier_frequency = 0.0f;
    s_config.sync_n = 1U;
    s_config.square_floating = false;
    s_config.square_freewheel_chopped = false;
    s_config.switchangle_bank = 0U;
    s_config.waveform = selected_waveform;
    s_config.high_frequency_injection_enabled = selected_hfi_enabled &&
        (selected_mode == MOD_ASYN) &&
        (selected_waveform <= MOD_WAVEFORM_THI_TRIANGLE);
    s_config.hfi_frequency_hz = selected_hfi_frequency_hz;
    s_config.hfi_amplitude = selected_hfi_amplitude;
    s_config.hfi_harmonic_proportional = selected_hfi_harmonic_proportional;
    s_config.hfi_amplitude_proportional = selected_hfi_amplitude_proportional;
    s_config.dtc = parameter->dtc;
    /* Normalise the DTC power-law width curve to this segment, not to a
       hard-coded 0..400 Hz. Runtime-only fields; the packed flash record is
       untouched. */
    s_config.dtc.curve_f_start_x10 =
        (uint16_t)(parameter->freq_start_hz * 10.0f + 0.5f);
    s_config.dtc.curve_f_end_x10 =
        (uint16_t)(parameter->freq_end_hz * 10.0f + 0.5f);
    /* Modifiy_Select() runs whenever the active row, tier or frequency changes,
       so the ceiling always tracks the row that is currently in effect. A value
       of 0 means "no ceiling": a parameter table written by an older host left
       the field at zero, and treating that literally would clamp the modulation
       index to zero and stop the drive. */
    s_config.modulation_ratio_limit =
        (parameter->modulation_ratio_limit > 0.0f) ?
        parameter->modulation_ratio_limit : MODIFIY_RATIO_WIRE_MAX;

    switch (selected_mode) {
        case MOD_ASYN:
            /* Recompute the base carrier for the current fundamental frequency. */
            s_async_carrier_base_hz = use_alternate ? selected_async_carrier_hz :
                Modifiy_CalculateAsyncCarrierFrequency(parameter, freq_hz);

            if (selected_random_enabled && selected_random_amplitude_hz > 0.0f &&
                selected_random_interval_us >= MODIFIY_RANDOM_INTERVAL_MIN_US) {
                /* Keep the current random deviation while the base curve changes. */
                s_config.carrier_frequency = Modifiy_Clamp(
                    s_async_carrier_base_hz + s_random_carrier_offset_hz,
                    0.1f, MODIFIY_RANDOM_CARRIER_MAX_HZ);
            } else {
                /* Random carrier disabled for this segment: restore exact base value. */
                s_random_carrier_elapsed_us = 0U;
                s_random_carrier_offset_hz = 0.0f;
                s_config.carrier_frequency = s_async_carrier_base_hz;
            }
            break;

        case MOD_SYNC:
            s_config.sync_n = selected_sync_ratio;
            s_config.carrier_frequency = freq_hz * (float)selected_sync_ratio;
            break;

        case MOD_Switchangle:
            s_config.switchangle_bank = selected_bank;
            if (s_config.switchangle_bank == MODIFIY_SWITCHANGLE_AUTO_BANK) {
                s_config.switchangle_bank = (uint16_t)(
                    SWITCHANGLE_STRAT_NUM - 1U -
                    ((uint32_t)((freq_hz - parameter->freq_start_hz) * 10.0f) *
                     SWITCHANGLE_STRAT_NUM) /
                    (uint32_t)((parameter->freq_end_hz - parameter->freq_start_hz) * 10.0f));
            }
            s_config.modulation_ratio = Modifiy_LimitSwitchAngleRatio(
                ratio, s_config.switchangle_bank);
            break;

        case MOD_SQUARE:
            /*
             * 两种载波来源都建立在同一个 120° 浮空拓扑上。调制比 m 是等效
             * 电压比，斩波占空比 D = m*pi/4（所有脉冲宽度的和 / 一步方波
             * 长度）：m = 1.273 时满占空比，m = 0 时零占空比。m 更小时
             * 占空比 D 的斩波直接作用在导通的输出桥臂上，回流桥臂按续流
             * 方式取"常通"或"同步斩波"，相电压平均值恒为 D * Vbus。
             * 换算统一放在 spwm.c 的 SPWM_SetFrequency() 中。
             */
            s_config.modulation_ratio = Modifiy_LimitSquareRatio(ratio);
            /* 拓扑与续流方式是两个独立开关：
                 square_floating = false        -> 180° 三桥臂同时斩波
                 square_floating = true         -> 120° 浮空，再由
                 square_freewheel_chopped 决定回流桥臂常通还是同步斩波。 */
            s_config.square_floating =
                (parameter->square_pwm_mode != (uint8_t)MOD_SQUARE_PWM_THREE_PHASE);
            s_config.square_freewheel_chopped =
                (parameter->square_pwm_mode == (uint8_t)MOD_SQUARE_PWM_SYNC);
            if (square_chop_mode == (uint8_t)MOD_SQUARE_CHOP_SYNC) {
                /* 同步倍频载波：每一步（60° 电角度）固定 N 个载波周期，
                   内部按每电周期 sync_n = 6N 次载波更新实现。导通拓扑固定
                   是 120° 浮空，续流方式由 square_freewheel_chopped 决定
                   回流桥臂是常通还是同步斩波。 */
                uint32_t pulses_per_step = (uint32_t)parameter->sync_carrier_ratio;
                if (pulses_per_step < 1U) {
                    pulses_per_step = MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
                }
                if (pulses_per_step > MODIFIY_SQUARE_MAX_PULSES_PER_STEP) {
                    pulses_per_step = MODIFIY_SQUARE_MAX_PULSES_PER_STEP;
                }
                s_config.sync_n = (uint16_t)(pulses_per_step * 6U);
                s_config.carrier_frequency = freq_hz * (float)s_config.sync_n;
            } else {
                /* 独立斩波频率：固定频率或随基波变化的频率，可叠加随机偏移。
                   sync_n = 1 让相位累加器按真实斩波周期推进（异步相序），
                   六步状态仍由相位查表得到。 */
                s_async_carrier_base_hz = use_alternate ? selected_async_carrier_hz :
                    Modifiy_CalculateAsyncCarrierFrequency(parameter, freq_hz);
                if (selected_random_enabled && selected_random_amplitude_hz > 0.0f &&
                    selected_random_interval_us >= MODIFIY_RANDOM_INTERVAL_MIN_US) {
                    s_config.carrier_frequency = Modifiy_Clamp(
                        s_async_carrier_base_hz + s_random_carrier_offset_hz,
                        0.1f, MODIFIY_RANDOM_CARRIER_MAX_HZ);
                } else {
                    s_random_carrier_elapsed_us = 0U;
                    s_random_carrier_offset_hz = 0.0f;
                    s_config.carrier_frequency = s_async_carrier_base_hz;
                }
                s_config.sync_n = 1U;
            }
            break;

        case MOD_DTC:
            /* Direct voltage-vector switching: no carrier frequency exists. */
            s_config.carrier_frequency = 0.0f;
            s_config.sync_n = 0U;
            s_config.high_frequency_injection_enabled = false;
            break;

        default:
            break;
    }

    s_nominal_modulation_ratio = s_config.modulation_ratio;
    return freq_x10;
}

void Modifiy_ApplyRatioMultiplier(float multiplier)
{
    float ratio;
    if (multiplier < 0.0f) multiplier = 0.0f;
    if (multiplier > 2.0f) multiplier = 2.0f;
    if (s_active_parameter_index >= Modifiy_GetParameterCount()) return;
    ratio = s_nominal_modulation_ratio * multiplier;
    if (!(ratio > 0.0f)) ratio = 0.0f;
    if (s_config.mode == MOD_Switchangle) {
        ratio = Modifiy_LimitSwitchAngleRatio(ratio, s_config.switchangle_bank);
    } else if (s_config.mode == MOD_SQUARE) {
        ratio = Modifiy_LimitSquareRatio(ratio);
    }
    /* Last clamp in the chain. The ceiling is checked after the switch-angle
       geometry limit so it is the final word on the value the modulator sees.
       Square mode is exempt because its ceiling is the physical 1.273
       modulation limit applied above, not a user-configured fraction. */
    if (s_config.mode != MOD_SQUARE && s_config.modulation_ratio_limit > 0.0f &&
        ratio > s_config.modulation_ratio_limit) {
        ratio = s_config.modulation_ratio_limit;
    }
    s_config.modulation_ratio = ratio;
}

void Modifiy_ApplyOutputScale(float scale)
{
    if (scale < 0.0f) scale = 0.0f;
    if (scale > 1.0f) scale = 1.0f;
    float ratio = s_config.modulation_ratio * scale;
    if (!(ratio > 0.0f)) ratio = 0.0f;
    if (s_config.mode == MOD_Switchangle) {
        ratio = Modifiy_LimitSwitchAngleRatio(ratio, s_config.switchangle_bank);
    } else if (s_config.mode == MOD_SQUARE) {
        ratio = Modifiy_LimitSquareRatio(ratio);
    }
    if (s_config.mode != MOD_SQUARE && s_config.modulation_ratio_limit > 0.0f &&
        ratio > s_config.modulation_ratio_limit) {
        ratio = s_config.modulation_ratio_limit;
    }
    s_config.modulation_ratio = ratio;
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
    uint64_t elapsed_total;
    float offset, amplitude;
    uint32_t interval;
    bool enabled;

    Modifiy_EnsureParametersInitialized();
    if (s_active_parameter_index >= Modifiy_GetParameterCount()) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_hz = 0.0f;
        return false;
    }

    parameter = &s_active_parameters[s_active_parameter_index];
    enabled = parameter->random_carrier_enabled;
    amplitude = parameter->random_carrier_amplitude_hz;
    interval = parameter->random_carrier_interval_us;

    if (s_active_cascade_tier_index != UINT16_MAX &&
        s_active_cascade_tier_index < s_active_cascade_tier_count &&
        s_active_cascade_tiers[s_active_cascade_tier_index].parent_index ==
            s_active_parameter_index) {
        enabled = s_selected_cascade_random_enabled;
        amplitude = s_selected_cascade_random_amplitude_hz;
        interval = s_selected_cascade_random_interval_us;
    }

    if (!Modifiy_AsyncCarrierActive() || !enabled || amplitude <= 0.0f ||
        interval < MODIFIY_RANDOM_INTERVAL_MIN_US) {
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_hz = 0.0f;
        if (Modifiy_AsyncCarrierActive()) s_config.carrier_frequency = s_async_carrier_base_hz;
        return false;
    }

    s_random_carrier_offset_hz = Modifiy_Clamp(
        s_random_carrier_offset_hz, -amplitude, amplitude);

    elapsed_total = (uint64_t)s_random_carrier_elapsed_us + (uint64_t)elapsed_us;
    if (elapsed_total < (uint64_t)interval) {
        s_random_carrier_elapsed_us = (uint32_t)elapsed_total;
        return false;
    }

    s_random_carrier_elapsed_us = (uint32_t)(elapsed_total % (uint64_t)interval);
    offset = ((2.0f * Modifiy_NextRandomUnit()) - 1.0f) * amplitude;
    s_random_carrier_offset_hz = offset;
    s_config.carrier_frequency = Modifiy_Clamp(
        s_async_carrier_base_hz + s_random_carrier_offset_hz,
        0.1f, MODIFIY_RANDOM_CARRIER_MAX_HZ);
    return true;
}

const ModulationConfig_t *Modifiy_GetConfig(void)
{
    return &s_config;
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
        s_nominal_modulation_ratio = 0.0f;
        s_async_carrier_base_hz = 0.0f;
        s_random_carrier_elapsed_us = 0U;
        s_random_carrier_offset_hz = 0.0f;
        s_random_state = 0xA341316CU;
    s_square_async_chop = false;
    }
}

bool Modifiy_SetDualParameters(const ModifiyParameter_t *acceleration,
    uint16_t acceleration_count, const ModifiyParameter_t *deceleration,
    uint16_t deceleration_count, bool same_for_both_directions)
{
    float acceleration_min = 65535.0f, acceleration_max = 0.0f;
    float deceleration_min = 65535.0f, deceleration_max = 0.0f;
    Modifiy_EnsureParametersInitialized();
    if (!Modifiy_IsValidParameterTable(acceleration, acceleration_count)) return false;

    for (uint16_t i = 0U; i < acceleration_count; ++i) {
        if (acceleration[i].freq_start_hz < acceleration_min) acceleration_min = acceleration[i].freq_start_hz;
        if (acceleration[i].freq_end_hz > acceleration_max) acceleration_max = acceleration[i].freq_end_hz;
    }

    if (same_for_both_directions) {
        deceleration = acceleration;
        deceleration_count = acceleration_count;
    } else {
        if (!Modifiy_IsValidParameterTable(deceleration, deceleration_count)) return false;
        for (uint16_t i = 0U; i < deceleration_count; ++i) {
            if (deceleration[i].freq_start_hz < deceleration_min) deceleration_min = deceleration[i].freq_start_hz;
            if (deceleration[i].freq_end_hz > deceleration_max) deceleration_max = deceleration[i].freq_end_hz;
        }
        if (fabsf(acceleration_min - deceleration_min) > 0.001f ||
            fabsf(acceleration_max - deceleration_max) > 0.001f) return false;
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
    s_nominal_modulation_ratio = 0.0f;
    s_async_carrier_base_hz = 0.0f;
    s_random_carrier_elapsed_us = 0U;
    s_random_carrier_offset_hz = 0.0f;
    s_random_state = 0xA341316CU;
    s_square_async_chop = false;

    if (s_parameter_count > 0U) {
        s_config.mode = s_active_parameters[0].mode;
        s_config.modulation_ratio = 0.0f;
        s_config.modulation_ratio_limit = s_active_parameters[0].modulation_ratio_limit;
        s_config.carrier_frequency = 0.0f;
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
    s_random_carrier_offset_hz = 0.0f;
}

bool Modifiy_SetWaveform(ModulationWaveform_t waveform)
{
    Modifiy_EnsureParametersInitialized();
    if (waveform < MOD_WAVEFORM_SPWM || waveform > MOD_WAVEFORM_THI_TRIANGLE) return false;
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
