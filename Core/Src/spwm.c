/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : spwm.c
  * @brief          : SPWM/async/sync/square waveform generator.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#include "spwm.h"
#include "adc_measurement.h"
#include "electrical_phase.h"
#include "timing_clock.h"
#include "stm32f1xx_hal.h"
#include <string.h>

extern TIM_HandleTypeDef htim1;

/* 360 点 = 每电周期 1 度一点：一个 60° 扇区正好 60 点，六步/方波的分段
   边界全部落在表点上（400 点做不到，会造成扇区首尾点数不等）。同时比
   400 点省下 3 个缓冲区共 240 B 的 RAM。参考波形由载波在每个载波周期
   采样一次，插值在表内进行，1° 的分辨率远高于实际需要。 */
#define SPWM_TABLE_SIZE          360U /* Each active/pending/build table has 360 points; phases share each table. */
#define SPWM_ARR_MAX             65535U
#define SPWM_PSC_MAX             65535U
#define SPWM_ARR_MIN             10U
/* Hard carrier ceiling shared with modifiy.h. Requests above it are clamped so
   the timer always resolves to a usable ARR instead of an out-of-range value. */
#define SPWM_CARRIER_MAX_HZ      MODIFIY_CARRIER_MAX_HZ
/* USER CODE BEGIN PV */
/* Three copies are update buffers (active/pending/build), not per-phase tables.
   All three phases already share the same lookup table with phase offsets. */
#define SPWM_TABLE_BUFFERS      3U

typedef struct
{
    uint16_t psc;
    uint16_t arr;
    uint32_t phase_step;
    bool sync_enabled;
    uint16_t sync_n;
    /* MOD_SQUARE 一律使用 120° 浮空拓扑：一桥臂斩波、一桥臂常通/斩波、
       第三相浮空。square_freewheel_chopped 决定回流桥臂是"斩波"还是
       "常通"，即 MOD_SQUARE_PWM_SYNC / MOD_SQUARE_PWM_ASYNC。 */
    bool square_floating;
    bool square_freewheel_chopped;
    bool hfi_enabled;
    uint32_t hfi_phase_step;
    uint32_t hfi_amplitude_counts;
} SpwmTimerConfig_t;

static uint16_t s_wave_tables[SPWM_TABLE_BUFFERS][SPWM_TABLE_SIZE];
static volatile uint8_t s_active_table_idx = 0U;
static volatile uint8_t s_pending_table_idx = 1U;
static uint8_t s_build_table_idx = 2U;

/*
 * Shape descriptor PER TABLE SLOT, indexed exactly like s_wave_tables[].
 *
 * Every table entry is a linear function of ARR (center = ARR/2, scale =
 * ARR/2). A pure carrier change therefore only needs a Q16 rescale of a
 * previous table instead of rebuilding 400 fixed-point references. That makes
 * sub-millisecond random-carrier intervals (down to 0.05 ms) affordable:
 * without it every hop costs a full table rebuild of several milliseconds.
 *
 * The descriptor is attached to the slot that owns it, not to "the table the
 * generator last produced". s_active_table_idx and s_pending_table_idx are the
 * only switch, and they are committed on the same UEV as TIM1->ARR. A reader
 * that resolves its slot first and then reads arr/mr/waveform from that slot
 * therefore can never pair the newly requested shape with the still-active
 * table during the one carrier between SPWM_SetFrequency() and the UEV.
 */
typedef struct
{
    uint32_t mr_q16;
    uint16_t arr;
    uint8_t  waveform;   /* ModulationWaveform_t, stored narrow: RAM is at 99% */
    bool     valid;
} SpwmTableMeta_t;

static SpwmTableMeta_t s_table_meta[SPWM_TABLE_BUFFERS];
/* Slot of the most recently generated table. Only the ARR-only rescale path
 * reads it; it is a build-time hint, never used to interpret the active PWM. */
static uint8_t s_last_built_table_idx = 0xFFU;

static volatile uint32_t s_phase_accumulator = 0U;
static volatile uint32_t s_phase_offset = ELECTRICAL_PHASE_Q32_90;
static volatile bool s_running = false;
static volatile bool s_phase_reverse = false;
static volatile bool s_pending = false;
static volatile bool s_defer_commit = false;
static volatile uint32_t s_active_phase_step = 0U;
static volatile uint16_t s_active_arr = 0U;
static volatile uint16_t s_active_psc = 0U;
static volatile bool s_active_sync_enabled = false;
static volatile bool s_active_square_floating = false;
static volatile bool s_active_square_freewheel_chopped = false;
static volatile bool s_force_phase_step = false; /* temporary base-frequency slope during engine handover */
static volatile uint16_t s_active_sync_n = 1U;
/*
 * Reciprocals of the committed timer geometry. Recomputed only where ARR and
 * the sync factor are committed (the UEV handler and the start paths), never
 * inside a carrier update. They turn the two divisions of the phase
 * interpolation into multiplies:
 *   2^32 = s_active_sync_base * n + s_active_sync_rem
 *   s_active_inv_full_q32 = ceil(2^32 / (2*ARR))
 */
static volatile uint32_t s_active_sync_base = 0U;
static volatile uint32_t s_active_sync_rem = 0U;
static volatile uint32_t s_active_inv_full_q32 = 0U;
static volatile uint16_t s_sync_index = 0U;
static volatile uint32_t s_hfi_phase_accumulator = 0U;
static volatile bool s_active_hfi_enabled = false;
static volatile uint32_t s_active_hfi_phase_step = 0U;
static volatile uint32_t s_active_hfi_amplitude_counts = 0U;
static volatile bool s_first_carrier_partial = false;
static volatile uint16_t s_handover_start_cnt = 0U;
/*
 * Free-running asynchronous carrier.
 *
 * With a free-running carrier the PWM spectrum is f_c +/- k*f1. Because f_c is
 * not an integer multiple of f1, none of those lines is a harmonic of the
 * fundamental: the ear resolves the difference tone
 *
 *     delta = | f_c - round(f_c/f1) * f1 |
 *
 * which is a sawtooth in f1 (it sweeps up, then collapses and sweeps up again,
 * i.e. "rises then falls"). Its sensitivity to the frequency command is
 * multiplied by the harmonic order N = round(f_c/f1): with f_c = 20 kHz and
 * f1 = 50 Hz, N = 400, so the 0.1 Hz command resolution moves delta by 40 Hz
 * per step, which is clearly audible as stairs.
 *
 * That is the physical behaviour of asynchronous modulation and is kept on
 * purpose: the carrier follows the strategy table (including the random-carrier
 * and sliding-carrier segments) without being re-quantized to N*f1.
 */
static SpwmTimerConfig_t s_pending_cfg;

/*
 * Runtime modulation index. The lookup table is generated once at unit
 * amplitude (m = 1); the live index is a single Q16 multiplier applied in the
 * carrier ISR. A modulation ramp therefore only writes this variable instead
 * of rebuilding the 400-point table on every step. 1.0 = 65536.
 *
 * Two stages, both uint32_t so every access is a single atomic word:
 *   s_amplitude_pending_q16 - published by the control path (main loop or the
 *                             current-loop ISR). May be written at ANY instant,
 *                             including from an interrupt the carrier ISR can
 *                             preempt.
 *   s_amplitude_q16         - in force. Written ONLY by the carrier ISR at the
 *                             UEV (and by the start paths, which begin a new
 *                             carrier train). This is what the CCR computation
 *                             reads.
 * Consequently a mid-carrier publish can never change the duty of the carrier
 * already being synthesized; it is adopted at the next boundary. That makes the
 * "angle sampled -> amplitude published -> amplitude applied" order structural
 * instead of a property of interrupt timing.
 */
static volatile uint32_t s_amplitude_q16 = 65536U;
static volatile uint32_t s_amplitude_pending_q16 = 65536U;

/*
 * Everything except the modulation index that changes the generated table or
 * the TIM1 timer configuration. Used by SPWM_SetFrequency() for an early exit:
 * a change of m alone never rebuilds the table again.
 */
static struct
{
    uint32_t freq_x10;
    uint32_t carrier_x1000;
    uint32_t hfi_x1000;
    uint32_t hfi_amplitude_base_q16;
    uint32_t table_mr_q16;   /* modulation index baked into the generated table */
    uint16_t waveform;
    uint16_t sync_n;
    uint16_t mode;
    uint8_t  hfi_enabled;
    uint8_t  hfi_harmonic_proportional;
    uint8_t  hfi_amplitude_proportional;
} s_last_request;
static bool s_has_last_request = false;
/* USER CODE END PV */

/* USER CODE BEGIN 0 */
/* Convert Q32 electrical phase to [0, 399] without a power-of-two table.
   The top 16 phase bits retain ample phase precision; multiplication is 32-bit. */
static inline uint16_t spwm_table_index(uint32_t phase_q32)
{
    return (uint16_t)((((phase_q32 >> 16U) * SPWM_TABLE_SIZE) >> 16U));
}
/* 120° 浮空拓扑的 compares 生成器，定义在 ISR 辅助函数那一节。这里声明是因为
   起机与握手路径要在载波启动之前先算好第一组 compares。 */
static void spwm_floating_compares(uint32_t phase_q32, uint16_t arr,
                                   uint32_t duty_q16, bool freewheel_chopped,
                                   uint16_t *ccr_u, uint16_t *ccr_v,
                                   uint16_t *ccr_w, uint32_t *ccer_out);
static void spwm_floating_compares_set(uint32_t phase_q32, uint16_t arr,
                                       uint32_t duty_q16, bool freewheel_chopped,
                                       uint16_t ccr[3], uint32_t *ccer_out);

/* Match waveform_reference(): V is U - 120 degrees, W is U + 120 degrees. */
static inline uint32_t spwm_phase_v(uint32_t phase_u)
{
    return phase_u + (s_phase_reverse ? ELECTRICAL_PHASE_Q32_120 :
                                       ELECTRICAL_PHASE_Q32_240);
}

static inline uint32_t spwm_phase_w(uint32_t phase_u)
{
    return phase_u + (s_phase_reverse ? ELECTRICAL_PHASE_Q32_240 :
                                       ELECTRICAL_PHASE_Q32_120);
}

static uint32_t hfi_phase_step_for(bool enabled, bool harmonic_proportional,
                                   uint32_t hfi_x1000, uint32_t carrier_x1000,
                                   uint32_t fundamental_phase_step)
{
    uint64_t turns_q32;

    if (!enabled || hfi_x1000 == 0U) return 0U;

    if (harmonic_proportional) {
        /* turns = (phase_step / 2^32) * hfi. */
        turns_q32 = ((uint64_t)fundamental_phase_step * hfi_x1000) / 1000ULL;
    } else {
        /* turns = hfi / carrier; keep only the fractional turn. */
        if (carrier_x1000 == 0U) return 0U;
        turns_q32 = (((uint64_t)(hfi_x1000 % carrier_x1000)) << 32) /
                    carrier_x1000;
    }
    return (uint32_t)turns_q32;
}

/* Nearest-entry HFI sine sample, taken from the shared flash table. */
static int16_t hfi_sine_q15(uint32_t phase_q32);

static uint16_t hfi_adjust_compare(uint16_t base_compare, uint16_t arr,
                                  uint32_t hfi_phase, bool enabled,
                                  uint32_t amplitude_counts)
{
    if (!enabled || amplitude_counts == 0U || arr == 0U) return base_compare;
    /* amplitude_counts is bounded to ARR+1 (max 65536); multiplying by the
       signed Q15 LUT value stays within int32_t, avoiding software float math
       in the high-rate TIM1 update ISR on Cortex-M3 (no FPU). The Q15 scale is
       applied as a shift: the LUT peak is 32767, so the injected amplitude is
       short by 1/32768 (0.003 %, i.e. below one TIM1 count) and the carrier
       path contains no division at all. */
    const int32_t delta = ((int32_t)amplitude_counts *
                           (int32_t)hfi_sine_q15(hfi_phase)) >> 15;
    int32_t value = (int32_t)base_compare + delta;
    if (value < 0) value = 0;
    if (value > (int32_t)arr) value = arr;
    return (uint16_t)value;
}

static void hfi_adjust_three_compares(uint16_t *compare_u, uint16_t *compare_v,
                                      uint16_t *compare_w, uint16_t arr,
                                      uint32_t phase, bool enabled,
                                      uint32_t amplitude_counts)
{
    if (compare_u == NULL || compare_v == NULL || compare_w == NULL) return;
    *compare_u = hfi_adjust_compare(*compare_u, arr, phase, enabled, amplitude_counts);
    *compare_v = hfi_adjust_compare(*compare_v, arr, spwm_phase_v(phase), enabled, amplitude_counts);
    *compare_w = hfi_adjust_compare(*compare_w, arr, spwm_phase_w(phase), enabled, amplitude_counts);
}


/* Q15 sine table: one full cycle in 400 steps (the same resolution as the
   modulation table); index 400 repeats index 0 so the interpolation never
   has to wrap. It replaces libm sinf(), which on a Cortex-M3 without FPU
   drags in ~3.8 KB of rem_pio2/cosf helpers. */
/* Q15 sine table: one HALF cycle in 200 steps.
   The second half is obtained by negation (sin(x + pi) = -sin(x)), so the
   table costs 402 B instead of 802 B. Index 200 is sin(pi) = 0 and is only
   reachable through the negated branch, which keeps index+1 in range.
   It replaces libm sinf(), which on a Cortex-M3 without FPU drags in
   ~3.8 KB of rem_pio2/cosf helpers. */
/* Q15 sine table: one HALF cycle, 200 samples.
   Sample k is sin(k * pi / 200), i.e. exactly the first 200 entries of the
   former 401-entry full-cycle table, so waveform resolution is unchanged.
   The second half of the cycle is this curve negated (sin(x + pi) = -sin(x)),
   which halves the table to 400 B. The one sample past the end is
   sin(pi) = 0 and is supplied by the reader instead of stored. */
static const int16_t s_sine_half_q15[200] = {
    0, 515, 1029, 1544, 2057, 2571, 3084, 3596, 4107, 4617, 5126, 5634,
    6140, 6645, 7148, 7649, 8149, 8646, 9142, 9635, 10126, 10614, 11099, 11582,
    12062, 12539, 13013, 13484, 13952, 14415, 14876, 15333, 15786, 16235, 16680, 17121,
    17557, 17990, 18418, 18841, 19260, 19674, 20083, 20487, 20886, 21280, 21669, 22053,
    22431, 22803, 23170, 23531, 23886, 24235, 24579, 24916, 25247, 25572, 25891, 26203,
    26509, 26808, 27101, 27387, 27666, 27938, 28204, 28462, 28714, 28958, 29196, 29426,
    29648, 29864, 30072, 30273, 30466, 30652, 30830, 31000, 31163, 31318, 31466, 31606,
    31738, 31862, 31978, 32086, 32187, 32279, 32364, 32440, 32509, 32569, 32622, 32666,
    32702, 32731, 32751, 32763, 32767, 32763, 32751, 32731, 32702, 32666, 32622, 32569,
    32509, 32440, 32364, 32279, 32187, 32086, 31978, 31862, 31738, 31606, 31466, 31318,
    31163, 31000, 30830, 30652, 30466, 30273, 30072, 29864, 29648, 29426, 29196, 28958,
    28714, 28462, 28204, 27938, 27666, 27387, 27101, 26808, 26509, 26203, 25891, 25572,
    25247, 24916, 24579, 24235, 23886, 23531, 23170, 22803, 22431, 22053, 21669, 21280,
    20886, 20487, 20083, 19674, 19260, 18841, 18418, 17990, 17557, 17121, 16680, 16235,
    15786, 15333, 14876, 14415, 13952, 13484, 13013, 12539, 12062, 11582, 11099, 10614,
    10126, 9635, 9142, 8646, 8149, 7649, 7148, 6645, 6140, 5634, 5126, 4617,
    4107, 3596, 3084, 2571, 2057, 1544, 1029, 515
};

/* Interpolate the half-cycle Q15 sine table directly from a Q32 turn.
 *
 * The table only stores [0, pi]; the second half of the cycle is that curve
 * negated. Folding it this way keeps the interpolation index below 200, so
 * index + 1 never runs off the end of the table.
 */
static int32_t sine_q15_from_phase(uint32_t phase_q32)
{
    const uint64_t scaled = (uint64_t)phase_q32 * SPWM_TABLE_SIZE;
    const uint32_t fraction = (uint32_t)(scaled >> 16) & 0xFFFFU;
    uint32_t index = (uint32_t)(scaled >> 32);          /* 0 .. 399 */
    const bool negative = (index >= (SPWM_TABLE_SIZE / 2U));
    if (negative) index -= (SPWM_TABLE_SIZE / 2U);      /* 1 .. 199, or 0 */
    const int32_t v0 = s_sine_half_q15[index];
    /* One step past the table is sin(pi) = 0, supplied instead of stored. */
    const int32_t v1 = (index + 1U < (SPWM_TABLE_SIZE / 2U))
                       ? s_sine_half_q15[index + 1U] : 0;
    const int32_t value =
        v0 + (int32_t)(((int64_t)(v1 - v0) * fraction) / 65536LL);
    return negative ? -value : value;
}

/* HFI sine sample without interpolation.
 *
 * The TIM1 update ISR runs at carrier rate and only needs a coarse sine for the
 * injected high-frequency ripple, so it reads the shared flash table directly.
 * The previous dedicated 256-entry RAM copy of this same curve was a pure
 * resample and cost 512 B of SRAM for no accuracy gain.
 */
static int16_t hfi_sine_q15(uint32_t phase_q32)
{
    uint32_t index = (uint32_t)(((uint64_t)phase_q32 * SPWM_TABLE_SIZE) >> 32);
    const bool negative = (index >= (SPWM_TABLE_SIZE / 2U));
    if (negative) index -= (SPWM_TABLE_SIZE / 2U);
    const int16_t value = s_sine_half_q15[index];
    return negative ? (int16_t)-value : value;
}

static uint32_t frequency_to_x1000(float value, uint32_t maximum_x1000)
{
    if (!(value > 0.0f)) return 0U;       /* also catches NaN */
    if (value >= (float)maximum_x1000 / 1000.0f) return maximum_x1000;
    return (uint32_t)(value * 1000.0f + 0.5f);
}

static uint32_t ratio_to_q16(float value, uint32_t maximum_q16)
{
    if (!(value > 0.0f)) return 0U;       /* also catches NaN */
    if (value >= (float)maximum_q16 / 65536.0f) return maximum_q16;
    return (uint32_t)(value * 65536.0f + 0.5f);
}

static int32_t scale_q15_q16(int32_t value_q15, uint32_t scale_q16)
{
    int64_t product = (int64_t)value_q15 * (int64_t)scale_q16;
    product += (product >= 0) ? 32768LL : -32768LL;
    return (int32_t)(product / 65536LL);
}

/* HFI amplitude in TIM1 counts. Extracted so that a modulation-only change can
 * refresh the proportional injection amplitude without rebuilding the table. */
static uint32_t hfi_amplitude_counts_for(const ModulationConfig_t *cfg,
                                         uint16_t arr, uint32_t amp_q16)
{
    uint32_t amplitude_q16 = ratio_to_q16(cfg->hfi_amplitude, 2U * 65536U);
    if (cfg->hfi_amplitude_proportional) {
        amplitude_q16 = (uint32_t)(((uint64_t)amplitude_q16 * amp_q16 + 32768ULL) /
                                   65536ULL);
        if (amplitude_q16 > 2U * 65536U) amplitude_q16 = 2U * 65536U;
    }
    uint32_t counts = (uint32_t)((((uint64_t)arr + 1ULL) * amplitude_q16 +
                                  65536ULL) / 131072ULL);
    if (counts > (uint32_t)arr + 1U) counts = (uint32_t)arr + 1U;
    return counts;
}

/*
 * Adopt the published modulation index. Called at every carrier boundary and
 * at every point that starts/restarts a carrier train, so the value used to
 * scale the table is always one that was published before that boundary.
 * Main-thread callers must hold the interrupt mask (they all do).
 */
static inline void spwm_adopt_amplitude(void)
{
    s_amplitude_q16 = s_amplitude_pending_q16;
}

/*
 * Apply the live modulation index to compares read from the unit-amplitude
 * table. Called at every place that turns a table entry into a CCR, so the
 * ISR, handover and state-prediction paths all see the same live amplitude.
 *
 * table_idx selects BOTH the table and its descriptor: arr/mr/waveform are
 * taken from s_table_meta[table_idx], never from a global "latest table"
 * record, so the shape used here always describes the table the compares were
 * actually read from.
 *
 * SPWM/THI: the reference is linear in m, so a rescale about ARR/2 is exact.
 *
 * DPWM: the m = 1 table also contains a zero-sequence offset built from the
 * m = 1 extrema. A plain rescale would leave the clamped phase at m*100%
 * instead of the rail, changing the switching pattern. The difference is a
 * common-mode term of +/-32768*(1-m) in Q15 reference units, identical for all
 * three phases; adding it back makes the result equivalent to rebuilding the
 * table at the current m (line voltages are unchanged either way).
 *
 * Square mode keeps its full-scale table and is never scaled.
 */
static void spwm_scale_three_compares(uint16_t *compare_u, uint16_t *compare_v,
                                      uint16_t *compare_w, uint8_t table_idx,
                                      uint32_t amp_q16, uint32_t phase_q32)
{
    if (compare_u == NULL || compare_v == NULL || compare_w == NULL) return;
    if (table_idx >= SPWM_TABLE_BUFFERS) return;
    const SpwmTableMeta_t *meta = &s_table_meta[table_idx];
    /* A non-unit table already carries its modulation index (overmodulated
     * DPWM fallback), so it must not be scaled a second time. */
    if (amp_q16 == 65536U || !meta->valid || meta->mr_q16 != 65536U) return;

    const uint16_t arr = meta->arr;
    uint16_t *compare[3] = {compare_u, compare_v, compare_w};
    const int64_t amp = (int64_t)amp_q16;
    const int64_t center = (int64_t)(arr / 2U);
    for (uint8_t p = 0U; p < 3U; p++) {
        const int64_t delta = (int64_t)*compare[p] - center;
        int64_t value = center + ((delta * amp + 32768LL) >> 16U);
        if (value < 0) value = 0;
        if (value > (int64_t)arr) value = (int64_t)arr;
        *compare[p] = (uint16_t)value;
    }

    const ModulationWaveform_t waveform = (ModulationWaveform_t)meta->waveform;
    const bool is_dpwm = (waveform >= MOD_WAVEFORM_DPWM0 &&
                          waveform <= MOD_WAVEFORM_DPWM_MAX) ||
                         (waveform == MOD_WAVEFORM_DPWM3);
    if (!is_dpwm) return;

    /* 32768*(1-m) in Q15 units; may be negative during overmodulation. */
    int64_t correction_q15 = ((int64_t)65536 - amp) / 2LL;
    if (waveform == MOD_WAVEFORM_DPWM_MIN) {
        correction_q15 = -correction_q15;
    } else if (waveform <= MOD_WAVEFORM_DPWM2 || waveform == MOD_WAVEFORM_DPWM3) {
        uint32_t clamp_phase = phase_q32 * 3U;
        if (waveform == MOD_WAVEFORM_DPWM1) clamp_phase += ELECTRICAL_PHASE_Q32_90;
        if (waveform == MOD_WAVEFORM_DPWM2) clamp_phase += 0x80000000UL;
        if (waveform == MOD_WAVEFORM_DPWM3) clamp_phase += 0xC0000000UL;
        if (sine_q15_from_phase(clamp_phase) < 0) correction_q15 = -correction_q15;
    }

    if (correction_q15 != 0) {
        const int64_t shift = (correction_q15 * (int64_t)arr + 32768LL) >> 16U;
        for (uint8_t p = 0U; p < 3U; p++) {
            int64_t value = (int64_t)*compare[p] + shift;
            if (value < 0) value = 0;
            if (value > (int64_t)arr) value = (int64_t)arr;
            *compare[p] = (uint16_t)value;
        }
    }
}

/* Third-harmonic triangle in phase with the Q15 sine table: zero at p = 0
 * and 0.5, +1 at p = 0.25, -1 at p = 0.75.
 *
 * The +1/4-turn offset below is essential. A -cos-shaped triangle puts its
 * corners at 0/60/120 deg and crosses zero at the fundamental crest (90 deg),
 * which shaves nothing and breaks odd symmetry (v(0) != 0). Aligned with
 * sine_q15_from_phase(), the extrema land at 30/90/150 deg, so the injected
 * zero sequence is negative at 90 deg and flattens the fundamental crest into
 * the usual 60/120 deg saddle. */
static int32_t triangle_q15_from_phase(uint32_t phase_q32)
{
    const int32_t x = (int32_t)((phase_q32 + 0x40000000U) >> 16);
    int32_t distance = x - 32768;
    if (distance < 0) distance = -distance;
    const int32_t value = 32767 - 2 * distance;
    return (value < -32767) ? -32767 : value;
}

static int32_t thi_component_q15(uint32_t phase_q32,
                                 ModulationWaveform_t waveform)
{
    const uint32_t phase3 = phase_q32 * 3U;
    if (waveform == MOD_WAVEFORM_THI_SINE) {
        return sine_q15_from_phase(phase3) / 6;
    }
    if (waveform == MOD_WAVEFORM_THI_TRIANGLE) {
        return triangle_q15_from_phase(phase3) / 6;
    }
    return 0;
}

static int32_t waveform_reference_q15(uint32_t phase_a, uint32_t mr_q16,
                                      ModulationWaveform_t waveform)
{
    const uint32_t phase_b = phase_a + ELECTRICAL_PHASE_Q32_240;
    const uint32_t phase_c = phase_a + ELECTRICAL_PHASE_Q32_120;
    int32_t a = sine_q15_from_phase(phase_a);
    int32_t b = sine_q15_from_phase(phase_b);
    int32_t c = sine_q15_from_phase(phase_c);

    if (waveform == MOD_WAVEFORM_THI_SINE ||
        waveform == MOD_WAVEFORM_THI_TRIANGLE) {
        /* Normalise each injected reference to unit peak, so m = 1 is the
         * largest undistorted modulation ratio:
         *   sin(x) + sin(3x)/6 : peak = sqrt(3)/2 -> 2/sqrt(3) = 1.154701
         *   sin(x) + tri(3x)/6 : peak = 0.884435 at acos(1/pi)
         *                                       -> 1.130665
         * The former 6/7 gain was derived for the mis-phased triangle and left
         * THI_TRIANGLE with a 0.857*m fundamental, below plain SPWM. */
        const uint32_t gain_q16 = (waveform == MOD_WAVEFORM_THI_SINE) ?
                                  75674U : 74099U; /* 2/sqrt(3) / 1.130665 */
        a = scale_q15_q16(scale_q15_q16(a + thi_component_q15(phase_a, waveform),
                                        mr_q16), gain_q16);
        b = scale_q15_q16(scale_q15_q16(b + thi_component_q15(phase_b, waveform),
                                        mr_q16), gain_q16);
        c = scale_q15_q16(scale_q15_q16(c + thi_component_q15(phase_c, waveform),
                                        mr_q16), gain_q16);
    } else {
        a = scale_q15_q16(a, mr_q16);
        b = scale_q15_q16(b, mr_q16);
        c = scale_q15_q16(c, mr_q16);
    }

    int32_t maximum = a;
    int32_t minimum = a;
    if (b > maximum) maximum = b;
    if (c > maximum) maximum = c;
    if (b < minimum) minimum = b;
    if (c < minimum) minimum = c;

    switch (waveform) {
        case MOD_WAVEFORM_DPWM_MIN:
            a += -32768 - minimum;
            break;
        case MOD_WAVEFORM_DPWM_MAX:
            a += 32768 - maximum;
            break;
        case MOD_WAVEFORM_DPWM0:
        case MOD_WAVEFORM_DPWM1:
        case MOD_WAVEFORM_DPWM2:
        case MOD_WAVEFORM_DPWM3: {
            /* The four phase-shifted DPWM variants clamp the phase whose
             * 3rd-harmonic gating signal is selected by a 0/90/180/270 deg
             * rotation: DPWM0..3 map to +0/+90/+180/+270 deg offsets. */
            uint32_t clamp_phase = phase_a * 3U;
            if (waveform == MOD_WAVEFORM_DPWM1) clamp_phase += ELECTRICAL_PHASE_Q32_90;
            if (waveform == MOD_WAVEFORM_DPWM2) clamp_phase += 0x80000000UL;
            if (waveform == MOD_WAVEFORM_DPWM3) clamp_phase += 0xC0000000UL;
            a += (sine_q15_from_phase(clamp_phase) >= 0) ?
                 (32768 - maximum) : (-32768 - minimum);
            break;
        }
        default:
            break;
    }
    return a;
}

static void generate_reference(uint16_t *tb, uint16_t arr, uint32_t mr_q16,
                               ModulationWaveform_t waveform)
{
    if (waveform > MOD_WAVEFORM_DPWM3) waveform = MOD_WAVEFORM_SPWM;

    for (uint16_t i = 0U; i < SPWM_TABLE_SIZE; i++) {
        const uint32_t phase = (uint32_t)(((uint64_t)i << 32) / SPWM_TABLE_SIZE);
        const int32_t reference_q15 = waveform_reference_q15(phase, mr_q16, waveform);
        int64_t value = (int64_t)arr * (32768LL + reference_q15);
        value = (value + 32768LL) / 65536LL;
        if (value < 0) value = 0;
        if (value > arr) value = arr;
        tb[i] = (uint16_t)value;
    }
}

static void generate_square(uint16_t *tb, uint16_t arr, uint32_t mr_q16)
{
    const uint16_t high_full = (arr < UINT16_MAX) ? (uint16_t)(arr + 1U) : arr;
    if (mr_q16 > 65536U) mr_q16 = 65536U;

    if (mr_q16 == 65536U) {
        for (uint16_t i = 0U; i < SPWM_TABLE_SIZE; i++) {
            tb[i] = (i < (SPWM_TABLE_SIZE / 2U)) ? high_full : 0U;
        }
        return;
    }

    /* Use twice-the-compare units so the (ARR+1)/2 midpoint keeps its half
       count for odd ARR values. All arithmetic after the config boundary is
       integer.
       value2_q16 is non-negative (center2*65536 + delta2*mr with |delta2| ==
       center2 and mr in [0,65536]), so the division by 2^17 is an exact shift:
       the cheap form matters because a chopping duty rebuild walks all 360
       points on every frequency or ratio update. */
    const int64_t center2 = (int64_t)arr + 1LL;
    const int64_t high_delta2 = 2LL * high_full - center2;
    const int64_t low_delta2 = -center2;
    for (uint16_t i = 0U; i < SPWM_TABLE_SIZE; i++) {
        const int64_t delta2 = (i < (SPWM_TABLE_SIZE / 2U)) ? high_delta2 : low_delta2;
        const int64_t value2_q16 = center2 * 65536LL + delta2 * mr_q16;
        int64_t value = (value2_q16 + 65536LL) >> 17;
        if (value < 0) value = 0;
        if (value > arr) value = arr;
        tb[i] = (uint16_t)value;
    }
}

static bool calculate_timer_x1000(uint32_t carrier_x1000, uint16_t *psc_out,
                                  uint16_t *arr_out, uint32_t *real_x1000)
{
    const uint32_t maximum_x1000 = (uint32_t)(SPWM_CARRIER_MAX_HZ * 1000.0f);
    const uint32_t timer_clock_hz = TimingClock_TIM1Hz();
    uint32_t psc = 0U;
    uint32_t arr = 0U;

    if (carrier_x1000 < 100U) carrier_x1000 = 100U;
    if (carrier_x1000 > maximum_x1000) carrier_x1000 = maximum_x1000;
    if (timer_clock_hz == 0U) return false;

    do {
        const uint64_t divisor = 2ULL * carrier_x1000 * ((uint64_t)psc + 1ULL);
        arr = (uint32_t)((((uint64_t)timer_clock_hz * 1000ULL) + divisor / 2ULL) /
                         divisor);
        if (arr >= SPWM_ARR_MIN && arr <= SPWM_ARR_MAX) break;
        if (arr < SPWM_ARR_MIN) break;
        psc++;
    } while (psc < SPWM_PSC_MAX);

    if (arr < SPWM_ARR_MIN) arr = SPWM_ARR_MIN;
    if (arr > SPWM_ARR_MAX) arr = SPWM_ARR_MAX;
    if (psc > SPWM_PSC_MAX) psc = SPWM_PSC_MAX;

    *psc_out = (uint16_t)psc;
    *arr_out = (uint16_t)arr;
    {
        const uint64_t divisor = 2ULL * arr * ((uint64_t)psc + 1ULL);
        *real_x1000 = (uint32_t)((((uint64_t)timer_clock_hz * 1000ULL) +
                                   divisor / 2ULL) / divisor);
    }
    return true;
}

static inline bool sync_mode_enabled(ModMode_t mode, uint16_t sync_n)
{
    /* Square mode also advances by a fixed number of carrier updates per
       electrical cycle; keep its phase sequence locked to that update count. */
    return ((mode == MOD_SYNC) || (mode == MOD_SQUARE)) && (sync_n >= 2U);
}

/*
 * Derived reciprocals for one committed (ARR, sync_n) pair. All three are
 * produced with 32-bit arithmetic only, so even the commit path never calls
 * the 64-bit divide helper.
 */
static void spwm_commit_geometry(uint16_t arr, uint16_t sync_n)
{
    const uint32_t full = 2U * (uint32_t)arr;
    /* floor(2^32/full), from 2^32-1 = q*full + r. A floor reciprocal can only
     * underestimate, so the scaled product never wraps past 2^32 when the exact
     * quotient is 0xFFFFFFFF (a ceil reciprocal does, and that is the one value
     * a full-scale phase step can legitimately produce). */
    if (full != 0U) {
        const uint32_t q = 0xFFFFFFFFU / full;
        const uint32_t r = 0xFFFFFFFFU - q * full;
        s_active_inv_full_q32 = ((r + 1U) == full) ? (q + 1U) : q;
    } else {
        s_active_inv_full_q32 = 0U;
    }

    if (sync_n < 2U) {
        s_active_sync_base = 0U;
        s_active_sync_rem = 0U;
        return;
    }
    /* (2^32-1) = q*n + r  =>  2^32 = q*n + (r+1); the carry into the quotient
     * appears exactly when r+1 == n (i.e. n divides 2^32). */
    const uint32_t q = 0xFFFFFFFFU / sync_n;
    const uint32_t r = 0xFFFFFFFFU - q * sync_n;
    if ((r + 1U) == sync_n) {
        s_active_sync_base = q + 1U;
        s_active_sync_rem = 0U;
    } else {
        s_active_sync_base = q;
        s_active_sync_rem = r + 1U;
    }
}

/*
 * delta = step * elapsed / (2*ARR), with two 32x32 multiplies instead of the
 * 64/32 library division. elapsed is clamped to 2*ARR by every caller, so the
 * quotient is <= step; with inv = floor(2^32/(2*ARR)) the product form is
 *   (prod>>32)*inv + ((prod&0xFFFFFFFF)*inv)>>32
 * where prod = step*elapsed fits in 49 bits, (prod>>32) <= 2^17 and inv <= 2^31,
 * so no intermediate exceeds 64 bits.
 *
 * The reciprocal is short by less than one LSB, so the result is never above
 * the exact quotient and is short by at most prod/2^32 - i.e. below 2^12 Q32
 * LSB for any step that a real carrier can produce. A table segment is 2^24
 * Q32 LSB, so the phase that reaches the 400-point table is identical.
 */
static inline uint32_t spwm_phase_delta(uint32_t step, uint64_t elapsed)
{
    const uint32_t inv = s_active_inv_full_q32;
    if (inv == 0U) return 0U;
    const uint64_t product = (uint64_t)step * elapsed;
    return (uint32_t)((product >> 32U) * inv +
                      (((product & 0xFFFFFFFFULL) * inv) >> 32U));
}

static uint32_t sync_step_for(uint16_t sync_n, uint16_t index)
{
    if (sync_n < 2U) {
        return 0U;
    }

    /*
     * 第 index 个载波所占的 Q32 相位步进直接由“累计分数”相减得到。
     * 因此任意连续 sync_n 个步进的和严格等于 2^32，不需要余数累加器，
     * 也不会因为频率变化而把时间误差累积到下一组。
     *
     * floor(k*2^32/n) = k*base + floor(k*rem/n) with base/rem committed once,
     * and two consecutive floors differ by at most one step:
     *   floor((k+1)rem/n) - floor(k*rem/n) = ((k*rem mod n) + rem >= n)
     * Since k < n <= 65535, k*rem < n^2 < 2^32: the whole step is one 32-bit
     * division plus a multiply, not two 64-bit library calls per carrier.
     */
    const uint32_t n = sync_n;
    const uint32_t fraction = (uint32_t)index * s_active_sync_rem;
    const uint32_t remainder = fraction - (fraction / n) * n;
    return s_active_sync_base +
           (((remainder + s_active_sync_rem) >= n) ? 1U : 0U);
}

static inline uint32_t spwm_current_phase_step(void)
{
    /* A zero fundamental is a real PWM hold state: carrier updates continue,
       but the electrical phase accumulator must not advance. */
    if (s_active_phase_step == 0U) return 0U;
    if (s_force_phase_step || !s_active_sync_enabled || (s_active_sync_n < 2U)) {
        return s_active_phase_step;
    }
    return sync_step_for(s_active_sync_n, s_sync_index);
}

static uint32_t phase_step_for_timer(uint32_t freq_x10, uint16_t arr, uint16_t psc)
{
    uint64_t numerator;
    uint64_t denominator;
    uint64_t whole_steps;
    uint64_t remainder;

    if ((freq_x10 == 0U) || (arr == 0U)) return 0U;
    denominator = (uint64_t)TimingClock_TIM1Hz() * 5ULL;
    if (denominator == 0ULL) return 0U;
    numerator = (uint64_t)freq_x10 * (uint64_t)arr * ((uint64_t)psc + 1ULL);
    whole_steps = numerator / denominator;
    remainder = numerator % denominator;
    uint32_t step = (uint32_t)((whole_steps << 32U) +
                               ((remainder << 32U) / denominator));
    return (step == 0U) ? 1U : step;
}

static uint8_t find_free_table(uint8_t active, uint8_t pending, uint8_t avoid)
{
    for (uint8_t i = 0U; i < SPWM_TABLE_BUFFERS; i++) {
        if ((i != active) && (i != pending) && (i != avoid)) {
            return i;
        }
    }

    /* 三缓冲下正常路径不会到这里。 */
    for (uint8_t i = 0U; i < SPWM_TABLE_BUFFERS; i++) {
        if (i != active) {
            return i;
        }
    }
    return 0U;
}

static void commit_pending_config_after_update(void)
{
    if (!s_pending) {
        return;
    }

    uint8_t old_active = s_active_table_idx;
    uint8_t new_active = s_pending_table_idx;
    bool old_sync_enabled = s_active_sync_enabled;
    bool old_square_floating = s_active_square_floating;
    uint16_t old_sync_n = s_active_sync_n;

    s_active_table_idx = new_active;
    s_active_psc = s_pending_cfg.psc;
    s_active_arr = s_pending_cfg.arr;
    s_active_phase_step = s_pending_cfg.phase_step;

    /* 只有同步关系本身变化时才开启新的同步组；普通连续变频不重置组位置。 */
    if (!old_sync_enabled || !s_pending_cfg.sync_enabled ||
        (old_sync_n != s_pending_cfg.sync_n)) {
        s_sync_index = 0U;
    }

    s_active_sync_enabled = s_pending_cfg.sync_enabled;
    s_active_sync_n = s_pending_cfg.sync_enabled ? s_pending_cfg.sync_n : 1U;
    s_active_square_floating = s_pending_cfg.square_floating;
    s_active_square_freewheel_chopped = s_pending_cfg.square_freewheel_chopped;
    if (old_square_floating && !s_active_square_floating) {
        /* Leaving the 120° floating-phase topology: restore all six outputs so
           the normal 180° table can drive every leg again. */
        TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                       TIM_CCER_CC2E | TIM_CCER_CC2NE |
                       TIM_CCER_CC3E | TIM_CCER_CC3NE);
    }
    /* 新的 ARR / 同步因子与表槽在同一次 UEV 提交，倒数也在同一处更新，
       所以 ISR 读到的插值几何永远与它正在使用的那张表一致。 */
    spwm_commit_geometry(s_active_arr, s_active_sync_n);
    if (!s_active_hfi_enabled && s_pending_cfg.hfi_enabled) s_hfi_phase_accumulator = 0U;
    s_active_hfi_enabled = s_pending_cfg.hfi_enabled;
    s_active_hfi_phase_step = s_pending_cfg.hfi_phase_step;
    s_active_hfi_amplitude_counts = s_pending_cfg.hfi_amplitude_counts;
    s_sync_index = s_pending_cfg.sync_enabled ?
                   (uint16_t)(s_sync_index % s_pending_cfg.sync_n) : 0U;

    s_pending = false;
    s_build_table_idx = old_active;
}

static void commit_stopped_config(void)
{
    if (!s_pending) {
        return;
    }

    s_active_table_idx = s_pending_table_idx;
    s_active_psc = s_pending_cfg.psc;
    s_active_arr = s_pending_cfg.arr;
    s_active_phase_step = s_pending_cfg.phase_step;
    /* No carrier is running here, so the published index can be adopted
       immediately: it belongs to the same boundary as this table. */
    spwm_adopt_amplitude();
    s_active_sync_enabled = s_pending_cfg.sync_enabled;
    s_active_sync_n = s_pending_cfg.sync_enabled ? s_pending_cfg.sync_n : 1U;
    s_active_square_floating = s_pending_cfg.square_floating;
    s_active_square_freewheel_chopped = s_pending_cfg.square_freewheel_chopped;
    if (!s_active_square_floating) {
        TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                       TIM_CCER_CC2E | TIM_CCER_CC2NE |
                       TIM_CCER_CC3E | TIM_CCER_CC3NE);
    }
    spwm_commit_geometry(s_active_arr, s_active_sync_n);
    if (!s_active_hfi_enabled && s_pending_cfg.hfi_enabled) s_hfi_phase_accumulator = 0U;
    s_active_hfi_enabled = s_pending_cfg.hfi_enabled;
    s_active_hfi_phase_step = s_pending_cfg.hfi_phase_step;
    s_active_hfi_amplitude_counts = s_pending_cfg.hfi_amplitude_counts;
    s_sync_index = 0U;
    s_first_carrier_partial = false;
    s_handover_start_cnt = 0U;
    s_pending = false;
    TIM1->PSC = s_active_psc;
    TIM1->ARR = s_active_arr;
    /* Park the ADC trigger at the peak while no carrier is running. With the
       engine stopped there is no current to measure, and keeping CCR4 == ARR
       guarantees the compare always matches whatever the next ARR turns out to
       be. Every running period overwrites this through ADC_SamplerPickTrigger()
       so the sequence lands inside the common low-side window of that period's
       duty. Preloaded (OC4PE) like ARR, so it commits on the same update. */
    TIM1->CCR4 = s_active_arr;
    s_build_table_idx = find_free_table(s_active_table_idx, 0xFFU, 0xFFU);
}

static void output_enable(void)
{
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE;
    TIM1->BDTR &= ~TIM_BDTR_AOE;
    TIM1->BDTR |= TIM_BDTR_MOE;
}

static void output_disable(void)
{
    TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                    TIM_CCER_CC2E | TIM_CCER_CC2NE |
                    TIM_CCER_CC3E | TIM_CCER_CC3NE);
    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
}
/* USER CODE END 0 */

void SPWM_Init(void)
{
    s_phase_reverse = false;
    memset(s_wave_tables, 0, sizeof(s_wave_tables));
    memset(&s_pending_cfg, 0, sizeof(s_pending_cfg));
    s_active_table_idx = 0U;
    s_pending_table_idx = 1U;
    s_build_table_idx = 2U;
    s_phase_accumulator = 0U;
    s_phase_offset = ELECTRICAL_PHASE_Q32_90;
    s_running = false;
    s_pending = false;
    s_defer_commit = false;
    s_active_phase_step = 0U;
    s_active_arr = 0U;
    s_active_psc = 0U;
    s_active_sync_enabled = false;
    s_active_square_floating = false;
    s_active_square_freewheel_chopped = false;
    s_force_phase_step = false;
    s_active_sync_n = 1U;
    spwm_commit_geometry(0U, 1U);
    s_sync_index = 0U;
    s_hfi_phase_accumulator = 0U;
    s_active_hfi_enabled = false;
    s_active_hfi_phase_step = 0U;
    s_active_hfi_amplitude_counts = 0U;
    s_first_carrier_partial = false;
    s_handover_start_cnt = 0U;
    memset(s_table_meta, 0, sizeof(s_table_meta));
    s_last_built_table_idx = 0xFFU;
    s_amplitude_q16 = 65536U;
    s_amplitude_pending_q16 = 65536U;
    s_has_last_request = false;
    memset(&s_last_request, 0, sizeof(s_last_request));
}

void SPWM_SetAmplitudeQ16(uint32_t amplitude_q16)
{
    /* Publish only. The carrier ISR adopts this at the next UEV together with
       the table it belongs to, so a write from any context (including a lower
       priority ISR the carrier can preempt) never splits a carrier. */
    s_amplitude_pending_q16 = amplitude_q16;
}

uint32_t SPWM_GetAmplitudeQ16(void)
{
    return s_amplitude_q16;
}

bool SPWM_SetPhaseReverse(bool reverse)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (s_running) {
        __set_PRIMASK(pm);
        return false;
    }
    s_phase_reverse = reverse;
    __set_PRIMASK(pm);
    return true;
}

void SPWM_ConfigureBase(void)
{
    TIM1->CR1 = (TIM1->CR1 & ~(TIM_CR1_CMS | TIM_CR1_DIR)) | TIM_CR1_CMS_0 | TIM_CR1_CMS_1;
    TIM1->CR1 |= TIM_CR1_ARPE;
    TIM1->RCR = 1U;
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);

    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M)) |
                  (6U << 4U) | (6U << 12U) |
                  TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC4M)) |
                  (6U << 4U) | TIM_CCMR2_OC3PE |
                  (6U << 12U) | TIM_CCMR2_OC4PE;
    TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P);
    /* CH4 output stays internal: PA3 is USART2_RX (a plain input, never in
       alternate-function mode), so enabling CC4E here only routes the internal
       OC4REF compare event to the ADC trigger - it drives no external pin.
       CC4E MUST be set: on STM32F1 the TIM1_CC4 ADC trigger is the CH4 output
       event, which is suppressed while CC4E is cleared, so leaving it off is
       why the injected sampler never ran and the currents fell back to noisy
       asynchronous reads. */
    TIM1->CCER |= TIM_CCER_CC4E;
    TIM1->CCR4 = TIM1->ARR;
    TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                    TIM_DIER_CC3IE | TIM_DIER_CC4IE);
}

void SPWM_SetFrequency(uint32_t freq_x10, const ModulationConfig_t *cfg)
{
    if (cfg == NULL) {
        return;
    }

    const uint32_t carrier_max_x1000 = (uint32_t)(SPWM_CARRIER_MAX_HZ * 1000.0f);
    uint32_t carrier_x1000 = frequency_to_x1000(cfg->carrier_frequency,
                                                carrier_max_x1000);
    /* No SPWM/SVPWM/DPWM modulation ceiling: allow overmodulation. The
       fixed-point wire format remains the numerical ceiling; CCR is saturated
       only to the physical TIM1 range when the table is generated. */
    uint32_t mr_q16 = ratio_to_q16(cfg->modulation_ratio, UINT32_MAX);

    /*
     * 方波以三相六步为基础：调制比 m 是等效电压比，斩波占空比
     * D = m/1.273（约等于 m*pi/4，即所有脉冲宽度和 / 一步方波长度）。
     * m = 1.273（≈4/pi）时 D = 1，
     * 即满占空比（N = 1 的同步斩波就是原来的六步方波）；m = 0 时 D = 0。
     *
     * 换算全程用定点数：先把 m 截成 Q16 并钳在 [0, round(1.273*65536)]，
     * 再与 pi/4 的 Q16 系数做一次 64 位整数乘加并右移 16 位，得到 D 的
     * Q16。D 必须烘进波形表（表里存的是 (1±D)/2 的 CCR），不能走
     * "单位表 + ISR 幅值缩放" 那条路 —— 那条路只对 SPWM 族有效。
     */
    const bool square_mode = (cfg->mode == MOD_SQUARE);
    uint32_t square_duty_q16 = 65536U;
    if (square_mode) {
        const uint32_t square_ratio_q16 = ratio_to_q16(
            cfg->modulation_ratio, MODIFIY_SQUARE_FULL_RATIO_Q16);
        square_duty_q16 = (uint32_t)((((uint64_t)square_ratio_q16 *
            (uint64_t)MODIFIY_SQUARE_DUTY_SCALE_Q16) + 32768ULL) >> 16U);
        /* 满量程点强制落到 65536，避免 Q16 取整让 1.273 差 1 LSB。 */
        if ((square_ratio_q16 >= MODIFIY_SQUARE_FULL_RATIO_Q16) ||
            (square_duty_q16 > 65536U)) square_duty_q16 = 65536U;
    }

    /* Publish the live amplitude before any early-exit check: a modulation
     * ramp changes only this variable, never the generated table. Adoption is
     * deferred to the next carrier boundary so the index and the table always
     * change at the same UEV. Square mode publishes the derived duty Q16:
     * the 120-degree floating topology consumes it directly in the ISR. */
    s_amplitude_pending_q16 = square_mode ? square_duty_q16 : mr_q16;

    /* DPWM above full modulation saturates the zero-sequence injection, so
     * the runtime common-mode correction is no longer exact. Those cases keep
     * the original rebuild-at-m path; SPWM/THI remain exact at any index. */
    const bool dpwm_waveform =
        (cfg->waveform >= MOD_WAVEFORM_DPWM0 &&
         cfg->waveform <= MOD_WAVEFORM_DPWM_MAX) ||
        (cfg->waveform == MOD_WAVEFORM_DPWM3);
    const bool unit_table = !(dpwm_waveform && mr_q16 > 65536U);
    /* 方波表的形状由 D 决定，所以 D 必须参与请求签名：占空比一变就重建整表。 */
    const uint32_t table_mr = square_mode ? square_duty_q16 :
                              (unit_table ? 65536U : mr_q16);

    if (carrier_x1000 < 100U) {
        /* Synchronous/square strategies derive carrier from fundamental, so
           their carrier request is zero in the 0-Hz hold state. Keep a valid
           independent PWM carrier while freezing the fundamental phase. */
        carrier_x1000 = (freq_x10 == 0U) ? 450000U : freq_x10 * 100U;
    }

    uint16_t psc;
    uint16_t arr;
    uint32_t real_carrier_x1000;

    if (!calculate_timer_x1000(carrier_x1000, &psc, &arr, &real_carrier_x1000) ||
        real_carrier_x1000 == 0U) {
        return;
    }

    uint32_t async_step;
    if (freq_x10 == 0U) {
        async_step = 0U;
    } else if ((cfg->mode == MOD_SQUARE) && (cfg->sync_n >= 2U)) {
        /*
         * Square mode uses a fixed number of timer updates per electrical
         * cycle. sync_mode_enabled() applies the exact remainder-aware step
         * sequence below; keep this fallback consistent with that ratio.
         */
        async_step = (uint32_t)(0x100000000ULL / (uint64_t)cfg->sync_n);
    } else {
        async_step = phase_step_for_timer(freq_x10, arr, psc);
    }
    if ((freq_x10 != 0U) && (async_step == 0U)) async_step = 1U;

    bool sync_enabled = (freq_x10 != 0U) && sync_mode_enabled(cfg->mode, cfg->sync_n);

    const uint32_t hfi_x1000 = frequency_to_x1000(cfg->hfi_frequency_hz,
                                                  carrier_max_x1000);
    const uint32_t hfi_base_q16 = ratio_to_q16(cfg->hfi_amplitude, 2U * 65536U);

    const bool same_request = s_has_last_request &&
        (s_last_request.freq_x10 == freq_x10) &&
        (s_last_request.carrier_x1000 == carrier_x1000) &&
        (s_last_request.hfi_x1000 == hfi_x1000) &&
        (s_last_request.hfi_amplitude_base_q16 == hfi_base_q16) &&
        (s_last_request.waveform == (uint16_t)cfg->waveform) &&
        (s_last_request.sync_n == cfg->sync_n) &&
        (s_last_request.mode == (uint16_t)cfg->mode) &&
        (s_last_request.hfi_enabled ==
            (uint8_t)(cfg->high_frequency_injection_enabled ? 1U : 0U)) &&
        (s_last_request.hfi_harmonic_proportional ==
            (uint8_t)(cfg->hfi_harmonic_proportional ? 1U : 0U)) &&
        (s_last_request.hfi_amplitude_proportional ==
            (uint8_t)(cfg->hfi_amplitude_proportional ? 1U : 0U)) &&
        (s_last_request.table_mr_q16 == table_mr);

    if (same_request && !s_pending) {
        /* Only the modulation index moved. The table, PSC/ARR and pending
         * state stay as they are; refresh the proportional HFI amplitude and
         * return. This is the modulation-ramp hot path. */
        s_active_hfi_amplitude_counts = hfi_amplitude_counts_for(cfg, arr, mr_q16);
        return;
    }

    s_last_request.freq_x10 = freq_x10;
    s_last_request.carrier_x1000 = carrier_x1000;
    s_last_request.hfi_x1000 = hfi_x1000;
    s_last_request.hfi_amplitude_base_q16 = hfi_base_q16;
    s_last_request.table_mr_q16 = table_mr;
    s_last_request.waveform = (uint16_t)cfg->waveform;
    s_last_request.sync_n = cfg->sync_n;
    s_last_request.mode = (uint16_t)cfg->mode;
    s_last_request.hfi_enabled =
        (uint8_t)(cfg->high_frequency_injection_enabled ? 1U : 0U);
    s_last_request.hfi_harmonic_proportional =
        (uint8_t)(cfg->hfi_harmonic_proportional ? 1U : 0U);
    s_last_request.hfi_amplitude_proportional =
        (uint8_t)(cfg->hfi_amplitude_proportional ? 1U : 0U);
    s_has_last_request = true;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint8_t build_idx = s_build_table_idx;
    __set_PRIMASK(pm);

    /*
     * 在第三个“build”缓冲区生成下一张完整波形表。
     * active 与 pending 都不会被 main 线程覆盖，因此即使 UPDATE 恰好发生，
     * 当前周期也不会读到一张正在生成的表。
     *
     * 表按单位幅度生成，只有波形或基波模式改变才真正重建；纯载波变化
     * （随机载波、自动载波段内滑移）只按 ARR 比例做一次整数重标定。
     * 调制比已经完全移出表生成路径，由 ISR 的 s_amplitude_q16 承担。
     *
     * 重标定的模板是“最近生成的那张表”，其形状从它自己槽位的元数据读取；
     * 只有 ARR 不同、m 与波形完全一致时才允许缩放复用。
     */
    bool shape_reused = false;
    if ((s_last_built_table_idx < SPWM_TABLE_BUFFERS) &&
        (s_last_built_table_idx != build_idx) &&
        (cfg->mode != MOD_SQUARE)) {
        const SpwmTableMeta_t *src_meta = &s_table_meta[s_last_built_table_idx];
        const uint16_t src_arr = src_meta->arr;
        if (src_meta->valid && (src_arr != 0U) && (arr != 0U) &&
            (src_arr != arr) && (src_meta->mr_q16 == table_mr) &&
            (src_meta->waveform == (uint8_t)cfg->waveform)) {
            const uint16_t *src = s_wave_tables[s_last_built_table_idx];
            uint16_t *dst = s_wave_tables[build_idx];
            const uint32_t ratio = ((uint32_t)arr << 16U) / (uint32_t)src_arr;

            for (uint16_t i = 0U; i < SPWM_TABLE_SIZE; i++) {
                uint32_t value = ((uint32_t)src[i] * ratio) >> 16U;
                dst[i] = (value > (uint32_t)arr) ? arr : (uint16_t)value;
            }
            shape_reused = true;
        }
    }

    if (!shape_reused) {
        switch (cfg->mode) {
            case MOD_SQUARE:
                generate_square(s_wave_tables[build_idx], arr, square_duty_q16);
                break;

            case MOD_ASYN:
            case MOD_SYNC:
            default:
                /* Unit amplitude: the modulation index is applied in the ISR.
                 * Overmodulated DPWM is the one case that keeps m in the table. */
                generate_reference(s_wave_tables[build_idx], arr, table_mr,
                                   cfg->waveform);
                break;
        }
    }

    SpwmTimerConfig_t cfg_new;
    cfg_new.psc = psc;
    cfg_new.arr = arr;
    cfg_new.phase_step = async_step;
    cfg_new.sync_enabled = sync_enabled;
    cfg_new.sync_n = sync_enabled ? cfg->sync_n : 1U;
    /* 方波有两种拓扑：120° 浮空（square_pwm_mode 为 ASYNC/SYNC）与 180°
       三桥臂同时斩波（square_pwm_mode 为 THREE_PHASE）。拓扑由配置字段决定，
       不再按 mode 一刀切。 */
    cfg_new.square_floating = (cfg->mode == MOD_SQUARE) && cfg->square_floating;
    cfg_new.square_freewheel_chopped = (cfg->mode == MOD_SQUARE) &&
                                        cfg->square_freewheel_chopped;
    cfg_new.hfi_enabled = (freq_x10 != 0U) && cfg->high_frequency_injection_enabled &&
        (cfg->mode == MOD_ASYN) &&
        (cfg->waveform <= MOD_WAVEFORM_DPWM3);
    cfg_new.hfi_phase_step = hfi_phase_step_for(cfg_new.hfi_enabled,
        cfg->hfi_harmonic_proportional, hfi_x1000,
        real_carrier_x1000, async_step);
    cfg_new.hfi_amplitude_counts = hfi_amplitude_counts_for(cfg, arr, mr_q16);

    pm = __get_PRIMASK();
    __disable_irq();

    /* Descriptor first, slot index second. The carrier ISR resolves a slot and
       then reads its descriptor, so publishing valid inside the same masked
       section as s_pending is what guarantees the pair is never observed half
       written - the one-carrier window that a single global "last table" record
       could not express. */
    s_table_meta[build_idx].arr = arr;
    s_table_meta[build_idx].mr_q16 = table_mr;
    s_table_meta[build_idx].waveform = (uint8_t)cfg->waveform;
    s_table_meta[build_idx].valid = (cfg->mode != MOD_SQUARE);
    s_last_built_table_idx = build_idx;

    /* 若 UPDATE 在表生成期间已经提交过上一份 pending，build_idx 仍然是空闲表。 */
    s_pending_table_idx = build_idx;
    s_pending_cfg = cfg_new;
    s_force_phase_step = false;

    if (!s_running) {
        s_pending = true;
        s_phase_offset = ELECTRICAL_PHASE_Q32_90;
        if (!s_defer_commit) {
            commit_stopped_config();
        }
    } else {
        /* PSC/ARR 是 TIM1 的预装载配置，在下一次 UEV 生效；phase_step 与其同一 UEV 提交。 */
        TIM1->PSC = psc;
        TIM1->ARR = arr;
        /* CCR4 is preloaded too, so it commits on that same UEV. It is set to
           the new ARR here only as a safe placeholder: if the new ARR were ever
           below a stale CCR4 the compare would stop matching and the ADC would
           lose its trigger. The first running period replaces it with the
           window-derived value from ADC_SamplerPickTrigger(). */
        TIM1->CCR4 = arr;
        s_pending = true;
        s_phase_offset = ELECTRICAL_PHASE_Q32_90;
        s_build_table_idx = find_free_table(s_active_table_idx,
                                            s_pending_table_idx,
                                            0xFFU);
    }

    __set_PRIMASK(pm);
}

void SPWM_SetFundamentalFrequency(uint32_t freq_x10)
{
    uint32_t pm = __get_PRIMASK();
    uint16_t active_arr;
    uint16_t active_psc;
    uint16_t pending_arr = 0U;
    uint16_t pending_psc = 0U;
    bool pending;

    if (!s_running || (freq_x10 == 0U)) return;

    __disable_irq();
    active_arr = s_active_arr;
    active_psc = s_active_psc;
    pending = s_pending;
    if (pending) {
        pending_arr = s_pending_cfg.arr;
        pending_psc = s_pending_cfg.psc;
    }

    /*
     * This is used only while waiting for a phase-matched engine change.
     * In SYNC mode the normal ISR uses exact 1/N carrier steps, which would
     * ignore a new target fundamental frequency while the old carrier runs.
     * Force the phase accumulator to follow freq_x10 / real_carrier instead.
     */
    uint32_t active_step = phase_step_for_timer(freq_x10, active_arr, active_psc);
    if (active_step != 0U) s_active_phase_step = active_step;
    if (pending) {
        uint32_t pending_step = phase_step_for_timer(freq_x10, pending_arr, pending_psc);
        if (pending_step != 0U) s_pending_cfg.phase_step = pending_step;
    }
    s_force_phase_step = true;
    __set_PRIMASK(pm);
}

void SPWM_PrepareFrequency(uint32_t freq_x10, const ModulationConfig_t *cfg)
{
    s_defer_commit = true;
    SPWM_SetFrequency(freq_x10, cfg);
    s_defer_commit = false;
}

void SPWM_ApplyPending(void)
{
    /*
     * 运行中的 SPWM 不能在主循环立即提交：PSC/ARR 要等硬件 UEV。
     * 停止状态则可以安全地立即采用 pending 配置。
     */
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (!s_running) {
        commit_stopped_config();
    }
    __set_PRIMASK(pm);
}

void SPWM_Start(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_force_phase_step = false;

    if (s_pending) {
        commit_stopped_config();
    }
    /* A new carrier train begins here, so the published index belongs to its
       very first period. */
    spwm_adopt_amplitude();

    /*
     * Start each standalone carrier train from a known center-aligned origin.
     * Synchronous modes also start at reference phase zero and carrier zero,
     * so sync_index always describes the first complete carrier in its group.
     */
    TIM1->CR1 = (TIM1->CR1 & ~(TIM_CR1_CEN | TIM_CR1_CMS | TIM_CR1_DIR)) |
                TIM_CR1_CMS_0 | TIM_CR1_CMS_1 | TIM_CR1_ARPE;
    TIM1->RCR = 1U;
    TIM1->CNT = 0U;
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    TIM1->CNT = 0U;
    if (s_active_sync_enabled && (s_active_sync_n >= 2U)) {
        /* Keep the configured reference offset (pi/2) at the first carrier. */
        s_phase_accumulator = 0U;
        s_sync_index = 0U;
    }

    uint32_t pa = s_phase_accumulator + s_phase_offset;

    uint16_t ccr_u;
    uint16_t ccr_v;
    uint16_t ccr_w;
    uint32_t floating_ccer = 0U;
    if (s_active_square_floating) {
        spwm_floating_compares(pa, s_active_arr, s_amplitude_q16,
                               s_active_square_freewheel_chopped,
                               &ccr_u, &ccr_v, &ccr_w, &floating_ccer);
    } else {
        uint32_t pb = spwm_phase_v(pa);
        uint32_t pc = spwm_phase_w(pa);
        const uint16_t *tb = s_wave_tables[s_active_table_idx];
        ccr_u = tb[spwm_table_index(pa)];
        ccr_v = tb[spwm_table_index(pb)];
        ccr_w = tb[spwm_table_index(pc)];
        spwm_scale_three_compares(&ccr_u, &ccr_v, &ccr_w, s_active_table_idx,
                                  s_amplitude_q16, pa);
        hfi_adjust_three_compares(&ccr_u, &ccr_v, &ccr_w, s_active_arr,
            s_hfi_phase_accumulator, s_active_hfi_enabled, s_active_hfi_amplitude_counts);
    }
    TIM1->CCR1 = ccr_u;
    TIM1->CCR2 = ccr_v;
    TIM1->CCR3 = ccr_w;
    /* Place the injected sequence inside this period's common low-side
       conduction window, which is [max(CCR) + dead time, ARR]. CCR4 is
       preloaded like CCR1..3, so the sampling instant commits on the same
       update event as the duty values it was computed from. In the 120°
       floating topology max(CCR) is the sourcing leg's compare, so the window
       below it is exactly the stretch where both conducting low sides are on. */
    TIM1->CCR4 = ADC_SamplerPickTrigger(s_active_arr, ccr_u, ccr_v, ccr_w);

    TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                    TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    TIM1->DIER |= TIM_DIER_UIE;

    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);

    output_enable();
    /* output_enable() asserts all six enables, which is right for the 180°
       table. The 120° floating topology has to start with the floating phase
       already released, otherwise the first carrier would drive all three
       legs. */
    if (s_active_square_floating) TIM1->CCER = floating_ccer;
    TIM1->CR1 |= TIM_CR1_CEN;
    htim1.State = HAL_TIM_STATE_BUSY;
    s_running = true;

    /* The sampler listens to this timer's own CH4 compare event, and the first
       period's CCR4 was already written above from the starting duty, so the
       injected sequence is phase-locked to the waveform with no reconfiguration
       and no engine handshake. */
    __set_PRIMASK(pm);
}

void SPWM_Stop(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    s_force_phase_step = false;
    s_running = false;
    s_first_carrier_partial = false;
    TIM1->DIER &= ~(TIM_DIER_UIE | TIM_DIER_CC1IE |
                    TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    TIM1->CR1 &= ~TIM_CR1_CEN;
    output_disable();
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    /* The table and its descriptor stay paired in their slot: stopping the
       carrier does not invalidate the waveform, it only parks the outputs.
       A later SPWM_Start() re-derives the CCRs from the same slot. */

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);

    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);

    __set_PRIMASK(pm);
}

static bool spwm_capture_phase(bool disable_outputs,
                               uint32_t *phase_out, uint8_t *state_mask,
                               uint32_t *cycle_anchor)
{
    uint32_t pm = __get_PRIMASK();
    uint32_t phase;
    uint16_t cnt;
    uint32_t cr1;
    uint32_t sr;
    uint32_t step;
    uint64_t elapsed;
    bool first_partial;

    __disable_irq();
    cnt = (uint16_t)TIM1->CNT;
    cr1 = TIM1->CR1;
    sr = TIM1->SR;

    TIM1->CR1 &= ~TIM_CR1_CEN;
    cnt = (uint16_t)TIM1->CNT;
    cr1 = TIM1->CR1;
    sr = TIM1->SR;
    /* The timer is stopped; anchor the phase snapshot after its final sample. */
    if (cycle_anchor != 0) *cycle_anchor = DWT->CYCCNT;

    if (state_mask != 0) {
        *state_mask = (uint8_t)(((cnt < (uint16_t)TIM1->CCR1) ? 1U : 0U) |
                                ((cnt < (uint16_t)TIM1->CCR2) ? 2U : 0U) |
                                ((cnt < (uint16_t)TIM1->CCR3) ? 4U : 0U));
    }

    first_partial = s_first_carrier_partial;
    step = spwm_current_phase_step();
    if ((sr & TIM_SR_UIF) != 0U) {
        if (first_partial) {
            uint64_t to_top = (uint64_t)s_active_arr -
                              (uint64_t)s_handover_start_cnt;
            if (s_active_inv_full_q32 != 0U) {
                s_phase_accumulator += spwm_phase_delta(step, to_top);
            }
            s_first_carrier_partial = false;
            commit_pending_config_after_update();
            step = spwm_current_phase_step();
            elapsed = (cr1 & TIM_CR1_DIR) ?
                      ((uint64_t)s_active_arr - (uint64_t)cnt) :
                      ((uint64_t)s_active_arr + (uint64_t)cnt);
        } else {
            commit_pending_config_after_update();
            step = spwm_current_phase_step();
            if (s_active_sync_enabled && s_active_sync_n >= 2U) {
                s_sync_index++;
                if (s_sync_index >= s_active_sync_n) s_sync_index = 0U;
            }
            s_phase_accumulator += step;
            elapsed = (cr1 & TIM_CR1_DIR) ?
                      ((uint64_t)s_active_arr - (uint64_t)cnt) :
                      ((uint64_t)s_active_arr + (uint64_t)cnt);
        }
        __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    } else if (first_partial && ((cr1 & TIM_CR1_DIR) == 0U)) {
        elapsed = (cnt >= s_handover_start_cnt) ?
                  ((uint64_t)cnt - (uint64_t)s_handover_start_cnt) : 0U;
    } else {
        elapsed = (cr1 & TIM_CR1_DIR) ?
                  ((uint64_t)s_active_arr - (uint64_t)cnt) :
                  ((uint64_t)s_active_arr + (uint64_t)cnt);
    }

    phase = s_phase_accumulator + s_phase_offset;
    if (s_active_arr > 0U) {
        const uint64_t full_counts = 2ULL * (uint64_t)s_active_arr;
        if (elapsed > full_counts) elapsed = full_counts;
        phase += spwm_phase_delta(step, elapsed);
    }

    if (phase_out != 0) *phase_out = phase;
    s_running = false;
    HAL_NVIC_DisableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_DisableIRQ(TIM1_CC_IRQn);
    TIM1->DIER &= ~(TIM_DIER_UIE | TIM_DIER_CC1IE |
                    TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    if (disable_outputs) output_disable();
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    __set_PRIMASK(pm);
    return true;
}

uint32_t SPWM_CapturePhaseAndStop(void)
{
    uint32_t phase = 0U;
    (void)spwm_capture_phase(true, &phase, 0, 0);
    return phase;
}

uint32_t SPWM_CapturePhaseAndHold(uint8_t *state_mask, uint32_t *cycle_anchor)
{
    uint32_t phase = 0U;
    (void)spwm_capture_phase(false, &phase, state_mask, cycle_anchor);
    return phase;
}

uint8_t SPWM_GetOutputState(void)
{
    uint16_t cnt = (uint16_t)TIM1->CNT;
    return (uint8_t)(((cnt < (uint16_t)TIM1->CCR1) ? 1U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR2) ? 2U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR3) ? 4U : 0U));
}

uint8_t SPWM_GetPreparedStateMismatch(uint32_t phase_q32,
                                     uint8_t target_state_mask)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    uint8_t table_idx = s_pending ? s_pending_table_idx : s_active_table_idx;
    /* arr/m/waveform come from the descriptor of the slot the compares are
       read from, so the predicted state cannot mix shapes across the pending
       boundary. */
    uint16_t arr = s_table_meta[table_idx].arr;
    const uint16_t *tb = s_wave_tables[table_idx];
    uint32_t pa = phase_q32;
    uint32_t pb = spwm_phase_v(pa);
    uint32_t pc = spwm_phase_w(pa);
    uint16_t ccr[3] = {
        tb[spwm_table_index(pa)],
        tb[spwm_table_index(pb)],
        tb[spwm_table_index(pc)]
    };
    /* 方波目标走 120° 浮空拓扑：此时 CCR 由扇区表给出，180° 表读出来的值只是
       占位，绝不能让握手点按它算，否则换手第一个载波会带 180° 形状的毛刺。 */
    if (s_pending && s_pending_cfg.square_floating) {
        uint32_t unused_ccer;
        spwm_floating_compares_set(phase_q32, arr, s_amplitude_pending_q16,
                                   s_pending_cfg.square_freewheel_chopped,
                                   ccr, &unused_ccer);
    } else {
        spwm_scale_three_compares(&ccr[0], &ccr[1], &ccr[2], table_idx,
                                  s_amplitude_pending_q16, phase_q32);
    }
    const bool hfi_enabled = s_pending ? s_pending_cfg.hfi_enabled : s_active_hfi_enabled;
    const uint32_t hfi_amplitude_counts = s_pending ? s_pending_cfg.hfi_amplitude_counts :
                                                      s_active_hfi_amplitude_counts;
    hfi_adjust_three_compares(&ccr[0], &ccr[1], &ccr[2], arr,
        s_hfi_phase_accumulator, hfi_enabled, hfi_amplitude_counts);
    uint16_t candidates[8] = {0U, arr, ccr[0], (uint16_t)(ccr[0] + 1U),
                              ccr[1], (uint16_t)(ccr[1] + 1U),
                              ccr[2], (uint16_t)(ccr[2] + 1U)};
    uint8_t best_diff = 4U;

    for (uint8_t i = 0U; i < 8U; i++) {
        uint16_t cnt = candidates[i];
        if (cnt > arr) cnt = arr;
        uint8_t state = (uint8_t)(((cnt < ccr[0]) ? 1U : 0U) |
                                  ((cnt < ccr[1]) ? 2U : 0U) |
                                  ((cnt < ccr[2]) ? 4U : 0U));
        uint8_t diff_bits = (uint8_t)(state ^ target_state_mask);
        uint8_t diff = (uint8_t)((diff_bits & 1U) +
                                 ((diff_bits >> 1U) & 1U) +
                                 ((diff_bits >> 2U) & 1U));
        if (diff < best_diff) best_diff = diff;
        if (diff == 0U) break;
    }

    __set_PRIMASK(pm);
    return best_diff;
}

void SPWM_ResumeHeld(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (!s_running) {
        TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                        TIM_DIER_CC3IE | TIM_DIER_CC4IE);
        TIM1->DIER |= TIM_DIER_UIE;
        HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
        HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
        HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
        HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
        s_running = true;
        TIM1->CR1 |= TIM_CR1_CEN;
    }
    __set_PRIMASK(pm);
}

bool SPWM_StartHandover(uint32_t phase_q32, uint8_t held_state_mask,
                        uint32_t cycle_anchor, uint32_t freq_x10)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint8_t table_idx = s_pending ? s_pending_table_idx : s_active_table_idx;
    uint16_t arr = s_table_meta[table_idx].arr;
    uint16_t psc = s_pending ? s_pending_cfg.psc : s_active_psc;
    uint16_t sync_n = s_pending ? s_pending_cfg.sync_n : s_active_sync_n;
    bool sync_enabled = s_pending ? s_pending_cfg.sync_enabled : s_active_sync_enabled;
    if ((arr == 0U) || (freq_x10 == 0U)) {
        __set_PRIMASK(pm);
        return false;
    }

    phase_q32 += TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor), freq_x10);

    /* This call starts a carrier train: adopt the published index before the
       first duty set is derived, so the handover period uses exactly the index
       the control path last published. */
    spwm_adopt_amplitude();

    uint32_t pa = phase_q32;
    uint32_t pb = spwm_phase_v(pa);
    uint32_t pc = spwm_phase_w(pa);
    const uint16_t *tb = s_wave_tables[table_idx];
    uint16_t ccr[3] = {
        tb[spwm_table_index(pa)],
        tb[spwm_table_index(pb)],
        tb[spwm_table_index(pc)]
    };
    /* 方波目标走 120° 浮空拓扑，CCR 由扇区表给出，与 SPWM_Start() 同源。 */
    if (s_pending && s_pending_cfg.square_floating) {
        uint32_t unused_ccer;
        spwm_floating_compares_set(phase_q32, arr, s_amplitude_q16,
                                   s_pending_cfg.square_freewheel_chopped,
                                   ccr, &unused_ccer);
    } else {
        spwm_scale_three_compares(&ccr[0], &ccr[1], &ccr[2], table_idx,
                                  s_amplitude_q16, phase_q32);
    }
    const bool hfi_enabled = s_pending ? s_pending_cfg.hfi_enabled : s_active_hfi_enabled;
    const uint32_t hfi_amplitude_counts = s_pending ? s_pending_cfg.hfi_amplitude_counts :
                                                      s_active_hfi_amplitude_counts;
    hfi_adjust_three_compares(&ccr[0], &ccr[1], &ccr[2], arr,
        s_hfi_phase_accumulator, hfi_enabled, hfi_amplitude_counts);

    uint32_t candidates[8] = {0U, arr, ccr[0], (uint32_t)ccr[0] + 1U,
                              ccr[1], (uint32_t)ccr[1] + 1U,
                              ccr[2], (uint32_t)ccr[2] + 1U};
    uint16_t start_cnt = 0U;
    bool exact_state_found = false;
    for (uint8_t i = 0U; i < 8U; i++) {
        uint32_t candidate = candidates[i];
        if (candidate > arr) candidate = arr;
        uint16_t count = (uint16_t)candidate;
        uint8_t state = (uint8_t)(((count < ccr[0]) ? 1U : 0U) |
                                  ((count < ccr[1]) ? 2U : 0U) |
                                  ((count < ccr[2]) ? 4U : 0U));
        if (state == (held_state_mask & 0x07U)) {
            start_cnt = count;
            exact_state_found = true;
            break;
        }
    }
    if (!exact_state_found) {
        __set_PRIMASK(pm);
        return false;
    }

    if (s_pending) commit_stopped_config();
    s_phase_accumulator = phase_q32 - s_phase_offset;
    s_sync_index = 0U;

    TIM1->CR1 = (TIM1->CR1 & ~(TIM_CR1_CMS | TIM_CR1_DIR)) | TIM_CR1_CMS_0 | TIM_CR1_CMS_1 | TIM_CR1_ARPE;
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
    TIM1->RCR = 1U;
    TIM1->PSC = psc;
    TIM1->ARR = arr;
    TIM1->CCR4 = ADC_SamplerPickTrigger(arr, ccr[0], ccr[1], ccr[2]);
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    TIM1->CCR1 = ccr[0];
    TIM1->CCR2 = ccr[1];
    TIM1->CCR3 = ccr[2];

    TIM1->CNT = start_cnt;
    s_handover_start_cnt = start_cnt;
    s_first_carrier_partial = true;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                    TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  (6U << 4U) | (6U << 12U);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  (6U << 4U);
    TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P);
    TIM1->CCER |= TIM_CCER_CC4E;   /* keep the ADC trigger path alive (see ConfigureBase) */
    TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    TIM1->DIER |= TIM_DIER_UIE;
    TIM1->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE;

    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
    output_enable();
    TIM1->CR1 |= TIM_CR1_CEN;
    htim1.State = HAL_TIM_STATE_BUSY;
    s_running = true;
    s_active_sync_enabled = sync_enabled;
    s_active_sync_n = sync_enabled ? sync_n : 1U;
    spwm_commit_geometry(arr, s_active_sync_n);
    s_force_phase_step = false;
    __set_PRIMASK(pm);
    return true;
}

/* Solve a TIM1 count that produces the requested static output state and whose
 * next compare edge occurs after tau_counts. This is analytic, not a candidate
 * search: each phase can be the limiting edge, and the count follows directly
 * from the up/down centre-aligned compare geometry. */
static bool spwm_solve_start_count(uint16_t arr, const uint16_t ccr[3],
                                   uint8_t state_mask, uint32_t tau_counts,
                                   uint16_t *start_cnt)
{
    uint64_t full = 2ULL * (uint64_t)arr;
    if ((arr == 0U) || (tau_counts == 0U) || (tau_counts > full)) return false;

    for (uint8_t p = 0U; p < 3U; p++) {
        uint32_t candidate;
        uint8_t produced;
        if ((state_mask & (uint8_t)(1U << p)) != 0U) {
            /* Active: CNT < CCR, next edge while counting up. */
            if ((ccr[p] == 0U) || (tau_counts >= (uint32_t)ccr[p])) continue;
            candidate = (uint32_t)ccr[p] - tau_counts;
        } else {
            /* Inactive: CNT >= CCR, next edge after wrap and down count. */
            if (tau_counts < (uint32_t)((uint64_t)arr - ccr[p])) continue;
            if (tau_counts > full - 2ULL * (uint64_t)ccr[p]) continue;
            candidate = (uint32_t)(full - (uint64_t)tau_counts - (uint64_t)ccr[p]);
        }
        if (candidate > (uint32_t)arr) continue;
        produced = (uint8_t)(((candidate < ccr[0]) ? 1U : 0U) |
                             ((candidate < ccr[1]) ? 2U : 0U) |
                             ((candidate < ccr[2]) ? 4U : 0U));
        if (produced == (state_mask & 0x07U)) {
            *start_cnt = (uint16_t)candidate;
            return true;
        }
    }
    return false;
}

bool SPWM_GetNextEdgeCoreCycles(uint32_t *remaining_core_cycles)
{
    if (remaining_core_cycles == 0) return false;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (!s_running || (s_active_arr == 0U)) {
        __set_PRIMASK(pm);
        return false;
    }
    uint16_t cnt = (uint16_t)TIM1->CNT;
    uint16_t arr = s_active_arr;
    bool down = ((TIM1->CR1 & TIM_CR1_DIR) != 0U);
    uint16_t ccr[3] = {(uint16_t)TIM1->CCR1, (uint16_t)TIM1->CCR2,
                       (uint16_t)TIM1->CCR3};
    uint64_t best = UINT64_MAX;
    for (uint8_t p = 0U; p < 3U; p++) {
        uint32_t counts;
        if (down) {
            counts = (cnt > ccr[p]) ? ((uint32_t)cnt - ccr[p]) :
                                      ((uint32_t)cnt + ccr[p]);
        } else {
            counts = (cnt < ccr[p]) ? ((uint32_t)ccr[p] - cnt) :
                                      (2U * (uint32_t)arr - cnt - ccr[p]);
        }
        if (counts == 0U) counts = 1U;
        if (counts < best) best = counts;
    }
    uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
    uint64_t tim1_hz = (uint64_t)TimingClock_TIM1Hz();
    if ((core_hz == 0U) || (tim1_hz == 0U) || (best == UINT64_MAX)) {
        __set_PRIMASK(pm);
        return false;
    }
    *remaining_core_cycles = (uint32_t)(((best * core_hz) + tim1_hz / 2U) / tim1_hz);
    __set_PRIMASK(pm);
    return true;
}

bool SPWM_StartFromHandover(uint32_t phase_q32, uint8_t state_mask,
                            uint32_t cycle_anchor, uint32_t remaining_core_cycles,
                            uint32_t freq_x10)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint8_t table_idx = s_pending ? s_pending_table_idx : s_active_table_idx;
    uint16_t arr = s_table_meta[table_idx].arr;
    uint16_t psc = s_pending ? s_pending_cfg.psc : s_active_psc;
    uint16_t sync_n = s_pending ? s_pending_cfg.sync_n : s_active_sync_n;
    bool sync_enabled = s_pending ? s_pending_cfg.sync_enabled : s_active_sync_enabled;
    if ((arr == 0U) || (freq_x10 == 0U)) {
        __set_PRIMASK(pm);
        return false;
    }

    uint32_t elapsed = (uint32_t)(DWT->CYCCNT - cycle_anchor);
    uint32_t remain = (remaining_core_cycles > elapsed) ?
                      (remaining_core_cycles - elapsed) : 0U;
    uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
    uint64_t tim1_hz = (uint64_t)TimingClock_TIM1Hz();
    uint64_t tau_counts = (core_hz != 0U) ?
                          (((uint64_t)remain * tim1_hz) + core_hz / 2U) / core_hz : 0U;
    /* Target carrier cannot reproduce a longer dwell than one full carrier
     * period. Do not clamp and force a shorter edge: leave the source engine
     * running until its remaining time falls inside the target's own range. */
    if (tau_counts == 0U || tau_counts > (2ULL * (uint64_t)arr)) {
        __set_PRIMASK(pm);
        return false;
    }

    phase_q32 += TimingClock_PhaseAdvanceQ32(elapsed, freq_x10);
    /* New carrier train: adopt the published index before deriving its first
       duty set, exactly like SPWM_Start(). */
    spwm_adopt_amplitude();
    uint32_t pa = phase_q32;
    uint32_t pb = spwm_phase_v(pa);
    uint32_t pc = spwm_phase_w(pa);
    const uint16_t *tb = s_wave_tables[table_idx];
    uint16_t ccr[3] = {tb[spwm_table_index(pa)], tb[spwm_table_index(pb)],
                       tb[spwm_table_index(pc)]};
    /* 方波目标走 120° 浮空拓扑，CCR 由扇区表给出，与 SPWM_Start() 同源。 */
    if (s_pending && s_pending_cfg.square_floating) {
        uint32_t unused_ccer;
        spwm_floating_compares_set(phase_q32, arr, s_amplitude_q16,
                                   s_pending_cfg.square_freewheel_chopped,
                                   ccr, &unused_ccer);
    } else {
        spwm_scale_three_compares(&ccr[0], &ccr[1], &ccr[2], table_idx,
                                  s_amplitude_q16, phase_q32);
    }
    const bool hfi_enabled = s_pending ? s_pending_cfg.hfi_enabled : s_active_hfi_enabled;
    const uint32_t hfi_amp = s_pending ? s_pending_cfg.hfi_amplitude_counts :
                                         s_active_hfi_amplitude_counts;
    hfi_adjust_three_compares(&ccr[0], &ccr[1], &ccr[2], arr,
                              s_hfi_phase_accumulator, hfi_enabled, hfi_amp);

    uint16_t start_cnt;
    if (!spwm_solve_start_count(arr, ccr, state_mask, (uint32_t)tau_counts, &start_cnt)) {
        /* No analytic solution at this instant; leave the old engine running.
         * The caller retries on the next control pass; nothing is forced. */
        __set_PRIMASK(pm);
        return false;
    }

    if (s_pending) commit_stopped_config();
    s_phase_accumulator = phase_q32 - s_phase_offset;
    s_sync_index = sync_enabled ? (uint16_t)(((uint64_t)phase_q32 * sync_n) >> 32U) : 0U;
    if (s_sync_index >= sync_n) s_sync_index = (uint16_t)(sync_n - 1U);

    TIM1->CR1 = (TIM1->CR1 & ~(TIM_CR1_CMS | TIM_CR1_DIR)) |
                TIM_CR1_CMS_0 | TIM_CR1_CMS_1 | TIM_CR1_ARPE;
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
    TIM1->RCR = 1U;
    TIM1->PSC = psc;
    TIM1->ARR = arr;
    TIM1->CCR4 = ADC_SamplerPickTrigger(arr, ccr[0], ccr[1], ccr[2]);
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    TIM1->CCR1 = ccr[0];
    TIM1->CCR2 = ccr[1];
    TIM1->CCR3 = ccr[2];
    TIM1->CNT = start_cnt;
    s_handover_start_cnt = start_cnt;
    s_first_carrier_partial = true;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                    TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  (6U << 4U) | (6U << 12U);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  (6U << 4U);
    TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P);
    TIM1->CCER |= TIM_CCER_CC4E;
    TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    TIM1->DIER |= TIM_DIER_UIE;
    TIM1->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE;

    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
    output_enable();
    TIM1->CR1 |= TIM_CR1_CEN;
    htim1.State = HAL_TIM_STATE_BUSY;
    s_running = true;
    s_active_sync_enabled = sync_enabled;
    s_active_sync_n = sync_enabled ? sync_n : 1U;
    spwm_commit_geometry(arr, s_active_sync_n);
    s_force_phase_step = false;
    __set_PRIMASK(pm);
    return true;
}

void SPWM_ResetPhase(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_phase_accumulator = 0U;
    s_sync_index = 0U;
    __set_PRIMASK(pm);
}

static uint32_t spwm_read_phase_and_state(uint8_t *state_mask,
                                          uint32_t *cycle_anchor)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    uint16_t cnt_before = (uint16_t)TIM1->CNT;
    uint32_t cr1 = TIM1->CR1;
    uint32_t sr = TIM1->SR;
    uint16_t cnt = (uint16_t)TIM1->CNT;
    if (cnt < cnt_before) sr |= TIM_SR_UIF;
    if (cycle_anchor != 0) *cycle_anchor = DWT->CYCCNT;

    if (state_mask != 0) {
        *state_mask = (uint8_t)(((cnt < (uint16_t)TIM1->CCR1) ? 1U : 0U) |
                                ((cnt < (uint16_t)TIM1->CCR2) ? 2U : 0U) |
                                ((cnt < (uint16_t)TIM1->CCR3) ? 4U : 0U));
    }

    uint32_t step = spwm_current_phase_step();
    uint32_t phase = s_phase_accumulator + s_phase_offset;
    uint16_t arr = s_active_arr;
    uint64_t elapsed;
    bool first_partial = s_first_carrier_partial;

    if ((sr & TIM_SR_UIF) != 0U) {
        if (first_partial) {
            uint64_t to_top = (uint64_t)arr - (uint64_t)s_handover_start_cnt;
            if (s_active_inv_full_q32 != 0U) {
                phase += spwm_phase_delta(step, to_top);
            }
        } else {
            phase += step;
        }
        elapsed = (cr1 & TIM_CR1_DIR) ?
                  ((uint64_t)arr - (uint64_t)cnt) :
                  ((uint64_t)arr + (uint64_t)cnt);
    } else if (first_partial && ((cr1 & TIM_CR1_DIR) == 0U)) {
        elapsed = (cnt >= s_handover_start_cnt) ?
                  ((uint64_t)cnt - (uint64_t)s_handover_start_cnt) : 0U;
    } else {
        elapsed = (cr1 & TIM_CR1_DIR) ?
                  ((uint64_t)arr - (uint64_t)cnt) :
                  ((uint64_t)arr + (uint64_t)cnt);
    }

    if (arr > 0U) {
        const uint64_t full_counts = 2ULL * (uint64_t)arr;
        if (elapsed > full_counts) elapsed = full_counts;
        phase += spwm_phase_delta(step, elapsed);
    }

    __set_PRIMASK(pm);
    return phase;
}

uint32_t SPWM_GetPhaseQ32(void)
{
    return spwm_read_phase_and_state(0, 0);
}

bool SPWM_CaptureControlState(SpwmControlState_t *state)
{
    if (state == NULL) return false;

    /* One masked section for the whole triple. The ADC interrupt runs below
       the carrier, so it can be preempted at any instruction; taking the angle
       and the index separately would let a UEV land between them and pair the
       angle of carrier k with the index adopted for k+1. */
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    state->phase_q32 = spwm_read_phase_and_state(0, &state->cycle_anchor);
    state->amplitude_q16 = s_amplitude_q16;
    const bool running = s_running;
    __set_PRIMASK(pm);
    return running;
}

uint32_t SPWM_GetActiveDutyPhaseQ32(void)
{
    /* At TIM1 UPDATE entry, before SPWM_TIM1_UpdateISR advances the accumulator,
       the accumulator plus table offset is the phase encoded by the CCR preload
       values that have just become active. Do not use the interpolated live-phase
       getter here: it intentionally predicts across a pending UPDATE and is one
       phase step ahead of the duty sample we are recording. */
    return s_phase_accumulator + s_phase_offset;
}

void SPWM_GetPhaseAndOutputState(uint32_t *phase_q32, uint8_t *state_mask,
                                 uint32_t *cycle_anchor)
{
    uint32_t phase = spwm_read_phase_and_state(state_mask, cycle_anchor);
    if (phase_q32 != 0) *phase_q32 = phase;
}

void SPWM_SetPhaseQ32(uint32_t phase_q32)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_phase_accumulator = phase_q32 - s_phase_offset;
    __set_PRIMASK(pm);
}

bool SPWM_IsRunning(void)
{
    return s_running;
}

/*
 * 120° conduction for the square strategy, with the third phase floating.
 *
 * Sector table (one row per 60°), each entry is the phase state:
 *   +1 leg sources current (high-side compare), -1 leg sinks current
 *   (low-side compare), 0 both outputs disabled (phase floats).
 *
 * Only two legs are driven at any instant and the third one floats instead of
 * being complementarily driven for the full 360°, which is what separates this
 * from the 180° three-phase table still used by the SPWM strategies.
 *
 * freewheel_chopped selects the freewheel path of the sinking leg — the "/" in
 * "one leg chopped, one leg continuous-or-chopped":
 *
 *   false (MOD_SQUARE_PWM_ASYNC, diode freewheel)
 *       CCR(+1) = high          CCR(-1) = 0     (low side of the sink leg held
 *                                                on for the whole carrier)
 *       average = D * Vbus, off-time current returns through the low-side body
 *       diode of the sourcing leg.
 *
 *   true  (MOD_SQUARE_PWM_SYNC, synchronous rectification)
 *       CCR(+1) = (ARR + high)/2    CCR(-1) = (ARR - high)/2
 *       average = ((1+D)/2 - (1-D)/2) * Vbus = D * Vbus, off-time current
 *       returns through both low-side MOSFETs.
 *
 * Both layouts switch the two conducting legs in phase, so the winding only
 * ever sees +Vbus during the active window and 0 V during the freewheel window.
 * A naive "chop the sink leg with the opposite phase" edit would give
 * (2m - 1) * Vbus and reverse the torque below m = 0.5.
 *
 * At m = 1.273 (D = 1) both variants degenerate to CCR = (ARR, 0): the classic
 * single-PWM pattern where the sinking leg's low side stays on all carrier.
 */
static void spwm_floating_compares(uint32_t phase_q32, uint16_t arr,
                                   uint32_t duty_q16, bool freewheel_chopped,
                                   uint16_t *ccr_u, uint16_t *ccr_v,
                                   uint16_t *ccr_w, uint32_t *ccer_out)
{
    static const int8_t states[6][3] = {
        { 1, -1,  0},   /* U+ V- Wf */
        { 1,  0, -1},   /* U+ W- Vf */
        { 0,  1, -1},   /* V+ W- Uf */
        {-1,  1,  0},   /* V+ U- Wf */
        {-1,  0,  1},   /* W+ U- Vf */
        { 0, -1,  1}    /* W+ V- Uf */
    };
    uint16_t *out[3] = {ccr_u, ccr_v, ccr_w};
    const uint32_t sector = (uint32_t)(((uint64_t)phase_q32 * 6ULL) >> 32U);
    const uint32_t high = (uint32_t)(((uint64_t)arr * (uint64_t)duty_q16) >> 16U);
    /* (ARR + high) and (ARR - high) share their parity, so the difference of
       the two shifted halves is exactly `high`: no amplitude is lost to
       rounding. */
    const uint16_t ccr_displaced_up = (uint16_t)(((uint32_t)arr + high) >> 1U);
    const uint16_t ccr_displaced_down = (uint16_t)(((uint32_t)arr - high) >> 1U);
    /* 非同步续流：输出桥臂仍是 (ARR±high)/2 才保证平均值 = D*Vbus；回流桥臂
       低边常通即 CCR = 0（CCR 越接近 ARR 高边越通，取 0 就是低边全通）。 */
    const uint16_t ccr_source = freewheel_chopped ? ccr_displaced_up : (uint16_t)high;
    const uint16_t ccr_sink = freewheel_chopped ? ccr_displaced_down : 0U;
    uint32_t ccer = TIM1->CCER;

    for (uint8_t p = 0U; p < 3U; ++p) {
        const int8_t state = states[(sector < 6U) ? sector : 5U][p];
        const uint32_t mask = (uint32_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE)
                              << (4U * p);
        if (state > 0) {
            *out[p] = ccr_source;
            ccer |= mask;   /* complementary drive, dead time from BDTR */
        } else if (state < 0) {
            *out[p] = ccr_sink;
            ccer |= mask;
        } else {
            *out[p] = 0U;   /* both outputs off: phase floats */
            ccer &= ~mask;
        }
    }
    *ccer_out = ccer;
}

/* CCR-only form for the bring-up / handover paths, which write the compares
   before the carrier is enabled and therefore only need the set values. */
static void spwm_floating_compares_set(uint32_t phase_q32, uint16_t arr,
                                       uint32_t duty_q16, bool freewheel_chopped,
                                       uint16_t ccr[3], uint32_t *ccer_out)
{
    spwm_floating_compares(phase_q32, arr, duty_q16, freewheel_chopped,
                           &ccr[0], &ccr[1], &ccr[2], ccer_out);
}

void SPWM_TIM1_UpdateISR(void)
{
    if (!s_running) {
        return;
    }

    /* PSC/ARR、表与模式在同一个载波边界提交。 */
    commit_pending_config_after_update();

    /* 同一个边界采用控制环发布过的调制比。写入方可以随时写（包括被本中断
       抢占的电流环），这里只认边界上已经发布的值，所以"角度采样 -> 幅值发布
       -> 幅值生效"的先后顺序由结构保证，而不依赖中断时序。 */
    spwm_adopt_amplitude();

    uint32_t step = spwm_current_phase_step();
    if (s_first_carrier_partial) {
        /*
         * Handover starts center-aligned counting up from start_cnt. The
         * first full-carrier update follows the remaining up-count and a full
         * down-count, so its elapsed interval is 2*ARR-start_cnt.
         */
        uint64_t full_counts = 2ULL * (uint64_t)s_active_arr;
        uint64_t elapsed = (full_counts > s_handover_start_cnt) ?
                           (full_counts - (uint64_t)s_handover_start_cnt) : 0U;
        if (s_active_inv_full_q32 != 0U) {
            s_phase_accumulator += spwm_phase_delta(step, elapsed);
        }
        s_first_carrier_partial = false;
        if (s_active_sync_enabled && (s_active_sync_n >= 2U)) {
            s_sync_index++;
            if (s_sync_index >= s_active_sync_n) s_sync_index = 0U;
        }
    } else {
        s_phase_accumulator += step;
        if (s_active_sync_enabled && (s_active_sync_n >= 2U)) {
            s_sync_index++;
            if (s_sync_index >= s_active_sync_n) s_sync_index = 0U;
        }
    }

    uint32_t pa = s_phase_accumulator + s_phase_offset;
    uint16_t ccr_u;
    uint16_t ccr_v;
    uint16_t ccr_w;
    if (s_active_square_floating) {
        /* 120° 浮空拓扑不走 180° 表：上面的扇区表决定哪两个桥臂导通，
           浮空相是唯一被关断输出的那一相。 */
        uint32_t floating_ccer;
        spwm_floating_compares(pa, s_active_arr, s_amplitude_q16,
                               s_active_square_freewheel_chopped,
                               &ccr_u, &ccr_v, &ccr_w, &floating_ccer);
        if (TIM1->CCER != floating_ccer) TIM1->CCER = floating_ccer;
    } else {
        uint32_t pb = spwm_phase_v(pa);
        uint32_t pc = spwm_phase_w(pa);
        const uint16_t *tb = s_wave_tables[s_active_table_idx];
        ccr_u = tb[spwm_table_index(pa)];
        ccr_v = tb[spwm_table_index(pb)];
        ccr_w = tb[spwm_table_index(pc)];
        spwm_scale_three_compares(&ccr_u, &ccr_v, &ccr_w, s_active_table_idx,
                                  s_amplitude_q16, pa);
        uint32_t hfi_phase = s_hfi_phase_accumulator;
        hfi_adjust_three_compares(&ccr_u, &ccr_v, &ccr_w, s_active_arr,
            hfi_phase, s_active_hfi_enabled, s_active_hfi_amplitude_counts);
    }
    TIM1->CCR1 = ccr_u;
    TIM1->CCR2 = ccr_v;
    TIM1->CCR3 = ccr_w;
    /* The sampling instant follows the duty. The injected sequence has to start
       where all three low sides already conduct and finish before the first of
       them opens, so CCR4 is derived from the same three compares that were just
       written. Both are preloaded: they commit on the same update event. */
    TIM1->CCR4 = ADC_SamplerPickTrigger(s_active_arr, ccr_u, ccr_v, ccr_w);
    if (s_active_hfi_enabled) s_hfi_phase_accumulator += s_active_hfi_phase_step;
}
