/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : modifiy.h
  * @brief          : Central modulation strategy and parameter configuration.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MODIFIY_H
#define __MODIFIY_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/**
  * @brief 调制模式。
  */
typedef enum
{
    MOD_ASYN = 0,
    MOD_SYNC,
    MOD_SQUARE,
    MOD_Switchangle,
    MOD_CASCADE,
    MOD_DTC
} ModMode_t;

/**
  * @brief SPWM lookup-table reference waveform.
  *
  * The selected waveform is used by ASYNC mode. Square and switch-angle
  * modes retain their dedicated waveform generators.
  */
typedef enum
{
    MOD_WAVEFORM_SPWM = 0,
    MOD_WAVEFORM_DPWM0,
    MOD_WAVEFORM_DPWM1,
    MOD_WAVEFORM_DPWM2,
    MOD_WAVEFORM_DPWM_MIN,
    MOD_WAVEFORM_DPWM_MAX,
    MOD_WAVEFORM_THI_SINE,
    MOD_WAVEFORM_THI_TRIANGLE,
    MOD_WAVEFORM_DPWM3
} ModulationWaveform_t;

/**
  * @brief 调制比策略。
  */
typedef enum
{
    MOD_RATIO_AUTO = 0,
    MOD_RATIO_FIXED
} ModulationRatioMode_t;

/* DTC loop-width controls mirror the adjustable fields exposed by the
   reference simulator  The MCU stores one set per frequency segment. */
typedef enum
{
    DTC_LOOP_SOURCE_FIXED_US = 0,
    DTC_LOOP_SOURCE_MODULATION = 1
} DTCLoopWidthSource_t;

/* DtcLoopWidthDelayMode raw values. */
typedef enum
{
    DTC_DELAY_OFF = 0,
    DTC_DELAY_FREQUENCY = 1,
    DTC_DELAY_MODULATION = 2,
    DTC_DELAY_BOTH = 3
} DTCDelayMode_t;

/* Host-selectable geometry modes. The host itself only chooses between the
   hexagon and the folded polygon via usesDsc() (f >= 18 Hz); the firmware extends the
   same 12c+6 family to 30/42/54/66 edges and offers a frequency-adaptive AUTO. */
typedef enum
{
    DTC_GEOM_MODE_FIXED    = 0,  /* fixed edge count from geometry_version */
    DTC_GEOM_MODE_AUTO     = 1,  /* usesDsc(): <18 Hz hexagon, >=18 Hz folded polygon */
    DTC_GEOM_MODE_ADAPTIVE = 2   /* firmware AUTO across 6..66 edges */
} DTCGeometryMode_t;

/* 参数校验上界：geometry_mode 合法取值为 0..2。 */
#define DTC_GEOM_MODE_MAX  ((uint8_t)DTC_GEOM_MODE_ADAPTIVE)

/* folded polygon constants (PolyFluxController <clinit>):
   FOLD = 10 deg, K1 = 0.2, K2 = 0.1, K1*K2 = 0.02, K1+K2 = 0.3,
   POLYGON_K = 1 - FOLD/60deg = 0.8333, MI limits 1.233 / 1.2. */
#define DTC_FOLD_MDEG            10000U
#define DTC_K1_X1000              200U
#define DTC_K2_X1000              100U
#define DTC_K1_K2_X1000            20U
#define DTC_K1_PLUS_K2_X1000     300U
#define DTC_POLYGON_K_X1000      833U
#define DTC_MAX_DTC_MI_X1000    1233U  /* MAXIMUM_DTC_MODULATION_INDEX  1.233 */
#define DTC_MAX_HEX_MI_X1000    1200U  /* MAXIMUM_TRACKABLE_HEXAGON_FLUX_MI 1.2 */
#define DTC_DSC_MIN_FREQ_X10     180U  /* usesDsc(): 18.0 Hz */

/* One bit per DTC option column, plus the 1/f clamp bit. */
#define DTC_CFG_SMOOTHING       0x01U
#define DTC_CFG_LOW_PASS        0x02U
#define DTC_CFG_SAMPLE_HOLD     0x04U
#define DTC_CFG_VARIABLE_DELAY  0x08U
#define DTC_CFG_CURVE_ENABLE    0x10U
#define DTC_CFG_MPOW_ENABLE     0x20U
#define DTC_CFG_PREWARM         0x40U
#define DTC_CFG_RATIO_LIMIT_1F  0x80U

/* Index into the adaptive-parameter array. Keeping these in one array
   lets the host parser, packed encoder/decoder and telemetry echo use loops
   instead of dozens of field-by-field statements (saves flash on Cortex-M3). */
typedef enum
{
    DTC_P_CURVE_Y1 = 0, DTC_P_CURVE_Y2, DTC_P_MPOW_Y1, DTC_P_MPOW_Y2,
    DTC_P_DELAY_MS, DTC_P_LOWPASS_MS, DTC_P_CURVE_EXP, DTC_P_MPOW_A,
    DTC_P_MPOW_X1, DTC_P_MPOW_X2, DTC_P_UPDATES,
    DTC_P_FOLD_MDEG, DTC_P_RADIUS, DTC_P_COUNT
} DTCParamIndex_t;

/* Runtime DTC configuration. Every column the host sends is stored here AND
   consumed by the loop-width scheduler / geometry selector in dtc.c; nothing
   is silently discarded. The former 40 B RAM-budget static assertion is
   deliberately NOT retained. */
typedef struct
{
    uint32_t loop_width_us_x1000;
    uint32_t flux_track_limit_milli_x10; /* 1/f clamp numerator K */
    uint16_t ref[DTC_P_COUNT];           /* all host wire values, x1000 / ms */
    /* Runtime-only: active strategy segment bounds (x10 Hz), filled by
       Modifiy_Select from the selected row. They normalise the power-law
       loop-width curve to the segment ([fs,fe] -> [Y1,Y2]). Not part of the
       packed flash record, so they do not affect its 108 B footprint. */
    uint16_t curve_f_start_x10;
    uint16_t curve_f_end_x10;
    uint8_t  source;                     /* DTCLoopWidthSource_t */
    uint8_t  delay_mode;                 /* DTCDelayMode_t */
    uint8_t  flags;                      /* DTC_CFG_* option bits */
    uint8_t  geometry_version;           /* packed high nibble = folds */
    uint8_t  geometry_mode;              /* DTCGeometryMode_t */
    uint8_t  reserved_u8;
} DTCConfig_t;

/* Named accessors keep the control-law code readable while the storage stays
   indexable. These also expand correctly inside designated initializers. */
#define curve_y1_x1000         ref[DTC_P_CURVE_Y1]
#define curve_y2_x1000         ref[DTC_P_CURVE_Y2]
#define mpow_y1_x1000          ref[DTC_P_MPOW_Y1]
#define mpow_y2_x1000          ref[DTC_P_MPOW_Y2]
#define delay_ms               ref[DTC_P_DELAY_MS]
#define lowpass_ms             ref[DTC_P_LOWPASS_MS]
#define curve_exponent_x1000   ref[DTC_P_CURVE_EXP]
#define mpow_a_x1000           ref[DTC_P_MPOW_A]
#define mpow_x1_x1000          ref[DTC_P_MPOW_X1]
#define mpow_x2_x1000          ref[DTC_P_MPOW_X2]
#define updates_per_second     ref[DTC_P_UPDATES]
#define fold_angle_mdeg        ref[DTC_P_FOLD_MDEG]
#define flux_radius_norm_x1000 ref[DTC_P_RADIUS]

/* Polygon family  N = 12*c + 6 = 6*(2c+1), c = folds per 60-degree side:
 *   c=0 -> 6, c=1 -> 18, c=2 -> 30, c=3 -> 42, c=4 -> 54, c=5 -> 66, ...
 * c (not a hard-coded list of three shapes) is packed into the high nibble of
 * geometry_version as (c+1) so the wire-facing ModifiyPackedParameter_t keeps
 * its exact 108 B footprint (no room for a new field there).
 *   0                -> legacy record, decode as 18 edges
 *   1..DTC_MAX_FOLDS+1 -> c = code-1
 *   15               -> AUTO (frequency-adaptive c)
 * The upper bound is a RAM budget choice, not an algorithmic limit: raising
 * DTC_VERTEX_MAX in dtc.c is all that is needed for more folds. */
#define DTC_GEOM_VERSION_MASK   0x0FU
#define DTC_GEOM_VERSION_VALUE  0x01U
#define DTC_POLY_SHIFT          4U
#define DTC_POLY_MASK           0xF0U
#define DTC_POLY_LEGACY         0U
#define DTC_POLY_AUTO_CODE      15U
#define DTC_MAX_FOLDS           5U   /* up to 66 edges within the SRAM budget */
#define DTC_GEOM_CODE(c)        ((uint8_t)(DTC_GEOM_VERSION_VALUE | \
                                          ((uint8_t)((c) + 1U) << DTC_POLY_SHIFT)))
#define DTC_GEOM_CODE_AUTO()    ((uint8_t)(DTC_GEOM_VERSION_VALUE | \
                                          (DTC_POLY_AUTO_CODE << DTC_POLY_SHIFT)))
#define DTC_GEOM_NIBBLE(ver)    ((uint8_t)(((ver) & DTC_POLY_MASK) >> DTC_POLY_SHIFT))
#define DTC_GEOM_IS_AUTO(ver)   (DTC_GEOM_NIBBLE(ver) == DTC_POLY_AUTO_CODE)
#define DTC_GEOM_FOLDS(ver)     (DTC_GEOM_IS_AUTO(ver) ? DTC_POLY_AUTO_CODE : \
                                 (DTC_GEOM_NIBBLE(ver) == DTC_POLY_LEGACY ? 1U : \
                                  (uint8_t)(DTC_GEOM_NIBBLE(ver) - 1U)))
#define DTC_GEOM_VALID(ver)     ((((ver) & DTC_GEOM_VERSION_MASK) == DTC_GEOM_VERSION_VALUE) && \
                                 (DTC_GEOM_NIBBLE(ver) <= DTC_MAX_FOLDS + 1U || \
                                  DTC_GEOM_IS_AUTO(ver)))
/* Wire field: actual edge count (6/18/30/42/54/66), 0 means AUTO. */
#define DTC_EDGES_AUTO          0U
#define DTC_EDGES_FOR_FOLDS(c)  (6U + 12U * (uint16_t)(c))
#define DTC_FOLDS_FOR_EDGES(e)  (uint8_t)(((e) - 6U) / 12U)

/* preset (ref_462_5hz_dtc_strategy.txt): m_field = 0.95 * 66.667 / f.
 * m * f is therefore pinned at 63.33, which holds the active duty at ~96 %
 * across the preset's own operating span. This is a reference-strategy
 * note only; no firmware control law is anchored to any particular frequency. */
#define DTC_FLUX_TRACK_LIMIT_MILLI_X10  633300UL

/* Defaults mirror vvvfsimulator.ref (PolyFluxController <init>,
   SimulationController.loadState SharedPreferences defaults and
   CustomScheduleJson.bandFromObject JSON fallbacks):
     width 1.1 us via the FIXED_US source. The APK's own
     loopWidth field is a TIME width evaluated on a 44.1 kHz simulation step,
     and this controller now runs on the same 1/44100 s tick, so the value
     transfers unchanged;
     sample-hold ON, low-pass ON (0.3 s), variable
     delay ON, delay 0.1 s / MODULATION, 4 loop-width updates per second,
     curve Y1/Y2 1.1 us with exponent 1.0, M-power A/Y1/Y2 1.0,
     X1 0, X2 1.233; curve / M-power / smoothing / prewarm OFF.
   Geometry stays on the fixed folded polygon with FOLD = 10 deg and radius 1.0;
   hosts may select the usesDsc() or frequency-adaptive AUTO mode.
   The 1/f clamp stays OFF so high-frequency collapse remains allowed. */
#define DTC_CONFIG_DEFAULT { \
    .loop_width_us_x1000 = 1100U, \
    .flux_track_limit_milli_x10 = DTC_FLUX_TRACK_LIMIT_MILLI_X10, \
    .curve_y1_x1000 = 1100U, .curve_y2_x1000 = 1100U, \
    .mpow_y1_x1000 = 1000U, .mpow_y2_x1000 = 1000U, \
    .delay_ms = 100U, .lowpass_ms = 300U, \
    .curve_exponent_x1000 = 1000U, .mpow_a_x1000 = 1000U, \
    .mpow_x1_x1000 = 0U, .mpow_x2_x1000 = DTC_MAX_DTC_MI_X1000, \
    .updates_per_second = 4U, \
    .fold_angle_mdeg = DTC_FOLD_MDEG, .flux_radius_norm_x1000 = 1000U, \
    .source = DTC_LOOP_SOURCE_FIXED_US, \
    .delay_mode = DTC_DELAY_MODULATION, \
    .flags = DTC_CFG_SAMPLE_HOLD | DTC_CFG_LOW_PASS | DTC_CFG_VARIABLE_DELAY, \
    .geometry_version = DTC_GEOM_CODE(1U), \
    .geometry_mode = DTC_GEOM_MODE_FIXED, .reserved_u8 = 0U \
}

/* Expanding the 20-field initializer at all five use sites costs hundreds of
   bytes of immediate loads on Cortex-M3. Keep it in one noinline function. */
void Modifiy_GetDefaultDtcConfig(DTCConfig_t *out);

#define MODIFIY_SWITCHANGLE_AUTO_BANK UINT16_MAX
/*
 * Strategy-table capacities are sized against the 20 KiB SRAM budget of
 * STM32F103C8T6, not against the protocol field width. Each capacity costs
 * SRAM three times over (acceleration set, deceleration set and the UART
 * staging buffer), so the values below are the largest that still fit:
 *
 *   16 x (136 B parameter + 120 B staging row)  = 4 096 B
 *    8 x ( 60 B tier      +  48 B staging row)  =   864 B
 *
 * Raise them only together with the matching MAX_DEVICE_* limits in
 * PC/protocol_utils.py and AndroidApp C8Protocol.kt, otherwise the upper
 * computer will send tables the firmware must reject with ERR,PARAM,COUNT.
 */
#define MODIFIY_PARAMETER_CAPACITY 16U
#define MODIFIY_CASCADE_TIER_CAPACITY 8U
/* Signed 32-bit fixed-point protocol fields use 1e6 counts per modulation unit.
   This is a wire representation ceiling, not an operating modulation clamp. */
#define MODIFIY_RATIO_WIRE_MAX 2147.483f
#define MODIFIY_RATIO_WIRE_MAX_SCALED 2147483000L
/* 方波（六步换向）调制比与斩波占空比是两种口径：
   m 是与 SPWM 等效的电压比，D 是所有脉冲宽度之和 / 一步方波的长度。
   两者按线性关系 D = m*pi/4 映射；工程上以 1.273（≈4/pi）为满量程，
   即 D = m/1.273：m = 0 -> D = 0，m = 1.273 -> D = 1（满占空比）。 */
#define MODIFIY_SQUARE_FULL_DUTY_RATIO     1.273f
/* 定点换算常量：Q16(m) = round(m * 65536)，
   Q16(D) = (Q16(m) * DUTY_SCALE_Q16 + 32768) >> 16。
   整个调制热路径只用 32/64 位整数，避免引入新的浮点乘除。 */
#define MODIFIY_SQUARE_FULL_RATIO_Q16      83427U  /* round(1.273 * 65536) */
#define MODIFIY_SQUARE_DUTY_SCALE_Q16      51482U  /* round(65536 / 1.273) */
/* 同步斩波：每一步（60° 电角度）固定 N 个脉冲，N = 1 且 m = 1.273 就是原六步
   方波。固件内部沿用同步调制的 uint16 载波计数，每电周期 sync_n = 6N。
   N = 1 不做特判：每步一个脉冲、满占空比的输出本身就会退化成六步。 */
#define MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP 1U
/* 6 × N 必须落在 uint16 内，因此 N 的上限是 65535 / 6。 */
#define MODIFIY_SQUARE_MAX_PULSES_PER_STEP 10922U

/*
 * Frequency range ceilings (Hz). These are the single source of truth shared
 * by the strategy validator, the protocol parser and the SPWM timer driver.
 *
 *  - Fundamental: 20000 Hz. Requires 32-bit 0.1-Hz fields (20000 Hz -> 200000).
 *  - Carrier:     100000 Hz. The centre-aligned ARR is f_tim1 / (2 * 100 kHz),
 *                 so the achievable ceiling scales with the runtime timer clock
 *                 (360 counts at 72 MHz, 750 at 150 MHz); the fixed dead time
 *                 costs a larger share of the carrier period as that ARR falls,
 *                 which is why 50 kHz is the practical recommendation.
 *  - Random amplitude: strictly below 20000 Hz (19999.9 Hz).
 *  - Random interval: microseconds, so 0.05 ms (50 us) becomes representable.
 */
#define MODIFIY_FUNDAMENTAL_MAX_HZ        20000.0f
#define MODIFIY_CARRIER_MAX_HZ            100000.0f
#define MODIFIY_RANDOM_AMPLITUDE_MAX_HZ   19999.9f
#define MODIFIY_RANDOM_INTERVAL_MIN_US    50U        /* 0.05 ms */
#define MODIFIY_RANDOM_INTERVAL_MAX_US    65535000U  /* 65.535 s */
#define MODIFIY_RANDOM_INTERVAL_DEFAULT_US 100000U   /* 100 ms */
/* DTC frequency ceiling for parameter validation. Matches
   DTC_MAX_FREQUENCY_X10 (dtc.h): on the 44.1 kHz control tick the 18-edge
   polygon still fits up to 44100/(18*6) = 408 Hz, above which the loop
   degrades into the 6-edge hexagon (3 pulses per half cycle) exactly as the APK
   does. Validating at 200 Hz kept every high-frequency DTC band out. */
#define MODIFIY_DTC_MAX_FREQUENCY_HZ     400.0f

/**
  * @brief 可运行时读取或更新的策略参数。
  *
  * 频率和载波频率单位为 Hz；调制比和斜率指数使用无量纲小数。
  * 异步载波分段以多条完整 ModifiyParameter_t 记录分别配置：
  * freq_start_hz/freq_end_hz 表示整个 MOD_ASYN 策略的总频率范围；
  * 每条异步记录中的 carrier_seg_freq_start_hz/
  * carrier_seg_freq_end_hz 与 carrier_seg_carrier_start_hz/
  * carrier_seg_carrier_end_hz 描述该条记录负责的一个载波分段。
  * 多条 MOD_ASYN 记录使用相同的策略总频率范围，但载波分段范围
  * 必须首尾连续且互不重叠。固定载波段将载波起止值设置为相同数值。
  * 其余策略参数仍按每条记录独立配置。
  */
/**
  * @brief 方波模式的载波来源：只有同步倍频与独立频率两种。
  *
  * 两种都建立在同一个 120° 导通拓扑之上（一桥臂斩波、一桥臂常通/斩波、
  * 第三相浮空，见 ModSquarePwmMode_t）。调制比 m 是等效电压比，实际斩波
  * 占空比为 D = m * pi/4（所有脉冲宽度的和 / 一步方波的长度）。
  *   SYNC  - 同步倍频载波：每一步固定 N 个脉冲（sync_carrier_ratio = N），
  *           内部按每电周期 6N 次载波更新实现，载波频率 = 6N * 基波频率，
  *           换向点恒定落在载波边界上。N = 1 且 m = 1.273（约 4/pi）就是
  *           原来的六步方波；固件不把 N = 1 特判成六步表，而是让"每步一个
  *           脉冲 + 满占空比"自然退化。
  *   ASYNC - 独立斩波频率：斩波频率与基波解耦，复用异步载波的全部机制：
  *           carrier_auto_enabled = false 时取 carrier_seg_carrier_start_hz
  *           作为恒定斩波频率；为 true 时按 carrier_seg_carrier_start/end
  *           与 carrier_slope_exponent 随基波变化。两种都可以再叠加
  *           random_carrier_*，与 MOD_ASYN 完全一致。
  */
typedef enum
{
    /* 0 = 同步倍频载波：全零结构体 / 旧主机缺省落到这里，等于每步一个脉冲。 */
    MOD_SQUARE_CHOP_SYNC = 0,
    MOD_SQUARE_CHOP_ASYNC = 1
} ModSquareChop_t;

/**
  * @brief 方波 120° 浮空拓扑下回流桥臂的续流方式（与载波来源正交）。
  *
  * 这是"一桥臂常通/斩波"里的那个斜杠。两种取值下相电压平均值都是
  * D * Vbus（D = m*pi/4），差别只在关断期间的续流路径与损耗：
  *   MOD_SQUARE_PWM_ASYNC - 非同步续流（回流桥臂低边**常通**）：
  *       输出桥臂高边斩波，关断期间电流经输出桥臂低边的体二极管续流。
  *       对应 VESC pwm_mode = PWM_MODE_NONSYNCHRONOUSLY_SWITCHED (0)。
 *   MOD_SQUARE_PWM_SYNC  - 同步整流（回流桥臂低边**斩波**）：
 *       两个低边 MOSFET 在关断期间同时导通续流，导通损耗低于体二极管。
 *       对应 VESC pwm_mode = PWM_MODE_SYNCHRONOUSLY_SWITCHED (1)。
 *   MOD_SQUARE_PWM_THREE_PHASE - 三相同时斩波（180° 导通）：
 *       三个桥臂全部互补斩波，没有浮空相。前两档是 120° 浮空拓扑的两种
 *       续流方式；这一档换的是拓扑本身，不是续流方式。VESC 的 pwm_mode
 *       只有 0/1 两个取值，2 是本项目为保留 180° 双极性输出而做的扩展，
 *       语义上等价于 SYNC/ASYNC 方波一直以来的行为。
 *
  * 两个 compares 的位置保证平均值等于 m * Vbus：
  *   同步整流 ccr_out = (ARR + high)/2、ccr_ret = (ARR - high)/2
  *     -> [(1+m)/2 - (1-m)/2] * Vbus = m * Vbus
  *   非同步   ccr_out = high、ccr_ret = 0
  *     -> m * Vbus - 0 = m * Vbus
  * 两条式子都按"两桥臂同相开关"摆放，绕组只会看到 +Vbus 或 0 V，不会出现
  * 反向母线电压（若两桥臂互补反相，平均值会变成 (2m-1)*Vbus，m < 0.5 时
  * 直接反转矩）。
  */
typedef enum
{
    MOD_SQUARE_PWM_ASYNC = 0,
    MOD_SQUARE_PWM_SYNC = 1,
    /* 2 是本项目扩展：180° 三桥臂同时斩波，没有浮空相。 */
    MOD_SQUARE_PWM_THREE_PHASE = 2
} ModSquarePwmMode_t;

typedef struct
{
    ModMode_t                mode;
    float                    freq_start_hz;
    float                    freq_end_hz;
    float                    carrier_seg_freq_start_hz;
    float                    carrier_seg_freq_end_hz;
    float                    carrier_seg_carrier_start_hz;
    float                    carrier_seg_carrier_end_hz;
    bool                     carrier_auto_enabled;
    float                    carrier_slope_exponent;
    bool                     random_carrier_enabled;
    float                    random_carrier_amplitude_hz;
    uint32_t                 random_carrier_interval_us;
    /* HFI settings are stored per strategy segment, independent of enable. */
    bool                     high_frequency_injection_enabled;
    float                    hfi_frequency_hz;
    float                    hfi_amplitude;
    bool                     hfi_harmonic_proportional;
    bool                     hfi_amplitude_proportional;
    /* 方波载波来源，见 ModSquareChop_t。放在布尔量之间，利用原有对齐填充，
       不改变本结构体的体积。SYNC 方式的斩波脉冲数复用 sync_carrier_ratio。 */
    uint8_t                  square_chop_mode;
    /* 方波续流方式，见 ModSquarePwmMode_t。与 square_chop_mode 正交：
       两者各是一个独立开关，所以方波有 2x2 种组合。 */
    uint8_t                  square_pwm_mode;
    ModulationWaveform_t     waveform;
    ModulationRatioMode_t    ratio_mode;
    float                    modulation_ratio;
    float                    modulation_ratio_start;
    float                    modulation_ratio_end;
    float                    modulation_ratio_exponent;
    float                    modulation_ratio_compensation;
    float                    modulation_ratio_limit;
    uint16_t                 sync_carrier_ratio;
    uint16_t                 switchangle_bank;
    DTCConfig_t            dtc;
} ModifiyParameter_t;

/**
  * @brief Compact, fixed-point UART staging representation.
  *
  * This compact fixed-point representation is used only while receiving a parameter
  * transaction; crossover metadata follows the original base-mode fields. Frequencies are in 0.1-Hz units, ratios in 1e-6 units and
  * exponents in 1e-3 units. The base control byte encodes mode, waveform,
  * ratio mode, automatic carrier, and random carrier. mode_specific_value is
  * the sync ratio for SYNC rows or the selected bank for CHM rows. The
 * CASCADE is represented by a parent row plus an independent, ordered child
 * table. Child rows carry their own modulation-ratio range and mode-specific
 * parameters; the separate table capacity is bounded by the MCU SRAM budget.
  */
typedef struct
{
    int32_t  ratio_start_scaled;
    int32_t  ratio_end_scaled;
    uint32_t ratio_exp_x1000;
    int32_t  compensation_scaled;
    int32_t  ratio_limit_scaled;
    uint32_t carrier_slope_exp_x1000;
    uint32_t freq_start_x10;
    uint32_t freq_end_x10;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    uint32_t random_amplitude_x10;
    uint32_t random_interval_us;
    uint32_t hfi_frequency_x10;     /* HFI frequency Hz, or harmonic order when proportional */
    uint32_t hfi_amplitude_x1e6;    /* HFI amplitude, normalized to [0, 2] */
    uint16_t mode_specific_value;
    uint8_t control; /* mode bits 0-2, waveform bits 3-5, ratio mode bit 6 */
    uint8_t flags;   /* bit0 auto carrier, bit1 random carrier, bit2 HFI enable,
                        bit3 harmonic-proportional, bit4 amplitude-proportional */
    uint32_t dtc_loop_width_us_x1000;
    /* The 9 former reserved wire uint32 columns now carry the adaptive
       parameters, packed two uint16 values per column. The record stays 108 B
       and the geometry-version offset is unchanged. dtc_ref_words[0..4] are
       (CURVE_Y1/Y2, MPOW_Y1/Y2, CURVE_EXP/MPOW_A, MPOW_X1/X2,
       DELAY/LOWPASS); [5] is (UPDATES, geometry mode). */
    uint32_t dtc_flux_track_limit_milli_x10;
    uint32_t dtc_ref_words[6];
    uint32_t dtc_reserved[2];
    uint8_t dtc_source;
    uint8_t dtc_delay_mode;              /* DTCDelayMode_t raw value */
    uint8_t dtc_flags;                   /* DTC_CFG_* option bits */
    uint8_t dtc_geometry_version;        /* consumes former alignment byte */
    uint16_t dtc_fold_angle_mdeg;
    uint16_t dtc_flux_radius_norm_x1000;
} ModifiyPackedParameter_t;

#define DTC_PACK16(lo, hi)   ((uint32_t)(uint16_t)(lo) | ((uint32_t)(uint16_t)(hi) << 16U))
#define DTC_UNPACK16_LO(v)   ((uint16_t)(v))
#define DTC_UNPACK16_HI(v)   ((uint16_t)((v) >> 16U))

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModifiyPackedParameter_t) == 108U,
               "Packed parameter size must remain stable for SRAM/flash compatibility");
_Static_assert(offsetof(ModifiyPackedParameter_t, dtc_geometry_version) + 1U ==
               offsetof(ModifiyPackedParameter_t, dtc_fold_angle_mdeg),
               "DTC geometry version must occupy the former alignment byte");
#endif

typedef struct
{
    uint16_t parent_index;
    float ratio_min;
    float ratio_max;
    ModMode_t mode; /* child strategies must be ASYNC/SYNC/CHM/SQUARE */
    ModulationWaveform_t waveform;
    bool carrier_auto_enabled;
    float carrier_start_hz;
    float carrier_end_hz;
    float carrier_slope_exponent;
    bool random_carrier_enabled;
    float random_carrier_amplitude_hz;
    uint32_t random_carrier_interval_us;
    bool high_frequency_injection_enabled;
    float hfi_frequency_hz;
    float hfi_amplitude;
    bool hfi_harmonic_proportional;
    bool hfi_amplitude_proportional;
    uint16_t sync_carrier_ratio;
    uint16_t switchangle_bank;
} ModifiyCascadeTier_t;

typedef struct
{
    uint16_t parent_index;
    int32_t ratio_min_scaled;
    int32_t ratio_max_scaled;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    uint32_t carrier_slope_exp_x1000;
    uint32_t random_amplitude_x10;
    uint32_t random_interval_us;
    uint32_t hfi_frequency_x10;
    uint32_t hfi_amplitude_x1e6;
    uint16_t sync_ratio;
    uint16_t switchangle_bank;
    uint8_t control; /* mode bits 0-2, waveform bits 3-5 */
    uint8_t flags;   /* bit0 auto carrier, bit1 random carrier, bit2 HFI enable,
                        bit3 harmonic-proportional, bit4 amplitude-proportional */
} ModifiyPackedCascadeTier_t;

/**
  * @brief 当前生效的调制配置。
  */
typedef struct
{
    ModMode_t              mode;
    float                  modulation_ratio;
    float                  carrier_frequency;
    /* Upper clamp on the modulation index actually handed to the modulator.
       Applied at the end of the ratio chain (Modifiy_ApplyOutputScale and
       Modifiy_ApplyRatioMultiplier), so an over-modulated curve, a ramp scale
       or a cascade tier can never exceed it. Square mode is exempt because its
       modulation index is fixed at 1 by definition. */
    float                  modulation_ratio_limit;
    uint16_t               sync_n;
    /* MOD_SQUARE 有两种拓扑：
         true  - 120° 浮空（一桥臂斩波、一桥臂常通/斩波、第三相浮空），
                 即 square_pwm_mode 为 ASYNC / SYNC 两档；
         false - 180° 三桥臂同时斩波，三个桥臂全部互补驱动，没有浮空相，
                 即 square_pwm_mode == MOD_SQUARE_PWM_THREE_PHASE。
       浮空拓扑下 square_freewheel_chopped 再区分回流桥臂是"常通"还是
       "斩波"，即同步整流与非同步续流。 */
    bool                   square_floating;
    bool                   square_freewheel_chopped;
    uint16_t               switchangle_bank;
    ModulationWaveform_t waveform;
    bool high_frequency_injection_enabled;
    float hfi_frequency_hz;
    float hfi_amplitude;
    bool hfi_harmonic_proportional;
    bool hfi_amplitude_proportional;
    DTCConfig_t dtc;
} ModulationConfig_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/* Shared Q16 power helper used by V/f curves and the DTC threshold scheduler. */
uint32_t Modifiy_FixedPowQ16(uint32_t x_q16, uint32_t exponent_x1000);
void Modifiy_Init(void);
void Modifiy_Reset(void);
void Modifiy_ApplyRatioMultiplier(float multiplier);
void Modifiy_ApplyOutputScale(float scale);
uint32_t Modifiy_Select(uint32_t freq_x10);

const ModulationConfig_t *Modifiy_GetConfig(void);
const ModifiyParameter_t *Modifiy_GetParameters(uint16_t *count);
bool Modifiy_SetParameter(uint16_t index, const ModifiyParameter_t *parameter);
bool Modifiy_SetParameters(const ModifiyParameter_t *parameters,
                           uint16_t count);
/* Independently configured acceleration/deceleration strategy tables. */
bool Modifiy_SetDualParameters(const ModifiyParameter_t *acceleration,
                               uint16_t acceleration_count,
                               const ModifiyParameter_t *deceleration,
                               uint16_t deceleration_count,
                               bool same_for_both_directions);
bool Modifiy_EncodePackedParameter(const ModifiyParameter_t *source,
                                    ModifiyPackedParameter_t *packed);
bool Modifiy_SetPackedParameters(const ModifiyPackedParameter_t *parameters,
                                 uint16_t count);
bool Modifiy_SetDualPackedParameters(
    const ModifiyPackedParameter_t *acceleration, uint16_t acceleration_count,
    const ModifiyPackedParameter_t *deceleration, uint16_t deceleration_count,
    bool same_for_both_directions);
bool Modifiy_EncodePackedCascadeTier(const ModifiyCascadeTier_t *source,
                                     ModifiyPackedCascadeTier_t *packed);
bool Modifiy_SetDualPackedParametersWithCascade(
    const ModifiyPackedParameter_t *acceleration, uint16_t acceleration_count,
    const ModifiyPackedCascadeTier_t *acceleration_tiers, uint16_t acceleration_tier_count,
    const ModifiyPackedParameter_t *deceleration, uint16_t deceleration_count,
    const ModifiyPackedCascadeTier_t *deceleration_tiers, uint16_t deceleration_tier_count,
    bool same_for_both_directions);
/* Incremental upload API: validates and commits one direction using a single
   compact staging buffer. Output should be stopped during the transaction. */
bool Modifiy_StagePackedDirectionWithCascade(
    bool deceleration,
    const ModifiyPackedParameter_t *parameters, uint16_t parameter_count,
    const ModifiyPackedCascadeTier_t *tiers, uint16_t tier_count,
    bool same_for_both_directions);
bool Modifiy_FinalizeStagedConfiguration(bool same_for_both_directions);
const ModifiyCascadeTier_t *Modifiy_GetAccelerationCascadeTiers(uint16_t *count);
const ModifiyCascadeTier_t *Modifiy_GetDecelerationCascadeTiers(uint16_t *count);
const ModifiyParameter_t *Modifiy_GetAccelerationParameters(uint16_t *count);
const ModifiyParameter_t *Modifiy_GetDecelerationParameters(uint16_t *count);
bool Modifiy_AreAccelerationDecelerationSame(void);
void Modifiy_ResetFrequencyDirection(void);
/* Advances the ASYNC pseudo-random carrier interval; elapsed time is in
   microseconds so sub-millisecond intervals (down to 0.05 ms) are honoured.
   Returns true when the carrier was updated. */
bool Modifiy_UpdateRandomCarrier(uint32_t elapsed_us);
/* Selects the next ASYNC/SYNC reference waveform; apply the config with SPWM_SetFrequency(). */
bool Modifiy_SetWaveform(ModulationWaveform_t waveform);
ModulationWaveform_t Modifiy_GetWaveform(void);


/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __MODIFIY_H */
