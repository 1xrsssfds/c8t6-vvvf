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
#define SPWM_TABLE_SIZE        360U /* 每张活动、待提交、构建中的表均有 360 点，三相共用表并以相位偏移区分。 */
/* 正弦源表：200 点 = 0..180°，第 k 点 = sin(k*π/200)，0.9°/点，400 B。
   负半周 sin(θ+π) = -sin(θ) 由读取方取负，表尾后一点 sin(π)=0 不存。
   SPWM_SINE_FULL=400 为查表基准，与参考波形表 360 点相互独立。 */
#define SPWM_SINE_HALF           200U
#define SPWM_SINE_FULL           (2U * SPWM_SINE_HALF)
#define SPWM_ARR_MAX             65535U
#define SPWM_PSC_MAX             65535U
#define SPWM_ARR_MIN             10U
/* 载波上限由 modifiy.h 共享，超出请求被钳位使 ARR 可用。 */
#define SPWM_CARRIER_MAX_HZ_X1000 (MODIFIY_CARRIER_MAX_HZ_X10 * 100U)
/* USER CODE BEGIN PV */
/* 三份为更新缓冲（active/pending/build），三相共享同一张表。 */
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

/* 每个表槽的形状描述符：表项为 ARR 的线性函数（center = ARR/2，scale = ARR/2）。
   纯载波变化只需按 Q16 重标定旧表，不必重建 360 点定点参考波形，
   从而支持低至 0.05 ms 的随机载波间隔。 */
typedef struct
{
    uint32_t mr_q16;
    uint16_t arr;
    uint8_t waveform;
/* ModulationWaveform_t 以窄类型存储以节省 RAM */
    bool     valid;
} SpwmTableMeta_t;

static SpwmTableMeta_t s_table_meta[SPWM_TABLE_BUFFERS];
/* 最近生成表的槽位，用于按 ARR 重标定提示。 */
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
static volatile bool s_force_phase_step = false; /* 引擎交接期间的临时基波斜率 */
static volatile uint16_t s_active_sync_n = 1U;
/* 已提交定时器几何的倒数，仅在 ARR 与同步因子提交时重算，
   把相位插值的两次除法转为乘法（2^32 = s_active_sync_base * n + s_active_sync_rem）。 */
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
/* 自由异步载波频谱为 f_c ± k*f1，其差拍频率 delta = |f_c - round(f_c/f1)*f1|
   随 f1 呈锯齿变化，形成可调音调。 */
static SpwmTimerConfig_t s_pending_cfg;

/* 运行时调制比：表按单位幅度生成一次，ISR 中只乘一个 Q16 系数（1.0 = 65536）。
   两级变量均为 uint32_t，访问为单字原子操作，调制斜坡无需重建表。 */
static volatile uint32_t s_amplitude_q16 = 65536U;
static volatile uint32_t s_amplitude_pending_q16 = 65536U;

/* 除调制比外影响表或 TIM1 配置的参数，供 SPWM_SetFrequency() 提前退出判定。 */
static struct
{
    uint32_t freq_x10;
    uint32_t carrier_x1000;
    uint32_t hfi_x1000;
    uint32_t hfi_amplitude_base_q16;
    uint32_t table_mr_q16;   /* 已烘入生成表的调制比 */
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
/* 将 Q32 电相位换算到 [0, 399]，取高 16 位保证精度，32 位乘法。 */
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

/* 与 waveform_reference() 一致：V 相滞后 U 相 120 度，W 相超前 120 度。 */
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
/* turns = (phase_step / 2^32) × hfi */
        turns_q32 = ((uint64_t)fundamental_phase_step * hfi_x1000) / 1000ULL;
    } else {
/* turns = hfi / carrier，仅保留小数转数 */
        if (carrier_x1000 == 0U) return 0U;
        turns_q32 = (((uint64_t)(hfi_x1000 % carrier_x1000)) << 32) /
                    carrier_x1000;
    }
    return (uint32_t)turns_q32;
}

/* 从共享 Flash 表取最近的 HFI 正弦采样 */
static int16_t hfi_sine_q15(uint32_t phase_q32);

static uint16_t hfi_adjust_compare(uint16_t base_compare, uint16_t arr,
                                  uint32_t hfi_phase, bool enabled,
                                  uint32_t amplitude_counts)
{
    if (!enabled || amplitude_counts == 0U || arr == 0U) return base_compare;
/* amplitude_counts 上限为 ARR+1，乘以有符号 Q15 表值落在 int32 内；
   Q15 比例以移位实现，峰值 32767 带来的幅度误差小于一个 TIM1 计数。 */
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


/* Q15 半周期正弦表：200 点 = sin(k*π/200), k=0..199，0.9°/点，400 B。
   负半周取负得到；sin(π)=0 由读取方给出，不存。替代无 FPU 的 sinf()。 */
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

/* 从 Q32 转数直接插值半周期 Q15 正弦表；负半周取负，
   使索引始终低于 200，index+1 不会越界。 */
static int32_t sine_q15_from_phase(uint32_t phase_q32)
{
    const uint64_t scaled = (uint64_t)phase_q32 * SPWM_SINE_FULL;
    const uint32_t fraction = (uint32_t)(scaled >> 16) & 0xFFFFU;
    uint32_t index = (uint32_t)(scaled >> 32);          /* 0 .. 399 */
    const bool negative = (index >= SPWM_SINE_HALF);
    if (negative) index -= SPWM_SINE_HALF;             /* 1 .. 199 或 0 */
    const int32_t v0 = s_sine_half_q15[index];
/* 表尾后一点为 sin(pi) = 0，由读取方给出。 */
    const int32_t v1 = (index + 1U < SPWM_SINE_HALF)
                       ? s_sine_half_q15[index + 1U] : 0;
    const int32_t value =
        v0 + (int32_t)(((int64_t)(v1 - v0) * fraction) / 65536LL);
    return negative ? -value : value;
}

/* TIM1 更新中断按载波率运行，HFI 只需粗正弦，直接读共享 Flash 表。 */
static int16_t hfi_sine_q15(uint32_t phase_q32)
{
    uint32_t index = (uint32_t)(((uint64_t)phase_q32 * SPWM_SINE_FULL) >> 32);
    const bool negative = (index >= SPWM_SINE_HALF);
    if (negative) index -= SPWM_SINE_HALF;
    const int16_t value = s_sine_half_q15[index];
    return negative ? (int16_t)-value : value;
}

/* 输入 0.1 Hz，输出 1 Hz / 1000 */
static uint32_t frequency_to_x1000(uint32_t value_x10, uint32_t maximum_x1000)
{
    uint32_t scaled;
    if (value_x10 == 0U) return 0U;
    scaled = value_x10 * 100U;
    if (scaled >= maximum_x1000) return maximum_x1000;
    return scaled;
}

/* 输入 1e-6 调制比，输出 Q16 */
static uint32_t ratio_to_q16(int32_t value_scaled, uint32_t maximum_q16)
{
    uint64_t q;
    if (value_scaled <= 0L) return 0U;
    q = ((uint64_t)value_scaled * 65536ULL + 500000ULL) / 1000000ULL;
    if (q >= (uint64_t)maximum_q16) return maximum_q16;
    return (uint32_t)q;
}

static int32_t scale_q15_q16(int32_t value_q15, uint32_t scale_q16)
{
    int64_t product = (int64_t)value_q15 * (int64_t)scale_q16;
    product += (product >= 0) ? 32768LL : -32768LL;
    return (int32_t)(product / 65536LL);
}

/* HFI 在 TIM1 计数中的幅度，供仅调制比变化时刷新比例注入幅度。 */
static uint32_t hfi_amplitude_counts_for(const ModulationConfig_t *cfg,
                                         uint16_t arr, uint32_t amp_q16)
{
    uint32_t amplitude_q16 = ratio_to_q16((int32_t)cfg->hfi_amplitude_x1e6, 2U * 65536U);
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

/* 在载波边界及启动路径采用已发布的调制比，保证缩放值与该边界属于同一表。
   主线程调用方均持有中断掩码。 */
static inline void spwm_adopt_amplitude(void)
{
    s_amplitude_q16 = s_amplitude_pending_q16;
}

/* 将单位幅度表的比较值按实时调制比缩放，ISR、交接与状态预测共用此路径。
   table_idx 同时决定表与其描述符，不从全局“最新表”读取。 */
static void spwm_scale_three_compares(uint16_t *compare_u, uint16_t *compare_v,
                                      uint16_t *compare_w, uint8_t table_idx,
                                      uint32_t amp_q16, uint32_t phase_q32)
{
    if (compare_u == NULL || compare_v == NULL || compare_w == NULL) return;
    if (table_idx >= SPWM_TABLE_BUFFERS) return;
    const SpwmTableMeta_t *meta = &s_table_meta[table_idx];
/* 非单位幅度表已自带调制比（过调制 DPWM 回退），不参与二次缩放。 */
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

/* 32768*(1-m) 的 Q15 值，过调制时可为负。 */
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

/* 与 Q15 正弦表同相的三次谐波三角波：p=0、0.5 处为 0，p=0.25 处 +1，p=0.75 处 -1。
   四分之一转偏移使极值落在 30/90/150 度并满足奇对称。 */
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
/* 注入参考归一化到单位峰值：
   sin(x) + sin(3x)/6 峰值为 sqrt(3)/2，系数 2/sqrt(3) = 1.154701；
   sin(x) + tri(3x)/6 峰值为 0.884435，系数 1.130665。 */
        const uint32_t gain_q16 = (waveform == MOD_WAVEFORM_THI_SINE) ?
                                  75674U : 74099U; /* 2/√3 / 1.130665 */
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
/* 四种相移 DPWM 按 0/90/180/270 度旋转选择三次谐波门控相，
   DPWM0..3 对应 +0/+90/+180/+270 度偏移。 */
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

/* 以两倍比较值单位运算，使奇数 ARR 的 (ARR+1)/2 中点保留半计数；
   配置边界之后全部为整数，除以 2^17 为精确移位。
   delta2 只依赖 (i < 半表)，整表仅取两个电平，各计算一次后填充。 */
    const int64_t center2 = (int64_t)arr + 1LL;
    const int64_t high_delta2 = 2LL * high_full - center2;
    const int64_t low_delta2 = -center2;
    int64_t value_high = (center2 * 65536LL +
                          high_delta2 * (int64_t)mr_q16 + 65536LL) >> 17;
    int64_t value_low  = (center2 * 65536LL +
                          low_delta2  * (int64_t)mr_q16 + 65536LL) >> 17;
    if (value_high < 0) value_high = 0;
    if (value_high > arr) value_high = arr;
    if (value_low < 0) value_low = 0;
    if (value_low > arr) value_low = arr;
    const uint16_t level_high = (uint16_t)value_high;
    const uint16_t level_low  = (uint16_t)value_low;
    for (uint16_t i = 0U; i < SPWM_TABLE_SIZE; i++) {
        tb[i] = (i < (SPWM_TABLE_SIZE / 2U)) ? level_high : level_low;
    }
}

static bool calculate_timer_x1000(uint32_t carrier_x1000, uint16_t *psc_out,
                                  uint16_t *arr_out, uint32_t *real_x1000)
{
    const uint32_t maximum_x1000 = SPWM_CARRIER_MAX_HZ_X1000;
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
/* 方波模式同样按每电周期固定载波更新数推进，相位序列与该计数锁定。 */
    return ((mode == MOD_SYNC) || (mode == MOD_SQUARE)) && (sync_n >= 2U);
}

/* 一组已提交的 (ARR, sync_n) 的派生倒数，全部用 32 位运算得到。 */
static void spwm_commit_geometry(uint16_t arr, uint16_t sync_n)
{
    const uint32_t full = 2U * (uint32_t)arr;
/* floor(2^32/full)，由 2^32-1 = q*full + r 得到；
   向下取整保证满量程相位步进的缩放乘积不回绕。 */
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
/* (2^32-1) = q*n + r 推出 2^32 = q*n + (r+1)，r+1 == n 时商进位。 */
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

/* delta = step * elapsed / (2*ARR)，用两次 32×32 乘法替代 64/32 库除法。
   elapsed 由调用方钳位到 2*ARR，inv = floor(2^32/(2*ARR))，
   所有中间量均不溢出 32 位（prod = step*elapsed 小于 2^49）。 */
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
/* 零基波是真实的 PWM 保持态：载波继续更新，电相位累加器不推进。 */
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

/* 仅同步关系本身变化时开启新同步组，普通连续变频不重置组位置。 */
    if (!old_sync_enabled || !s_pending_cfg.sync_enabled ||
        (old_sync_n != s_pending_cfg.sync_n)) {
        s_sync_index = 0U;
    }

    s_active_sync_enabled = s_pending_cfg.sync_enabled;
    s_active_sync_n = s_pending_cfg.sync_enabled ? s_pending_cfg.sync_n : 1U;
    s_active_square_floating = s_pending_cfg.square_floating;
    s_active_square_freewheel_chopped = s_pending_cfg.square_freewheel_chopped;
    if (old_square_floating && !s_active_square_floating) {
/* 离开 120 度浮空拓扑时恢复全部六路输出，供 180 度表驱动。 */
        TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                       TIM_CCER_CC2E | TIM_CCER_CC2NE |
                       TIM_CCER_CC3E | TIM_CCER_CC3NE);
    }
/* 新 ARR / 同步因子与表槽在同一 UEV 提交，倒数同步更新。 */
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
/* 无载波运行时无中间边界，可直接采用已发布调制比。 */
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
/* 无载波时将 ADC 触发停在峰值，CCR4 = ARR 保证与下一个 ARR 总能匹配；
   每个运行周期由 ADC_SamplerPickTrigger() 改写为公共低边导通窗口起点。 */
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
/* 只发布索引，载波 ISR 在下一 UEV 与所属表一同采用，不撕裂载波。 */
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
/* CH4 为内部触发：PA3 为 USART2_RX，CC4E 仅把 OC4REF  routed 到 ADC 触发，
   不驱动外部引脚；STM32F1 的 TIM1_CC4 ADC 触发即 CH4 输出事件，CC4E 必须置位。 */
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

    const uint32_t carrier_max_x1000 = SPWM_CARRIER_MAX_HZ_X1000;
    uint32_t carrier_x1000 = frequency_to_x1000(cfg->carrier_frequency_x10,
                                                carrier_max_x1000);
/* SPWM/SVPWM/DPWM 无调制比上限，允许过调制；线协议定点格式为数值上限，
   生成表时才把 CCR 饱和到 TIM1 物理范围。 */
    uint32_t mr_q16 = ratio_to_q16(cfg->modulation_ratio_scaled, UINT32_MAX);

    /*
     * 方波以三相六步为基础：调制比 m 是等效电压比，斩波占空比
     * D = m/1.273（约等于 m*pi/4，即所有脉冲宽度和 / 一步方波长度）。
     * m = 1.273（≈4/pi）时 D = 1，
     * 即满占空比（N = 1 的同步斩波即六步方波）；m = 0 时 D = 0。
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
            cfg->modulation_ratio_scaled, MODIFIY_SQUARE_FULL_RATIO_Q16);
        square_duty_q16 = (uint32_t)((((uint64_t)square_ratio_q16 *
            (uint64_t)MODIFIY_SQUARE_DUTY_SCALE_Q16) + 32768ULL) >> 16U);
        /* 满量程点强制落到 65536，避免 Q16 取整让 1.273 差 1 LSB。 */
        if ((square_ratio_q16 >= MODIFIY_SQUARE_FULL_RATIO_Q16) ||
            (square_duty_q16 > 65536U)) square_duty_q16 = 65536U;
    }

/* 先发布实时调制比再做提前退出判定：调制斜坡只改该变量，
   在下一载波边界采用，保证索引与表同边界生效。方波发布派生占空比 Q16。 */
    s_amplitude_pending_q16 = square_mode ? square_duty_q16 : mr_q16;

    const bool dpwm_waveform =
        (cfg->waveform >= MOD_WAVEFORM_DPWM0 &&
         cfg->waveform <= MOD_WAVEFORM_DPWM_MAX) ||
        (cfg->waveform == MOD_WAVEFORM_DPWM3);
    const bool unit_table = !(dpwm_waveform && mr_q16 > 65536U);
    /* 方波表的形状由 D 决定，所以 D 必须参与请求签名：占空比一变就重建整表。 */
    const uint32_t table_mr = square_mode ? square_duty_q16 :
                              (unit_table ? 65536U : mr_q16);

    if (carrier_x1000 < 100U) {
/* 同步与方波策略的载波由基波导出，0 Hz 保持态下其载波请求为零；
   冻结基波相位时仍维持独立的 PWM 载波。 */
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
/* 方波每电周期使用固定定时器更新数，与 sync_mode_enabled() 的精确余数步进序列一致。 */
        async_step = (uint32_t)(0x100000000ULL / (uint64_t)cfg->sync_n);
    } else {
        async_step = phase_step_for_timer(freq_x10, arr, psc);
    }
    if ((freq_x10 != 0U) && (async_step == 0U)) async_step = 1U;

    bool sync_enabled = (freq_x10 != 0U) && sync_mode_enabled(cfg->mode, cfg->sync_n);

    const uint32_t hfi_x1000 = frequency_to_x1000(cfg->hfi_frequency_x10,
                                                  carrier_max_x1000);
    const uint32_t hfi_base_q16 = ratio_to_q16((int32_t)cfg->hfi_amplitude_x1e6,
                                               2U * 65536U);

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
/* 仅调制比变化：表、PSC/ARR 与待提交状态不变，刷新比例 HFI 幅度后返回。 */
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
/* 单位幅度表由 ISR 施加调制比；过调制 DPWM 是表内保留 m 的唯一情形。 */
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
       三桥臂同时斩波（square_pwm_mode 为 THREE_PHASE）。拓扑由配置字段决定。 */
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

/* 先发布描述符再发布槽位索引，二者在同一临界区内写入，
   保证载波 ISR 不会观察到半写状态。 */
    s_table_meta[build_idx].arr = arr;
    s_table_meta[build_idx].mr_q16 = table_mr;
    s_table_meta[build_idx].waveform = (uint8_t)cfg->waveform;
    s_table_meta[build_idx].valid = (cfg->mode != MOD_SQUARE);
    s_last_built_table_idx = build_idx;

/* 若 UPDATE 在表生成期间已提交上一份 pending，build_idx 仍为空闲表。 */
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
/* PSC/ARR 为 TIM1 预装载配置，在下一 UEV 生效；phase_step 同一 UEV 提交。 */
        TIM1->PSC = psc;
        TIM1->ARR = arr;
/* CCR4 同样预装载，先置为新 ARR 作为安全占位，防止新 ARR 低于旧 CCR4 导致比较停止；
   首个运行周期使用 ADC_SamplerPickTrigger() 返回的窗口起点。 */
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

/* 仅在等待相位匹配的引擎切换时使用：SYNC 模式正常 ISR 采用精确 1/N 步进，
   此处强制相位累加器跟随 freq_x10 / real_carrier。 */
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
/* 运行中的 SPWM 不能在主循环立即提交（PSC/ARR 须等 UEV）；
   停止状态可立即采用 pending 配置。 */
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
/* 新载波序列由此开始，已发布调制比属于其第一个周期。 */
    spwm_adopt_amplitude();

/* 每个独立载波序列从中心对齐原点与参考相位零启动，
   sync_index 始终描述同步组中的首个完整载波。 */
    TIM1->CR1 = (TIM1->CR1 & ~(TIM_CR1_CEN | TIM_CR1_CMS | TIM_CR1_DIR)) |
                TIM_CR1_CMS_0 | TIM_CR1_CMS_1 | TIM_CR1_ARPE;
    TIM1->RCR = 1U;
    TIM1->CNT = 0U;
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    TIM1->CNT = 0U;
    if (s_active_sync_enabled && (s_active_sync_n >= 2U)) {
/* 首个载波保持配置的参考偏移（pi/2）。 */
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
/* 将注入序列置于本周期公共低边导通窗口 [max(CCR)+死区, ARR] 内；
   CCR4 与 CCR1..3 一同预装载，在同一更新事件生效。 */
    TIM1->CCR4 = ADC_SamplerPickTrigger(s_active_arr, ccr_u, ccr_v, ccr_w);

    TIM1->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                    TIM_DIER_CC3IE | TIM_DIER_CC4IE);
    TIM1->DIER |= TIM_DIER_UIE;

    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);

    output_enable();
/* output_enable() 使能全部六路以适配 180 度表；
   120 度浮空拓扑须先释放浮空相，避免首个载波驱动三桥臂。 */
    if (s_active_square_floating) TIM1->CCER = floating_ccer;
    TIM1->CR1 |= TIM_CR1_CEN;
    htim1.State = HAL_TIM_STATE_BUSY;
    s_running = true;

/* 采样器监听本定时器 CH4 比较事件，首周期 CCR4 由起始占空比写入，
   注入序列与波形相位锁定，无需重配或握手。 */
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
/* 表与描述符成对留在槽位中：停机只停输出，不使波形失效，
   后续 SPWM_Start() 从同一槽位重新推导 CCR。 */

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
/* 定时器已停，在最后一次采样后锚定相位快照。 */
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

/* 120° 浮空拓扑中浮空相两路门极均关断，三相不能再用三位二值电平表示。
   由 PA8..10（上管门极 TIM1_CH1..3）与 PB13..15（下管门极 TIM1_CH1N..3N）
   的实际电平还原到六步扇区，并按 B[sector]={1,3,2,6,4,5} 写入低三位：
   该映射与同扇区二值有源矢量同方向，旧版只解三位状态的接收端仍能得到
   正六边形；bit3 置位标识该编码，新接收端据此按 120° 浮空模型精确积分。 */
static uint8_t square_floating_event_state(uint8_t high_mask, uint8_t low_mask)
{
    uint8_t code = 0x07U;
    if (high_mask == 0x01U) {
        if (low_mask == 0x02U) code = 0x01U;      /* 扇区 0：U+ V- W浮空 */
        else if (low_mask == 0x04U) code = 0x03U; /* 扇区 1：U+ W- V浮空 */
    } else if (high_mask == 0x02U) {
        if (low_mask == 0x04U) code = 0x02U;      /* 扇区 2：V+ W- U浮空 */
        else if (low_mask == 0x01U) code = 0x06U; /* 扇区 3：V+ U- W浮空 */
    } else if (high_mask == 0x04U) {
        if (low_mask == 0x01U) code = 0x04U;      /* 扇区 4：W+ U- V浮空 */
        else if (low_mask == 0x02U) code = 0x05U; /* 扇区 5：W+ V- U浮空 */
    }
    return (uint8_t)(0x08U | code);
}

uint8_t SPWM_CaptureEventState(void)
{
    const uint8_t high_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
    if (!s_active_square_floating) {
        return high_mask;
    }
    const uint8_t low_mask = (uint8_t)((GPIOB->IDR >> 13U) & 0x07U);
    return square_floating_event_state(high_mask, low_mask);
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
/* arr/m/waveform 取自比较值所在槽位的描述符，预测状态不跨挂起边界混用形状。 */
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

/* 本调用启动载波序列，在推导第一组占空比前先采用已发布调制比。 */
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
/* 保持 ADC 触发通路有效 */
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

/* 解析求得产生目标静态输出且下一比较沿晚于 tau_counts 的 TIM1 计数，
   由中心对齐比较几何直接推出，不做候选搜索。 */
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
/* 有效态：CNT < CCR，下一边沿在上行计数。 */
            if ((ccr[p] == 0U) || (tau_counts >= (uint32_t)ccr[p])) continue;
            candidate = (uint32_t)ccr[p] - tau_counts;
        } else {
/* 无效态：CNT >= CCR，下一边沿在回绕后的下行计数。 */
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
/* 目标载波无法产生长于一个完整载波周期的驻留；
   不钳位成更短边沿，保持源引擎运行至剩余时间落入目标范围。 */
    if (tau_counts == 0U || tau_counts > (2ULL * (uint64_t)arr)) {
        __set_PRIMASK(pm);
        return false;
    }

    phase_q32 += TimingClock_PhaseAdvanceQ32(elapsed, freq_x10);
/* 新载波序列在推导第一组占空比前采用已发布调制比，与 SPWM_Start() 一致。 */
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
/* 此刻无解析解，保持旧引擎运行，控制环下次重试。 */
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

/* 三元组在同一临界区内读取：ADC 中断低于载波可被抢占，
   分开读取角度与调制比会让 UEV 落入其间，错配相邻载波。 */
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
/* TIM1 UPDATE 入口在 SPWM_TIM1_UpdateISR 推进累加器之前，
   累加器加表偏移即刚生效的 CCR 预装载值所编码的相位；
   不用插值实时相位接口，它预测跨 UPDATE 而超前一步。 */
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

/* 方波 120 度导通，第三相浮空。
 * 每 60 度扇区一行，相位状态 +1 为输出桥臂（高边比较），-1 为回流桥臂（低边比较），
 * 0 为两路输出关断（相浮空）。
 * freewheel_chopped 选择回流桥臂的续流路径：
 *   false 非同步续流：CCR(+1) = high，CCR(-1) = 0（回流桥臂低边全程导通），
 *         平均值 D*Vbus，关断期间电流经输出桥臂低边体二极管续流；
 *   true 同步整流：CCR(+1) = (ARR + high)/2，CCR(-1) = (ARR - high)/2，
 *         平均值 D*Vbus，关断期间电流经两只低边 MOSFET 续流。
 * 两种布局的两导通桥臂同相斩波，绕组只在有效窗口承受 +Vbus、续流窗口承受 0 V。
 * m = 1.273（D = 1）时两种均退化为 CCR = (ARR, 0)，即经典单管 PWM 六步形态。 */
static void spwm_floating_compares(uint32_t phase_q32, uint16_t arr,
                                   uint32_t duty_q16, bool freewheel_chopped,
                                   uint16_t *ccr_u, uint16_t *ccr_v,
                                   uint16_t *ccr_w, uint32_t *ccer_out)
{
    static const int8_t states[6][3] = {
        { 1, -1,  0},   /* U+ V- W 浮空 */
        { 1,  0, -1},   /* U+ W- V 浮空 */
        { 0,  1, -1},   /* V+ W- U 浮空 */
        {-1,  1,  0},   /* V+ U- W 浮空 */
        {-1,  0,  1},   /* W+ U- V 浮空 */
        { 0, -1,  1}    /* W+ V- U 浮空 */
    };
    uint16_t *out[3] = {ccr_u, ccr_v, ccr_w};
    const uint32_t sector = (uint32_t)(((uint64_t)phase_q32 * 6ULL) >> 32U);
    const uint32_t high = (uint32_t)(((uint64_t)arr * (uint64_t)duty_q16) >> 16U);
    /* (ARR + high) 与 (ARR - high) 奇偶性相同，两半移位后相减恰为 high，
       舍入不损失幅值。 */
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
            ccer |= mask;   /* 互补驱动，死区由 BDTR 产生 */
        } else if (state < 0) {
            *out[p] = ccr_sink;
            ccer |= mask;
        } else {
            *out[p] = 0U;   /* 两路输出关断，相浮空 */
            ccer &= ~mask;
        }
    }
    *ccer_out = ccer;
}

/* 仅写 CCR 的形式，用于启动与交接路径：载波使能前写比较值，只需置位值。 */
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
        /* 交接从 start_cnt 开始中心对齐向上计数，首次完整载波更新在剩余上行计数
         * 加一次完整下行计数之后，间隔为 2*ARR-start_cnt。 */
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
    /* 采样时刻随占空比变化。注入序列须在三相下管均已导通时启动，
       并在任一相下管关断前结束，因此 CCR4 由刚写入的三相比较值推导；
       两者均预装载，在同一更新事件生效。 */
    TIM1->CCR4 = ADC_SamplerPickTrigger(s_active_arr, ccr_u, ccr_v, ccr_w);
    if (s_active_hfi_enabled) s_hfi_phase_accumulator += s_active_hfi_phase_step;
}
