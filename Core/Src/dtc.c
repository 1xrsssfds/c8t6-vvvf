#ifdef DSC_HOST_CORE_ONLY
#include <stdint.h>
#include <stddef.h>
#include "dtc.h"
#else
#include "main.h"
#include "dtc.h"
#include "timing_clock.h"
#include "adc_measurement.h"
#include <limits.h>
#include <stddef.h>
#endif

/* ============================================================================
 * DTC 引擎：DSC 波形生成核心（18/6 态磁链状态机 + 滞环零矢量调制）与
 * 公开接口适配层。核心按 20 kHz（TIM3 中断）逐拍推进，输出逻辑开关矢量
 * a<<2|b<<1|c，映射到 TIM1 上桥强制电平（bit0=U, bit1=V, bit2=W）。
 *
 * 相位约定：phase_q32 与 SPWM 的 U 相参考相位同义，正向递增、反向递减；
 * 核心内部按 thetaR = reverse ? phase : phase - 180° 计算磁链与转矩轴，
 * 输出矢量 a/b/c 直接对应 U/V/W 上桥状态。
 * ========================================================================== */

/* ======================== DSC 波形生成核心 ======================== */

/* 定点常量 */
#define DSC_Q30_ONE          1073741824LL   /* 1.0, Q30 */
#define DSC_PI_Q30           3373259426LL   /* pi, Q30 */
#define DSC_PI_BY_2_Q30      1686629713LL   /* pi/2, Q30 */

#define DSC_K_Q28            222801428L     /* 0.83 */
#define DSC_HALF_Q28         134217728L     /* 0.5 */
#define DSC_SQRT3_Q28        464943848L     /* sqrt(3) */
#define DSC_SQRT3_BY_2_Q28   232471924L     /* sqrt(3)/2 */
#define DSC_ONE_PLUS_K_Q28   491236884L     /* 1 + 0.83 */
#define DSC_SQRT3_1MK_Q28    79040454L      /* sqrt(3) * (1 - 0.83) */
#define DSC_TWO_MINUS_K_Q28  314069484L     /* 2 - 0.83 */
#define DSC_SQRT3K_Q28       385903394L     /* sqrt(3) * 0.83 */

#define DSC_PSI18_Q16        66826U         /* 1 / BOUNDARY_PER_FUND_18 */
#define DSC_PSI6_Q16         69007U         /* 1 / BOUNDARY_PER_FUND_6 */

#define DSC_D_MIN_Q16        2621U          /* 0.04 */
#define DSC_FULL_MOD_Q16     65274U         /* 0.996 */
#define DSC_D0_MAX_Q28       263066747L     /* 0.98 */
#define DSC_D0_THRESH_Q28    21474836L      /* 0.08 */
#define DSC_D0_ALPHA_Q28     535799L        /* 1/501 = ctrlDt/(0.025+ctrlDt) */
#define DSC_FX10_COEF        914116801ULL   /* 6*sqrt(3)*65536*2^28/(20000*10) */
#define DSC_BOUNDARY_MIN_Q28 26844L         /* 1e-4 */

/* HTML TN28 配方内置的宽滞环频率闭环守旧上下限，非上位机可调项。 */
#define DSC_RECIPE_BAND_MIN_HZ 400U
#define DSC_RECIPE_BAND_MAX_HZ 800U

/* 三角函数多项式系数（Q30，[-pi/4, pi/4] 泰勒展开） */
#define DSC_S3_Q30           (-178956971LL)
#define DSC_S5_Q30           (8947849LL)
#define DSC_S7_Q30           (-213044LL)
#define DSC_S9_Q30           (2959LL)
#define DSC_C2_Q30           (-536870912LL)
#define DSC_C4_Q30           (44739243LL)
#define DSC_C6_Q30           (-1491308LL)
#define DSC_C8_Q30           (26631LL)
#define DSC_C10_Q30          (-296LL)

/* Q16 比例系数 */
#define DSC_Q16_ONE          65536
#define DSC_JIT_FAST_A       52429      /* 0.80 */
#define DSC_JIT_FAST_B       13107      /* 0.20 */
#define DSC_JIT_SLOW_A       65077      /* 0.993 */
#define DSC_JIT_SLOW_B       459        /* 0.007 */
#define DSC_GAUSS_GAIN       95027      /* 1.45 */
#define DSC_JIT_FAST_W       9175       /* 0.14 */
#define DSC_JIT_SLOW_W       8520       /* 0.13 */
#define DSC_KH_MAX           196608     /* 3.0 */
#define DSC_KH_MIN           22938      /* 0.35 */
#define DSC_KH_WIDE_UP       69468      /* 1.06 */
#define DSC_KH_WIDE_DN       61604      /* 0.94 */
#define DSC_KH_TIGHT_UP      70124      /* 1.07 */
#define DSC_KH_TIGHT_DN      60948      /* 0.93 */
#define DSC_BAND_WIDE_UP     78643      /* 1.20 */
#define DSC_BAND_WIDE_DN     52429      /* 0.80 */
#define DSC_BAND_TIGHT_UP    70779      /* 1.08 */
#define DSC_BAND_TIGHT_DN    60293      /* 0.92 */

/* 逻辑矢量编码 a<<2|b<<1|c 下的 alpha/beta 投影，Q28。 */
static const int32_t s_vec_ua_q28[8] = {
    0, -89478485L, -89478485L, -178956971L,
    178956971L, 89478485L, 89478485L, 0
};
static const int32_t s_vec_ub_q28[8] = {
    0, -154981283L, 154981283L, 0,
    0, -154981283L, 154981283L, 0
};

/* 入口分区单位向量表。 */
static const int32_t s_entry_cs_q28[6] = {
    DSC_Q28_ONE, DSC_HALF_Q28, -DSC_HALF_Q28,
    -DSC_Q28_ONE, -DSC_HALF_Q28, DSC_HALF_Q28
};
static const int32_t s_entry_sn_q28[6] = {
    0, DSC_SQRT3_BY_2_Q28, DSC_SQRT3_BY_2_Q28,
    0, -DSC_SQRT3_BY_2_Q28, -DSC_SQRT3_BY_2_Q28
};

#define DSC_RNG_SEED         0x13579BDFU

/* 带四舍五入的 64 位除以 32 位有符号除法（den > 0）。 */
static int32_t dsc_div_round64(int64_t num, int32_t den)
{
    if (num >= 0) {
        return (int32_t)((num + (den >> 1)) / den);
    }
    return (int32_t)(-((-num + (den >> 1)) / den));
}

/* 单拍相位求 sin/cos，phase_q32 一圈为 2^32，输出 Q30。 */
static void dsc_sincos_q30(uint32_t phase_q32, int32_t *sin_q30, int32_t *cos_q30)
{
    uint32_t quad = phase_q32 >> 30;
    uint32_t frac = phase_q32 & 0x3FFFFFFFU;
    uint8_t swap = 0;

    if (frac > 0x20000000U) {
        frac = 0x40000000U - frac;
        swap = 1;
    }

    int64_t x = ((int64_t)frac * DSC_PI_BY_2_Q30) >> 30;  /* Q30 rad */
    int64_t x2 = (x * x) >> 30;

    int64_t ps = DSC_S9_Q30;
    ps = DSC_S7_Q30 + ((ps * x2) >> 30);
    ps = DSC_S5_Q30 + ((ps * x2) >> 30);
    ps = DSC_S3_Q30 + ((ps * x2) >> 30);
    ps = DSC_Q30_ONE + ((ps * x2) >> 30);
    int64_t sa = (x * ps) >> 30;

    int64_t pc = DSC_C10_Q30;
    pc = DSC_C8_Q30 + ((pc * x2) >> 30);
    pc = DSC_C6_Q30 + ((pc * x2) >> 30);
    pc = DSC_C4_Q30 + ((pc * x2) >> 30);
    pc = DSC_C2_Q30 + ((pc * x2) >> 30);
    pc = DSC_Q30_ONE + ((pc * x2) >> 30);

    if (swap) {
        int64_t tmp = sa;
        sa = pc;
        pc = tmp;
    }

    int32_t s, c;
    switch (quad) {
    case 0:  s = (int32_t)sa;  c = (int32_t)pc;  break;
    case 1:  s = (int32_t)pc;  c = (int32_t)-sa; break;
    case 2:  s = (int32_t)-sa; c = (int32_t)-pc; break;
    default: s = (int32_t)-pc; c = (int32_t)sa;  break;
    }
    *sin_q30 = s;
    *cos_q30 = c;
}

int32_t dsc_core_sin_q15(uint32_t phase_q32)
{
    int32_t s, c;
    dsc_sincos_q30(phase_q32, &s, &c);
    int32_t v = (s + (1 << 14)) >> 15;
    if (v > 32767) v = 32767;
    if (v < -32767) v = -32767;
    return v;
}

int32_t dsc_core_cos_q15(uint32_t phase_q32)
{
    int32_t s, c;
    dsc_sincos_q30(phase_q32, &s, &c);
    int32_t v = (c + (1 << 14)) >> 15;
    if (v > 32767) v = 32767;
    if (v < -32767) v = -32767;
    return v;
}

/* xorshift32，返回 [0, 2^32) 均匀整数。 */
static uint32_t dsc_rng_next(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* 4 次均匀分布求和近似的零均值噪声，Q16。 */
static int32_t dsc_rng_gauss_q16(uint32_t *state)
{
    uint32_t sum = 0;
    sum += dsc_rng_next(state) >> 16;
    sum += dsc_rng_next(state) >> 16;
    sum += dsc_rng_next(state) >> 16;
    sum += dsc_rng_next(state) >> 16;
    int32_t d = (int32_t)sum - 131072;   /* (sum/65536 - 2) 的 Q16 */
    return (int32_t)(((int64_t)d * DSC_GAUSS_GAIN) >> 16);
}

/* ---------------- 磁链状态机 ---------------- */

static uint8_t dsc18_active_vec(uint8_t sec)
{
    switch (sec) {
    case 1: case 8:  case 17: return 2;
    case 7: case 2:  case 10: return 3;
    case 9: case 3:  case 12: return 1;
    case 11: case 4: case 14: return 5;
    case 13: case 5: case 16: return 4;
    case 15: case 6: case 18: return 6;
    default: return 2;
    }
}

static uint8_t dsc18_next_sector(uint8_t sec, uint8_t rev,
                                 int32_t fa, int32_t fb, int32_t fc)
{
    const int32_t h = DSC_Q28_ONE;
    const int32_t k = DSC_K_Q28;
    if (!rev) {
        switch (sec) {
        case 1:  return (fa >  k) ? 7  : 1;
        case 7:  return (fb > -k) ? 8  : 7;
        case 8:  return (fa >  h) ? 2  : 8;
        case 2:  return (fc < -k) ? 9  : 2;
        case 9:  return (fa <  k) ? 10 : 9;
        case 10: return (fc < -h) ? 3  : 10;
        case 3:  return (fb >  k) ? 11 : 3;
        case 11: return (fc > -k) ? 12 : 11;
        case 12: return (fb >  h) ? 4  : 12;
        case 4:  return (fa < -k) ? 13 : 4;
        case 13: return (fb <  k) ? 14 : 13;
        case 14: return (fa < -h) ? 5  : 14;
        case 5:  return (fc >  k) ? 15 : 5;
        case 15: return (fa > -k) ? 16 : 15;
        case 16: return (fc >  h) ? 6  : 16;
        case 6:  return (fb < -k) ? 17 : 6;
        case 17: return (fc <  k) ? 18 : 17;
        case 18: return (fb < -h) ? 1  : 18;
        default: return 1;
        }
    }
    switch (sec) {
    case 1:  return (fc < -k) ? 18 : 1;
    case 18: return (fb <  k) ? 17 : 18;
    case 17: return (fc < -h) ? 6  : 17;
    case 6:  return (fa >  k) ? 16 : 6;
    case 16: return (fc > -k) ? 15 : 16;
    case 15: return (fa >  h) ? 5  : 15;
    case 5:  return (fb < -k) ? 14 : 5;
    case 14: return (fa <  k) ? 13 : 14;
    case 13: return (fb < -h) ? 4  : 13;
    case 4:  return (fc >  k) ? 12 : 4;
    case 12: return (fb > -k) ? 11 : 12;
    case 11: return (fc >  h) ? 3  : 11;
    case 3:  return (fa < -k) ? 10 : 3;
    case 10: return (fc <  k) ? 9  : 10;
    case 9:  return (fa < -h) ? 2  : 9;
    case 2:  return (fb >  k) ? 8  : 2;
    case 8:  return (fa > -k) ? 7  : 8;
    case 7:  return (fb >  h) ? 1  : 7;
    default: return 1;
    }
}

static uint8_t dsc6_active_vec(uint8_t sec)
{
    switch (sec) {
    case 1: return 2;
    case 2: return 3;
    case 3: return 1;
    case 4: return 5;
    case 5: return 4;
    case 6: return 6;
    default: return 2;
    }
}

static uint8_t dsc6_next_sector(uint8_t sec, uint8_t rev,
                                int32_t fa, int32_t fb, int32_t fc)
{
    const int32_t h = DSC_Q28_ONE;
    if (!rev) {
        switch (sec) {
        case 1: return (fa >  h) ? 2 : 1;
        case 2: return (fc < -h) ? 3 : 2;
        case 3: return (fb >  h) ? 4 : 3;
        case 4: return (fa < -h) ? 5 : 4;
        case 5: return (fc >  h) ? 6 : 5;
        case 6: return (fb < -h) ? 1 : 6;
        default: return 1;
        }
    }
    switch (sec) {
    case 1: return (fc < -h) ? 6 : 1;
    case 6: return (fa >  h) ? 5 : 6;
    case 5: return (fb < -h) ? 4 : 5;
    case 4: return (fc >  h) ? 3 : 4;
    case 3: return (fa < -h) ? 2 : 3;
    case 2: return (fb >  h) ? 1 : 2;
    default: return 1;
    }
}

static uint8_t min_zero_vector(uint8_t vec)
{
    uint8_t hi = (uint8_t)(((vec >> 2) & 1U) + ((vec >> 1) & 1U) + (vec & 1U));
    return (hi >= 2) ? 7U : 0U;
}

/* 边沿率与阈值比较：edges / (6*time) > thr6 / 65536。 */
static uint8_t dsc_edge_rate_gt(uint32_t edges, uint32_t time_q32, uint32_t thr6_q16)
{
    uint64_t lhs = (uint64_t)edges << 40;
    uint64_t rhs = ((uint64_t)thr6_q16 * time_q32) >> 8;
    return (lhs > rhs) ? 1U : 0U;
}

static uint8_t dsc_edge_rate_lt(uint32_t edges, uint32_t time_q32, uint32_t thr6_q16)
{
    uint64_t lhs = (uint64_t)edges << 40;
    uint64_t rhs = ((uint64_t)thr6_q16 * time_q32) >> 8;
    return (lhs < rhs) ? 1U : 0U;
}

/* ---------------- 核心接口 ---------------- */

void dsc_core_prepare(DscCoreCfg *cfg, const DscCoreParams *p)
{
    const uint32_t mmax_q16 = p->is6 ? DSC_MMAX6_Q16 : DSC_MMAX18_Q16;
    const uint32_t psi_q16 = p->is6 ? DSC_PSI6_Q16 : DSC_PSI18_Q16;
    const uint32_t base_sw_order = p->is6 ? 1U : 3U;
    uint32_t f10 = p->freq_x10;

    cfg->dt_q32 = DSC_CORE_DT_Q32;
    cfg->ctrl_dt_q32 = DSC_CORE_CTRL_DT_Q32;
    cfg->min_dwell_q32 = DSC_CORE_MIN_DWELL_Q32;
    cfg->jit_period_q32 = DSC_CORE_JIT_PERIOD_Q32;
    cfg->edge_window_q32 = DSC_CORE_EDGE_WIN_Q32;
    cfg->freq_x10 = f10;
    cfg->jitter_q16 = p->jitter_q16;
    cfg->model = p->model;
    cfg->is6 = p->is6;
    cfg->reverse = p->reverse;

    /* D = clamp(m / Mmax, 0.04, 1.0)，Q16 */
    uint32_t d_q16 = (uint32_t)(((uint64_t)p->m_q16 * 65536ULL + (mmax_q16 >> 1)) / mmax_q16);
    if (d_q16 < DSC_D_MIN_Q16) d_q16 = DSC_D_MIN_Q16;
    if (d_q16 > 65536U) d_q16 = 65536U;
    cfg->d_q16 = d_q16;
    cfg->full_mod = (d_q16 >= DSC_FULL_MOD_Q16) ? 1U : 0U;

    /* 初始零矢量占空滤波值：clamp(1 - m/Mmax, 0, 0.98)，Q28 */
    int64_t ratio_q28 = ((int64_t)p->m_q16 << 28) / (int64_t)mmax_q16;
    int64_t d0 = (int64_t)DSC_Q28_ONE - ratio_q28;
    if (d0 < 0) d0 = 0;
    if (d0 > DSC_D0_MAX_Q28) d0 = DSC_D0_MAX_Q28;
    cfg->d0_init_q28 = (int32_t)d0;

    /* 每拍磁链增量：vGain * VEC_U * dt，Q28。
     * step_scale = 6*sqrt(3)*f*dt/D，其中 f=freq_x10/10。 */
    uint32_t s10 = (f10 == 0U) ? 1U : f10;
    uint64_t scale = ((uint64_t)DSC_FX10_COEF * s10 + (d_q16 >> 1)) / d_q16;
    /* 基波频率可达全局上限，scale 超出定点乘法范围时先限幅，
       结果再饱和到 int32，避免 64 位乘法与步进累加溢出。 */
    const uint64_t scale_max =
        (uint64_t)((INT64_MAX - (1LL << 27)) / 178956971LL);
    if (scale > scale_max) scale = scale_max;
    for (uint32_t v = 0; v < 8U; v++) {
        int64_t sa = ((int64_t)scale * s_vec_ua_q28[v] + (1LL << 27)) >> 28;
        int64_t sb = ((int64_t)scale * s_vec_ub_q28[v] + (1LL << 27)) >> 28;
        if (sa > INT32_MAX) sa = INT32_MAX;
        if (sa < INT32_MIN) sa = INT32_MIN;
        if (sb > INT32_MAX) sb = INT32_MAX;
        if (sb < INT32_MIN) sb = INT32_MIN;
        cfg->step_a_q28[v] = (int32_t)sa;
        cfg->step_b_q28[v] = (int32_t)sb;
    }

    /* 40 ms 开关频率窗口上下限（6*f 的 Q16）。band_hz 为 0.1 Hz 单位。 */
    if (p->model == DSC_CORE_MODEL_WIDE) {
        uint32_t fhi_q16 = (uint32_t)(((uint64_t)p->band_hz * DSC_BAND_WIDE_UP + 5U) / 10U);
        uint32_t flo_q16 = (uint32_t)(((uint64_t)p->band_hz * DSC_BAND_WIDE_DN + 5U) / 10U);
        /* TN28 配方（目标 ≤750 Hz）保留 HTML 的 400..800 Hz 窗口守卫；
           超出原配方范围的目标改用随目标浮动的 ±20% 窗口。 */
        if (p->band_hz <= 7500U) {
            uint32_t fhi_alt = (uint32_t)DSC_RECIPE_BAND_MAX_HZ << 16;
            uint32_t flo_alt = (uint32_t)DSC_RECIPE_BAND_MIN_HZ << 16;
            if (fhi_alt > fhi_q16) fhi_q16 = fhi_alt;
            if (flo_alt < flo_q16) flo_q16 = flo_alt;
        }
        cfg->thr_hi6_q16 = 6U * fhi_q16;
        cfg->thr_lo6_q16 = 6U * flo_q16;

        /* H = pi * max(30, baseFreq) * psi / (4 * fPeakZero)，baseFreq 固定为
           DTC_VF_BASE_FREQ_X10（68.0 Hz，HTML 默认值）。 */
        uint32_t base_hz_q16 = (DTC_VF_BASE_FREQ_X10 * 65536U + 5U) / 10U;
        int32_t band_eff = (int32_t)p->band_hz - (int32_t)(base_sw_order * 300U);
        if (band_eff < 600) band_eff = 600;
        uint32_t fpeak_x10 = 3U * (uint32_t)band_eff;
        if (fpeak_x10 < 2000U) fpeak_x10 = 2000U;
        uint64_t t = ((uint64_t)DSC_PI_Q30 * base_hz_q16) >> 30;
        t = (t * psi_q16) >> 16;
        uint64_t h = ((t << 12) * 10ULL) / (4ULL * fpeak_x10);
        if (h > (uint64_t)DSC_H_MAX_Q28) h = (uint64_t)DSC_H_MAX_Q28;
        cfg->h_base_q28 = (int32_t)h;
    } else {
        uint32_t fhi_q16 = (uint32_t)(((uint64_t)p->band_hz * DSC_BAND_TIGHT_UP + 5U) / 10U);
        uint32_t flo_q16 = (uint32_t)(((uint64_t)p->band_hz * DSC_BAND_TIGHT_DN + 5U) / 10U);
        cfg->thr_hi6_q16 = 6U * fhi_q16;
        cfg->thr_lo6_q16 = 6U * flo_q16;

        /* H = pi * f * psi * (1-D) / (3 * max(35, band - baseSwOrder*f)) */
        int32_t diff = (int32_t)p->band_hz - (int32_t)(base_sw_order * s10);
        if (diff < 350) diff = 350;
        uint32_t fzero_x10 = 3U * (uint32_t)diff;
        uint32_t omd_q16 = 65536U - d_q16;
        uint64_t t = ((uint64_t)DSC_PI_Q30 * s10) >> 14;
        t = (t * psi_q16) >> 16;
        t = (t * omd_q16) >> 16;
        uint64_t h = ((t << 12) + (fzero_x10 >> 1)) / fzero_x10;
        if (h > (uint64_t)DSC_H_MAX_Q28) h = (uint64_t)DSC_H_MAX_Q28;
        cfg->h_base_q28 = (int32_t)h;
    }
}

void dsc_core_reset(DscCoreState *state)
{
    state->psa_q28 = 0;
    state->psb_q28 = 0;
    state->jit_fast_q16 = 0;
    state->jit_slow_q16 = 0;
    state->jit_scale_q16 = (int32_t)DSC_Q16_ONE;
    state->dwell_q32 = 0;
    state->ctrl_acc_q32 = 0;
    state->jit_acc_q32 = 0;
    state->kh_q16 = (uint32_t)DSC_Q16_ONE;
    state->rng = DSC_RNG_SEED;
    state->edge_time_q32 = 0;
    state->edge_count = 0;
    state->d0_filt_q28 = 0;
    state->sec = 1;
    state->is_zero = 0;
    state->zero_vec = 0;
    state->prev_vec = 0;
    state->current_vec = 0;
    state->init = 0;
}

/* 按当前相位分区并初始化虚拟磁链与零矢量。 */
void dsc_core_start(DscCoreState *state, const DscCoreCfg *cfg, uint32_t phase_q32)
{
    uint8_t is6 = cfg->is6;
    uint8_t rev = cfg->reverse;

    /* thetaR = reverse ? phase : phase - 180° */
    uint32_t theta = rev ? phase_q32 : (phase_q32 + 0x80000000U);
    int32_t s30, c30;
    dsc_sincos_q30(theta, &s30, &c30);
    int32_t ca = c30 >> 2;   /* Q28 */
    int32_t sb = s30 >> 2;

    int32_t alpha = ca;
    int32_t beta = sb;
    if (rev) {
        int32_t nx = (int32_t)((-(int64_t)alpha * DSC_HALF_Q28
                                - (int64_t)beta * DSC_SQRT3_BY_2_Q28) >> 28);
        int32_t nb = (int32_t)((-(int64_t)alpha * DSC_SQRT3_BY_2_Q28
                                + (int64_t)beta * DSC_HALF_Q28) >> 28);
        alpha = nx;
        beta = nb;
    }

    int32_t u, v;
    if (is6) {
        u = alpha;
        v = beta;
    } else {
        u = (int32_t)(((int64_t)DSC_ONE_PLUS_K_Q28 * alpha
                       + (int64_t)DSC_SQRT3_1MK_Q28 * beta) >> 28);
        v = (int32_t)(((int64_t)DSC_ONE_PLUS_K_Q28 * beta
                       - (int64_t)DSC_SQRT3_1MK_Q28 * alpha) >> 28);
    }

    uint8_t main_sec;
    if (v > 0) {
        if (u > 0 && (int64_t)v * DSC_Q28_ONE < (int64_t)u * DSC_SQRT3_Q28) {
            main_sec = 0;
        } else if (u < 0 && (int64_t)v * DSC_Q28_ONE <= -(int64_t)u * DSC_SQRT3_Q28) {
            main_sec = 2;
        } else {
            main_sec = 1;
        }
    } else if (v < 0) {
        if (u < 0 && -(int64_t)v * DSC_Q28_ONE < -(int64_t)u * DSC_SQRT3_Q28) {
            main_sec = 3;
        } else if (u > 0 && -(int64_t)v * DSC_Q28_ONE <= (int64_t)u * DSC_SQRT3_Q28) {
            main_sec = 5;
        } else {
            main_sec = 4;
        }
    } else {
        main_sec = (u >= 0) ? 0 : 3;
    }

    int32_t x = (int32_t)(((int64_t)s_entry_cs_q28[main_sec] * alpha
                           + (int64_t)s_entry_sn_q28[main_sec] * beta) >> 28);
    int32_t y = (int32_t)(((int64_t)s_entry_cs_q28[main_sec] * beta
                           - (int64_t)s_entry_sn_q28[main_sec] * alpha) >> 28);

    uint8_t part = 0;
    if (!is6) {
        if ((int64_t)y * DSC_Q28_ONE >= (int64_t)x * DSC_SQRT3_Q28) {
            part = 2;
        } else if ((int64_t)DSC_TWO_MINUS_K_Q28 * y >= (int64_t)DSC_SQRT3K_Q28 * x) {
            part = 1;
        }
    }

    int32_t boundary = (int32_t)(((int64_t)DSC_SQRT3_BY_2_Q28 * x
                                  + (int64_t)DSC_HALF_Q28 * y) >> 28);
    if (!is6) {
        if (part == 1) {
            boundary = dsc_div_round64((int64_t)y << 28, DSC_K_Q28);
        } else if (part == 2) {
            boundary = dsc_div_round64((int64_t)boundary << 28, DSC_K_Q28);
        }
    }

    uint8_t sec = (part == 0) ? (uint8_t)(main_sec + 1)
                 : (uint8_t)(7 + 2 * main_sec + part - 1);
    if (rev) {
        if (sec <= 6) {
            sec = (sec == 1) ? 1 : (uint8_t)(8 - sec);
        } else {
            sec = (uint8_t)(25 - sec);
        }
    }

    int32_t psa, psb;
    if (boundary > DSC_BOUNDARY_MIN_Q28) {
        psa = dsc_div_round64((int64_t)ca << 28, boundary);
        psb = dsc_div_round64((int64_t)sb << 28, boundary);
    } else {
        psa = ca;
        psb = sb;
    }

    state->psa_q28 = psa;
    state->psb_q28 = psb;
    state->sec = sec;
    state->is_zero = 0;
    uint8_t init_vec = is6 ? dsc6_active_vec(sec) : dsc18_active_vec(sec);
    state->zero_vec = min_zero_vector(init_vec);
    state->dwell_q32 = DSC_CORE_MIN_DWELL_Q32;
    state->ctrl_acc_q32 = 0;
    state->kh_q16 = (uint32_t)DSC_Q16_ONE;
    state->d0_filt_q28 = (uint32_t)cfg->d0_init_q28;
    state->init = 1;
}

uint8_t dsc_core_tick(DscCoreState *state, const DscCoreCfg *cfg, uint32_t phase_q32)
{
    if (!state->init) {
        dsc_core_start(state, cfg, phase_q32);
    }

    /* 1 ms 抖动噪声更新 */
    state->jit_acc_q32 += cfg->dt_q32;
    if (state->jit_acc_q32 >= cfg->jit_period_q32) {
        state->jit_acc_q32 -= cfg->jit_period_q32;
        int32_t g = dsc_rng_gauss_q16(&state->rng);
        state->jit_fast_q16 = (int32_t)(((int64_t)DSC_JIT_FAST_A * state->jit_fast_q16
                                         + (int64_t)DSC_JIT_FAST_B * g) >> 16);
        g = dsc_rng_gauss_q16(&state->rng);
        state->jit_slow_q16 = (int32_t)(((int64_t)DSC_JIT_SLOW_A * state->jit_slow_q16
                                         + (int64_t)DSC_JIT_SLOW_B * g) >> 16);
        int64_t mix = ((int64_t)DSC_JIT_FAST_W * state->jit_fast_q16
                       + (int64_t)DSC_JIT_SLOW_W * state->jit_slow_q16) >> 16;
        int64_t js = (int64_t)DSC_Q16_ONE
                     + (((int64_t)(int32_t)cfg->jitter_q16 * mix) >> 16);
        state->jit_scale_q16 = (int32_t)js;
    }

    uint8_t is6 = cfg->is6;
    uint8_t rev = cfg->reverse;
    uint8_t sec = state->sec;
    uint8_t vec;

    if (cfg->full_mod) {
        state->is_zero = 0;
    }

    if (!state->is_zero) {
        int32_t psa = state->psa_q28;
        int32_t psb = state->psb_q28;
        int32_t fa = psb;
        int32_t fb = (int32_t)(-(((int64_t)DSC_SQRT3_BY_2_Q28 * psa
                                  + (int64_t)DSC_HALF_Q28 * psb) >> 28));
        int32_t fc = (int32_t)((((int64_t)DSC_SQRT3_BY_2_Q28 * psa
                                 - (int64_t)DSC_HALF_Q28 * psb) >> 28));

        for (uint8_t iter = 0; iter < 2U; iter++) {
            uint8_t nxt = is6 ? dsc6_next_sector(sec, rev, fa, fb, fc)
                              : dsc18_next_sector(sec, rev, fa, fb, fc);
            if (nxt == sec) {
                break;
            }
            sec = nxt;
        }
        state->sec = sec;
        vec = is6 ? dsc6_active_vec(sec) : dsc18_active_vec(sec);

        int32_t na = psa + cfg->step_a_q28[vec];
        int32_t nb = psb + cfg->step_b_q28[vec];
        if (na > DSC_Q28_MAX) na = DSC_Q28_MAX;
        else if (na < -DSC_Q28_MAX) na = -DSC_Q28_MAX;
        if (nb > DSC_Q28_MAX) nb = DSC_Q28_MAX;
        else if (nb < -DSC_Q28_MAX) nb = -DSC_Q28_MAX;
        state->psa_q28 = na;
        state->psb_q28 = nb;
    } else {
        vec = state->zero_vec;
    }

    state->dwell_q32 += cfg->dt_q32;
    state->ctrl_acc_q32 += cfg->dt_q32;
    if (state->ctrl_acc_q32 >= cfg->ctrl_dt_q32) {
        state->ctrl_acc_q32 -= cfg->ctrl_dt_q32;

        int32_t target = state->is_zero ? (int32_t)DSC_Q28_ONE : 0;
        int32_t d0 = (int32_t)state->d0_filt_q28;
        d0 += (int32_t)(((int64_t)DSC_D0_ALPHA_Q28 * (int64_t)(target - d0)) >> 28);
        state->d0_filt_q28 = (uint32_t)d0;

        if (!cfg->full_mod) {
            uint32_t theta = rev ? phase_q32 : (phase_q32 + 0x80000000U);
            int32_t s30, c30;
            dsc_sincos_q30(theta, &s30, &c30);
            int64_t trq = ((int64_t)c30 * state->psb_q28
                           - (int64_t)s30 * state->psa_q28) >> 30;
            if (rev) {
                trq = -trq;
            }

            int64_t h = cfg->h_base_q28;
            h = (h * (int32_t)state->kh_q16) >> 16;
            h = (h * (int32_t)state->jit_scale_q16) >> 16;
            if (h < DSC_H_MIN_Q28) h = DSC_H_MIN_Q28;
            if (h > DSC_H_MAX_Q28) h = DSC_H_MAX_Q28;

            if (!state->is_zero) {
                if (trq >= h && state->dwell_q32 >= cfg->min_dwell_q32) {
                    uint8_t cur = is6 ? dsc6_active_vec(state->sec)
                                      : dsc18_active_vec(state->sec);
                    state->is_zero = 1;
                    state->zero_vec = min_zero_vector(cur);
                    state->dwell_q32 = 0;
                }
            } else if (trq <= -h && state->dwell_q32 >= cfg->min_dwell_q32) {
                state->is_zero = 0;
                state->dwell_q32 = 0;
            }
        }
    }

    /* 40 ms 开关频率统计与带宽闭环修调 */
    uint8_t changed = (uint8_t)(vec ^ state->prev_vec);
    uint8_t edges = (uint8_t)((changed & 1U) + ((changed >> 1) & 1U) + ((changed >> 2) & 1U));
    state->edge_count += edges;
    state->edge_time_q32 += cfg->dt_q32;
    if (state->edge_time_q32 >= cfg->edge_window_q32) {
        uint8_t hi = dsc_edge_rate_gt(state->edge_count, state->edge_time_q32,
                                      cfg->thr_hi6_q16);
        uint8_t lo = dsc_edge_rate_lt(state->edge_count, state->edge_time_q32,
                                      cfg->thr_lo6_q16);
        int32_t kh = (int32_t)state->kh_q16;
        if (cfg->model == DSC_CORE_MODEL_WIDE) {
            if (hi) {
                kh = (int32_t)(((int64_t)kh * DSC_KH_WIDE_UP + 32768) >> 16);
            } else if (lo && (int32_t)state->d0_filt_q28 > DSC_D0_THRESH_Q28) {
                kh = (int32_t)(((int64_t)kh * DSC_KH_WIDE_DN + 32768) >> 16);
            }
        } else {
            if (hi) {
                kh = (int32_t)(((int64_t)kh * DSC_KH_TIGHT_UP + 32768) >> 16);
            } else if (lo && (int32_t)state->d0_filt_q28 > DSC_D0_THRESH_Q28) {
                kh = (int32_t)(((int64_t)kh * DSC_KH_TIGHT_DN + 32768) >> 16);
            }
        }
        if (kh < DSC_KH_MIN) kh = DSC_KH_MIN;
        if (kh > DSC_KH_MAX) kh = DSC_KH_MAX;
        state->kh_q16 = (uint32_t)kh;
        state->edge_count = 0;
        state->edge_time_q32 = 0;
    }

    state->prev_vec = vec;
    state->current_vec = vec;
    return vec;
}

#ifndef DSC_HOST_CORE_ONLY

/* ======================== DTC 引擎适配层 ======================== */

#define DTC_PHASE_DENOMINATOR   (DTC_CONTROL_HZ * 10U)
#define DTC_TIM3_PRESCALER      0U
#define DTC_FORCE_ACTIVE        (0x5U << 4U) /* OCxM = 101，PWM 模式 1 */
#define DTC_FORCE_INACTIVE      (0x4U << 4U) /* OCxM = 100，强制输出无效 */
#define DTC_OUTPUT_ENABLE_MASK  (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                                 TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                                 TIM_CCER_CC3E | TIM_CCER_CC3NE)

/* 返回默认 DTC 配置，供协议解析与 DTC 初始化共用。 */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
void DTC_GetDefaultConfig(DTCConfig_t *out)
{
    static const DTCConfig_t defaults = DTC_CONFIG_DEFAULT;
    if (out != NULL) *out = defaults;
}

/* 仅固化 HTML 之外的运行门限，不向上位机暴露可调项。 */
#define DTC_MUTE_FREQ_X10       5U     /* 静音频率 0.5 Hz */
#define DTC_MUTE_MOD_Q16        1311U  /* 静音调制比 0.020，Q16 */
#define DTC_SOFTSTART_MS        5U     /* 软启动 5 ms */
#define DTC_VF_BOOST_Q16        2294U  /* V/f 偏置 0.035 */

/* 运行状态与中断节拍计时。 */
typedef struct {
    volatile uint32_t phase_q32;    /* ISR 每拍推进，波形流前台读取 */
    uint32_t phase_step_q32;
    DTCConfig_t config;
    DscCoreCfg core_cfg;
    DscCoreState core_state;
    uint32_t modulation_q16;        /* 当前调制比 m，Q16 */
    int32_t  classic_ratio_scaled;  /* 当前段经典调制比（1e-6 定标） */
    uint32_t frequency_x10;         /* 指令基波频率，0.1 Hz */
    volatile uint8_t switch_state;  /* TIM1 上桥逻辑状态 bit0=U bit1=V bit2=W，波形流前台读取 */
    uint8_t  core_is6;              /* 1=6 态，0=18 态 */
    uint8_t  core_model;            /* DSC_CORE_MODEL_* */
    volatile bool running;
    bool phase_reverse;
} DTC_State_t;

static DTC_State_t s_dtc;
static uint32_t s_tick_count;
static uint32_t s_softstart_ticks;
static uint32_t s_handover_hold_ticks;
static bool s_dsc_active;
/* TIM3 时基由时钟树解析：divider = round(f_tim3/20000), ARR = divider-1。 */
static uint16_t s_dtc_tim3_arr = 1U;

static void dtc_recompute_modulation(void);

/* 指令调制比 m（Q16）：经典调制比模式直接取当前段的经典调制比并钳到
   当前几何满调制上限 topM；否则按 HTML 的 V/f 线性段升到 topM。 */
static uint32_t dtc_commanded_modulation_q16(uint32_t frequency_x10)
{
    uint32_t top = s_dtc.core_is6 ? DSC_MMAX6_Q16 : DSC_MMAX18_Q16;
    if (s_dtc.config.classic_mod != 0U) {
        int64_t scaled = (int64_t)s_dtc.classic_ratio_scaled;
        int64_t mq16;
        if (scaled <= 0) return 0U;
        mq16 = (scaled * 65536LL + 500000LL) / 1000000LL;
        if (mq16 > (int64_t)top) mq16 = (int64_t)top;
        return (uint32_t)mq16;
    }
    uint32_t boost = (DTC_VF_BOOST_Q16 > top) ? top : DTC_VF_BOOST_Q16;
    uint32_t denom = (uint32_t)DTC_VF_BASE_FREQ_X10;
    uint32_t span = top - boost;
    uint32_t mq16;

    if (denom < 200U) denom = 200U;
    mq16 = boost + (uint32_t)(((uint64_t)span * (uint32_t)frequency_x10 +
                               denom / 2U) / denom);
    if (mq16 > top) mq16 = top;
    return mq16;
}

static uint8_t dtc_resolve_is6(const DTCConfig_t *config)
{
    return (config->edges == DTC_EDGES_6) ? 1U : 0U;
}

static uint8_t dtc_resolve_model(const DTCConfig_t *config)
{
    return (config->model == DTC_MODEL_TIGHT) ?
           (uint8_t)DSC_CORE_MODEL_TIGHT : (uint8_t)DSC_CORE_MODEL_WIDE;
}

static void dtc_build_core_cfg(DscCoreCfg *out, uint32_t mq16)
{
    DscCoreParams p;
    p.freq_x10 = (uint32_t)s_dtc.frequency_x10;
    p.m_q16 = mq16;
    p.band_hz = s_dtc.config.band_hz;
    p.jitter_q16 = (uint32_t)(((uint64_t)s_dtc.config.jitter_x1000 * 65536ULL +
                               500ULL) / 1000ULL);
    p.model = s_dtc.core_model;
    p.is6 = s_dtc.core_is6;
    p.reverse = s_dtc.phase_reverse ? 1U : 0U;
    dsc_core_prepare(out, &p);
}

/* 计算并原子替换运行中的调制比与核心参数；不重置磁链状态。 */
static void dtc_recompute_modulation(void)
{
    uint32_t mq16 = dtc_commanded_modulation_q16(s_dtc.frequency_x10);
    DscCoreCfg next_cfg;

    dtc_build_core_cfg(&next_cfg, mq16);

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.core_cfg = next_cfg;
    s_dtc.modulation_q16 = mq16;
    __set_PRIMASK(pm);
}

static void dtc_tim3_timing_resolve(void)
{
    uint32_t tim3_hz = TimingClock_TIM3Hz();
    uint32_t divider;

    if (tim3_hz == 0U) {
        s_dtc_tim3_arr = 1U;
        return;
    }
    divider = (tim3_hz + (DTC_CONTROL_HZ / 2U)) / DTC_CONTROL_HZ;
    if (divider < 2U) divider = 2U;
    if (divider > 65536U) divider = 65536U;
    s_dtc_tim3_arr = (uint16_t)(divider - 1U);
}

/* DTC 分流采样：每 8 拍请求，至少两个下桥导通；换向边沿由 set_output_state 上报。 */
#define DTC_SAMPLE_DECIMATION  8U
static uint8_t s_sample_div;

static uint8_t dtc_shunt_count(uint8_t mask)
{
    uint8_t n = 0U;
    mask &= 0x07U;
    while (mask != 0U) {
        n = (uint8_t)(n + (mask & 1U));
        mask >>= 1U;
    }
    return n;
}

static void dtc_sampling_tick(void)
{
    if (++s_sample_div < DTC_SAMPLE_DECIMATION) return;
    if (dtc_shunt_count((uint8_t)(~s_dtc.switch_state & 0x07U)) < 2U) return;
    if (ADC_MeasurementRequestInjected()) s_sample_div = 0U;
}

static void set_output_state(uint8_t state)
{
    uint32_t ccmr1;
    uint32_t ccmr2;

    state &= 0x07U;
    if (state == s_dtc.switch_state) return;

    ccmr1 = TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    ccmr2 = TIM1->CCMR2 & ~TIM_CCMR2_OC3M;
    ccmr1 |= (state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;
    ccmr1 |= (state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) : (DTC_FORCE_INACTIVE << 8U);
    ccmr2 |= (state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;

    TIM1->CCMR1 = ccmr1;
    TIM1->CCMR2 = ccmr2;
    TIM1->EGR = TIM_EGR_COMG;
    ADC_MeasurementNotifySwitchEdge();
    s_dtc.switch_state = state;
}

static uint32_t dtc_project_phase(uint32_t phase_q32, uint32_t cycle_anchor)
{
    uint32_t advance = TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor),
        s_dtc.frequency_x10);
    return s_dtc.phase_reverse ? (phase_q32 - advance) : (phase_q32 + advance);
}

/* 传给 DSC 核心的参考相位：正向直接使用 phase_q32；反向时 main.c 传入关于零
 * 镜像的正向基波相位，核心按 sin(phase) 生成 a 相基波，需补 180° 才能与
 * SPWM 反向（U 相 sin(原相位)、交换 V/W 逆序）同相。 */
static uint32_t dtc_core_phase(uint32_t phase_q32)
{
    return s_dtc.phase_reverse ? (phase_q32 + 0x80000000U) : phase_q32;
}

/* 配置 TIM3/TIM1，按给定相位与桥臂状态准备一次 DTC 启动。 */
static bool dtc_prepare_start(uint32_t phase_q32, uint8_t output_state,
                              bool force_outputs_enable)
{
    uint8_t state = (uint8_t)(output_state & 0x07U);
    bool outputs_were_enabled;
    DscCoreCfg next_cfg;

    dtc_build_core_cfg(&next_cfg, s_dtc.modulation_q16);

    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    TIM3->PSC = DTC_TIM3_PRESCALER;
    TIM3->ARR = s_dtc_tim3_arr;
    TIM3->CNT = 0U;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;

    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->DIER = 0U;
    outputs_were_enabled = ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) &&
        ((TIM1->CCER & DTC_OUTPUT_ENABLE_MASK) == DTC_OUTPUT_ENABLE_MASK);
    if (force_outputs_enable || outputs_were_enabled) {
        if (!outputs_were_enabled) {
            TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
            TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
        } else {
            TIM1->BDTR &= ~TIM_BDTR_AOE;
        }
    } else {
        TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    }
    TIM1->CR2 |= TIM_CR2_CCPC;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                   TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  ((state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE) |
                  ((state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) :
                                     (DTC_FORCE_INACTIVE << 8U));
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  ((state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE);
    TIM1->EGR = TIM_EGR_COMG;
    ADC_MeasurementNotifySwitchEdge();
    if (!outputs_were_enabled) {
        TIM1->CCER |= DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~TIM_BDTR_AOE;
        TIM1->BDTR |= TIM_BDTR_MOE;
    }

    s_dtc.phase_q32 = phase_q32;
    s_dtc.switch_state = state;
    s_dtc.core_cfg = next_cfg;
    dsc_core_reset(&s_dtc.core_state);
    s_dsc_active = false;

    ADC_MeasurementUseCarrierTrigger(false);
    TIM1->CNT = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;

    s_tick_count = 0U;
    s_sample_div = 0U;
    s_handover_hold_ticks = 0U;
    s_softstart_ticks = (uint32_t)DTC_SOFTSTART_MS *
                        (DTC_CONTROL_HZ / 1000U);
    s_dtc.running = true;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* 优先级：PWM(0/1) > 串口命令与编码器(2) > 波形数据(3)。 */
    HAL_NVIC_SetPriority(TIM3_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;
    return true;
}

void DTC_Init(void)
{
    DTCConfig_t defaults;
    DTC_GetDefaultConfig(&defaults);
    /* TIM3 为 DTC 专用控制定时器，TIM2 留给开关角引擎。 */
    __HAL_RCC_TIM3_CLK_ENABLE();
    dtc_tim3_timing_resolve();
    s_tick_count = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = 0U;
    s_handover_hold_ticks = 0U;
    s_dsc_active = false;
    s_dtc.running = false;
    s_dtc.frequency_x10 = 0U;
    s_dtc.modulation_q16 = 65536U;
    s_dtc.classic_ratio_scaled = 0;
    s_dtc.phase_reverse = false;
    s_dtc.phase_q32 = 0U;
    s_dtc.phase_step_q32 = 0U;
    s_dtc.config = defaults;
    s_dtc.core_is6 = dtc_resolve_is6(&defaults);
    s_dtc.core_model = dtc_resolve_model(&defaults);
    s_dtc.switch_state = 0U;
    dsc_core_reset(&s_dtc.core_state);
    dtc_build_core_cfg(&s_dtc.core_cfg, s_dtc.modulation_q16);
}

void DTC_SetCommand(uint32_t frequency_x10, bool phase_reverse,
                    const DTCConfig_t *config, int32_t modulation_ratio_scaled)
{
    DTCConfig_t next_config;
    uint32_t pm;
    uint32_t new_phase_step_q32;
    uint32_t freq_x10 = frequency_x10;
    uint8_t next_is6;
    uint8_t next_model;

    if (config != NULL) next_config = *config;
    else DTC_GetDefaultConfig(&next_config);
    if (next_config.model > DTC_MODEL_TIGHT) next_config.model = DTC_MODEL_WIDE;
    if (next_config.edges != DTC_EDGES_6) next_config.edges = DTC_EDGES_18;
    if (next_config.classic_mod > 1U) next_config.classic_mod = 0U;
    if (next_config.band_hz < DTC_BAND_HZ_X10_MIN) next_config.band_hz = DTC_BAND_HZ_X10_MIN;
    if (next_config.band_hz > DTC_BAND_HZ_X10_MAX) next_config.band_hz = DTC_BAND_HZ_X10_MAX;
    next_is6 = dtc_resolve_is6(&next_config);
    next_model = dtc_resolve_model(&next_config);
    new_phase_step_q32 = (freq_x10 == 0U) ? 0U :
        (uint32_t)((((uint64_t)freq_x10 << 32U) + (DTC_PHASE_DENOMINATOR / 2U)) /
                   DTC_PHASE_DENOMINATOR);

    pm = __get_PRIMASK();
    __disable_irq();
    if (s_dtc.running &&
        (next_is6 != s_dtc.core_is6 || phase_reverse != s_dtc.phase_reverse)) {
        /* 反向或 18/6 态切换时下一拍按当前相位重新初始化磁链。 */
        s_dtc.core_state.init = 0U;
    }
    s_dtc.config = next_config;
    s_dtc.frequency_x10 = freq_x10;
    s_dtc.phase_reverse = phase_reverse;
    s_dtc.phase_step_q32 = new_phase_step_q32;
    s_dtc.core_is6 = next_is6;
    s_dtc.core_model = next_model;
    s_dtc.classic_ratio_scaled = modulation_ratio_scaled;
    __set_PRIMASK(pm);

    dtc_recompute_modulation();
}

bool DTC_Start(void)
{
    return DTC_StartAtPhase(0U, 0U, DWT->CYCCNT, false);
}

bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                      uint32_t cycle_anchor, bool phase_valid)
{
    uint32_t pm;
    bool ok;

    dtc_tim3_timing_resolve();
    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.modulation_q16 == 0U) return false;

    dtc_recompute_modulation();
    if (!phase_valid) output_state = 0U;
    if (phase_valid) phase_q32 = dtc_project_phase(phase_q32, cycle_anchor);

    pm = __get_PRIMASK();
    __disable_irq();
    ok = dtc_prepare_start(phase_q32, output_state, false);
    __set_PRIMASK(pm);
    return ok;
}

bool DTC_CaptureForHandover(uint32_t *phase_q32, uint8_t *output_state,
                            uint32_t *cycle_anchor)
{
    if (!s_dtc.running) return false;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    if (phase_q32 != 0) *phase_q32 = s_dtc.phase_q32;
    if (output_state != 0) *output_state = s_dtc.switch_state;
    if (cycle_anchor != 0) *cycle_anchor = DWT->CYCCNT;
    s_dtc.running = false;
    s_dsc_active = false;
    __set_PRIMASK(pm);
    return true;
}

void DTC_StopHold(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.running = false;
    s_dsc_active = false;
    s_handover_hold_ticks = 0U;
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* 保持 MOE/CCER 与强制矢量，下一引擎通过 COM 锁存后再改变桥臂。 */
    ADC_MeasurementUseCarrierTrigger(true);
    __set_PRIMASK(pm);
}

bool DTC_StartFromHandover(uint32_t phase_q32, uint8_t output_state,
                           uint32_t cycle_anchor, uint32_t hold_core_cycles)
{
    uint32_t pm;
    bool ok;

    dtc_tim3_timing_resolve();
    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.modulation_q16 == 0U) return false;

    dtc_recompute_modulation();
    if (cycle_anchor != 0U) phase_q32 = dtc_project_phase(phase_q32, cycle_anchor);

    pm = __get_PRIMASK();
    __disable_irq();
    ok = dtc_prepare_start(phase_q32, output_state, true);
    if (ok) {
        if (hold_core_cycles != 0U) {
            uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
            s_handover_hold_ticks = (core_hz != 0U) ?
                (uint32_t)(((uint64_t)hold_core_cycles * DTC_CONTROL_HZ + core_hz / 2U) /
                           core_hz) : 0U;
        } else {
            s_handover_hold_ticks = 0U;
        }
    }
    __set_PRIMASK(pm);
    return ok;
}

void DTC_Stop(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    s_dtc.running = false;
    s_dsc_active = false;
    s_sample_div = 0U;
    s_handover_hold_ticks = 0U;
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);

    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M)) |
                  DTC_FORCE_INACTIVE | (DTC_FORCE_INACTIVE << 8U);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~TIM_CCMR2_OC3M) | DTC_FORCE_INACTIVE;

    ADC_MeasurementUseCarrierTrigger(true);
    __set_PRIMASK(pm);
}

/* 每控制拍：推进相位 → 交接保持/静音门控 → DSC 核心逐拍推进 → 更新 TIM1 强制电平。 */
void DTC_TIM3_IRQHandler(void)
{
    bool muted;

    if (!s_dtc.running) return;

    if (s_dtc.phase_reverse) s_dtc.phase_q32 -= s_dtc.phase_step_q32;
    else s_dtc.phase_q32 += s_dtc.phase_step_q32;
    ++s_tick_count;

    /* 交接保持：维持源矢量，不推进 DSC，交付剩余驻留后由 DSC 按当前相位接管。 */
    if (s_handover_hold_ticks != 0U) {
        --s_handover_hold_ticks;
        dtc_sampling_tick();
        return;
    }

    muted = (s_dtc.frequency_x10 < DTC_MUTE_FREQ_X10) ||
            (s_dtc.modulation_q16 < DTC_MUTE_MOD_Q16) ||
            (s_tick_count < s_softstart_ticks);
    if (muted) {
        if (s_dsc_active) {
            dsc_core_reset(&s_dtc.core_state);
            s_dsc_active = false;
        }
        if (s_dtc.switch_state != 0U) set_output_state(0U);
        dtc_sampling_tick();
        return;
    }

    s_dsc_active = true;
    uint8_t vec = dsc_core_tick(&s_dtc.core_state, &s_dtc.core_cfg,
                                dtc_core_phase(s_dtc.phase_q32));
    set_output_state(dsc_core_vec_to_state(vec));
    dtc_sampling_tick();
}

bool DTC_IsRunning(void)
{
    return s_dtc.running;
}

uint32_t DTC_GetPhaseQ32(void)
{
    return s_dtc.phase_q32;
}

uint8_t DTC_GetSwitchState(void)
{
    return (uint8_t)(s_dtc.switch_state & 0x07U);
}

#endif /* !DSC_HOST_CORE_ONLY */
