#include "main.h"
#include "dtc.h"
#include "timing_clock.h"
#include "adc_measurement.h"
#include <limits.h>
#include <stddef.h>

/* 磁链轨迹为电压矢量积分 psi_s = ∫u_s dt；六个有源矢量相隔 60°，
 * 相邻边只能 ±60° 步进，折角出现在矢量切换处。
 *   N = 12c + 6 = 6(2c+1)，c 为每 60° 边折角对数；对外 c=0(6 边)/c=1(18 边)。
 *   c=1: vector(s,0..2) = [s+4,s+5,s]，widths = [FOLD,60000-2FOLD,FOLD]。
 * psi_th 直边 / psi_thz = K*psi_th 折边，由实际边长求得。 */
#define DTC_NORM_RADIUS_SCALE       1000U
#define DTC_NORM_Q15_ONE            32768L
/* 参考幅值标定：按弧长归一化时 18 边基波 0.8808*mi，APK 参考 0.9848*mi。 */
#define DTC_REF_GAIN_Q15            36634U   /* 1.11799 x 32768 */
/* 滞环阈值只由时间宽度 loop_width_us 决定，无频率项。 */
#define DTC_LOOP_THRESHOLD_MIN_Q15  1U  /* 阈值下限 */
#define DTC_MIN_FOLD_MDEG          1000U
#define DTC_MAX_FOLD_MDEG          20000U
#define DTC_MIN_FLUX_RADIUS_X1000     1U
#define DTC_MAX_FLUX_RADIUS_X1000  4000U
#define DTC_PHASE_DENOMINATOR       (DTC_CONTROL_HZ * 10U)
/* TIM3 时基由运行频率解析，TIM2 保留给开关角引擎：
 *   divider = round(f_tim3/DTC_CONTROL_HZ), ARR = divider - 1
 *   s_dtc_tick_ns = divider * 1e9 / f_tim3 */
#define DTC_TIM3_PRESCALER          0U
#define DTC_ACTIVE_VECTOR_COUNT     6U
/* 内部通用 12c+6 构造：DTC_MAX_FOLDS 为 RAM/CPU 上界，数组按它缩放。 */
#define DTC_VERTEX_MAX              (DTC_EDGES_FOR_FOLDS(DTC_MAX_FOLDS))
/* 每 60° 边最大子段数 2*c+1，存每段矢量偏移。 */
#define DTC_SEGMENTS_PER_SIDE_MAX   (2U * DTC_MAX_FOLDS + 1U)
/* 阈值整数式：|Σ(e_q15)| >= (w_us/tick_us)*Q15，满量程为一个控制拍。 */
#define DTC_LOOP_WIDTH_FULL_SCALE_X1000  (s_dtc_tick_ns)
#define DTC_FORCE_ACTIVE            (0x5U << 4U) /* OCxM = 101，PWM 模式 1 */
#define DTC_FORCE_INACTIVE           (0x4U << 4U) /* OCxM = 100，强制输出无效 */
#define DTC_OUTPUT_ENABLE_MASK      (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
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

/* 高级参数默认值：受控矢量取满母线，参考半径为 MI 限幅值。 */
static const uint16_t s_adv_default[DTC_ADV_COUNT] = {
    5U,      /* 静音频率 0.5 Hz */
    20U,     /* 静音调制比 0.020 */
    5U,      /* 软启动 5 ms */
    1U,      /* 最小开关拍数 1 */
    0U,      /* FLUX_STEP_MODE    0=满母线 1=xMI 2=xMI*f/50 */
    1000U,   /* 磁链步进增益 */
    250U,    /* 环宽变化率 25% */
    0U,      /* MI_MODE           0=策略表 1=V/f 2=手动 */
    1000U,   /* 手动调制比 */
    1000U,   /* 调制比增益 */
    10U,     /* 压频偏移 0.01 */
    1273U,   /* 压频斜率 1.27324 */
    600U,    /* 压频拐点 60.0 Hz */
    180U,    /* DSC 起始频率 18.0 Hz */
    DTC_MAX_HEX_MI_X1000, /* MAX_MI  1.200 */
    /* 环宽曲线 17 对 (频率×0.1Hz, 环宽×0.01µs)：
     * 默认 0/25/.../400 Hz、1.10 µs；频率和环宽均可由上位机自由改写。 */
      0U, DTC_CURVE_DEFAULT_CS,   250U, DTC_CURVE_DEFAULT_CS,
    500U, DTC_CURVE_DEFAULT_CS,   750U, DTC_CURVE_DEFAULT_CS,
   1000U, DTC_CURVE_DEFAULT_CS,  1250U, DTC_CURVE_DEFAULT_CS,
   1500U, DTC_CURVE_DEFAULT_CS,  1750U, DTC_CURVE_DEFAULT_CS,
   2000U, DTC_CURVE_DEFAULT_CS,  2250U, DTC_CURVE_DEFAULT_CS,
   2500U, DTC_CURVE_DEFAULT_CS,  2750U, DTC_CURVE_DEFAULT_CS,
   3000U, DTC_CURVE_DEFAULT_CS,  3250U, DTC_CURVE_DEFAULT_CS,
   3500U, DTC_CURVE_DEFAULT_CS,  3750U, DTC_CURVE_DEFAULT_CS,
   4000U, DTC_CURVE_DEFAULT_CS
};
static const uint16_t s_adv_min[DTC_ADV_COUNT] = {
    0U, 0U, 0U, 1U, 0U, 0U, 1U, 0U, 0U, 0U, 0U, 0U, 1U, 0U, 1U,
    /* 曲线节点：频率下限 0 Hz，环宽下限 0.01 µs（避免零环宽）。 */
    0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U,
    0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U, 0U, 1U
};
static const uint16_t s_adv_max[DTC_ADV_COUNT] = {
    2000U, 2000U, 1000U, 200U, 2U, 4000U, 1000U, 2U, 2000U,
    2000U, 1000U, 4000U, 2000U, 2000U, 2000U,
    /* 曲线节点：频率上限 6553.5 Hz（uint16 ×0.1Hz），环宽上限 600.00 µs。 */
    65535U, 60000U, 65535U, 60000U, 65535U, 60000U, 65535U, 60000U,
    65535U, 60000U, 65535U, 60000U, 65535U, 60000U, 65535U, 60000U,
    65535U, 60000U, 65535U, 60000U, 65535U, 60000U, 65535U, 60000U,
    65535U, 60000U, 65535U, 60000U, 65535U, 60000U, 65535U, 60000U,
    65535U, 60000U
};
static uint16_t s_adv[DTC_ADV_COUNT];
static void dtc_curve_normalize(void);
static void dtc_refresh_curve_width(void);
/* ISR 节拍、最近换向与软启动计时，置于 DTC_State_t 外以守住 168 B 预算。 */
static uint32_t s_tick_count;
static uint32_t s_last_switch_tick;
static uint32_t s_softstart_ticks;
static uint32_t s_handover_hold_ticks;

uint16_t DTC_AdvancedGet(uint8_t index)
{
    return (index < DTC_ADV_COUNT) ? s_adv[index] : 0U;
}

bool DTC_AdvancedSet(uint8_t index, uint16_t value)
{
    bool curve_changed;

    if (index >= DTC_ADV_COUNT) return false;
    if (value < s_adv_min[index] || value > s_adv_max[index]) return false;
    s_adv[index] = value;
    /* 曲线节点在命令上下文即时刷新运行环宽与阈值，调音时无需重传策略表。 */
    curve_changed = (index >= (uint8_t)DTC_ADV_CURVE_FIRST);
    if (curve_changed) {
        dtc_curve_normalize();
        dtc_refresh_curve_width();
    }
    return true;
}

void DTC_AdvancedReset(void)
{
    for (uint8_t i = 0U; i < DTC_ADV_COUNT; ++i) s_adv[i] = s_adv_default[i];
    dtc_curve_normalize();
    dtc_refresh_curve_width();
}

/* V/f: m = 0.01 + 1.27324*f/60，随频率单调上升，限幅 MAX_MI=1.233。 */
static uint16_t commanded_modulation_milli(uint16_t frequency_x10,
                                           uint16_t requested_milli)
{
    uint32_t mi;
    uint8_t mode = (uint8_t)s_adv[DTC_ADV_MI_MODE];
    if (mode == 1U) {
        mi = (uint32_t)s_adv[DTC_ADV_VF_OFFSET] +
             ((uint32_t)s_adv[DTC_ADV_VF_SLOPE] * (uint32_t)frequency_x10) /
             (uint32_t)s_adv[DTC_ADV_VF_KNEE_X10];
    } else if (mode == 2U) {
        mi = s_adv[DTC_ADV_MI_MANUAL];
    } else {
        mi = requested_milli;
    }
    mi = (mi * (uint32_t)s_adv[DTC_ADV_MI_GAIN]) / 1000U;
    if (mi > s_adv[DTC_ADV_MAX_MI]) mi = s_adv[DTC_ADV_MAX_MI];
    return (uint16_t)mi;
}

/* 运行期几何在配置变更时构建一次，不在 ISR 内；各表由 FOLD + per_side 推导。 */
static int16_t s_vertex_x_q15[DTC_VERTEX_MAX];
static int16_t s_vertex_y_q15[DTC_VERTEX_MAX];
/* 区域判定用原始顶点叉积，符号与长度无关，省去 Q14 射线表与 isqrt。 */
static uint8_t s_segment_vector[DTC_VERTEX_MAX];
static uint8_t s_vertex_count = 18U;
static uint8_t s_per_side = 3U;
static uint16_t s_fold_width_mdeg = DTC_FOLD_MDEG;
static uint16_t s_straight_width_mdeg = 40000U;
static uint32_t s_fold_inverse_q32;
static uint32_t s_straight_inverse_q32;
/* 每个 60° 边中直段 j = (per_side-1)/2，由 build_geometry 设置。 */
static uint8_t s_center_index = 1U;
/* 相对扇区六边形平行矢量 (s+5) 的偏移，由 build_fold_pattern 按切换规则生成。 */
static int8_t s_vector_offset[DTC_SEGMENTS_PER_SIDE_MAX] = {-1, 0, 1};
static uint32_t s_perimeter_q15;
static uint32_t s_flux_threshold_fold_q15;
static uint32_t s_flux_threshold_main_q15;
/* loopIntegral 阈值，Q15×拍，仅由 loop_width_us 决定。 */
static uint32_t s_loop_threshold_q15;
/* 已安装几何签名：bit7=圆形，低 4 位=折数 */
static uint8_t s_geometry_signature;
/* 上桥逻辑状态：V1=100 V2=110 V3=010 V4=011 V5=001 V6=101。 */
static const uint8_t s_active_states[DTC_ACTIVE_VECTOR_COUNT] = {
    0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x05U
};

/* 单位电压矢量方向。每拍磁链步长随频率 f 缩放：
 *   psi = integral(u dtheta), dtheta = 2*pi*f*dt
 *   step_q15 = dir * 2*pi * (4/3) / 44100 * f * 32768
 *            = dir * 1.8997e-4 * f = dir * 6.226e-3 * f_x10
 * 4/3 为 APK 单门态 Clarke 增益；表存单位方向，故并入缩放系数。 */
static const int16_t s_vector_direction_alpha_q15[DTC_ACTIVE_VECTOR_COUNT] = {
    32767, 16384, -16384, -32767, -16384, 16384
};
static const int16_t s_vector_direction_beta_q15[DTC_ACTIVE_VECTOR_COUNT] = {
    0, 28378, 28378, 0, -28378, -28378
};
/* 圆形磁链：30 等分顶点（每 60° 扇区 5 段），起点 120° 与六边形首顶点同相。
 * 顶点为 Q15 单位圆采样，与 12c+6 多边形共用同一顶点表与滞环 ISR。 */
#define DTC_CIRCLE_SEGMENTS_PER_SIDE 5U
#define DTC_CIRCLE_VERTEX_COUNT     (6U * DTC_CIRCLE_SEGMENTS_PER_SIDE)
#define DTC_CIRCLE_SEG_WIDTH_MDEG   (60000U / DTC_CIRCLE_SEGMENTS_PER_SIDE)

static const int16_t s_circle_x_q15[DTC_CIRCLE_VERTEX_COUNT] = {
    -16383, -21925, -26509, -29934, -32051, -32767,
    -32051, -29934, -26509, -21925, -16384, -10126,
     -3425,   3425,  10126,  16384,  21925,  26509,
     29934,  32051,  32767,  32051,  29934,  26509,
     21925,  16383,  10126,   3425,  -3425, -10126,
};
static const int16_t s_circle_y_q15[DTC_CIRCLE_VERTEX_COUNT] = {
     28377,  24351,  19260,  13328,   6813,      0,
     -6813, -13328, -19260, -24351, -28377, -31163,
    -32587, -32587, -31163, -28377, -24351, -19260,
    -13328,  -6813,      0,   6813,  13328,  19260,
     24351,  28377,  31163,  32587,  32587,  31163,
};
/* 0.6226*f_x10 的 Q15 值（f_x10=500 → 311，50 Hz 每拍 0.0095 满量程）。 */
#define DTC_FLUX_STEP_SCALE_Q15(f_x10)  ((uint32_t)(6226U * (uint32_t)(f_x10)) / 10000U)

typedef struct {
/* 32 位算术状态前置以保持 Cortex-M3 对齐 */
    uint32_t phase_q32;
    uint32_t phase_step_q32;
    int32_t virtual_flux_alpha_norm_q15;
    int32_t virtual_flux_beta_norm_q15;
    DTCConfig_t config;
    uint16_t frequency_x10;              /* DTC 上限 400.0 Hz */
    uint16_t modulation_ratio_milli;     /* 滤波后调制比 0..2000 */
    uint16_t target_modulation_ratio_milli; /* 最新指令值 */
    uint16_t active_fold_angle_mdeg;
    uint16_t active_flux_radius_norm_x1000;
    /* 切向误差积分 (e.T)/|T|，Q15×拍；|T| 为本拍参考轨迹实际增量，与频率无关。
       达到 ±阈值时翻转有源/零矢量并清零。 */
    int64_t loop_integral_q15;
    int32_t prev_ref_alpha_q15;          /* 上一参考磁链，用于切向 */
    int32_t prev_ref_beta_q15;
    uint8_t subinterval;                 /* 子区间 1..per_side */
    uint8_t previous_subinterval;        /* 上一子区间 */
    uint8_t flux_sector;                 /* 扇区 0..5 */
    uint8_t switch_state;
    volatile bool running;
    bool phase_reverse;
} DTC_State_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(DTC_State_t) <= 168U, "DTC_State_t RAM budget regression");
#endif

static DTC_State_t s_dtc;

static void reference_flux_at_phase(uint32_t phase_q32,
                                    int32_t *alpha_norm_q15,
                                    int32_t *beta_norm_q15,
                                    uint32_t *position_out,
                                    uint8_t *sector_out,
                                    uint8_t *subinterval_out);

static int32_t clamp_i64_to_i32(int64_t value)
{
    if (value > INT32_MAX) return INT32_MAX;
    if (value < INT32_MIN) return INT32_MIN;
    return (int32_t)value;
}

/* 质心四舍五入除法：c=0 时 98301/6 截断得 16383，最右顶点为 32768 溢出 int16_t；
 * 取整得 16384 避免回绕破坏轨迹。 */
static int32_t divide_round_nearest_i64(int64_t value, int64_t denom)
{
    int64_t half = denom / 2;
    if (value >= 0LL) return (int32_t)((value + half) / denom);
    return (int32_t)(-(((-value) + half) / denom));
}

/* 居中顶点饱和写入：方向表按 32767/32768 缩放，±32768 可达；饱和误差 ≤1 Q15。 */
static int16_t saturate_q15_to_i16(int32_t value)
{
    if (value > 32767L) return (int16_t)32767;
    if (value < -32768L) return (int16_t)(-32768);
    return (int16_t)value;
}

/* 整数平方根，仅在配置变更时调用。 */
static uint32_t isqrt_u64(uint64_t value)
{
    uint64_t bit = 1ULL << 62U;
    uint64_t result = 0ULL;
    while (bit > value) bit >>= 2U;
    while (bit != 0ULL) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1U) + bit;
        } else {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return (uint32_t)result;
}

/* ISR 用 32 位版本：tangent_sq 为 Q30，合法参数内远小于 2^32，16 次迭代足够。 */
static uint32_t isqrt_u32(uint32_t value)
{
    uint32_t bit = 1UL << 30U;
    uint32_t result = 0UL;
    while (bit > value) bit >>= 2U;
    while (bit != 0UL) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1U) + bit;
        } else {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return result;
}

/* 12c+6 族段宽：每扇区相位预算 60000 mdeg，
 *   straight_w = 60000 - 2c*fold_w
 * 18 边形 FOLD=10° → 10/40/10；折段宽上限 30000/c 保证直段不为 0。
 * c=0 为六边形：单条 60° 边，无折段。POLYGON_K = 1 - FOLD/60°。 */
static void segment_widths(uint16_t fold_mdeg, uint8_t folds,
                           uint32_t *fold_width, uint32_t *straight_width)
{
    uint32_t c;
    uint32_t limit;
    uint32_t delta;

    if (folds == 0U) {
        *fold_width = 0U;
        *straight_width = 60000U;
        return;
    }
    c = (uint32_t)folds;
    limit = 30000U / c;
    delta = (uint32_t)fold_mdeg;
    if (delta > limit) delta = limit;
    if (delta == 0U) delta = 1U;
    *fold_width = delta;
    /* 钳位后 2c*delta <= 60000，无下溢。 */
    *straight_width = 60000U - 2U * c * delta;
}

/* 12c+6 矢量偏移，由 psi_s=∫u_s dt 推导；每扇区 2c+1 子段，
 * 相对 V_(s+5) 偏移仅 -1/0/+1（60° 为单位）：
 *   j<c: (c-j) 为奇取 -1 否则 0；j==c: 0；j>c: (j-c) 为奇取 +1 否则 0。
 * 相邻方向差 ±60°，闭合轨迹含 6c 个凹折角。与 PC/dtc_geometry.py 一致。 */
static void build_fold_pattern(uint8_t c)
{
    uint8_t j;
    uint8_t i;

    for (j = 0U; j < c; ++j) {
        s_vector_offset[j] = (int8_t)((((c - j) & 1U) != 0U) ? -1 : 0);
    }
    s_vector_offset[c] = 0;
    for (i = 1U; i <= c; ++i) {
        s_vector_offset[c + i] = (int8_t)(((i & 1U) != 0U) ? 1 : 0);
    }
}

/* 两段共用的段几何，sector/j 增量推进无运行期除法：
 *   vector(sector,j) = (sector + 5 + s_vector_offset[j]) mod 6
 * j==c 为长直段，其余为宽 fold_w 的短折段；c=0 为六边形。 */
static uint32_t segment_at(uint8_t sector, uint8_t j, uint8_t per_side,
                           uint32_t fold_w, uint32_t straight_w,
                           uint8_t *vector)
{
    uint8_t c = (uint8_t)((per_side - 1U) / 2U);   /* 六边形每顶点的折数 */
    if (c == 0U) {
        *vector = (uint8_t)((sector + 4U) % 6U);
    } else {
        int32_t off = (int32_t)sector + 5 + (int32_t)s_vector_offset[j];
        *vector = (uint8_t)((off % 6 + 6) % 6);
    }
    if (j == c) return straight_w;
    return fold_w;
}

/* 将 12c+6 折角六边形写入运行期表：顶点用 ISR 同款方向表在 Q15 累加。
 * 两遍（质心、写入）无需临时数组，避免 Cortex-M3 1.5 KiB 栈溢出。 */
static bool build_geometry(uint16_t fold_mdeg, uint8_t folds)
{
    uint8_t per_side = (uint8_t)(2U * folds + 1U);
    uint8_t total = (uint8_t)(6U * per_side);
    uint32_t fold_w;
    uint32_t straight_w;
    int32_t cursor_x = 0;
    int32_t cursor_y = 0;
    int64_t sum_x = 0LL;
    int64_t sum_y = 0LL;
    int32_t center_x;
    int32_t center_y;
    uint8_t sector;
    uint8_t j;

    if (folds > DTC_MAX_FOLDS) return false;
    if (folds != 0U &&
        (fold_mdeg < DTC_MIN_FOLD_MDEG || fold_mdeg > DTC_MAX_FOLD_MDEG)) {
        return false;
    }
    segment_widths(fold_mdeg, folds, &fold_w, &straight_w);
    /* 2c 折段须容于 60° 扇区，c 越大允许 FOLD 越小；超限则拒绝而不改形。 */
    if (folds != 0U &&
        (2U * (uint32_t)folds) * (uint32_t)fold_mdeg >= 60000U) return false;
    if (straight_w == 0U || (folds != 0U && fold_w == 0U)) return false;
    if (total > DTC_VERTEX_MAX) return false;

    /* 按切换规则求各子段矢量，须在两遍读取 segment_at() 之前完成。 */
    if (folds != 0U) build_fold_pattern(folds);

    /* 第一遍：未居中顶点游走的质心。 */
    sector = 0U; j = 0U;
    for (uint8_t i = 0U; i < total; ++i) {
        uint8_t vector;
        uint32_t width = segment_at(sector, j, per_side, fold_w, straight_w, &vector);
        sum_x += cursor_x;
        sum_y += cursor_y;
        cursor_x += ((int32_t)s_vector_direction_alpha_q15[vector] *
                     (int32_t)width) / 60000;
        cursor_y += ((int32_t)s_vector_direction_beta_q15[vector] *
                     (int32_t)width) / 60000;
        if (++j == per_side) { j = 0U; ++sector; }
    }
    center_x = divide_round_nearest_i64(sum_x, (int64_t)total);
    center_y = divide_round_nearest_i64(sum_y, (int64_t)total);

    /* 第二遍：写入。参数校验已保证轨迹可表示，此遍不会失败或写半张表。 */
    cursor_x = 0; cursor_y = 0; sector = 0U; j = 0U;
    for (uint8_t i = 0U; i < total; ++i) {
        uint8_t vector;
        uint32_t width = segment_at(sector, j, per_side, fold_w, straight_w, &vector);
        s_vertex_x_q15[i] = saturate_q15_to_i16(cursor_x - center_x);
        s_vertex_y_q15[i] = saturate_q15_to_i16(cursor_y - center_y);
        s_segment_vector[i] = vector;
        cursor_x += ((int32_t)s_vector_direction_alpha_q15[vector] *
                     (int32_t)width) / 60000;
        cursor_y += ((int32_t)s_vector_direction_beta_q15[vector] *
                     (int32_t)width) / 60000;
        if (++j == per_side) { j = 0U; ++sector; }
    }
    s_vertex_count = total;
    s_per_side = per_side;
    s_center_index = (uint8_t)((per_side - 1U) / 2U);
    return true;
}

/* 安装圆形参考表：单位圆 30 等分点直接写入运行期顶点表。
 * 每 60° 扇区 5 段等宽，无直段/折段之分；段矢量取该段弦方向
 * 点积最大的有效矢量，供滞环在落后时推进磁链。 */
static bool build_circle_geometry(void)
{
    uint8_t i;
    uint8_t v;

    for (i = 0U; i < DTC_CIRCLE_VERTEX_COUNT; ++i) {
        uint8_t next = (uint8_t)((i + 1U) % DTC_CIRCLE_VERTEX_COUNT);
        int32_t dx = (int32_t)s_circle_x_q15[next] - s_circle_x_q15[i];
        int32_t dy = (int32_t)s_circle_y_q15[next] - s_circle_y_q15[i];
        int64_t best_dot = 0;
        uint8_t best = 0U;

        s_vertex_x_q15[i] = s_circle_x_q15[i];
        s_vertex_y_q15[i] = s_circle_y_q15[i];
        for (v = 0U; v < DTC_ACTIVE_VECTOR_COUNT; ++v) {
            int64_t dot = (int64_t)dx * s_vector_direction_alpha_q15[v] +
                          (int64_t)dy * s_vector_direction_beta_q15[v];
            if (dot > best_dot) {
                best_dot = dot;
                best = v;
            }
        }
        s_segment_vector[i] = best;
    }
    s_vertex_count = DTC_CIRCLE_VERTEX_COUNT;
    s_per_side = DTC_CIRCLE_SEGMENTS_PER_SIDE;
    s_center_index = 0xFFU;
    s_fold_width_mdeg = DTC_CIRCLE_SEG_WIDTH_MDEG;
    s_straight_width_mdeg = DTC_CIRCLE_SEG_WIDTH_MDEG;
    s_fold_inverse_q32 = (uint32_t)((1ULL << 32U) / DTC_CIRCLE_SEG_WIDTH_MDEG);
    s_straight_inverse_q32 = s_fold_inverse_q32;
    return true;
}

/* psi_th / psi_thz：两类对称边长取均值。 */
static bool build_flux_threshold_parameters(uint8_t count, uint8_t per_side)
{
    uint64_t fold_sum = 0ULL;
    uint64_t main_sum = 0ULL;
    uint64_t perimeter = 0ULL;
    uint32_t fold_count = 0U;
    uint32_t main_count = 0U;

    for (uint8_t segment = 0U; segment < count; ++segment) {
        uint8_t next = (uint8_t)((segment + 1U) % count);
        int32_t dx = (int32_t)s_vertex_x_q15[next] - s_vertex_x_q15[segment];
        int32_t dy = (int32_t)s_vertex_y_q15[next] - s_vertex_y_q15[segment];
        uint32_t length_q15 = isqrt_u64((uint64_t)((int64_t)dx * dx) +
                                        (uint64_t)((int64_t)dy * dy));
        perimeter += length_q15;
        if ((segment % per_side) == s_center_index) {
            main_sum += length_q15;
            ++main_count;
        } else {
            fold_sum += length_q15;
            ++fold_count;
        }
    }
    if (fold_count == 0U && main_count == 0U) return false;
    if (fold_count == 0U) {
        s_flux_threshold_fold_q15 = (uint32_t)(main_sum / main_count);
    } else {
        s_flux_threshold_fold_q15 =
            (uint32_t)((fold_sum + fold_count / 2U) / fold_count);
    }
    if (main_count == 0U) {
        s_flux_threshold_main_q15 = s_flux_threshold_fold_q15;
    } else {
        s_flux_threshold_main_q15 =
            (uint32_t)((main_sum + main_count / 2U) / main_count);
    }
    s_perimeter_q15 = (uint32_t)perimeter;
    return (s_flux_threshold_fold_q15 > 0U) &&
           (s_flux_threshold_main_q15 > 0U);
}

/* loopThreshold 仍是时间 (width_us/1e6)，积分器比较 (e.T)/|T|。
 * BASE 宽度由策略幂律频率曲线在活动段归一化（或固定值），经 M-power、
 * 低通/平滑/延迟后每拍斜率限幅。 */
static uint16_t s_loop_update_ticks;
static uint16_t s_loop_update_counter;
static uint16_t s_loop_delay_ticks;
static uint16_t s_loop_delay_left;
static uint16_t s_loop_prev_frequency_x10;
static uint16_t s_loop_prev_ratio_milli;
static uint32_t s_loop_lpf_alpha_q15;
static uint32_t s_loop_width_x1000;          /* 保持 BASE，尚未乘调制比 */
static uint32_t s_loop_width_pending_x1000;

/* TIM3 时基由实时时钟树解析；解析前两值保持 1，保证除数为有限值。 */
static uint16_t s_dtc_tim3_arr = 1U;
static uint32_t s_dtc_tick_ns = 1U;
/* loopThreshold 换算系数：round(32768 * 2^20 / tick_ns)，仅在时基解析时算一次，
 * ISR 内只用一次 32x32 乘法移位，避免 64 位软件除法。 */
static uint32_t s_loop_width_to_q15_q20;

static void dtc_tim3_timing_resolve(void)
{
    uint32_t tim3_hz = TimingClock_TIM3Hz();
    uint32_t divider;

    if (tim3_hz == 0U) {
        s_dtc_tim3_arr = 1U;
        s_dtc_tick_ns = 1U;
        s_loop_width_to_q15_q20 = 0U;
        return;
    }
    divider = (tim3_hz + (DTC_CONTROL_HZ / 2U)) / DTC_CONTROL_HZ;
    if (divider < 2U) divider = 2U;
    if (divider > 65536U) divider = 65536U;

    s_dtc_tim3_arr = (uint16_t)(divider - 1U);
    s_dtc_tick_ns = (uint32_t)(((uint64_t)divider * 1000000000ULL) / tim3_hz);
    if (s_dtc_tick_ns == 0U) s_dtc_tick_ns = 1U;
    s_loop_width_to_q15_q20 = (uint32_t)(
        ((uint64_t)(uint32_t)DTC_NORM_Q15_ONE << 20U) /
        (uint64_t)s_dtc_tick_ns);
}

static uint32_t width_to_threshold_q15(uint32_t width_x1000)
{
    /* 阈值 = width_x1000 * 32768 / tick_ns；改写成 Q20 定点乘法后右移，
     * 四舍五入，结果恒大于 0。 */
    uint64_t scaled = ((uint64_t)width_x1000 *
                       (uint64_t)s_loop_width_to_q15_q20) + (1ULL << 19U);
    uint32_t threshold = (uint32_t)(scaled >> 20U);
    return (threshold < (uint32_t)DTC_LOOP_THRESHOLD_MIN_Q15) ?
           (uint32_t)DTC_LOOP_THRESHOLD_MIN_Q15 : threshold;
}

/* 曲线节点对：偶数位为频率 ×0.1 Hz，奇数位为环宽 ×0.01 µs。 */
#define DTC_CURVE_FREQ(i)  s_adv[DTC_ADV_CURVE_FIRST + (uint8_t)((i) * DTC_CURVE_STRIDE)]
#define DTC_CURVE_WIDTH(i) s_adv[DTC_ADV_CURVE_FIRST + (uint8_t)((i) * DTC_CURVE_STRIDE + 1U)]

/* 有符号定点乘并右移：乘数归一化防 32 位溢出，无 64 位除法。 */
static int32_t curve_mul_shift(int32_t a, uint32_t b, uint8_t shift)
{
    uint32_t ua = (a < 0) ? (uint32_t)(-a) : (uint32_t)a;
    int32_t result;

    while (ua != 0U && b > (UINT32_MAX / ua)) {
        ua >>= 1U;
        b >>= 1U;
        if (shift > 0U) shift--;
        else return (a < 0) ? INT32_MIN : INT32_MAX;
    }
    result = (int32_t)((ua * b) >> shift);
    return (a < 0) ? -result : result;
}

/* 命令上下文调用：按频率升序排列 17 对节点并合并同频节点，
 * 保证插值区间频率严格递增（同频保留最后一次写入的环宽）。 */
static void dtc_curve_normalize(void)
{
    uint8_t i, j, k;

    for (i = 1U; i < DTC_CURVE_POINTS; ++i) {
        uint16_t f = DTC_CURVE_FREQ(i);
        uint16_t w = DTC_CURVE_WIDTH(i);
        j = i;
        while (j > 0U && DTC_CURVE_FREQ(j - 1U) > f) {
            DTC_CURVE_FREQ(j) = DTC_CURVE_FREQ(j - 1U);
            DTC_CURVE_WIDTH(j) = DTC_CURVE_WIDTH(j - 1U);
            --j;
        }
        DTC_CURVE_FREQ(j) = f;
        DTC_CURVE_WIDTH(j) = w;
    }
    k = 1U;
    for (i = 1U; i < DTC_CURVE_POINTS; ++i) {
        if (DTC_CURVE_FREQ(i) == DTC_CURVE_FREQ(k - 1U)) {
            DTC_CURVE_WIDTH(k - 1U) = DTC_CURVE_WIDTH(i);
        } else {
            DTC_CURVE_FREQ(k) = DTC_CURVE_FREQ(i);
            DTC_CURVE_WIDTH(k) = DTC_CURVE_WIDTH(i);
            ++k;
        }
    }
    for (i = k; i < DTC_CURVE_POINTS; ++i) {
        DTC_CURVE_FREQ(i) = 65535U;
        DTC_CURVE_WIDTH(i) = DTC_CURVE_WIDTH(k - 1U);
    }
}

/* 非等距中心差分切线（对归一化区间参数 t 的斜率，单位 0.001 µs/t）。
 * 端点用单侧差分；切线限幅到 ±3×本区间宽度差，避免非等距节点过冲，
 * 平坦区间切线归零，使曲线 C1 光滑且保持单调过渡。 */
static int32_t curve_tangent_x1000(uint8_t i, uint32_t h, int32_t dw)
{
    int32_t tangent = dw;
    int32_t limit;

    if (i > 0U && i + 1U < DTC_CURVE_POINTS &&
        DTC_CURVE_FREQ(i + 1U) > DTC_CURVE_FREQ(i - 1U)) {
        int32_t dw_span = ((int32_t)DTC_CURVE_WIDTH(i + 1U) -
                           (int32_t)DTC_CURVE_WIDTH(i - 1U)) * 10;
        uint32_t df_span = (uint32_t)DTC_CURVE_FREQ(i + 1U) -
                           (uint32_t)DTC_CURVE_FREQ(i - 1U);
        int32_t slope_q11 = (dw_span * 2048) / (int32_t)df_span;
        tangent = curve_mul_shift(slope_q11, h, 11U);
    }
    limit = 3 * (dw >= 0 ? dw : -dw);
    if (tangent > limit) tangent = limit;
    if (tangent < -limit) tangent = -limit;
    return tangent;
}

/* 唯一环宽来源：按当前基波频率在 (频率, 环宽) 节点间做三次 Hermite 插值，
 * 光滑且过节点；高于最高节点或低于最低节点时钳位端点。
 * 全程定点运算，仅用 32 位硬件除法。 */
static uint32_t loop_width_target_x1000(void)
{
    uint32_t f = s_dtc.frequency_x10;
    uint8_t last = DTC_CURVE_POINTS - 1U;
    uint8_t i;
    uint32_t h, frac;
    int32_t t_q11, t2, t3, h00, h10, h01, h11;
    int32_t w0, w1, dw, d0, d1;
    int64_t acc;

    if (f <= DTC_CURVE_FREQ(0)) return (uint32_t)DTC_CURVE_WIDTH(0) * 10U;
    if (f >= DTC_CURVE_FREQ(last)) return (uint32_t)DTC_CURVE_WIDTH(last) * 10U;

    for (i = 0U; i < last; ++i) {
        if (f <= DTC_CURVE_FREQ(i + 1U)) break;
    }
    h = (uint32_t)DTC_CURVE_FREQ(i + 1U) - (uint32_t)DTC_CURVE_FREQ(i);
    if (h == 0U) return (uint32_t)DTC_CURVE_WIDTH(i + 1U) * 10U;
    frac = f - (uint32_t)DTC_CURVE_FREQ(i);
    t_q11 = (int32_t)(((frac * 2048U) + (h / 2U)) / h);
    if (t_q11 > 2048) t_q11 = 2048;
    t2 = (t_q11 * t_q11) >> 11U;
    t3 = (t2 * t_q11) >> 11U;
    h00 = 2 * t3 - 3 * t2 + 2048;
    h10 = t3 - 2 * t2 + t_q11;
    h01 = -2 * t3 + 3 * t2;
    h11 = t3 - t2;

    w0 = (int32_t)DTC_CURVE_WIDTH(i) * 10;
    w1 = (int32_t)DTC_CURVE_WIDTH(i + 1U) * 10;
    dw = w1 - w0;
    d0 = curve_tangent_x1000(i, h, dw);
    d1 = curve_tangent_x1000((uint8_t)(i + 1U), h, dw);

    acc = (int64_t)w0 * h00 + (int64_t)d0 * h10 +
          (int64_t)w1 * h01 + (int64_t)d1 * h11;
    acc = (acc + 1024) >> 11U;
    if (acc < 10) acc = 10;
    if (acc > 600000) acc = 600000;
    return (uint32_t)acc;
}

/* 滞环阈值只由曲线环宽决定，曲线上的 µs 数值即实际环宽，
 * 音调随频率的变化由该曲线决定。 */
static void refresh_loop_threshold(void)
{
    s_loop_threshold_q15 = width_to_threshold_q15(s_loop_width_x1000);
}

static void apply_loop_width(uint32_t base_x1000)
{
    /* 二阶环宽平滑：按每次更新的相对步长限幅；首次提交直接写入。 */
    uint32_t current = s_loop_width_x1000;
    uint32_t step;
    if (current != 0U) {
        step = (current * (uint32_t)s_adv[DTC_ADV_WIDTH_SLEW]) / 1000U;
        if (step == 0U) step = 1U;
        if (base_x1000 > current + step) base_x1000 = current + step;
        else if (base_x1000 + step < current) base_x1000 = current - step;
    }
    s_loop_width_x1000 = base_x1000;
    refresh_loop_threshold();
}

/* 在指令/几何重建时调用，不在 ISR 热路径。 */
static void update_loop_threshold(void)
{
    const DTCConfig_t *cfg = &s_dtc.config;
    uint16_t ups = cfg->ref[DTC_P_UPDATES];
    uint32_t target;

    if (ups == 0U) ups = 4U;
    if (ups > 100U) ups = 100U;
    s_loop_update_ticks = (uint16_t)(DTC_CONTROL_HZ / ups);
    if (s_loop_update_ticks == 0U) s_loop_update_ticks = 1U;
    s_loop_delay_ticks = (uint16_t)(((uint32_t)cfg->ref[DTC_P_DELAY_MS] *
                                      DTC_CONTROL_HZ) / 1000U);
    /* alpha = dt/(tau+dt)，dt=1/ups [s]，tau=lowpass_ms/1000 [s]。 */
    s_loop_lpf_alpha_q15 = (uint32_t)((1000UL * DTC_NORM_Q15_ONE) /
        ((uint32_t)cfg->ref[DTC_P_LOWPASS_MS] * ups + 1000U));
    if (s_loop_lpf_alpha_q15 > (uint32_t)DTC_NORM_Q15_ONE)
        s_loop_lpf_alpha_q15 = (uint32_t)DTC_NORM_Q15_ONE;
    s_loop_update_counter = 0U;
    s_loop_delay_left = 0U;
    s_loop_prev_frequency_x10 = s_dtc.frequency_x10;
    s_loop_prev_ratio_milli = s_dtc.modulation_ratio_milli;
    target = loop_width_target_x1000();
    s_loop_width_pending_x1000 = target;
    apply_loop_width(target);
}

/* DTCADV 曲线节点变更后立即刷新运行中的环宽与阈值；命令上下文调用，
 * 短临界区内完成，不改变控制拍与滞环判决逻辑。 */
static void dtc_refresh_curve_width(void)
{
    uint32_t pm;
    uint32_t target;

    if (!s_dtc.running) return;
    pm = __get_PRIMASK();
    __disable_irq();
    target = loop_width_target_x1000();
    s_loop_width_x1000 = target;
    s_loop_width_pending_x1000 = target;
    s_loop_delay_left = 0U;
    refresh_loop_threshold();
    __set_PRIMASK(pm);
}

/* 每控制拍调用一次；sample-hold 稳态仅一次比较，曲线采样/LPF/延迟按计划更新。 */
static void service_loop_width_scheduler(void)
{
    const DTCConfig_t *cfg = &s_dtc.config;
    uint8_t flags = cfg->flags;
    uint32_t target;
    uint8_t trigger;

    if (s_loop_delay_left > 0U && --s_loop_delay_left == 0U)
        apply_loop_width(s_loop_width_pending_x1000);
    if ((flags & DTC_CFG_SAMPLE_HOLD) == 0U) {
        /* 无保持：曲线环宽每拍重采样。 */
        apply_loop_width(loop_width_target_x1000());
        return;
    }
    if (++s_loop_update_counter < s_loop_update_ticks) return;
    s_loop_update_counter = 0U;

    target = loop_width_target_x1000();
    if ((flags & (DTC_CFG_LOW_PASS | DTC_CFG_SMOOTHING)) != 0U) {
        int64_t diff = (int64_t)target - (int64_t)s_loop_width_x1000;
        int64_t step = (diff * (int64_t)s_loop_lpf_alpha_q15) /
                       DTC_NORM_Q15_ONE;
        if ((flags & DTC_CFG_SMOOTHING) != 0U) step += step / 2;
        target = (uint32_t)((int64_t)s_loop_width_x1000 + step);
    }
    /* DTCDelayMode_t 兼作触发掩码：FREQUENCY=bit0, MODULATION=bit1。 */
    trigger = 0U;
    if (s_loop_prev_frequency_x10 != s_dtc.frequency_x10) trigger |= 1U;
    if (s_loop_prev_ratio_milli != s_dtc.modulation_ratio_milli) trigger |= 2U;
    s_loop_prev_frequency_x10 = s_dtc.frequency_x10;
    s_loop_prev_ratio_milli = s_dtc.modulation_ratio_milli;
    if ((flags & DTC_CFG_VARIABLE_DELAY) != 0U &&
        (cfg->delay_mode & trigger) != 0U && s_loop_delay_ticks > 0U &&
        target != s_loop_width_x1000) {
        s_loop_width_pending_x1000 = target;
        s_loop_delay_left = s_loop_delay_ticks;
    } else {
        apply_loop_width(target);
    }
}

static void update_geometry_reciprocals(uint16_t fold_mdeg, uint8_t per_side)
{
    uint32_t fold_w;
    uint32_t straight_w;
/* 按 uint16_t* 传入，不按 uint32_t* 传入。 */
    segment_widths(fold_mdeg, (uint8_t)((per_side - 1U) / 2U),
                   &fold_w, &straight_w);
    s_fold_width_mdeg = (uint16_t)fold_w;
    s_straight_width_mdeg = (uint16_t)straight_w;
    s_fold_inverse_q32 = (fold_w == 0U) ? 0U :
        (uint32_t)((1ULL << 32U) / fold_w);
    s_straight_inverse_q32 = (straight_w == 0U) ? 0U :
        (uint32_t)((1ULL << 32U) / straight_w);
}

static uint16_t slew_u16_1_over_64(uint16_t current, uint16_t target)
{
    int32_t error = (int32_t)target - (int32_t)current;
    if (error != 0) {
        int32_t step = error / 64L;
        if (step == 0L) step = (error > 0L) ? 1L : -1L;
        current = (uint16_t)((int32_t)current + step);
    }
    return current;
}

static void update_dynamic_targets(void)
{
    s_dtc.modulation_ratio_milli = slew_u16_1_over_64(
        s_dtc.modulation_ratio_milli, s_dtc.target_modulation_ratio_milli);
}

/* 由指令相位推导 (sector,subinterval)，不用积分磁链：相位单调，每拍最多跨
 * 一个子段边界。18 边形按 FOLD/(60-2FOLD)/FOLD 划分，子区间 1..per_side。 */
static void region_from_phase(uint32_t phase_q32, uint8_t *sector,
                              uint8_t *subinterval)
{
    uint64_t sector_phase = (uint64_t)phase_q32 * 6ULL;
    uint32_t within = (uint32_t)sector_phase;
    uint32_t angle_mdeg = (uint32_t)(((uint64_t)within * 60000ULL) >> 32U);
    uint32_t accumulated = 0U;
    uint8_t sub = s_per_side;

    *sector = (uint8_t)(sector_phase >> 32U);
    for (uint8_t j = 0U; j < s_per_side; ++j) {
        uint32_t width = (j == s_center_index) ? s_straight_width_mdeg
                                              : s_fold_width_mdeg;
        if (angle_mdeg < accumulated + width) {
            sub = (uint8_t)(j + 1U);
            break;
        }
        accumulated += width;
    }
    *subinterval = sub;
}

/* 子段有源矢量：s_segment_vector[] 由 build_fold_pattern 生成。 */
static uint8_t active_vector_for_region(uint8_t sector, uint8_t subinterval)
{
    uint16_t vertex = (uint16_t)sector * (uint16_t)s_per_side +
                      (uint16_t)(subinterval - 1U);
    uint8_t vector_index;

    if (vertex >= s_vertex_count) vertex = 0U;
    vector_index = s_segment_vector[vertex];
    if (s_dtc.phase_reverse) {
        vector_index = (uint8_t)((vector_index + 3U) % DTC_ACTIVE_VECTOR_COUNT);
    }
    return vector_index;
}

/* 零矢量取同时跳变最少者：置位两相的矢量（奇数项）配 111，其余配 000。 */
static uint8_t zero_state_for_active(uint8_t vector_index)
{
    return ((vector_index & 1U) != 0U) ? 0x07U : 0x00U;
}

/* 滞环判决：
 *   T = reference(t)-reference(t-1)，e = 积分磁链 - 参考
 *   loopIntegral += (e.T)/|T|，Q15×拍
 * |loopIntegral| >= 阈值时翻转（超前→零矢量，滞后→有源矢量）并清零；
 * 带内保持，子区间变化时强制有源矢量。每拍最多切换一次。 */
#define DTC_GATE_HOLD    0U
#define DTC_GATE_ZERO    1U
#define DTC_GATE_ACTIVE  2U

static uint8_t advance_gate(int32_t reference_alpha_q15,
                            int32_t reference_beta_q15,
                            uint8_t subinterval)
{
    int32_t err_alpha_q15 = s_dtc.virtual_flux_alpha_norm_q15 - reference_alpha_q15;
    int32_t err_beta_q15  = s_dtc.virtual_flux_beta_norm_q15  - reference_beta_q15;
    int32_t tan_alpha_q15 = reference_alpha_q15 - s_dtc.prev_ref_alpha_q15;
    int32_t tan_beta_q15  = reference_beta_q15  - s_dtc.prev_ref_beta_q15;
    int64_t tangent_sq;
    uint32_t tangent_mag_q15;
    int64_t dot;
    int32_t dot_q15;
    int64_t integral;

    s_dtc.prev_ref_alpha_q15 = reference_alpha_q15;
    s_dtc.prev_ref_beta_q15  = reference_beta_q15;

    tangent_sq = (int64_t)tan_alpha_q15 * tan_alpha_q15 +
                 (int64_t)tan_beta_q15  * tan_beta_q15;      /* Q30 */

    /* 参考近似静止时 |T| 无方向，本拍不累加。 */
    if (tangent_sq >= ((int64_t)1 << 6)) {
        /* sqrt(Q30)=Q15；越界半径下饱和根仍单调。 */
        tangent_mag_q15 = isqrt_u32((uint32_t)((tangent_sq > (int64_t)UINT32_MAX) ?
                                               (int64_t)UINT32_MAX : tangent_sq));
        if (tangent_mag_q15 != 0U) {
            dot = (int64_t)err_alpha_q15 * tan_alpha_q15 +
                  (int64_t)err_beta_q15  * tan_beta_q15;     /* Q30 */
            /* 商为 Q15，可达状态两因子均在 32 位内，用 32 位除法；饱和仅防瞬态。 */
            if (dot > (int64_t)INT32_MAX) dot_q15 = INT32_MAX;
            else if (dot < (int64_t)INT32_MIN) dot_q15 = INT32_MIN;
            else dot_q15 = (int32_t)dot;
            s_dtc.loop_integral_q15 += dot_q15 / (int32_t)tangent_mag_q15;
        }
    }

    integral = s_dtc.loop_integral_q15;
    if (integral < 0LL) integral = -integral;
    if (integral >= (int64_t)s_loop_threshold_q15) {
        uint8_t decision = (s_dtc.loop_integral_q15 > 0LL) ?
                           (uint8_t)DTC_GATE_ZERO : (uint8_t)DTC_GATE_ACTIVE;
        s_dtc.loop_integral_q15 = 0LL;
        return decision; /* 超前置零矢量，滞后置有源矢量 */
    }
    if (s_dtc.previous_subinterval != subinterval) {
        s_dtc.previous_subinterval = subinterval;
        return (uint8_t)DTC_GATE_ACTIVE;
    }
    return (uint8_t)DTC_GATE_HOLD;
}

/* DTC 分流采样：
 *   触发源 = 软件启动（DTC 无固定占空比，TIM1_CC4 落在基波任意相位）；
 *   DTC_StartAtPhase -> ADC_MeasurementUseCarrierTrigger(false)。
 *   采样率 = 44100 / DTC_SAMPLE_DECIMATION(8) = 5.5 kHz，逐拍请求，
 *   不依赖换向事件（多边形顶点附近矢量保持多拍）。
 *   有效帧条件：至少两个下桥导通。
 *   下桥掩码 = ~state & 0x07：000 三相导通，单上桥两相，双上桥一相。
 *   两相电流足够：第三相由 Iu + Iv + Iw = 0 推出。
 *   重试条件：换向消隐窗口、可用分流 < 2（111 为 0）；
 *   ADC_MeasurementRequestInjected() 在上一结果未读时不启动新序列。 */
#define DTC_SAMPLE_DECIMATION  8U
static uint8_t s_sample_div;

static uint8_t dtc_low_shunt_mask(uint8_t state)
{
    return (uint8_t)(~state & 0x07U);
}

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
    if (dtc_shunt_count(dtc_low_shunt_mask(s_dtc.switch_state)) < 2U) return;
    if (ADC_MeasurementRequestInjected()) s_sample_div = 0U;
}

static void set_output_state(uint8_t state, bool force)
{
    uint32_t ccmr1;
    uint32_t ccmr2;

    state &= 0x07U;
    if (state == s_dtc.switch_state) return;
    /* 开关频率上限：拒绝同一拍内第二次换向，避开音频近奈奎斯特区。 */
    if (!force &&
        (uint32_t)(s_tick_count - s_last_switch_tick) <
        (uint32_t)s_adv[DTC_ADV_MIN_SWITCH_TICKS]) return;
    s_last_switch_tick = s_tick_count;

    ccmr1 = TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    ccmr2 = TIM1->CCMR2 & ~TIM_CCMR2_OC3M;
    ccmr1 |= (state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;
    ccmr1 |= (state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) : (DTC_FORCE_INACTIVE << 8U);
    ccmr2 |= (state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;

    TIM1->CCMR1 = ccmr1;
    TIM1->CCMR2 = ccmr2;
    TIM1->EGR = TIM_EGR_COMG;
    /* 换向消隐：丢弃该边沿后消隐窗内的采样，DTC 异步于载波，需上报边沿。 */
    ADC_MeasurementNotifySwitchEdge();
    s_dtc.switch_state = state;
}

static int32_t s_flux_step_a;
static int32_t s_flux_step_b;
static uint8_t s_flux_step_state = 0xFFU;
static int32_t s_flux_step_gain = -1;
static int32_t s_flux_step_scale = -1;

/* DTC 无占空比，采样以换向边沿为时基（载波比较会混叠）。
 * 换向一拍后采样，按 DTC_SAMPLE_DECIMATION 分频；换向事件由 set_output_state 上报。 */

static void integrate_virtual_flux(void)
{
    uint8_t state = s_dtc.switch_state;
    uint8_t mode = (uint8_t)s_adv[DTC_ADV_FLUX_STEP_MODE];
    int32_t gain_q15 = (int32_t)DTC_NORM_Q15_ONE;
    int32_t scale_q15;
    if (state == 0U || state == 7U) return;

    if (mode == 1U || mode == 2U) {
        gain_q15 = (int32_t)(((uint32_t)s_dtc.modulation_ratio_milli *
                              (uint32_t)DTC_NORM_Q15_ONE) / 1000U);
        if (mode == 2U && s_dtc.frequency_x10 < 500U) {
            /* 32 位常数除法（/500 由编译器化为乘移位）：gain<=65536、
             * freq<500，乘积在 32 位内，不在每拍 ISR 中调用 64 位软件除法。 */
            gain_q15 = ((int32_t)gain_q15 *
                        (int32_t)s_dtc.frequency_x10) / 500;
        }
    }
    /* 32 位常数除法（/1000 由编译器化为乘移位）：gain<=65536、步进增益
     * <=4000，乘积 < 2^31，满足 32 位内四舍五入。 */
    gain_q15 = ((int32_t)gain_q15 *
                (int32_t)s_adv[DTC_ADV_FLUX_STEP_GAIN] + 500) / 1000;
    if (gain_q15 > 131072L) gain_q15 = 131072L;

    /* 每拍 dtheta 折算为参考同单位的 Q15 步长，只在指令频率变化时重算。 */
    scale_q15 = (int32_t)DTC_FLUX_STEP_SCALE_Q15(s_dtc.frequency_x10);

    /* 状态/增益变化时才解析方向与缩放，避免每拍扫描。 */
    if (state != s_flux_step_state || gain_q15 != s_flux_step_gain ||
        scale_q15 != s_flux_step_scale) {
        int32_t da = 0;
        int32_t db = 0;
        int32_t scale_gain = (int32_t)(((int64_t)scale_q15 * gain_q15) >> 15);
        for (uint8_t index = 0U; index < DTC_ACTIVE_VECTOR_COUNT; ++index) {
            if (s_active_states[index] == state) {
                da = ((int32_t)s_vector_direction_alpha_q15[index] * scale_gain) >> 15;
                db = ((int32_t)s_vector_direction_beta_q15[index] * scale_gain) >> 15;
                break;
            }
        }
        s_flux_step_a = da;
        s_flux_step_b = db;
        s_flux_step_state = state;
        s_flux_step_gain = gain_q15;
        s_flux_step_scale = scale_q15;
    }
    s_dtc.virtual_flux_alpha_norm_q15 = clamp_i64_to_i32(
        (int64_t)s_dtc.virtual_flux_alpha_norm_q15 + s_flux_step_a);
    s_dtc.virtual_flux_beta_norm_q15 = clamp_i64_to_i32(
        (int64_t)s_dtc.virtual_flux_beta_norm_q15 + s_flux_step_b);
}

static int32_t s_ref_ax, s_ref_ay, s_ref_dx, s_ref_dy;
static uint8_t s_ref_cached_seg = 0xFFU;
static uint16_t s_ref_cached_ratio;
static uint32_t s_ref_cached_radius;

static void reference_flux_at_phase(uint32_t phase_q32,
                                    int32_t *alpha_norm_q15,
                                    int32_t *beta_norm_q15,
                                    uint32_t *position_out,
                                    uint8_t *sector_out,
                                    uint8_t *subinterval_out)
{
    uint64_t sector_phase = (uint64_t)phase_q32 * 6ULL;
    uint8_t group = (uint8_t)(sector_phase >> 32U); /* 0..5 */
    uint8_t segment = 0U;
    uint32_t position_q32 = 0U;
    uint8_t next;
    uint16_t ratio_milli = s_dtc.modulation_ratio_milli;
    uint32_t flux_radius_norm_q15 =
        ((uint32_t)s_dtc.active_flux_radius_norm_x1000 * (uint32_t)DTC_NORM_Q15_ONE) /
        DTC_NORM_RADIUS_SCALE;
    /* 同一 MI 对应与 APK 相同的磁链（见 DTC_REF_GAIN_Q15）。 */
    flux_radius_norm_q15 = (flux_radius_norm_q15 * (uint32_t)DTC_REF_GAIN_Q15) >> 15U;
    uint32_t within_sector_q32 = (uint32_t)sector_phase;
    uint32_t angle_in_sector_mdeg =
        (uint32_t)(((uint64_t)within_sector_q32 * 60000ULL) >> 32U);
    uint32_t accumulated = 0U;

    for (uint8_t j = 0U; j < s_per_side; ++j) {
        bool is_straight = (j == s_center_index);
        uint32_t width = is_straight ? s_straight_width_mdeg : s_fold_width_mdeg;
        uint32_t inverse = is_straight ? s_straight_inverse_q32 : s_fold_inverse_q32;
        if (angle_in_sector_mdeg < accumulated + width ||
            j == (uint8_t)(s_per_side - 1U)) {
            uint32_t offset = angle_in_sector_mdeg - accumulated;
            segment = (uint8_t)(group * s_per_side + j);
            position_q32 = (uint32_t)((uint64_t)offset * inverse);
            break;
        }
        accumulated += width;
    }
    next = (uint8_t)((segment + 1U) % s_vertex_count);
    if (position_out != NULL) *position_out = position_q32;
    /* 与 region_from_phase 同遍历，一次搜索同时给出扇区/子区间与参考点。 */
    if (sector_out != NULL) *sector_out = group;
    if (subinterval_out != NULL) {
        *subinterval_out = (uint8_t)(segment - group * s_per_side + 1U);
    }

    /* 段/比例/半径变化时才重算四个缩放段矢量，其余拍用缓存。 */
    if (segment != s_ref_cached_seg || ratio_milli != s_ref_cached_ratio ||
        flux_radius_norm_q15 != s_ref_cached_radius) {
        /* 顶点与半径均为 Q15，乘积 < 2^30，可用 32 位。 */
        int32_t base_ax = ((int32_t)s_vertex_x_q15[segment] *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_ay = ((int32_t)s_vertex_y_q15[segment] *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_dx = ((int32_t)(s_vertex_x_q15[next] - s_vertex_x_q15[segment]) *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_dy = ((int32_t)(s_vertex_y_q15[next] - s_vertex_y_q15[segment]) *
                           (int32_t)flux_radius_norm_q15) >> 15U;

        s_ref_ax = (base_ax * (int32_t)ratio_milli) / 1000;
        s_ref_ay = (base_ay * (int32_t)ratio_milli) / 1000;
        s_ref_dx = (base_dx * (int32_t)ratio_milli) / 1000;
        s_ref_dy = (base_dy * (int32_t)ratio_milli) / 1000;
        s_ref_cached_seg = segment;
        s_ref_cached_ratio = ratio_milli;
        s_ref_cached_radius = flux_radius_norm_q15;
    }

    *alpha_norm_q15 = clamp_i64_to_i32((int64_t)s_ref_ax +
                                       (((int64_t)s_ref_dx * position_q32) >> 32U));
    *beta_norm_q15 = clamp_i64_to_i32((int64_t)s_ref_ay +
                                      (((int64_t)s_ref_dy * position_q32) >> 32U));
}

/* 边数全频率以配置为准，不做频率/模式自动切换。 */
static uint8_t resolve_folds(const DTCConfig_t *cfg)
{
    return DTC_GEOM_FOLDS(cfg->geometry_version);
}

/* 几何签名：bit7=圆形，低 4 位=折数；用于判定是否需要重建顶点表。 */
static uint8_t geometry_signature(const DTCConfig_t *cfg)
{
    if (DTC_GEOM_IS_CIRCLE(cfg->geometry_version)) return 0x80U;
    return (uint8_t)(DTC_GEOM_FOLDS(cfg->geometry_version) & 0x0FU);
}

/* 安装新几何：先按类型构建并校验，关中断窗口内写一致的表并重置虚拟磁链。 */
static bool apply_geometry(const DTCConfig_t *cfg)
{
    uint32_t pm;
    uint8_t count;
    const uint8_t folds = (uint8_t)(DTC_GEOM_FOLDS(cfg->geometry_version) & 0x0FU);
    const bool circle = DTC_GEOM_IS_CIRCLE(cfg->geometry_version);

    pm = __get_PRIMASK();
    __disable_irq();
    /* 参数校验在写表前完成，被拒的 FOLD/c 不改变当前几何。 */
    if (circle) {
        if (!build_circle_geometry()) {
            __set_PRIMASK(pm);
            return false;
        }
    } else if (!build_geometry(cfg->fold_angle_mdeg, folds)) {
        __set_PRIMASK(pm);
        return false;
    }
    s_geometry_signature = geometry_signature(cfg);
    count = s_vertex_count;
    s_dtc.active_fold_angle_mdeg = cfg->fold_angle_mdeg;
    if (!circle) {
        update_geometry_reciprocals(cfg->fold_angle_mdeg, s_per_side);
    }
    if (!build_flux_threshold_parameters(count, s_per_side)) {
        __set_PRIMASK(pm);
        return false;
    }
    if (s_dtc.running) {
        int32_t alpha;
        int32_t beta;
        uint8_t sector;
        uint8_t subinterval;
        reference_flux_at_phase(s_dtc.phase_q32, &alpha, &beta, NULL, NULL, NULL);
        s_dtc.virtual_flux_alpha_norm_q15 = alpha;
        s_dtc.virtual_flux_beta_norm_q15 = beta;
        region_from_phase(s_dtc.phase_q32, &sector, &subinterval);
        s_dtc.flux_sector = sector;
        s_dtc.subinterval = subinterval;
        s_dtc.previous_subinterval = subinterval;
    }
    __set_PRIMASK(pm);
    update_loop_threshold();
    return true;
}

void DTC_Init(void)
{
    DTCConfig_t defaults; DTC_GetDefaultConfig(&defaults);
    DTC_AdvancedReset();
    /* TIM3 为 DTC 专用控制定时器，TIM2 留给开关角引擎；两者共用 APB1 时钟。 */
    __HAL_RCC_TIM3_CLK_ENABLE();
    /* 由实时时钟树解析 TIM3 周期/拍长，不使用常量。 */
    dtc_tim3_timing_resolve();
    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = 0U;
    s_handover_hold_ticks = 0U;
    s_dtc.running = false;
    s_dtc.frequency_x10 = 0U;
    s_dtc.modulation_ratio_milli = 1000U;
    s_dtc.target_modulation_ratio_milli = 1000U;
    s_dtc.loop_integral_q15 = 0LL;
    s_dtc.prev_ref_alpha_q15 = 0;
    s_dtc.prev_ref_beta_q15 = 0;
    s_dtc.subinterval = 0U;
    s_dtc.previous_subinterval = 0U;
    s_dtc.phase_reverse = false;
    s_dtc.phase_q32 = 0U;
    s_dtc.phase_step_q32 = 0U;
    s_dtc.config = defaults;
    s_dtc.active_fold_angle_mdeg = defaults.fold_angle_mdeg;
    s_dtc.active_flux_radius_norm_x1000 = defaults.flux_radius_norm_x1000;
    s_dtc.virtual_flux_alpha_norm_q15 = 0;
    s_dtc.virtual_flux_beta_norm_q15 = 0;
    s_dtc.flux_sector = 0U;
    s_dtc.switch_state = 0U;
    (void)apply_geometry(&defaults);
}

void DTC_SetCommand(uint32_t frequency_x10, uint16_t modulation_ratio_milli,
                      bool phase_reverse, const DTCConfig_t *config)
{
    uint32_t pm;
    uint32_t new_phase_step_q32;
    DTCConfig_t next_config;
    uint8_t target_folds;
    uint8_t target_signature;

    if (config != NULL) next_config = *config;
    else {
        DTCConfig_t defaults; DTC_GetDefaultConfig(&defaults);
        next_config = defaults;
    }
    if (modulation_ratio_milli > 2000U) modulation_ratio_milli = 2000U;
    if (frequency_x10 > UINT16_MAX) frequency_x10 = UINT16_MAX;
    /* 调制比来源：模式 0 保留策略表，模式 1 用 V/f 公式值。 */
    modulation_ratio_milli = commanded_modulation_milli(
        (uint16_t)frequency_x10, modulation_ratio_milli);
    if (next_config.fold_angle_mdeg < DTC_MIN_FOLD_MDEG ||
        next_config.fold_angle_mdeg > DTC_MAX_FOLD_MDEG) {
        next_config.fold_angle_mdeg = DTC_FOLD_MDEG;
    }
    if (next_config.flux_radius_norm_x1000 < DTC_MIN_FLUX_RADIUS_X1000 ||
        next_config.flux_radius_norm_x1000 > DTC_MAX_FLUX_RADIUS_X1000) {
        next_config.flux_radius_norm_x1000 = DTC_NORM_RADIUS_SCALE;
    }
    if (!DTC_GEOM_VALID(next_config.geometry_version)) {
        next_config.geometry_version = DTC_GEOM_CODE(1U);
    }
    target_folds = resolve_folds(&next_config);
    target_signature = geometry_signature(&next_config);
    /* 圆形不使用折角参数；多边形按折数钳位 FOLD 保证轨迹可构造。 */
    if (!DTC_GEOM_IS_CIRCLE(next_config.geometry_version)) {
        if (target_folds == 0U) {
            next_config.fold_angle_mdeg = DTC_FOLD_MDEG;
        } else {
            uint16_t max_fold = (uint16_t)(59999U /
                                           (2U * (uint16_t)target_folds));
            if (max_fold > DTC_MAX_FOLD_MDEG) max_fold = DTC_MAX_FOLD_MDEG;
            if (max_fold < DTC_MIN_FOLD_MDEG) max_fold = DTC_MIN_FOLD_MDEG;
            if (next_config.fold_angle_mdeg > max_fold) {
                next_config.fold_angle_mdeg = max_fold;
            }
        }
    }

    /* 1/f 前馈可选，默认关闭。 */
    if ((next_config.flags & DTC_CFG_RATIO_LIMIT_1F) != 0U &&
        s_adv[DTC_ADV_MI_MODE] == 0U && frequency_x10 > 0U) {
        /* 限幅分子 K：limit_milli = K / frequency_x10。 */
        uint32_t limit_milli = (uint32_t)(next_config.flux_track_limit_milli_x10 /
                                          frequency_x10);
        if (limit_milli < modulation_ratio_milli) {
            modulation_ratio_milli = (uint16_t)limit_milli;
        }
    }

    if (target_signature != s_geometry_signature ||
        (!DTC_GEOM_IS_CIRCLE(next_config.geometry_version) &&
         next_config.fold_angle_mdeg != s_dtc.active_fold_angle_mdeg) ||
        s_vertex_count == 0U) {
        if (!apply_geometry(&next_config)) {
            return;
        }
    }

    if (!s_dtc.running) {
        s_dtc.active_flux_radius_norm_x1000 = next_config.flux_radius_norm_x1000;
    }
    pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.config = next_config;
    s_dtc.target_modulation_ratio_milli = modulation_ratio_milli;
    if (!s_dtc.running) {
        s_dtc.modulation_ratio_milli = modulation_ratio_milli;
    }
    s_dtc.phase_reverse = phase_reverse;
    s_dtc.frequency_x10 = (uint16_t)frequency_x10;
    new_phase_step_q32 = (frequency_x10 == 0U) ? 0U :
        (uint32_t)(((uint64_t)frequency_x10 << 32U) / DTC_PHASE_DENOMINATOR);
    s_dtc.phase_step_q32 = new_phase_step_q32;
    __set_PRIMASK(pm);

    /* 新指令下重建环宽调度：刷新率、低通系数、延迟拍与保持的 BASE。 */
    update_loop_threshold();
}

bool DTC_Start(void)
{
    return DTC_StartAtPhase(0U, 0U, DWT->CYCCNT, false);
}

bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                        uint32_t cycle_anchor, bool phase_valid)
{
    uint32_t pm;
    bool outputs_were_enabled;
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t reference_region;
    uint8_t reference_subinterval;

    dtc_tim3_timing_resolve();

    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.frequency_x10 > DTC_MAX_FREQUENCY_X10 ||
        s_dtc.target_modulation_ratio_milli == 0U) return false;

    if (s_vertex_count == 0U &&
        !apply_geometry(&s_dtc.config)) return false;

    if (!phase_valid) output_state = 0U;
    output_state &= 0x07U;

    if (!build_flux_threshold_parameters(s_vertex_count, s_per_side)) return false;
    s_dtc.active_flux_radius_norm_x1000 = s_dtc.config.flux_radius_norm_x1000;
    s_dtc.modulation_ratio_milli = s_dtc.target_modulation_ratio_milli;
    update_loop_threshold();

    pm = __get_PRIMASK();
    __disable_irq();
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
    if (!outputs_were_enabled) {
        TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    } else {
        TIM1->BDTR &= ~TIM_BDTR_AOE;
    }
    TIM1->CR2 |= TIM_CR2_CCPC;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                  TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  ((output_state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE) |
                  ((output_state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) :
                                            (DTC_FORCE_INACTIVE << 8U));
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  ((output_state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE);
    TIM1->EGR = TIM_EGR_COMG;
    /* 入口强制新矢量，按换向沿处理以避开进入 DTC 后的首个消隐窗。 */
    ADC_MeasurementNotifySwitchEdge();
    if (!outputs_were_enabled) {
        TIM1->CCER |= DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~TIM_BDTR_AOE;
        TIM1->BDTR |= TIM_BDTR_MOE;
    }

    if (phase_valid) {
        uint32_t elapsed_cycles = (uint32_t)(DWT->CYCCNT - cycle_anchor);
        uint32_t phase_advance = TimingClock_PhaseAdvanceQ32(
            elapsed_cycles, (uint16_t)s_dtc.frequency_x10);
        if (s_dtc.phase_reverse) phase_q32 -= phase_advance;
        else phase_q32 += phase_advance;
    }

    s_dtc.phase_q32 = phase_q32;
    s_dtc.switch_state = output_state;
    reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha, &reference_beta,
                            NULL, NULL, NULL);
    s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
    s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
    s_dtc.prev_ref_alpha_q15 = reference_alpha;
    s_dtc.prev_ref_beta_q15 = reference_beta;
    s_dtc.loop_integral_q15 = 0LL;
    region_from_phase(s_dtc.phase_q32, &reference_region, &reference_subinterval);
    s_dtc.flux_sector = reference_region;
    s_dtc.subinterval = reference_subinterval;
    /* previousSubinterval 置 0 使启动后首拍强制调度有源矢量。 */
    s_dtc.previous_subinterval = 0U;

    /* 强制电平期间载波比较无效，注入组使用软件启动，由 DTC 自定采样时序。 */
    ADC_MeasurementUseCarrierTrigger(false);

    TIM1->CNT = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;

    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = (uint32_t)s_adv[DTC_ADV_SOFTSTART_MS] *
                        (DTC_CONTROL_HZ / 1000U);
    s_dtc.running = true;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* 优先级：PWM(0/1) > 串口命令与编码器(2) > 波形数据(3)；波形流不抢占滞环。 */
    HAL_NVIC_SetPriority(TIM3_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;

    __set_PRIMASK(pm);
    return true;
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
    __set_PRIMASK(pm);
    return true;
}

void DTC_StopHold(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.running = false;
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
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t reference_region;
    uint8_t reference_subinterval;
    uint32_t pm;

    dtc_tim3_timing_resolve();

    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.frequency_x10 > DTC_MAX_FREQUENCY_X10 ||
        s_dtc.target_modulation_ratio_milli == 0U) return false;
    if (s_vertex_count == 0U &&
        !apply_geometry(&s_dtc.config)) return false;
    if (!build_flux_threshold_parameters(s_vertex_count, s_per_side)) return false;
    s_dtc.active_flux_radius_norm_x1000 = s_dtc.config.flux_radius_norm_x1000;
    s_dtc.modulation_ratio_milli = s_dtc.target_modulation_ratio_milli;
    update_loop_threshold();

    output_state &= 0x07U;
    pm = __get_PRIMASK();
    __disable_irq();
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
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        TIM1->CCER |= DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~TIM_BDTR_AOE;
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
    TIM1->BDTR &= ~TIM_BDTR_AOE;
    TIM1->CR2 |= TIM_CR2_CCPC;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                  TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  ((output_state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE) |
                  ((output_state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) :
                                            DTC_FORCE_INACTIVE);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  ((output_state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE);
    TIM1->EGR = TIM_EGR_COMG;
    ADC_MeasurementNotifySwitchEdge();

    if (cycle_anchor != 0U) {
        uint32_t advance = TimingClock_PhaseAdvanceQ32(
            (uint32_t)(DWT->CYCCNT - cycle_anchor),
            (uint16_t)s_dtc.frequency_x10);
        phase_q32 += s_dtc.phase_reverse ? (0U - advance) : advance;
    }
    s_dtc.phase_q32 = phase_q32;
    s_dtc.switch_state = output_state;
    reference_flux_at_phase(phase_q32, &reference_alpha, &reference_beta,
                            NULL, NULL, NULL);
    s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
    s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
    s_dtc.prev_ref_alpha_q15 = reference_alpha;
    s_dtc.prev_ref_beta_q15 = reference_beta;
    s_dtc.loop_integral_q15 = 0LL;
    region_from_phase(phase_q32, &reference_region, &reference_subinterval);
    s_dtc.flux_sector = reference_region;
    s_dtc.subinterval = reference_subinterval;
    /* 不强制首拍有源矢量：源矢量已锁存。 */
    s_dtc.previous_subinterval = reference_subinterval;

    ADC_MeasurementUseCarrierTrigger(false);
    TIM1->CNT = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;
    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = (uint32_t)s_adv[DTC_ADV_SOFTSTART_MS] *
                        (DTC_CONTROL_HZ / 1000U);
    {
        uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
        s_handover_hold_ticks = (core_hz != 0U) ?
            (uint32_t)(((uint64_t)hold_core_cycles * DTC_CONTROL_HZ + core_hz / 2U) /
                       core_hz) : 0U;
    }
    s_dtc.running = true;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    HAL_NVIC_SetPriority(TIM3_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;
    __set_PRIMASK(pm);
    return true;
}

void DTC_Stop(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    s_dtc.running = false;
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

    /* 采样交还载波比较：下一引擎写入自己的 CCR4 导通窗口触发点。 */
    ADC_MeasurementUseCarrierTrigger(true);

    __set_PRIMASK(pm);
}

/* 每控制拍顺序：推进参考相位 → 积分当前矢量 → 定位参考点扇区/子区间 →
 * 取调度有源矢量与零矢量 → 切向滞环锁存。 */
void DTC_TIM3_IRQHandler(void)
{
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t active_index;
    uint8_t active_state;
    uint8_t zero_state;
    uint8_t decision;

    if (!s_dtc.running) return;

    if (s_dtc.phase_reverse) s_dtc.phase_q32 -= s_dtc.phase_step_q32;
    else s_dtc.phase_q32 += s_dtc.phase_step_q32;
    ++s_tick_count;

    /* 交接保持：仅积分源矢量，交付完剩余伏秒前不作滞环判决。 */
    if (s_handover_hold_ticks != 0U) {
        --s_handover_hold_ticks;
        integrate_virtual_flux();
        dtc_sampling_tick();
        return;
    }

    /* 静音门控：频率/调制比过低或软启动期保持零矢量并把磁链重置到参考，
     * 避免上电高频啸叫。 */
    if (s_dtc.frequency_x10 < s_adv[DTC_ADV_MUTE_FREQ_X10] ||
        s_dtc.target_modulation_ratio_milli < s_adv[DTC_ADV_MUTE_RATIO] ||
        s_tick_count < s_softstart_ticks) {
        reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha,
                                &reference_beta, NULL, NULL, NULL);
        s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
        s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
        s_dtc.prev_ref_alpha_q15 = reference_alpha;
        s_dtc.prev_ref_beta_q15 = reference_beta;
        s_dtc.loop_integral_q15 = 0LL;
        s_dtc.subinterval = 0U;
        s_dtc.previous_subinterval = 0U;
        if (s_dtc.switch_state != 0U) set_output_state(0U, true);
        dtc_sampling_tick();
        return;
    }

    update_dynamic_targets();
    /* 环宽调度：sample-hold / 更新率 / 低通 / 平滑 / 延迟 / 曲线 / M-power。 */
    service_loop_width_scheduler();

    reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha, &reference_beta,
                            NULL, &s_dtc.flux_sector, &s_dtc.subinterval);
    integrate_virtual_flux();

    active_index = active_vector_for_region(s_dtc.flux_sector,
                                            s_dtc.subinterval);
    active_state = s_active_states[active_index];
    zero_state = zero_state_for_active(active_index);

    decision = advance_gate(reference_alpha, reference_beta, s_dtc.subinterval);
    if (decision == DTC_GATE_ACTIVE) {
        set_output_state(active_state, false);
    } else if (decision == DTC_GATE_ZERO) {
        set_output_state(zero_state, false);
    }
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
