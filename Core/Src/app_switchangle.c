#include "app_switchangle.h"
#include "main.h"
#include "boot_meta.h"
#include "swa_catalog.h"
#include "adc_measurement.h"
#include "electrical_phase.h"
#include "wave_capture.h"
#include "timing_clock.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_flash_ex.h"
#include <string.h>

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

/* 基本配置 */

#define SWA_ARR                 65535U
#define SWA_MAX_FREQ_X10        2000U

/* 支持到 16 角：边沿 <= 4N+2 = 66 */
#define SWA_MAX_ANGLES          16U
#define SWA_MAX_EVENTS          66U

/* 用户可调参数 */

/*
 * 调度裕量，单位：tick，当前 1 tick = 1us。
 * schedule_phase_from() 中，已经到达或距离当前时间小于该值的边沿会直接补写电平。
 */
#ifndef SWA_NOW_MARGIN
/* 不预消费未来边沿：输出由中断改变，前瞻窗口过大会吞掉窄但有效的开关角脉冲。
   保持为 0，只执行已到期的边沿；若需裕量须严格小于最小计划脉宽。 */
#define SWA_NOW_MARGIN          0U
#endif


/*
 * 计划层最小脉宽，单位：tick。
 */
#ifndef SWA_MIN_PULSE_TICK
#define SWA_MIN_PULSE_TICK      5U
#endif

#if (SWA_NOW_MARGIN >= SWA_MIN_PULSE_TICK)
#error "SWA_NOW_MARGIN must be smaller than SWA_MIN_PULSE_TICK; otherwise narrow switch-angle pulses can be skipped."
#endif

/*
 * 角度域最小裕量，Q32 单位。
 */
#ifndef SWA_ANGLE_EPS_Q32
#define SWA_ANGLE_EPS_Q32       (1U << 20)   /* 约 0.09° */
#endif

/*
 * 边界附近安全裕量。
 * 如果边界中断已经晚到接近下一个周期，则重同步到当前时间，避免 CC4 再次错过。
 */
#ifndef SWA_BOUNDARY_SAFE_MARGIN
#define SWA_BOUNDARY_SAFE_MARGIN 16U
#endif

/*
 * 最小周期和最大周期，单位：tick。
 */
#ifndef SWA_MIN_PERIOD_TICK
#define SWA_MIN_PERIOD_TICK     4096U
#endif

#ifndef SWA_MAX_PERIOD_TICK
#define SWA_MAX_PERIOD_TICK     65535U
#endif

#ifndef SWA_LEVEL_ACTIVE
#define SWA_LEVEL_ACTIVE(lvl)   (((lvl) != 0) ? 1U : 0U)
#endif

#define SWA_HEALTH_STALL_LIMIT  8U
#define SWA_HEALTH_EVENT_LIMIT  16U

#define SWA_FORCE_ACTIVE        (0x5U << 4U)   /* OCxM = 101，PWM 模式 1 */
#define SWA_FORCE_INACTIVE      (0x4U << 4U)   /* OCxM = 100，强制输出无效 */

#define SWA_CCER_OUT_MASK       (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                                 TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                                 TIM_CCER_CC3E | TIM_CCER_CC3NE)

/* 内部类型 */

/* 定时器周期上限 65535 us，tick 与状态打包为一个 32 位字。 */
typedef struct
{
    uint32_t tick : 16;
    uint32_t state : 3;
    uint32_t reserved : 13;
} SwEvent_t;

typedef struct
{
    uint8_t    n;
    uint8_t    init_state;
    SwEvent_t  ev[SWA_MAX_EVENTS];
} SwPhasePlan_t;

/* 相位只需 29 位加 3 位状态；舍弃 Q32 相位低 3 位，远低于定时与中断分辨率。 */
typedef struct
{
    uint32_t q_div8 : 29;
    uint32_t state : 3;
} QEv_t;

static uint32_t qev_get_q(const QEv_t *event)
{
    return event->q_div8 << 3U;
}

static void qev_set_q(QEv_t *event, uint32_t q)
{
    event->q_div8 = q >> 3U;
}

typedef struct
{
    uint32_t        period;
    uint8_t         valid;
    SwPhasePlan_t   plan[3];
} SwPlanSet_t;

/* 全局状态 */

static const ModelRegion_t *sel_bank     = 0;
static uint16_t             sel_bank_num = 0;
static const PolyModel_t   *current_model = 0;

static volatile uint16_t    g_m_q16 = 0;
static volatile uint32_t    g_fx10 = 0U;
static volatile bool        s_running = false;
static volatile uint64_t    s_vtime = 0;
/* 虚拟时间原点：切换时保存的电角度对应 TIM1 CNT=0。 */
static volatile uint64_t    s_time_origin = 0;
static uint64_t             s_health_last_vtime = 0;
static uint8_t              s_health_stall_count = 0U;
static volatile uint32_t    s_event_count = 0U;
static uint32_t             s_health_last_event = 0U;
static uint8_t              s_health_event_stall_count = 0U;

static uint32_t             next_period = 0;
static volatile uint32_t    s_active_period = 0;

/* 双缓冲计划 */
static SwPlanSet_t          s_sets[2];
static volatile uint8_t     s_active_idx = 0U;

static volatile uint8_t     s_pending_valid = 0U;
static uint8_t              s_pending_idx = 0U;

static volatile uint8_t     s_building_valid = 0U;
static uint8_t              s_building_idx = 0U;

/*
 * 连续更新请求标志：
 * 当前已有计划正在构建或等待边界提交时，新的目标不立即重建，
 * 只记录最新目标并置位 s_update_request，等安全时再重建。
 */
static volatile uint8_t     s_update_request = 0U;
static volatile bool        s_force_update = false;

/* 运行时调度状态 */
static uint64_t             period_start    = 0;
static uint64_t             boundary_target = 0;
static uint64_t             phase_target[3] = {0, 0, 0};
static uint8_t              next_idx[3]     = {0, 0, 0};
static uint8_t              current_state[3] = {0, 0, 0};
static volatile bool        s_phase_reverse = false;

/* A 相边沿表 */
static QEv_t                s_aev[SWA_MAX_EVENTS];
/* 移相暂存与 A 相源表共用存储：build_phase_plan() 把当前表整体平移 120 度
   并原地排序，按 A、B、C 顺序构建时 B 相由 A 相表移相得到、C 相再由 B 相表
   移相得到，全程只需一份边沿表。每次 build_set() 入口都会先重建 A 相表。 */
#define s_qtmp s_aev
static uint8_t              a_init_state = 0;
static uint8_t              aev_n = 0;

/* 计算型策略（CP / EP）状态 */
/* 计算型策略（CP / EP）激活标志：为 true 时绕过 select_model()/查表路径。 */
static bool        g_computed_active = false;
static uint16_t    g_computed_id = 0U;             /* 相对 SWITCHANGLE_COMPUTED_BASE 的索引 */
static PolyModel_t g_computed_sentinel;             /* 占位模型，用于变更检测 */
uint32_t           g_computed_ep_edge_deg = 12U;  /* EP 边缘角(度)，可被命令覆盖 */

/* Flash 开关角表运行时目录 */
static PolyModel_t    s_dyn_model;
static ModelRegion_t  s_dyn_region;
static uint16_t       s_swa_count = 0U;
static uint16_t       s_dyn_idx = 0xFFFFU;
static bool           s_dynamic_active = false;
static uint32_t       s_dyn_m_min_q = 0U;
static uint32_t       s_dyn_m_max_q = 0U;

static uint32_t swa_cat_addr_page(void)
{
    return BootMeta_CatPage();
}

static uint32_t swa_table_limit(void)
{
    /* 与 bootloader 一致：策略区起点为上界，随固件与策略实际大小伸缩。 */
    return BootMeta_TableLimit();
}

static SwaCatHeader_t s_cat_hdr;
static uint32_t s_cat_addr = 0xFFFFFFFFUL;

static uint32_t swa_program_end(void)
{
    /* 固件末端以 meta 页记录为准，与 bootloader 分区一致。 */
    return BootMeta_ProgramEnd();
}

static bool swa_entry_at(uint16_t idx, SwaCatEntry_t *e)
{
    /* 表区为 [策略区起点, 数据区末端)；区间外的表项无效。 */
    uint32_t low = swa_table_limit();
    uint32_t data_end = BootMeta_DataEnd();

    if (s_cat_addr == 0xFFFFFFFFUL || idx >= s_cat_hdr.count) return false;
    memcpy(e, (const void *)(s_cat_addr + sizeof(SwaCatHeader_t) +
                             (size_t)idx * sizeof(SwaCatEntry_t)), sizeof(*e));
    if (e->addr < low || (e->addr & 3U) != 0U || e->size < SWA_TBL_HEADER_SIZE ||
        e->addr > data_end || e->size > data_end - e->addr) {
        return false;
    }
    return true;
}

/* 直接校验 Flash 中的表头并返回指针，避免在调用栈上复制 92 字节表头。 */
static const SwaTableHeader_t *swa_header_ptr(uint16_t idx)
{
    SwaCatEntry_t e;
    const SwaTableHeader_t *th;
    if (!swa_entry_at(idx, &e)) return NULL;
    th = (const SwaTableHeader_t *)e.addr;
    if (th->magic != SWA_TBL_MAGIC || th->version != SWA_TBL_VERSION ||
        th->coeff_bits != 32U || th->a_num == 0U || th->seg_num == 0U ||
        SWA_TBL_HEADER_SIZE + th->data_size > e.size) {
        return NULL;
    }
    return th;
}

static void swa_runtime_load(void)
{
    uint32_t cat = swa_cat_addr_page();
    s_swa_count = 0U;
    s_cat_addr = 0xFFFFFFFFUL;
    if (!SwaCatalog_CatValid(cat, &s_cat_hdr)) {
        memset(&s_cat_hdr, 0, sizeof(s_cat_hdr));
        s_cat_hdr.version = SWA_CAT_VERSION;
        return;
    }
    s_cat_addr = cat;
    for (uint16_t i = 0U; i < s_cat_hdr.count; ++i) {
        if (swa_header_ptr(i) != NULL) s_swa_count++;
    }
}

static bool swa_bind_bank(uint16_t idx)
{
    SwaCatEntry_t e;
    const SwaTableHeader_t *th;
    uint32_t data_size;
    const uint8_t *base;

    if (!swa_entry_at(idx, &e)) return false;
    th = swa_header_ptr(idx);
    if (th == NULL) return false;
    data_size = SWA_TBL_HEADER_SIZE + th->data_size;
    if (SwaCatalog_TableCrc32(e.addr, data_size) != th->crc32) return false;
    /* off_* 为表头之后的 payload 相对偏移。 */
    base = (const uint8_t *)e.addr + SWA_TBL_HEADER_SIZE;
    s_dyn_model.a_num = th->a_num;
    s_dyn_model.seg_num = th->seg_num;
    s_dyn_model.q_shift = th->q_shift;
    s_dyn_model.b = (const uint16_t *)(base + th->off_b);
    s_dyn_model.c = (const poly_coeff_t *)(base + th->off_c);
    s_dyn_model.lv = (const int8_t *)(base + th->off_lv);
    s_dyn_model.seg_lut = (const uint8_t *)(base + th->off_seg_lut);
    s_dyn_model.lut_off = (th->n_lut > 0U) ? (const uint16_t *)(base + th->off_lut_off) : NULL;
    s_dyn_model.lut_n = (th->n_lut > 0U) ? (const uint16_t *)(base + th->off_lut_n) : NULL;
    s_dyn_model.lut_m = (th->n_lut > 0U) ? (const uint16_t *)(base + th->off_lut_m) : NULL;
    s_dyn_model.lut_a = (th->n_lut > 0U) ? (const int16_t *)(base + th->off_lut_a) : NULL;
    s_dyn_m_min_q = th->m_min_q;
    s_dyn_m_max_q = th->m_max_q;
    s_dyn_region.start = 0U;
    s_dyn_region.end = 65531U;
    s_dyn_region.model = &s_dyn_model;
    s_dyn_idx = idx;
    return true;
}

/* 内部函数声明 */
static uint64_t switchangle_read_now(void);
static void build_a_from_angles(uint32_t *aq, uint8_t n, uint8_t init, uint32_t eps_q);
static uint8_t computed_angles_q32(uint16_t cid, poly_m_t m_q, uint32_t *aq);
static void build_current_set(SwPlanSet_t *set, uint16_t m_q16, uint32_t period);

/* 临界区 */

static inline uint32_t swa_crit_enter(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static uint32_t period_from_frequency_x10(uint32_t freq_x10)
{
    uint32_t period = (10000000U + (freq_x10 >> 1U)) / freq_x10;

    if (period < SWA_MIN_PERIOD_TICK) {
        period = SWA_MIN_PERIOD_TICK;
    }
    if (period > SWA_MAX_PERIOD_TICK) {
        period = SWA_MAX_PERIOD_TICK;
    }
    return period;
}

static inline void swa_crit_exit(uint32_t pm)
{
    __set_PRIMASK(pm);
}

/* 小工具 */

static inline uint8_t swap_vw_mask(uint8_t mask)
{
    if (s_phase_reverse) {
        uint8_t v = (uint8_t)((mask >> 1U) & 1U);
        uint8_t w = (uint8_t)((mask >> 2U) & 1U);
        mask = (uint8_t)((mask & (uint8_t)~0x06U) | (uint8_t)(v << 2U) | (uint8_t)(w << 1U));
    }
    return (uint8_t)(mask & 0x07U);
}

static inline void set_ccr_ch(uint8_t ph, uint64_t target)
{
    /*
     * s_time_origin 始终是当前硬件计数周期的虚拟 CNT=0 原点，
     * 因此 CCR 只保存 target 在当前 16 位物理计数周期内的相对位置。
     */
    uint16_t v = (uint16_t)(target - s_time_origin);

    if (ph == 0U) {
        TIM2->CCR1 = v;
    } else if (ph == 1U) {
        TIM2->CCR2 = v;
    } else {
        TIM2->CCR3 = v;
    }
}

static inline void clear_cc_flag(uint8_t ph)
{
    uint32_t f = (ph == 0U) ? TIM_FLAG_CC1 :
                 ((ph == 1U) ? TIM_FLAG_CC2 : TIM_FLAG_CC3);

    __HAL_TIM_CLEAR_FLAG(&htim2, f);
}

static inline void enable_cc_it(uint8_t ph)
{
    TIM2->DIER |= (TIM_DIER_CC1IE << ph);
}

static inline void disable_cc_it(uint8_t ph)
{
    TIM2->DIER &= ~(TIM_DIER_CC1IE << ph);
}

static inline void set_phase_state(uint8_t ph, uint8_t active)
{
    uint32_t mode = active ? SWA_FORCE_ACTIVE : SWA_FORCE_INACTIVE;

    if (ph == 0U) {
        TIM1->CCMR1 = (uint32_t)((TIM1->CCMR1 & ~TIM_CCMR1_OC1M) | mode);
    } else if (ph == 1U) {
        TIM1->CCMR1 = (uint32_t)((TIM1->CCMR1 & ~TIM_CCMR1_OC2M) | (mode << 8U));
    } else {
        TIM1->CCMR2 = (uint32_t)((TIM1->CCMR2 & ~TIM_CCMR2_OC3M) | mode);
    }
}

static inline void apply_phase_states(void)
{
    uint32_t ccmr1 = TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    uint32_t ccmr2 = TIM1->CCMR2 & ~TIM_CCMR2_OC3M;

    ccmr1 |= current_state[0] ? SWA_FORCE_ACTIVE : SWA_FORCE_INACTIVE;
/* 反转即交换 V/W 输出桥臂，事件计划仍按 U/V/W 表示。 */
    uint8_t channel2_state = s_phase_reverse ? current_state[2] : current_state[1];
    uint8_t channel3_state = s_phase_reverse ? current_state[1] : current_state[2];
    ccmr1 |= (channel2_state ? SWA_FORCE_ACTIVE : SWA_FORCE_INACTIVE) << 8U;
    ccmr2 |= channel3_state ? SWA_FORCE_ACTIVE : SWA_FORCE_INACTIVE;

/* 先发布三相状态，再记录合并状态掩码。 */
    TIM1->CCMR1 = ccmr1;
    TIM1->CCMR2 = ccmr2;
/* 通知采样链刚刚换相，消隐窗内的样本丢弃。 */
    ADC_MeasurementNotifySwitchEdge();
    if (WaveCapture_StreamActive() &&
        WaveCapture_StreamMode() == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
/* 以实际 MCU 引脚电平与开关角参考相位判定；相位环绕服务覆盖一个完整电周期。 */
        uint8_t actual_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
        WaveCapture_PhaseService(SwitchAngle_GetPhaseQ32(), actual_mask, DWT->CYCCNT);
    }
}

static inline uint32_t q_to_tick(uint32_t q, uint32_t period)
{
    /* 四舍五入 */
    uint64_t tmp = (uint64_t)q * (uint64_t)period + (1ULL << 31);
    uint32_t tick = (uint32_t)(tmp >> 32);

    if (tick >= period) {
        tick = period - 1U;
    }

    return tick;
}

static inline void swa_force_all_inactive(void)
{
    TIM1->CCMR1 = (uint32_t)((TIM1->CCMR1 & ~TIM_CCMR1_OC1M) | SWA_FORCE_INACTIVE);
    TIM1->CCMR1 = (uint32_t)((TIM1->CCMR1 & ~TIM_CCMR1_OC2M) | (SWA_FORCE_INACTIVE << 8U));
    TIM1->CCMR2 = (uint32_t)((TIM1->CCMR2 & ~TIM_CCMR2_OC3M) | SWA_FORCE_INACTIVE);
}

static inline void swa_disable_power_stage(void)
{
    swa_force_all_inactive();

    TIM1->CCER &= ~SWA_CCER_OUT_MASK;
/* 保持 CC4E 置位：TIM1_CC4 的 ADC 触发为 CH4 输出事件，清 CC4E 会抑制触发；
   CH4 不驱动外部引脚，仅用于内部触发通路。 */

/* 同时清 MOE 与 AOE，防止 AOE=1 时后续更新自动重新打开 MOE。 */
    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
}

/* 模型求值 */

static int64_t eval_raw(const PolyModel_t *mo, uint16_t ai, uint16_t x)
{
    uint16_t s = 0U;

    if (x >= mo->b[mo->seg_num]) {
        x = (uint16_t)(mo->b[mo->seg_num] - 1U);
    }

    while ((s + 1U < mo->seg_num) && (x >= mo->b[s + 1U])) {
        s++;
    }

/* 段类型：0xFF 为多项式，其余为 LUT 段序号；LUT 段走原始点线性插值。 */
    uint8_t lut_sel = mo->seg_lut[s];
    if (lut_sel != 0xFFU) {
        uint16_t off = mo->lut_off[lut_sel];
        uint16_t cnt = mo->lut_n[lut_sel];
        const uint16_t *mm = &mo->lut_m[off];
/* lut_a 为 [point][a_num] 行优先布局，通道 ai 的第 p 点在 lut_a[p * a_num + ai]。
   须按 a_num 步进跨点，连续读取会取到同一采样点的其他通道。 */
        uint16_t stride = (mo->a_num != 0U) ? mo->a_num : 1U;
        const int16_t *col = &mo->lut_a[ai];          /* 通道 ai 的列首 */
        int32_t y0 = (int32_t)col[(uint32_t)off * stride];

        if (cnt == 0U) {
            return y0;
        }
        if (x <= mm[0]) {
            return y0;
        }
        if (x >= mm[cnt - 1U]) {
            return (int32_t)col[(uint32_t)(off + cnt - 1U) * stride];
        }
        /* 找 x 所在的采样间隔：mm 严格递增 CSV 采样点。 */
        uint16_t k = 0U;
        while ((k + 1U < cnt) && (x >= mm[k + 1U])) {
            k++;
        }
        uint32_t m0 = mm[k], m1 = mm[k + 1U];
        int32_t yk = (int32_t)col[(uint32_t)(off + k) * stride];
        int32_t y1 = (int32_t)col[(uint32_t)(off + k + 1U) * stride];
        if (m1 <= m0) {
            return yk;
        }
/* y = yk + dy*(x-m0)/den，四舍五入。全程 32 位：|dy*(x-m0)| < 2^31，
   除法走 Cortex-M3 硬件 UDIV，不使用 64 位软件除法。 */
        int32_t dy = y1 - yk;
        uint32_t den = m1 - m0;
        int32_t num = dy * (int32_t)(x - m0);
        if (num >= 0) {
            num += (int32_t)(den >> 1U);
        } else {
            num -= (int32_t)(den >> 1U);
        }
        return yk + num / (int32_t)den;
    }

    uint16_t x0 = mo->b[s];
    uint16_t x1 = mo->b[s + 1U];
    uint32_t one  = (1U << mo->q_shift);
    uint32_t half = one >> 1U;              /* 2^(q_shift-1): 四舍五入偏置 */
    uint32_t u;

    if (x <= x0) {
        u = 0U;
    } else if (x >= x1) {
        u = one;
    } else {
/* 四舍五入：u = round(num / den)，q_shift <= 15 时 (x - x0) << q_shift 不溢出 uint32。 */
        uint32_t num = (uint32_t)(x - x0) << mo->q_shift;
        uint32_t den = (uint32_t)(x1 - x0);
        u = (num + (den >> 1U)) / den;
    }

    const poly_coeff_t *c = &mo->c[((uint32_t)ai * mo->seg_num + s) * 6U];

/* Horner 每步加半个 LSB 后算术右移，误差不超过 0.5 LSB。 */
    const int64_t half64 = (int64_t)half;
    int64_t y = c[5];
    y = (((y * (int64_t)u) + half64) >> mo->q_shift) + c[4];
    y = (((y * (int64_t)u) + half64) >> mo->q_shift) + c[3];
    y = (((y * (int64_t)u) + half64) >> mo->q_shift) + c[2];
    y = (((y * (int64_t)u) + half64) >> mo->q_shift) + c[1];
    y = (((y * (int64_t)u) + half64) >> mo->q_shift) + c[0];

    return y;
}

/* 开关角定义域为第一象限 0~90°，(1<<q_shift) 对应 90° */
static uint32_t eval_angle_q32(const PolyModel_t *mo, uint16_t ai, uint16_t m)
{
    int64_t y = eval_raw(mo, ai, m);

    if (y < 0) {
        y = 0;
    }

/* Q32 = y * 2^32 / 2^q_shift，移位实现并四舍五入，误差不超过 0.5 LSB。 */
    uint64_t rnd = ((uint64_t)1U << mo->q_shift) >> 1U;
    uint64_t val = (((uint64_t)y * (uint64_t)ELECTRICAL_PHASE_Q32_90) + rnd)
                   >> mo->q_shift;

    if (val > ELECTRICAL_PHASE_Q32_90) {
        val = ELECTRICAL_PHASE_Q32_90;
    }

    return (uint32_t)val;
}

/* 模型选择 */

#define SWA_HYST_Q16 300U

static const PolyModel_t *select_model(uint16_t m)
{
    static uint16_t cur = 0U;

    /* 查表模型仅来自动态表目录；未绑定表时无模型可选。 */
    const ModelRegion_t *R  = sel_bank;
    uint16_t             RN = sel_bank_num;

    if (R == 0 || RN == 0U) {
        return 0;
    }

    if (cur >= RN) {
        cur = 0U;
    }

    int32_t mv = (int32_t)m;

    if ((cur + 1U < RN) && (mv > (int32_t)R[cur].end + SWA_HYST_Q16)) {
        cur++;
    } else if ((cur > 0U) && (mv < (int32_t)R[cur].start - SWA_HYST_Q16)) {
        cur--;
    }

    if ((mv < (int32_t)R[cur].start) || (mv > (int32_t)R[cur].end)) {
        for (uint16_t i = 0U; i < RN; i++) {
            if ((mv >= (int32_t)R[i].start) && (mv <= (int32_t)R[i].end)) {
                cur = i;
                break;
            }
        }
    }

    return R[cur].model;
}

/* A 相边沿构建 */

static void sort_qev(QEv_t *a, uint8_t n)
{
    for (uint8_t i = 1U; i < n; i++) {
        QEv_t k = a[i];
        int8_t j = (int8_t)(i - 1U);

        while ((j >= 0) && (qev_get_q(&a[j]) > qev_get_q(&k))) {
            a[j + 1] = a[j];
            j--;
        }

        a[j + 1] = k;
    }
}

static uint32_t make_min_q(uint32_t period)
{
    uint32_t q = SWA_ANGLE_EPS_Q32;

    if (period != 0U) {
        uint64_t v = ((uint64_t)SWA_MIN_PULSE_TICK << 32) / period;

        if (v > 0xFFFFFFFFULL) {
            v = 0xFFFFFFFFULL;
        }

        if ((uint32_t)v > q) {
            q = (uint32_t)v;
        }
    }

    if (q >= (ELECTRICAL_PHASE_Q32_90 / 2U)) {
        q = ELECTRICAL_PHASE_Q32_90 / 4U;
    }

    if (q == 0U) {
        q = 1U;
    }

    return q;
}

static void build_a_generic(const PolyModel_t *mo, uint16_t m, uint32_t eps_q)
{
    uint16_t n = mo->a_num;

    if (n > SWA_MAX_ANGLES) {
        n = SWA_MAX_ANGLES;
    }

    uint8_t init = SWA_LEVEL_ACTIVE(mo->lv[0]);

    uint32_t aq[SWA_MAX_ANGLES];

    for (uint16_t i = 0U; i < n; i++) {
        aq[i] = eval_angle_q32(mo, i, m);
    }

    build_a_from_angles(aq, (uint8_t)n, init, eps_q);
}

/*
 * 把第一象限开关角数组(0..ELECTRICAL_PHASE_Q32_90)与初电平构建成半波互补的
 * s_aev[] 边沿表。角度数组会被原地排序并按 eps_q 去重。查表策略(build_a_generic)
 * 与计算型策略(build_set)共用此函数。
 */
static void build_a_from_angles(uint32_t *aq, uint8_t n, uint8_t init, uint32_t eps_q)
{
    if (n > SWA_MAX_ANGLES) {
        n = SWA_MAX_ANGLES;
    }

    if (eps_q == 0U) {
        eps_q = 1U;
    }

    if (eps_q >= (ELECTRICAL_PHASE_Q32_90 / 2U)) {
        eps_q = ELECTRICAL_PHASE_Q32_90 / 4U;
    }

    /* 计算并排序第一象限角度 */
    uint16_t an = 0U;
    for (uint16_t i = 0U; i < n; i++) {
        uint32_t q = aq[i];

        if (q <= eps_q) {
            q = eps_q;
        }

        if (q >= (ELECTRICAL_PHASE_Q32_90 - eps_q)) {
            q = ELECTRICAL_PHASE_Q32_90 - eps_q;
        }

        int16_t j = (int16_t)an - 1;
        while ((j >= 0) && (aq[j] > q)) {
            aq[j + 1] = aq[j];
            j--;
        }

        aq[j + 1] = q;
        an++;
    }

    /* 删除过近的相邻角度对 */
    uint16_t out = 0U;
    for (uint16_t i = 0U; i < an; i++) {
        if ((out > 0U) && (aq[i] <= (aq[out - 1U] + eps_q))) {
            out--;
            continue;
        }

        aq[out] = aq[i];
        out++;
    }

    an = out;

/* 复用全局相位暂存数组，避免在计划构建时占用 264 B 栈空间；
   该函数仅主循环单线程调用。 */
    QEv_t *tmp = s_qtmp;
    uint16_t tn = 0U;

    /* 0° 初始电平 */
    qev_set_q(&tmp[tn], 0U);
    tmp[tn].state = init;
    tn++;

    /* 第一象限：αj 处翻转 */
    for (uint16_t j = 0U; j < an; j++) {
        uint8_t after = (uint8_t)(init ^ ((j + 1U) & 1U));

        qev_set_q(&tmp[tn], aq[j]);
        tmp[tn].state = after;
        tn++;
    }

    /* 90°轴对称：180° - αj 处恢复到 αj 之前的电平 */
    for (uint16_t j = 0U; j < an; j++) {
        uint8_t before = (uint8_t)(init ^ (j & 1U));

        qev_set_q(&tmp[tn], ELECTRICAL_PHASE_Q32_180 - aq[j]);
        tmp[tn].state = before;
        tn++;
    }

    /* 180° 中心对称起点 */
    qev_set_q(&tmp[tn], ELECTRICAL_PHASE_Q32_180);
    tmp[tn].state = (uint8_t)(1U - init);
    tn++;

    /* 180° + αj */
    for (uint16_t j = 0U; j < an; j++) {
        uint8_t after = (uint8_t)(init ^ ((j + 1U) & 1U));

        qev_set_q(&tmp[tn], ELECTRICAL_PHASE_Q32_180 + aq[j]);
        tmp[tn].state = (uint8_t)(1U - after);
        tn++;
    }

    /* 360° - αj */
    for (uint16_t j = 0U; j < an; j++) {
        uint8_t before = (uint8_t)(init ^ (j & 1U));

        qev_set_q(&tmp[tn], 0U - aq[j]);
        tmp[tn].state = (uint8_t)(1U - before);
        tn++;
    }

    sort_qev(tmp, (uint8_t)tn);

    /* 同相位去重、提取真实跳变 */
    a_init_state = init;
    aev_n = 0U;

    uint8_t cur = init;
    uint16_t i = 0U;

    while (i < tn) {
        uint32_t q = qev_get_q(&tmp[i]);
        uint8_t st = tmp[i].state;
        i++;

        while ((i < tn) && (qev_get_q(&tmp[i]) == q)) {
            st = tmp[i].state;
            i++;
        }

        if (q == 0U) {
            cur = init;
            continue;
        }

        if (st != cur) {
            if (aev_n < SWA_MAX_EVENTS) {
                qev_set_q(&s_aev[aev_n], q);
                s_aev[aev_n].state = st;
                aev_n++;
            }

            cur = st;
        }
    }

    /*
     * 如果周期末电平 != 初始电平，说明 360°/0° 有隐含跳变。
     * B/C 相移相后，这个边沿必须放进 s_aev[]。
     */
    if ((cur != init) && (aev_n < SWA_MAX_EVENTS)) {
        memmove(&s_aev[1], &s_aev[0], (size_t)aev_n * sizeof(s_aev[0]));

        qev_set_q(&s_aev[0], 0U);
        s_aev[0].state = init;
        aev_n++;
    }

    a_init_state = init;
}

/* 三相计划构建 */

static void build_phase_plan(SwPhasePlan_t *pl, uint8_t ph, uint32_t period)
{
    pl->n = 0U;
    pl->init_state = 0U;

    if (period == 0U) {
        return;
    }

    /* A 相直接使用 A 相边沿表；B、C 相按 A、B、C 的顺序连续构建，
       每次在前一次结果上整体平移 120 度，因此源表可原地复用。 */
    const uint32_t shift = (ph == 0U) ? 0U : ELECTRICAL_PHASE_Q32_120;

    uint32_t t0 = 0U - shift;
    uint8_t st = a_init_state;

    for (uint8_t i = 0U; i < aev_n; i++) {
        if (qev_get_q(&s_aev[i]) <= t0) {
            st = s_aev[i].state;
        } else {
            break;
        }
    }

    pl->init_state = st;

    uint8_t sn = 0U;

    for (uint8_t i = 0U; i < aev_n; i++) {
        qev_set_q(&s_qtmp[sn], qev_get_q(&s_aev[i]) + shift);
        s_qtmp[sn].state = s_aev[i].state;
        sn++;
    }

    sort_qev(s_qtmp, sn);

    uint8_t cur = pl->init_state;
    uint8_t i = 0U;

    while (i < sn) {
        uint32_t first_q = qev_get_q(&s_qtmp[i]);
        uint32_t tick = q_to_tick(first_q, period);
        uint8_t final_state = s_qtmp[i].state;
        uint8_t has_q0 = (first_q == 0U) ? 1U : 0U;

        i++;

        while (i < sn) {
            uint32_t tick2 = q_to_tick(qev_get_q(&s_qtmp[i]), period);

            if (tick2 != tick) {
                break;
            }

            if (qev_get_q(&s_qtmp[i]) == 0U) {
                has_q0 = 1U;
            }

            final_state = s_qtmp[i].state;
            i++;
        }

        if (tick >= period) {
            tick = period - 1U;
        }

        if (tick == 0U) {
            if (has_q0 != 0U) {
                cur = final_state;
                pl->init_state = cur;
                continue;
            }

            if (period > 2U) {
                tick = 1U;
            } else {
                cur = final_state;
                pl->init_state = cur;
                continue;
            }
        }

        if (final_state != cur) {
            if (pl->n < SWA_MAX_EVENTS) {
                pl->ev[pl->n].tick = tick;
                pl->ev[pl->n].state = final_state;
                pl->n++;
            }

            cur = final_state;
        }
    }

    /* 严格单调，防极端舍入重合 */
    for (uint8_t k = 1U; k < pl->n; k++) {
        if (pl->ev[k].tick <= pl->ev[k - 1U].tick) {
            uint32_t t = pl->ev[k - 1U].tick + 1U;

            if (t >= period) {
                t = period - 1U;
            }

            pl->ev[k].tick = t;
        }

        if (pl->ev[k].tick >= period) {
            pl->ev[k].tick = period - 1U;
        }
    }

    /* 再次压缩无效状态 */
    uint8_t outn = 0U;
    cur = pl->init_state;

    for (uint8_t k = 0U; k < pl->n; k++) {
        if (pl->ev[k].state != cur) {
            if (outn != k) {
                pl->ev[outn] = pl->ev[k];
            }

            outn++;
            cur = pl->ev[k].state;
        }
    }

    pl->n = outn;
}

/* 计划集构建 */

static void build_set(SwPlanSet_t *set, const PolyModel_t *mo, uint16_t m_q16, uint32_t period)
{
    set->period = period;
    set->valid = 1U;

    if (period == 0U) {
        for (uint8_t p = 0U; p < 3U; p++) {
            set->plan[p].n = 0U;
            set->plan[p].init_state = 0U;
        }

        a_init_state = 0U;
        aev_n = 0U;
        return;
    }

    uint32_t eps_q = make_min_q(period);

    /* 未绑定动态表且非计算型时无模型可用，输出空计划。 */
    if (!g_computed_active && mo == 0) {
        for (uint8_t p = 0U; p < 3U; p++) {
            set->plan[p].n = 0U;
            set->plan[p].init_state = 0U;
        }
        a_init_state = 0U;
        aev_n = 0U;
        return;
    }

    if (g_computed_active) {
        /* 计算型策略（CP / EP）：归一化 q16 -> Q16 定点调制比，全程整数；
         * 复用强制互补 + 死区引擎。 */
        const poly_m_t lo = poly_model_m_min_q;
        const poly_m_t hi = poly_model_m_max_q;
        poly_m_t m_q = lo;
        if (hi > lo) {
            /* 逆映射与 SwitchAngle_MQ_To_Q16 的 65534 坐标域配套。 */
            m_q = lo + (poly_m_t)(((uint64_t)m_q16 * (uint64_t)(hi - lo)
                                   + 32765ULL) / 65531ULL);
        }
        const poly_m_t m_q_cap = 83492U;   /* 1.274 × POLY_M_ONE */
        if (m_q > m_q_cap) m_q = m_q_cap;

        uint32_t aq[SWA_MAX_ANGLES];
        uint8_t  n    = computed_angles_q32(g_computed_id, m_q, aq);
        uint8_t  init = (g_computed_id <= 6U) ? 1U : 0U;
        build_a_from_angles(aq, n, init, eps_q);
    } else {
        build_a_generic(mo, m_q16, eps_q);
    }

    /* 必须按 A、B、C 顺序构建：B 相在 A 相表上平移 120 度，
       C 相在已移相的 B 相表上再平移 120 度。 */
    for (uint8_t p = 0U; p < 3U; p++) {
        build_phase_plan(&set->plan[p], p, period);
    }
}

/* CP / EP 整型查表计算
 * 由调制比 m 与 EP 边角直接算出第一象限开关角，复用 build_a_from_angles
 * 构建半波互补事件，并走强制互补加死区的开关角引擎。
 * CP: flag=0，初电平 2(high)、活动态 1；EP: flag=1，初电平 0(low)、活动态 0。
 * CP15..CP3 对应 cid 0..6，EP9..EP3 对应 cid 7..10。
 * 每个 CP 开关角 = B_q32 + C * V，V 为调制比 m（或 k=m/1.274）的 Q15 定点。 */
#define SWA_DEG_TO_Q32   11930464u   /* 每度对应的 Q32 增量（约 Q32_90 / 90） */

static const int32_t  s_cpB[7][7] = {
    { 715828190,  818088872,  818088872,  920350237,  920350237, 1022611602, 1022611602},
    { 715828190,  835132205,  835132205,  954436903,  954436903, 1073741824, 1073741824},
    { 715828190,  858993418,  858993418, 1002159329, 1002159329, 1073741824, 1073741824},
    { 715828190,  913235006,  913235006, 1073741824, 1073741824, 1073741824, 1073741824},
    { 715828190,  954436903,  954436903, 1073741824, 1073741824, 1073741824, 1073741824},
    { 715828190, 1073741824, 1073741824, 1073741824, 1073741824, 1073741824, 1073741824},
    { 715828190, 1073741824, 1073741824, 1073741824, 1073741824, 1073741824, 1073741824}
};
static const int16_t  s_cpC[7][7] = {
    {  1225,  -1225,   1225,  -1225,   1225,  -1225,   1225},
    {  1429,  -1429,   1429,  -1429,   1429,  -1429,      0},
    {  1715,  -1715,   1715,  -1715,   1715,      0,      0},
    {  3641,  -2367,   2731,  -2185,      0,      0,      0},
    {  4369,  -2913,   3641,      0,      0,      0,      0},
    {  6554,  -4369,      0,      0,      0,      0,      0},
    {  8574,      0,      0,      0,      0,      0,      0}
};

/* m_q 为调制比的 Q16 定点值；Vm = m*32768 = m_q/2，避免任何浮点运算。 */
static uint8_t computed_angles_q32(uint16_t cid, poly_m_t m_q, uint32_t *aq)
{
    int32_t  Vm = (int32_t)(m_q >> 1U);                            /* Q16 -> Q15 */
    int32_t  Vk = (int32_t)(((int64_t)Vm * 32768) / 41727);       /* k=m/1.274 -> Q15 */
    /* CP9/CP7/CP5 (cid 3..5) 由 k 调制，其余 CP 由 m 调制 */
    int32_t  V  = ((cid >= 3U) && (cid <= 5U)) ? Vk : Vm;
    uint32_t edge_q32 = g_computed_ep_edge_deg * SWA_DEG_TO_Q32; /* edge(度)->Q32 */
    uint8_t  out = 0U;

    if (cid <= 6U) {
        for (uint8_t j = 0U; j < 7U; j++) {
            int32_t q = s_cpB[cid][j] + (int32_t)s_cpC[cid][j] * V;
            if (q <= (int32_t)SWA_ANGLE_EPS_Q32) continue;
            if (q >= (int32_t)(ELECTRICAL_PHASE_Q32_90 - SWA_ANGLE_EPS_Q32)) continue;
            if (out >= SWA_MAX_ANGLES) break;
            aq[out++] = (uint32_t)q;
        }
        return out;
    }

    /* EP：含运行时边角 edge（度）的整型推导 */
    uint32_t cand[4];
    uint8_t  nc = 0U;

    if (cid == 7U) {                                   /* EP9 */
        cand[nc++] = (uint32_t)(((uint64_t)edge_q32 * (uint64_t)Vk) >> 15); /* 边沿角乘 k */
        cand[nc++] = (uint32_t)( 715828190 +   7646 * Vk);                   /* 60+21k  */
        cand[nc++] = (uint32_t)( 966367851 -    364 * Vk);                   /* 81-1k   */
        cand[nc++] = (uint32_t)( 954436903 +   3641 * Vk);                   /* 80+10k  */
    } else if (cid == 8U) {                            /* EP7 */
        int32_t b_q32 = (int32_t)((150u * SWA_DEG_TO_Q32 + edge_q32) / 2u);
        int32_t d     = (int32_t)(90u * SWA_DEG_TO_Q32 - (uint32_t)b_q32);
        int32_t a_q32 = (int32_t)(((int64_t)d * (32768 - Vk)) >> 15);
        cand[nc++] = edge_q32;
        cand[nc++] = (uint32_t)(b_q32 - a_q32);
        cand[nc++] = (uint32_t)(b_q32 + a_q32);
    } else if (cid == 9U) {                            /* EP5 */
        int32_t d2   = (int32_t)(30u * SWA_DEG_TO_Q32 - edge_q32);
        int32_t term = (int32_t)(((int64_t)d2 * (32768 - Vk)) >> 15);
        cand[nc++] = edge_q32;
        cand[nc++] = (uint32_t)(ELECTRICAL_PHASE_Q32_90 - (uint32_t)term);
    } else {                                           /* EP3 (cid==10) */
        cand[nc++] = (uint32_t)(((uint64_t)edge_q32 * (uint64_t)Vk) >> 15); /* 边沿角乘 k */
    }

    for (uint8_t i = 0U; i < nc; i++) {
        if (cand[i] <= SWA_ANGLE_EPS_Q32) continue;
        if (cand[i] >= (ELECTRICAL_PHASE_Q32_90 - SWA_ANGLE_EPS_Q32)) continue;
        if (out >= SWA_MAX_ANGLES) break;
        aq[out++] = cand[i];
    }
    return out;
}

/* 分派到当前策略（查表 / 计算型）的计划构建路径。 */
static void build_current_set(SwPlanSet_t *set, uint16_t m_q16, uint32_t period)
{
    build_set(set, current_model, m_q16, period);
}

uint8_t SwitchAngle_ComputedAngleCount(uint16_t cid)
{
    /* 各计算型策略名义开关角数（用于策略目录上报；实际运行时按 m 去重）。 */
    static const uint8_t n[SWITCHANGLE_COMPUTED_COUNT] = {
        7, 7, 7, 4, 3, 2, 1,   /* CP15 CP13 CP11 CP9 CP7 CP5 CP3 */
        4, 3, 2, 1             /* EP9  EP7  EP5 EP3 */
    };
    if (cid >= (uint16_t)SWITCHANGLE_COMPUTED_COUNT) return 0U;
    return n[cid];
}

/* 计算型策略名（与 app_switchangle.h 枚举顺序一致），供目录字符串上报。 */
static const char *const s_computed_names[SWITCHANGLE_COMPUTED_COUNT] = {
    "CP15", "CP13", "CP11", "CP9", "CP7", "CP5", "CP3",
    "EP9", "EP7", "EP5", "EP3"
};

const char *SwitchAngle_ComputedBankName(uint16_t cid)
{
    if (cid >= (uint16_t)SWITCHANGLE_COMPUTED_COUNT) return NULL;
    return s_computed_names[cid];
}

/* 按名称查找开关角策略：先匹配计算型（CP/EP），再匹配 Flash 动态表。 */
bool SwitchAngle_BankByName(const char *name, uint16_t *bank)
{
    uint16_t i, idx;
    if (name == NULL || bank == NULL) return false;
    for (i = 0; i < (uint16_t)SWITCHANGLE_COMPUTED_COUNT; ++i) {
        if (strcmp(s_computed_names[i], name) == 0) {
            *bank = (uint16_t)(SWITCHANGLE_COMPUTED_BASE + i);
            return true;
        }
    }
    for (idx = 0; idx < s_swa_count; ++idx) {
        const char *dyn = SwitchAngle_DynamicBankName(idx);
        if (dyn != NULL && strcmp(dyn, name) == 0) {
            *bank = (uint16_t)(SWITCHANGLE_DYNAMIC_BASE + idx);
            return true;
        }
    }
    return false;
}

/* 双缓冲更新 */

static bool begin_build(void)
{
    uint32_t pm = swa_crit_enter();

    /*
     * 如果已有计划正在等待提交，或正在构建，则不允许新开构建。
     * 这是连续升频稳定的关键：不丢弃未提交计划。
     */
    if ((s_pending_valid != 0U) || (s_building_valid != 0U)) {
        swa_crit_exit(pm);
        return false;
    }

    s_building_idx = (uint8_t)(1U - s_active_idx);
    s_building_valid = 1U;

    swa_crit_exit(pm);
    return true;
}

static void end_build(void)
{
    uint32_t pm = swa_crit_enter();

    if (s_building_valid != 0U) {
        s_pending_idx = s_building_idx;
        s_pending_valid = 1U;
        s_building_valid = 0U;
    }

    swa_crit_exit(pm);
}

static void commit_pending(void)
{
    uint32_t pm = swa_crit_enter();

    if ((s_pending_valid != 0U) && (s_building_valid == 0U)) {
        s_active_idx = s_pending_idx;
        s_pending_valid = 0U;
        s_active_period = s_sets[s_active_idx].period;
    }

    swa_crit_exit(pm);
}

/* 运行时调度 */

static void schedule_phase_from(uint8_t ph, uint64_t start, uint64_t now)
{
    const SwPlanSet_t *set = &s_sets[s_active_idx];
    uint32_t period = s_active_period;

    if ((set->valid == 0U) || (period == 0U)) {
        disable_cc_it(ph);
        return;
    }

    const SwPhasePlan_t *pl = &set->plan[ph];

    uint64_t elapsed = now - start;
    uint64_t limit = elapsed + SWA_NOW_MARGIN;

    if (limit < elapsed) {
        limit = UINT64_MAX;
    }

    uint8_t i = next_idx[ph];
    uint8_t st = current_state[ph];

    while ((i < pl->n) && (pl->ev[i].tick <= limit)) {
        st = pl->ev[i].state;
        i++;
    }

    if (st != current_state[ph]) {
        current_state[ph] = st;
    }

    next_idx[ph] = i;

    if (i < pl->n) {
        phase_target[ph] = start + pl->ev[i].tick;

        clear_cc_flag(ph);
        set_ccr_ch(ph, phase_target[ph]);
        enable_cc_it(ph);
    } else {
        disable_cc_it(ph);
        phase_target[ph] = start + period;
    }
}

static void begin_period(uint64_t start, uint64_t now)
{
    /* 周期边界提交新计划 */
    commit_pending();

    uint32_t period = s_active_period;
    const SwPlanSet_t *set = &s_sets[s_active_idx];

    TIM2->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE);

    if ((set->valid == 0U) || (period == 0U)) {
        for (uint8_t p = 0U; p < 3U; p++) {
            next_idx[p] = 0U;
            current_state[p] = 0U;
            disable_cc_it(p);
        }

        boundary_target = start;
        apply_phase_states();
        return;
    }

    period_start = start;
    boundary_target = start + period;

/* 不把电相位原点重锚到 ISR 到达时刻；若周期更新使下一边界已过期，
   从现有相位栅格按当前周期的整数倍推进，保持相位连续且与 ISR 延迟无关。 */
    if ((int64_t)(now - boundary_target) >= 0) {
        uint64_t elapsed = now - start;
        uint64_t whole_periods = elapsed / (uint64_t)period;
        start += whole_periods * (uint64_t)period;
        if (start > now) start -= period;
        period_start = start;
        boundary_target = start + period;
    }

    for (uint8_t p = 0U; p < 3U; p++) {
        next_idx[p] = 0U;
        current_state[p] = set->plan[p].init_state;
        schedule_phase_from(p, period_start, now);
    }
    apply_phase_states();

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1 |
                                 TIM_FLAG_CC2 |
                                 TIM_FLAG_CC3 |
                                 TIM_FLAG_CC4);

    TIM2->CCR4 = (uint16_t)(boundary_target - s_time_origin);

    TIM2->DIER |= TIM_DIER_CC4IE;
}

static void handle_due_phase_events(uint64_t now)
{
    const SwPlanSet_t *set = &s_sets[s_active_idx];
    uint64_t limit = now + SWA_NOW_MARGIN;
    bool state_changed = false;

    if (set->valid == 0U) return;

    for (uint8_t ph = 0U; ph < 3U; ph++) {
        const SwPhasePlan_t *pl = &set->plan[ph];
        uint32_t flag = (ph == 0U) ? TIM_FLAG_CC1 :
                        ((ph == 1U) ? TIM_FLAG_CC2 : TIM_FLAG_CC3);
        uint32_t ie = (ph == 0U) ? TIM_DIER_CC1IE :
                      ((ph == 1U) ? TIM_DIER_CC2IE : TIM_DIER_CC3IE);
        bool pending = ((TIM2->SR & flag) != 0U) &&
                       ((TIM2->DIER & ie) != 0U);

        if (next_idx[ph] >= pl->n) {
            if (pending) clear_cc_flag(ph);
            continue;
        }

        bool within_batch = ((int64_t)(limit - phase_target[ph]) >= 0);
        if (pending || within_batch) {
            clear_cc_flag(ph);
            schedule_phase_from(ph, period_start, now);
            state_changed = true;
        }
    }

    if (state_changed) apply_phase_states();
}

static void handle_boundary_irq(uint64_t now)
{
    uint32_t period = s_active_period;

    if (period == 0U) {
        return;
    }

    s_event_count++;

    int64_t d = (int64_t)(now - boundary_target);

    if (d < 0) {
        /* 极短的提前 IRQ 不改变电周期原点，只等待真正边界。 */
        return;
    }

    /* 开关角时间网格：按整数倍 period 回退到最近已开始的周期并重排事件；
     * period_start 保持周期起点而非 now，避免隐含相位跳变。 */
/* now 与 boundary_target 均为 32 位 DWT 快照，d >= 0 时落在 32 位内；
   用 32 位除法选中硬件 UDIV，避免边界 IRQ 支付 64 位库除法开销。 */
    uint32_t cycles_late = (uint32_t)d / period;
    uint64_t start = boundary_target + cycles_late * (uint64_t)period;

    if (start > now) {
        start -= period;
    }

    begin_period(start, now);
}

/* 寄存器配置 */

static void apply_switchangle_regs(void)
{
/* TIM2 调度微秒事件，TIM1 保持载波模式。 */
    TIM2->CR1 &= ~TIM_CR1_DIR;
    TIM2->PSC = TimingClock_TIM2PrescalerForUsTicks();
    TIM2->ARR = SWA_ARR;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CCMR1 &= ~(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE |
                     TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    TIM2->CCMR2 &= ~(TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE |
                     TIM_CCMR2_OC3M | TIM_CCMR2_OC4M);
    TIM2->CCER = 0U;
    TIM2->DIER = 0U;

/* TIM1 通道保持使能并强制到匹配矢量。 */
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
    TIM1->CCMR1 &= ~(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    TIM1->CCMR2 &= ~TIM_CCMR2_OC3PE;
/* 保持 CC4E 使能，TIM1_CC4 的 ADC 触发贯穿各载波周期的导通窗口。 */
    TIM1->DIER &= ~(TIM_DIER_UIE | TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                    TIM_DIER_CC3IE | TIM_DIER_CC4IE);
}

/* 对外 API */

bool SwitchAngle_SetPhaseReverse(bool reverse)
{
    uint32_t pm = swa_crit_enter();
    if (s_running) {
        swa_crit_exit(pm);
        return false;
    }
    s_phase_reverse = reverse;
    swa_crit_exit(pm);
    return true;
}

void SwitchAngle_Init(void)
{
    swa_runtime_load();
    s_dynamic_active = false;
    s_phase_reverse = false;
    sel_bank = 0;
    sel_bank_num = 0;

    current_model = 0;

    s_running = false;
    s_vtime = 0;
    s_health_last_vtime = 0;
    s_health_stall_count = 0U;
    s_event_count = 0U;
    s_health_last_event = 0U;
    s_health_event_stall_count = 0U;

    g_m_q16 = 0;
    g_fx10 = 0U;

    next_period = 0;
    s_active_period = 0;

    s_active_idx = 0U;
    s_pending_valid = 0U;
    s_pending_idx = 0U;
    s_building_valid = 0U;
    s_building_idx = 0U;

    s_update_request = 0U;
    s_force_update = false;

    memset(s_sets, 0, sizeof(s_sets));
    s_sets[0].valid = 1U;
    s_sets[1].valid = 1U;

    memset(phase_target, 0, sizeof(phase_target));
    memset(next_idx, 0, sizeof(next_idx));
    memset(current_state, 0, sizeof(current_state));

    a_init_state = 0U;
    aev_n = 0U;
}

void SwitchAngle_SetBankById(uint16_t id)
{
    if (id >= SWITCHANGLE_TOTAL + s_swa_count) {
        return;
    }

    if (id >= SWITCHANGLE_TOTAL) {
        uint16_t idx = (uint16_t)(id - SWITCHANGLE_TOTAL);
        if (!swa_bind_bank(idx)) {
            return;
        }
        if ((sel_bank != &s_dyn_region) || (sel_bank_num != 1U) ||
            (s_dyn_idx != idx) || (!s_dynamic_active)) {
            sel_bank = &s_dyn_region;
            sel_bank_num = 1U;
            s_force_update = true;
        }
        s_dynamic_active = true;
        g_computed_active = false;
    } else {
        /* 计算型策略（CP / EP） */
        uint16_t cid = (uint16_t)(id - SWITCHANGLE_COMPUTED_BASE);
        if ((cid != g_computed_id) || (!g_computed_active)) {
            g_computed_id = cid;
            g_computed_active = true;
            s_force_update = true;
        }
        s_dynamic_active = false;
        current_model = &g_computed_sentinel;
    }
}

void SwitchAngle_RefreshCatalog(void)
{
    swa_runtime_load();
}

uint16_t SwitchAngle_DynamicBankCount(void)
{
    return s_swa_count;
}

void SwitchAngle_TableRegion(uint32_t *low, uint32_t *high)
{
    if (low) *low = swa_program_end();
    if (high) *high = swa_table_limit();
}

bool SwitchAngle_DynamicBankEntry(uint16_t idx, uint32_t *addr, uint32_t *size)
{
    SwaCatEntry_t e;
    if (!swa_entry_at(idx, &e)) return false;
    if (addr) *addr = e.addr;
    if (size) *size = e.size;
    return true;
}

const char *SwitchAngle_DynamicBankName(uint16_t idx)
{
    const SwaTableHeader_t *th;
    if (idx >= s_swa_count) return NULL;
    th = swa_header_ptr(idx);
    return (th != NULL) ? th->name : NULL;
}

void SwitchAngle_DynamicBankDims(uint16_t idx, uint16_t *a_num, uint16_t *seg_num)
{
    const SwaTableHeader_t *th = (idx < s_swa_count) ? swa_header_ptr(idx) : NULL;
    if (th == NULL) {
        if (a_num) *a_num = 0U;
        if (seg_num) *seg_num = 0U;
        return;
    }
    if (a_num) *a_num = th->a_num;
    if (seg_num) *seg_num = th->seg_num;
}

void SwitchAngle_DynamicBankLimits(uint16_t idx, uint32_t *m_min_q, uint32_t *m_max_q)
{
    const SwaTableHeader_t *th = (idx < s_swa_count) ? swa_header_ptr(idx) : NULL;
    if (th == NULL) {
        if (m_min_q) *m_min_q = 0U;
        if (m_max_q) *m_max_q = POLY_M_ONE;
        return;
    }
    if (m_min_q) *m_min_q = th->m_min_q;
    if (m_max_q) *m_max_q = th->m_max_q;
}

/* Q16 定点调制比 -> 归一化查表坐标 q16(0..65531)。
   上界 65531 保证右开区间边界 C+2 不超出 uint16_t。
   与生成器 Q16_COORD_MAX 必须一致。 */
uint16_t SwitchAngle_MQ_To_Q16(poly_m_t m_q)
{
    const poly_m_t lo = s_dynamic_active ? s_dyn_m_min_q : poly_model_m_min_q;
    const poly_m_t hi = s_dynamic_active ? s_dyn_m_max_q : poly_model_m_max_q;

    if (hi <= lo) {
        return 0U;
    }
    if (m_q <= lo) {
        return 0U;
    }
    if (m_q >= hi) {
        return 65531U;
    }

    const uint64_t num = (uint64_t)(m_q - lo) * 65531ULL;
    const uint64_t den = (uint64_t)(hi - lo);
    return (uint16_t)((num + den / 2ULL) / den);
}

/* 调用方传 1e-6 口径调制比，此处一次换算到模型的 Q16 定点口径。 */
uint16_t SwitchAngle_M_Scaled_To_Q16(int32_t m_scaled)
{
    if (m_scaled <= 0L) return 0U;
    const poly_m_t m_q = (poly_m_t)(((uint64_t)m_scaled * (uint64_t)POLY_M_ONE +
                                     500000ULL) / 1000000ULL);
    return SwitchAngle_MQ_To_Q16(m_q);
}

void SwitchAngle_SetTarget(uint16_t m_q16, uint32_t freq_x10)
{
    if (freq_x10 == 0U) {
        return;
    }

    if (freq_x10 > SWA_MAX_FREQ_X10) {
        freq_x10 = SWA_MAX_FREQ_X10;
    }

    uint32_t period = period_from_frequency_x10(freq_x10);

    const PolyModel_t *mo;
    if (g_computed_active) {
        mo = &g_computed_sentinel;
    } else {
        mo = select_model(m_q16);
    }

    bool changed = s_force_update;

    if ((m_q16 != g_m_q16) ||
        (freq_x10 != g_fx10) ||
        (mo != current_model) ||
        (period != next_period)) {
        changed = true;
    }

    s_force_update = false;

    g_m_q16 = m_q16;
    g_fx10 = freq_x10;
    current_model = mo;
    next_period = period;

    if (!changed) {
        return;
    }

    if (!s_running) {
        uint32_t pm = swa_crit_enter();
        s_pending_valid = 0U;
        s_building_valid = 0U;
        s_update_request = 0U;
        swa_crit_exit(pm);

        build_current_set(&s_sets[s_active_idx], m_q16, period);
        s_active_period = period;
        return;
    }

    /*
     * 运行中：
     * 如果当前没有待提交/构建计划，则立即构建；
     * 否则只记录请求，等 SwitchAngle_Process() 或边界后再构建。
     */
    if (begin_build()) {
        s_update_request = 0U;
        build_current_set(&s_sets[s_building_idx], m_q16, next_period);
        end_build();
    } else {
        s_update_request = 1U;
    }
}

void SwitchAngle_Process(void)
{
    if (!s_running) {
        return;
    }

    if (s_update_request == 0U) {
        return;
    }

    if (begin_build()) {
        s_update_request = 0U;
        build_current_set(&s_sets[s_building_idx], g_m_q16, next_period);
        end_build();
    }
}

bool SwitchAngle_StartAtPhase(uint32_t phase_q32, uint8_t held_state_mask,
                              uint32_t cycle_anchor, uint32_t freq_x10)
{
    uint32_t pm = __get_PRIMASK();
    uint32_t period;
    uint32_t phase_tick;
    uint32_t takeover_phase;
    uint8_t target_state = 0U;
    uint8_t live_state = 0U;
    uint8_t committed_state = 0U;
    uint32_t ccer_snapshot;
    uint32_t ccmr1_snapshot;
    uint32_t ccmr2_snapshot;
    uint32_t cr2_snapshot;
    bool timer_was_running;

    if (s_running || (g_fx10 == 0U)) return false;

    __disable_irq();
    period = next_period;
    if (period == 0U) {
        period = period_from_frequency_x10(g_fx10);
        next_period = period;
    }

    if ((s_sets[s_active_idx].valid == 0U) ||
        (s_sets[s_active_idx].period != period)) {
        __set_PRIMASK(pm);
        return false;
    }

/* TIM1 继续生成 SPWM 时，将相位投影到交接点。 */
    takeover_phase = phase_q32 + TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor), freq_x10);
    phase_tick = (uint32_t)(((uint64_t)takeover_phase * period) >> 32U);
    if (phase_tick >= period) phase_tick = period - 1U;
    uint64_t limit = (uint64_t)phase_tick + SWA_NOW_MARGIN;
    for (uint8_t ph = 0U; ph < 3U; ph++) {
        const SwPhasePlan_t *plan = &s_sets[s_active_idx].plan[ph];
        uint8_t state = plan->init_state;
        for (uint8_t i = 0U; i < plan->n; i++) {
            if ((uint64_t)plan->ev[i].tick <= limit) state = plan->ev[i].state;
            else break;
        }
        target_state |= (uint8_t)((state & 1U) << ph);

    }
    target_state = swap_vw_mask(target_state);

    timer_was_running = ((TIM1->CR1 & TIM_CR1_CEN) != 0U);
    ccer_snapshot = TIM1->CCER;
    ccmr1_snapshot = TIM1->CCMR1;
    ccmr2_snapshot = TIM1->CCMR2;
    cr2_snapshot = TIM1->CR2;

    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    __HAL_TIM_DISABLE(&htim2);

    if (timer_was_running && (held_state_mask != 0xFFU)) {
/* 预装载三路强制输出模式，仅在实时引脚仍匹配投影相位的 SWAngle 矢量时，
   通过 COM 事件一并转移；计数器持续运行。 */
        TIM1->CR2 |= TIM_CR2_CCPC;
         TIM1->CCER = ccer_snapshot;
         for (uint8_t attempt = 0U; attempt < 2U; attempt++) {
             set_phase_state(0U, (uint8_t)(target_state & 1U));
             set_phase_state(1U, (uint8_t)((target_state >> 1U) & 1U));
             set_phase_state(2U, (uint8_t)((target_state >> 2U) & 1U));
             committed_state = target_state;

             takeover_phase = phase_q32 + TimingClock_PhaseAdvanceQ32(
                 (uint32_t)(DWT->CYCCNT - cycle_anchor), freq_x10);
             target_state = SwitchAngle_GetStateAtPhase(takeover_phase);
             live_state = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
             if (target_state == committed_state) {
                 break;
             }
        }
         if ((live_state != target_state) ||
             (target_state != committed_state)) {
             TIM1->CCMR1 = ccmr1_snapshot;
             TIM1->CCMR2 = ccmr2_snapshot;
             TIM1->CCER = ccer_snapshot;
             TIM1->CR2 = cr2_snapshot;
             HAL_NVIC_EnableIRQ(TIM2_IRQn);
             __set_PRIMASK(pm);
             return false;
         }
         TIM1->EGR = TIM_EGR_COMG;
/* 本路径通过 COM 事件锁存强制矢量，须显式上报换相边沿。 */
        ADC_MeasurementNotifySwitchEdge();
    } else {
        if (held_state_mask == 0xFFU) held_state_mask = target_state;
        set_phase_state(0U, (uint8_t)(held_state_mask & 1U));
        set_phase_state(1U, (uint8_t)((held_state_mask >> 1U) & 1U));
        set_phase_state(2U, (uint8_t)((held_state_mask >> 2U) & 1U));
    }

/* COM 已锁存匹配电平，载波定时器未停。 */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);

/* SetTarget 在 SPWM 仍驱动输出时构造了该候选计划。 */
    apply_switchangle_regs();

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    TIM2->CNT = 0U;
    takeover_phase = phase_q32 + TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor), freq_x10);
    phase_tick = (uint32_t)(((uint64_t)takeover_phase * period) >> 32U);
    if (phase_tick >= period) phase_tick = period - 1U;

    s_time_origin = (uint64_t)phase_tick;
    s_vtime = s_time_origin;
    s_health_last_vtime = s_vtime;
    s_health_stall_count = 0U;
    s_event_count = 0U;
    s_health_last_event = 0U;
    s_health_event_stall_count = 0U;
    period_start = 0U;
    boundary_target = 0U;
    memset(phase_target, 0, sizeof(phase_target));
    memset(next_idx, 0, sizeof(next_idx));
    memset(current_state, 0, sizeof(current_state));

    s_pending_valid = 0U;
    s_building_valid = 0U;
    s_update_request = 0U;
    s_active_period = period;

    begin_period(0ULL, s_time_origin + (uint64_t)(uint16_t)TIM2->CNT);

/* 保持 CC4E 使能，使 TIM1_CC4 触发到达采样器。 */
    TIM1->CCER |= SWA_CCER_OUT_MASK;
    TIM1->BDTR &= ~TIM_BDTR_AOE;
    TIM1->BDTR |= TIM_BDTR_MOE;
    s_running = true;

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
    TIM2->DIER |= TIM_DIER_UIE;
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    __HAL_TIM_ENABLE(&htim2);
    __set_PRIMASK(pm);
    return true;
}

void SwitchAngle_Stop(void)
{
    /* 停止必须幂等：即使启动未完成，也要清理 TIM2 调度状态。 */
    HAL_NVIC_DisableIRQ(TIM2_IRQn);

    uint32_t pm = swa_crit_enter();

    s_running = false;

    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE |
                                 TIM_IT_CC1 |
                                 TIM_IT_CC2 |
                                 TIM_IT_CC3 |
                                 TIM_IT_CC4);

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE |
                                 TIM_FLAG_CC1 |
                                 TIM_FLAG_CC2 |
                                 TIM_FLAG_CC3 |
                                 TIM_FLAG_CC4);

    swa_disable_power_stage();

    __HAL_TIM_DISABLE(&htim2);

    swa_crit_exit(pm);

    HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);

    pm = swa_crit_enter();
    s_pending_valid = 0U;
    s_building_valid = 0U;
    s_update_request = 0U;
    s_event_count = 0U;
    s_health_last_event = 0U;
    s_health_event_stall_count = 0U;
    swa_crit_exit(pm);
}

static bool switchangle_capture_phase(bool disable_outputs,
                                      uint32_t *phase_out, uint8_t *state_mask,
                                      uint32_t *cycle_anchor)
{
    uint32_t pm = __get_PRIMASK();
    uint32_t phase;
    uint32_t period;
    uint64_t vtime;

    __disable_irq();
    if (!s_running) {
        __set_PRIMASK(pm);
        return false;
    }

    period = s_active_period;

/* 先冻结定时器，再读取最终虚拟时间与输出状态，
   保证相位、GPIO 与 DWT 锚点对应同一时刻。 */
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE | TIM_IT_CC1 |
                                 TIM_IT_CC2 | TIM_IT_CC3 | TIM_IT_CC4);
    __HAL_TIM_DISABLE(&htim2);
    vtime = switchangle_read_now();
    if (cycle_anchor != 0) *cycle_anchor = DWT->CYCCNT;
    if (state_mask != 0) {
        *state_mask = swap_vw_mask((uint8_t)((current_state[0] & 1U) |
                                             ((current_state[1] & 1U) << 1U) |
                                             ((current_state[2] & 1U) << 2U)));
    }
    if ((period == 0U) || (vtime < period_start)) {
        phase = 0U;
    } else {
/* 使用与 SwitchAngle_GetPhaseQ32() 相同的相位原点；
   不对可能已变化的周期取绝对虚拟时间模，以免出现相位游移。 */
        uint64_t elapsed = vtime - period_start;
        uint32_t tick;
        elapsed %= (uint64_t)period;
        tick = (uint32_t)elapsed;
        phase = (uint32_t)(((uint64_t)tick << 32U) / (uint64_t)period);
    }
    if (phase_out != 0) *phase_out = phase;

    s_running = false;
    if (disable_outputs) {
        swa_disable_power_stage();
    }
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                  TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
    s_pending_valid = 0U;
    s_building_valid = 0U;
    s_update_request = 0U;
    __set_PRIMASK(pm);
    return true;
}

uint32_t SwitchAngle_CapturePhaseAndStop(void)
{
    uint32_t phase = 0U;
    (void)switchangle_capture_phase(true, &phase, 0, 0);
    return phase;
}

uint32_t SwitchAngle_CapturePhaseAndHold(uint8_t *state_mask,
                                         uint32_t *cycle_anchor)
{
    uint32_t phase = 0U;
    (void)switchangle_capture_phase(false, &phase, state_mask, cycle_anchor);
    return phase;
}

bool SwitchAngle_IsRunning(void)
{
    return s_running;
}

uint8_t SwitchAngle_GetStateAtPhase(uint32_t phase_q32)
{
    uint32_t pm = swa_crit_enter();
    const SwPlanSet_t *set = &s_sets[s_active_idx];
    uint32_t period = s_active_period;
    uint8_t mask = 0U;

    if ((set->valid == 0U) || (period == 0U)) {
        swa_crit_exit(pm);
        return 0U;
    }

    uint32_t tick = (uint32_t)(((uint64_t)phase_q32 * period) >> 32U);
    if (tick >= period) tick = period - 1U;
    uint64_t limit = (uint64_t)tick + SWA_NOW_MARGIN;

    for (uint8_t ph = 0U; ph < 3U; ph++) {
        const SwPhasePlan_t *pl = &set->plan[ph];
        uint8_t state = pl->init_state;
        for (uint8_t i = 0U; i < pl->n; i++) {
            if ((uint64_t)pl->ev[i].tick <= limit) state = pl->ev[i].state;
            else break;
        }
        mask |= (uint8_t)((state & 1U) << ph);
    }

    mask = swap_vw_mask(mask);
    swa_crit_exit(pm);
    return mask;
}

uint32_t SwitchAngle_GetPhaseQ32(void)
{
    uint32_t period;
    uint32_t pm;
    uint64_t vtime;
    uint64_t cycle_start;
    uint64_t elapsed;

/* 原子读取时钟、有效周期与电周期原点；嵌套临界区保持同一掩码。 */
    pm = swa_crit_enter();
    if (!s_running) {
        swa_crit_exit(pm);
        return 0U;
    }
    vtime = switchangle_read_now();
    period = s_active_period;
    cycle_start = period_start;
    swa_crit_exit(pm);

/* 变频斜坡中绝对虚拟时间模周期会随除数变化产生相位跳变；
   相位原点取 period_start，仅在真实周期边界推进。 */
    if (period == 0U || vtime < cycle_start) return 0U;
    elapsed = vtime - cycle_start;
/* 边界 ISR 迟到时，仍在有效周期内报告相位，不重锚电周期原点。 */
    elapsed %= (uint64_t)period;
    return (uint32_t)((elapsed << 32U) / (uint64_t)period);
}

static uint32_t switchangle_us_to_core_cycles(uint32_t microseconds)
{
    uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
    if (core_hz == 0U) return 0U;
    return (uint32_t)(((uint64_t)microseconds * core_hz + 500000ULL) / 1000000ULL);
}

bool SwitchAngle_GetNextEdgeCoreCycles(uint32_t *remaining_core_cycles)
{
    if (remaining_core_cycles == 0) return false;
    uint32_t pm = swa_crit_enter();
    if (!s_running || (s_active_period == 0U)) {
        swa_crit_exit(pm);
        return false;
    }
    uint64_t now = switchangle_read_now();
    uint32_t best_us = s_active_period;
    for (uint8_t p = 0U; p < 3U; p++) {
        if (phase_target[p] > now) {
            uint64_t delta = phase_target[p] - now;
            if (delta < best_us) best_us = (uint32_t)delta;
        }
    }
    swa_crit_exit(pm);
    *remaining_core_cycles = switchangle_us_to_core_cycles(best_us);
    return true;
}

bool SwitchAngle_TargetNextEdgeCoreCyclesAtPhase(uint32_t phase_q32,
                                                 uint32_t *remaining_core_cycles)
{
    if (remaining_core_cycles == 0) return false;
    uint32_t pm = swa_crit_enter();
    const SwPlanSet_t *set = &s_sets[s_active_idx];
    uint32_t period = s_active_period;
    if ((set->valid == 0U) || (period == 0U)) {
        swa_crit_exit(pm);
        return false;
    }
    uint32_t tick = (uint32_t)(((uint64_t)phase_q32 * period) >> 32U);
    if (tick >= period) tick = period - 1U;
    uint32_t best_us = period - tick;
    for (uint8_t p = 0U; p < 3U; p++) {
        const SwPhasePlan_t *pl = &set->plan[p];
        for (uint8_t i = 0U; i < pl->n; i++) {
            if (pl->ev[i].tick > tick) {
                uint32_t delta = pl->ev[i].tick - tick;
                if (delta < best_us) best_us = delta;
                break;
            }
        }
    }
    swa_crit_exit(pm);
    *remaining_core_cycles = switchangle_us_to_core_cycles(best_us);
    return true;
}

uint8_t SwitchAngle_GetOutputState(void)
{
    uint32_t pm = swa_crit_enter();
    uint8_t mask = swap_vw_mask((uint8_t)((current_state[0] & 1U) |
                                           ((current_state[1] & 1U) << 1U) |
                                           ((current_state[2] & 1U) << 2U)));
    swa_crit_exit(pm);
    return mask;
}

/* 中断入口 */

static uint64_t switchangle_read_now(void)
{
    uint32_t pm = swa_crit_enter();
    uint16_t cnt_before = (uint16_t)TIM2->CNT;
    uint32_t sr = TIM2->SR;
    uint16_t cnt_after = (uint16_t)TIM2->CNT;

    if (((sr & TIM_FLAG_UPDATE) != 0U) || (cnt_after < cnt_before)) {
        s_vtime += 65536ULL;
/* 每次 TIM2 溢出将物理 CNT=0 映射到虚拟时间，
   使已排定的 CCR 值跨电周期保持有效。 */
        s_time_origin = s_vtime;
        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    }

    uint64_t now = s_vtime + (uint64_t)cnt_after;
    swa_crit_exit(pm);
    return now;
}

/* 在 HAL 清除 UIF 前处理 TIM2 UPDATE / CC1~CC4。 */
static void switchangle_handle_irq(void)
{
    if (!s_running) {
        return;
    }

    uint32_t pending = TIM2->SR & TIM2->DIER;
    uint64_t now = switchangle_read_now();
    bool boundary_due = (boundary_target != 0U) &&
                        ((int64_t)(now - boundary_target) >= 0);
    bool boundary_flagged = (pending & TIM_FLAG_CC4) != 0U;

    /* UPDATE 是可靠的周期心跳，补偿切换期间可能丢失的 CC4 边界标志。 */
    if (boundary_due && !boundary_flagged) {
        handle_boundary_irq(now);
    }

/* 在有限调度窗口内合并跨相边沿。 */
    handle_due_phase_events(now);

    pending = TIM2->SR & TIM2->DIER;
    if ((pending & TIM_FLAG_CC4) != 0U) {
/* UPDATE 与 CC4 可能在同一计数点分别触发 UP/CC 中断；
   再采样 UIF，防止 CC4 先进入时使用上一圈虚拟时间。 */
        pending = TIM2->SR & TIM2->DIER;
        now = switchangle_read_now();

        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC4);
        handle_boundary_irq(now);
    }
}

void SwitchAngle_TIM2_IRQHandler(void)
{
    switchangle_handle_irq();
}

void SwitchAngle_ResumeHeld(uint32_t cycle_anchor)
{
    uint32_t pm = swa_crit_enter();
    if (!s_running && (s_active_period != 0U)) {
        uint32_t elapsed_ticks = TimingClock_CoreCyclesToUs((uint32_t)(DWT->CYCCNT - cycle_anchor));
        uint64_t advanced_count = (uint64_t)(uint16_t)TIM2->CNT + elapsed_ticks;
        uint64_t wraps = advanced_count >> 16U;
        s_vtime += wraps << 16U;
        s_time_origin += wraps << 16U;
        TIM2->CNT = (uint16_t)advanced_count;

        TIM2->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                        TIM_DIER_CC3IE | TIM_DIER_CC4IE);
        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                                     TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);

        uint64_t now = s_vtime + (uint64_t)(uint16_t)TIM2->CNT;
        if ((boundary_target != 0U) &&
            ((int64_t)(now - boundary_target) >= 0)) {
            handle_boundary_irq(now);
        } else {
            TIM2->CCR4 = (uint16_t)(boundary_target - s_time_origin);
            TIM2->DIER |= TIM_DIER_CC4IE;
            for (uint8_t ph = 0U; ph < 3U; ph++) {
                schedule_phase_from(ph, period_start, now);
            }
            apply_phase_states();
        }

        TIM2->DIER |= TIM_DIER_UIE;
        s_running = true;
        HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
        __HAL_TIM_ENABLE(&htim2);
        switchangle_handle_irq();
    }
    swa_crit_exit(pm);
}
