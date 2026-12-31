#ifndef DTC_H
#define DTC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ DTC 参数模型 ============================ */

/* 滞环模型：宽滞环对应 DSC 的 hyst_wide（固定带宽 H），
   紧滞环对应 hyst_tight（H 随频率与调制比变化）。 */
#define DTC_MODEL_WIDE          0U
#define DTC_MODEL_TIGHT         1U

/* 磁链状态机几何：18 态削角六边形或 6 态六边形。 */
#define DTC_EDGES_18            18U
#define DTC_EDGES_6             6U

/* 单个策略频段的 DTC 参数：目标开关频率（0.1 Hz 单位）、滞环模型、磁链状态数、
 * 经典调制比模式与滞环抖动强度，对应 HTML 的 DSC 可调量，由线协议 DTCFG 块
 * 下发并随参数表固化。 */
typedef struct
{
    uint16_t band_hz;                    /* 目标开关频率 ×0.1 Hz（1..50000） */
    uint16_t jitter_x1000;               /* 滞环抖动强度 ×1000 */
    uint8_t  model;                      /* DTC_MODEL_* */
    uint8_t  edges;                      /* DTC_EDGES_* */
    uint8_t  classic_mod;                /* 1=经典调制比模式，0=V/f 自动曲线 */
} DTCConfig_t;

#define DTC_BAND_HZ_X10_MIN     1U
/* 目标开关频率上限由 20 kHz 控制拍与 100 µs 最小矢量驻留决定：
 * 一次插零加一次退出至少 200 µs，等效开关频率最高 5 kHz。 */
#define DTC_BAND_HZ_X10_MAX     50000U
/* 非经典调制比模式时 V/f 曲线的满调制基频（68.0 Hz，HTML 默认值）。 */
#define DTC_VF_BASE_FREQ_X10    680U

/* 默认参数：TN28 配方，18 态宽滞环，目标 500.0 Hz，
   V/f 自动曲线，抖动 1.0。 */
#define DTC_CONFIG_DEFAULT { \
    .band_hz = 5000U, \
    .jitter_x1000 = 1000U, \
    .model = DTC_MODEL_WIDE, \
    .edges = DTC_EDGES_18, \
    .classic_mod = 0U \
}

/* 返回默认 DTC 配置，供协议解析、参数初始化与封包解码共用。 */
void DTC_GetDefaultConfig(DTCConfig_t *out);

/* ============================ 波形输出接口 ============================ */

/* DSC 控制拍：TIM3 20 kHz 中断逐拍推进状态机，经 TIM1 强制电平驱动三相桥臂。 */
#define DTC_CONTROL_HZ             20000U

void DTC_Init(void);
/* modulation_ratio_scaled 为当前段经典调制比（1e-6 定标），
   仅 classic_mod=1 时作为指令调制比 m，其它情况仍由 V/f 曲线给出。 */
void DTC_SetCommand(uint32_t frequency_x10, bool phase_reverse,
                    const DTCConfig_t *config, int32_t modulation_ratio_scaled);
bool DTC_Start(void);
/* 相位对齐交接：在 cycle_anchor 捕获 phase_q32 与 output_state，phase_valid 时
 * 按同一电气时基投影到接管时刻，期间保持原桥臂状态。 */
bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                      uint32_t cycle_anchor, bool phase_valid);
/* 确定性交接：保持源矢量 hold_core_cycles 拍，不以磁链幅值或角度为条件。 */
bool DTC_StartFromHandover(uint32_t phase_q32, uint8_t output_state,
                           uint32_t cycle_anchor, uint32_t hold_core_cycles);
/* 捕获 DTC 相位与矢量但不关桥，仅停 DTC 时基；强制矢量保持到下一引擎 COM 锁存。 */
bool DTC_CaptureForHandover(uint32_t *phase_q32, uint8_t *output_state,
                            uint32_t *cycle_anchor);
void DTC_StopHold(void);
void DTC_Stop(void);
void DTC_TIM3_IRQHandler(void);
bool DTC_IsRunning(void);
uint32_t DTC_GetPhaseQ32(void);
/* 当前 DSC 决策的上桥逻辑状态（bit0=U, bit1=V, bit2=W），供波形流直接采样。 */
uint8_t DTC_GetSwitchState(void);

/* ============================ DSC 波形核心 ============================ */
/* 以下为 dtc.c 内部核心结构，供引擎层与主机对拍测试使用。 */

enum {
    DSC_CORE_MODEL_WIDE = 0,    /* 固定带宽 H，对应 hyst_wide */
    DSC_CORE_MODEL_TIGHT = 1    /* 随频率与调制比变化的 H，对应 hyst_tight */
};

/* 磁链、带宽与三角函数的定点标度。 */
#define DSC_Q28_ONE         268435456L
#define DSC_Q28_MAX         2147483647L               /* Q4.28 磁链饱和上界 */
#define DSC_H_MIN_Q28       2147484L                   /* 0.008 */
#define DSC_H_MAX_Q28       (DSC_Q28_ONE * 4L)         /* 高于 4 的带宽等效于不切零矢量 */
#define DSC_MMAX18_Q16      80805U                     /* 满调制 m 上限（18 态） */
#define DSC_MMAX6_Q16       83443U                     /* 满调制 m 上限（6 态） */

/* 控制拍时长（Q32 秒），按 20 kHz 标称拍长取整。 */
#define DSC_CORE_DT_Q32         214748U     /* 1 / 20000 s，与 HTML ctrlDt 一致 */
#define DSC_CORE_CTRL_DT_Q32    214748U     /* 50 us，滞环控制更新周期 */
#define DSC_CORE_MIN_DWELL_Q32  429497U     /* 100 us，最小矢量驻留 */
#define DSC_CORE_JIT_PERIOD_Q32 4294967U    /* 1 ms，抖动噪声更新周期 */
#define DSC_CORE_EDGE_WIN_Q32   171798692U  /* 40 ms，开关频率统计窗口 */

/* 命令期计算的常量，由 dsc_core_prepare 写入后中断只读。 */
typedef struct {
    uint32_t dt_q32;            /* 控制拍时长，Q32 秒 */
    uint32_t ctrl_dt_q32;       /* 滞环控制更新周期（50 us） */
    uint32_t min_dwell_q32;     /* 最小驻留（100 us） */
    uint32_t jit_period_q32;    /* 抖动噪声更新周期（1 ms） */
    uint32_t edge_window_q32;   /* 开关频率统计窗口（40 ms） */
    uint32_t freq_x10;          /* 指令基波频率（0.1 Hz） */
    uint32_t thr_hi6_q16;       /* 6 * fHi 的 Q16，窗口边沿数比较用 */
    uint32_t thr_lo6_q16;       /* 6 * fLo 的 Q16 */
    int32_t  h_base_q28;        /* 滞环带宽基数（Q4.28），未乘 kh 与抖动 */
    int32_t  step_a_q28[8];     /* 每拍磁链增量，按开关矢量编码 a<<2|b<<1|c 索引 */
    int32_t  step_b_q28[8];
    int32_t  d0_init_q28;       /* 初始化时的零矢量占空滤波值，Q28 */
    uint32_t d_q16;             /* D = clamp(m/Mmax, 0.04, 1)，Q16 */
    uint32_t jitter_q16;        /* 抖动强度，Q16 */
    uint8_t  model;             /* DSC_CORE_MODEL_* */
    uint8_t  is6;               /* 1=6 态六边形，0=18 态削角六边形 */
    uint8_t  full_mod;          /* D >= 0.996，强制不插零矢量 */
    uint8_t  reverse;           /* 1=逆序 */
} DscCoreCfg;

/* 命令参数（整数原始量），dsc_core_prepare 据此生成 DscCoreCfg。 */
typedef struct {
    uint32_t freq_x10;          /* 基波频率，0.1 Hz */
    uint32_t m_q16;             /* 调制比 m，Q16 */
    uint16_t band_hz;           /* 目标开关频率 ×0.1 Hz */
    uint32_t jitter_q16;        /* 抖动强度，Q16 */
    uint8_t  model;             /* DSC_CORE_MODEL_* */
    uint8_t  is6;               /* 1=6 态 */
    uint8_t  reverse;           /* 1=逆序 */
} DscCoreParams;

/* 运行期状态。 */
typedef struct {
    int32_t  psa_q28;           /* 虚拟磁链 alpha，Q4.28 */
    int32_t  psb_q28;           /* 虚拟磁链 beta，Q4.28 */
    int32_t  jit_fast_q16;      /* 1 kHz 快速抖动，Q16 */
    int32_t  jit_slow_q16;      /* 1 kHz 慢速抖动，Q16 */
    int32_t  jit_scale_q16;     /* 1 + jitter*(0.14*jitFast+0.13*jitSlow)，Q16 */
    uint32_t dwell_q32;         /* 当前矢量驻留时间，Q32 秒 */
    uint32_t ctrl_acc_q32;      /* 50 us 控制更新累加器 */
    uint32_t jit_acc_q32;       /* 1 ms 噪声更新累加器 */
    uint32_t kh_q16;            /* 闭环频带修调系数 0.35..3.0，Q16 */
    uint32_t rng;               /* xorshift32 状态，种子 0x13579bdf */
    uint32_t edge_time_q32;     /* 40 ms 测频窗累计时间 */
    uint32_t edge_count;        /* 测频窗内三相边沿总数 */
    uint32_t d0_filt_q28;       /* 零矢量占空滤波值，Q28 */
    uint8_t  sec;               /* 磁链扇区号：18 态 1..18，6 态 1..6 */
    uint8_t  is_zero;           /* 1=当前输出零矢量 */
    uint8_t  zero_vec;          /* 零矢量编码 0/7 */
    uint8_t  prev_vec;          /* 上一拍输出逻辑矢量，用于边沿统计 */
    uint8_t  current_vec;       /* 本拍输出逻辑矢量，编码 a<<2|b<<1|c */
    uint8_t  init;              /* 状态机已按当前相位初始化 */
} DscCoreState;

/* 由命令参数生成完整配置（含 64 位整数除法，仅在命令上下文调用）。 */
void dsc_core_prepare(DscCoreCfg *cfg, const DscCoreParams *params);

/* 清空状态机、抖动噪声与测频窗口。 */
void dsc_core_reset(DscCoreState *state);

/* 按当前相位初始化状态机；phase_q32 为 U 相参考相位，与 SPWM 同义。 */
void dsc_core_start(DscCoreState *state, const DscCoreCfg *cfg, uint32_t phase_q32);

/* 执行一个控制拍，推进磁链并返回逻辑开关矢量（a<<2 | b<<1 | c）。 */
uint8_t dsc_core_tick(DscCoreState *state, const DscCoreCfg *cfg, uint32_t phase_q32);

/* 定点正弦/余弦，phase_q32 一圈 2^32，返回 Q15。 */
int32_t dsc_core_sin_q15(uint32_t phase_q32);
int32_t dsc_core_cos_q15(uint32_t phase_q32);

/* 逻辑开关矢量（a<<2|b<<1|c）转 TIM1 上桥状态位（bit0=U, bit1=V, bit2=W）。 */
static inline uint8_t dsc_core_vec_to_state(uint8_t vec)
{
    return (uint8_t)(((vec >> 2) & 1U) | (vec & 2U) | ((vec & 1U) << 2));
}

/* 反向输出：交换 V/W 两相状态位。 */
static inline uint8_t dsc_core_swap_vw(uint8_t state)
{
    return (uint8_t)((state & 1U) | ((state & 2U) << 1) | ((state & 4U) >> 1));
}

/* TIM1 上桥状态位转逻辑开关矢量编码。 */
static inline uint8_t dsc_core_state_to_vec(uint8_t state)
{
    return (uint8_t)(((state & 1U) << 2) | (state & 2U) | ((state & 4U) >> 2));
}

#ifdef __cplusplus
}
#endif

#endif /* DTC_H */
