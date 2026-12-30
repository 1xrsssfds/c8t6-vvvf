#ifndef DTC_H
#define DTC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* DTC 环宽控制字段，每个频段保存一组参数。 */
typedef enum
{
    DTC_LOOP_SOURCE_FIXED_US = 0,
    DTC_LOOP_SOURCE_MODULATION = 1
} DTCLoopWidthSource_t;

/* DtcLoopWidthDelayMode 取值 */
typedef enum
{
    DTC_DELAY_OFF = 0,
    DTC_DELAY_FREQUENCY = 1,
    DTC_DELAY_MODULATION = 2,
    DTC_DELAY_BOTH = 3
} DTCDelayMode_t;

/* 几何模式字段保留线协议布局，边数由 geometry_version 决定。 */
typedef enum
{
    DTC_GEOM_MODE_FIXED    = 0,
    DTC_GEOM_MODE_AUTO     = 1,
    DTC_GEOM_MODE_ADAPTIVE = 2
} DTCGeometryMode_t;

/* geometry_mode 校验上界 0..2 */
#define DTC_GEOM_MODE_MAX  ((uint8_t)DTC_GEOM_MODE_ADAPTIVE)

/* 折线多边形常量：FOLD = 10 度，K1 = 0.2，K2 = 0.1，
   K1*K2 = 0.02，K1+K2 = 0.3，POLYGON_K = 1 - FOLD/60 = 0.8333，
   MI 上限 1.233 / 1.2。 */
#define DTC_FOLD_MDEG            10000U
#define DTC_K1_X1000              200U
#define DTC_K2_X1000              100U
#define DTC_K1_K2_X1000            20U
#define DTC_K1_PLUS_K2_X1000     300U
#define DTC_POLYGON_K_X1000      833U
#define DTC_MAX_DTC_MI_X1000    1233U  /* DTC 调制比上限 1.233 */
#define DTC_MAX_HEX_MI_X1000    1200U  /* 六边形磁链可跟踪调制比上限 1.2 */
#define DTC_DSC_MIN_FREQ_X10     180U  /* DSC 启用门限 18.0 Hz */

/* DTC 各选项位及 1/f 钳位位 */
#define DTC_CFG_SMOOTHING       0x01U
#define DTC_CFG_LOW_PASS        0x02U
#define DTC_CFG_SAMPLE_HOLD     0x04U
#define DTC_CFG_VARIABLE_DELAY  0x08U
#define DTC_CFG_CURVE_ENABLE    0x10U
#define DTC_CFG_MPOW_ENABLE     0x20U
#define DTC_CFG_PREWARM         0x40U
#define DTC_CFG_RATIO_LIMIT_1F  0x80U

/* 自适应参数数组索引，协议解析、封包编解码与遥测回显共用循环处理。 */
typedef enum
{
    DTC_P_CURVE_Y1 = 0, DTC_P_CURVE_Y2, DTC_P_MPOW_Y1, DTC_P_MPOW_Y2,
    DTC_P_DELAY_MS, DTC_P_LOWPASS_MS, DTC_P_CURVE_EXP, DTC_P_MPOW_A,
    DTC_P_MPOW_X1, DTC_P_MPOW_X2, DTC_P_UPDATES,
    DTC_P_FOLD_MDEG, DTC_P_RADIUS, DTC_P_COUNT
} DTCParamIndex_t;

/* 运行时 DTC 配置，上位机下发的每个字段均由 dtc.c 的环宽调度与几何选择使用。 */
typedef struct
{
    uint32_t loop_width_us_x1000;
    uint32_t flux_track_limit_milli_x10; /* 1/f 钳位分子 K */
    uint16_t ref[DTC_P_COUNT];           /* 上位机线协议数值，×1000 或 ms */
    /* 当前策略频段边界（×10 Hz），由 Modifiy_Select 填入，
       将幂律环宽曲线归一化到 [fs,fe] -> [Y1,Y2]。不写入 108 B 固化记录。 */
    uint16_t curve_f_start_x10;
    uint16_t curve_f_end_x10;
    uint8_t  source;                     /* 环宽来源 */
    uint8_t  delay_mode;                 /* 延迟模式 */
    uint8_t  flags;                      /* DTC_CFG_* 选项位 */
    uint8_t  geometry_version;           /* 高半字节打包折数 */
    uint8_t  geometry_mode;              /* 几何模式 */
    uint8_t  reserved_u8;
} DTCConfig_t;

/* 按名称访问字段，存储仍保持数组可索引。 */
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

/* 磁链轨迹类型打包进 geometry_version 高半字节，保持 108 B 布局。
 * 多边形 N = 12c + 6 = 6*(2c+1)，nibble = c+1：
 *   0 对应 18 边，1..DTC_MAX_FOLDS+1 对应 c = nibble-1，
 *   DTC_POLY_CIRCLE_CODE 为圆形磁链，15 为 AUTO（线协议保留）。
 * 对外提供六边形、十八边形与圆形磁链。 */
#define DTC_GEOM_VERSION_MASK   0x0FU
#define DTC_GEOM_VERSION_VALUE  0x01U
#define DTC_POLY_SHIFT          4U
#define DTC_POLY_MASK           0xF0U
#define DTC_POLY_LEGACY         0U
#define DTC_POLY_AUTO_CODE      15U
#define DTC_POLY_CIRCLE_CODE    7U   /* 圆形轨迹 */
#define DTC_MAX_FOLDS           5U   /* 内部通用构造上限 */
#define DTC_GEOM_CODE(c)        ((uint8_t)(DTC_GEOM_VERSION_VALUE | \
                                          ((uint8_t)((c) + 1U) << DTC_POLY_SHIFT)))
#define DTC_GEOM_CODE_AUTO()    ((uint8_t)(DTC_GEOM_VERSION_VALUE | \
                                          (DTC_POLY_AUTO_CODE << DTC_POLY_SHIFT)))
#define DTC_GEOM_CODE_CIRCLE()  ((uint8_t)(DTC_GEOM_VERSION_VALUE | \
                                          (DTC_POLY_CIRCLE_CODE << DTC_POLY_SHIFT)))
#define DTC_GEOM_NIBBLE(ver)    ((uint8_t)(((ver) & DTC_POLY_MASK) >> DTC_POLY_SHIFT))
#define DTC_GEOM_IS_AUTO(ver)   (DTC_GEOM_NIBBLE(ver) == DTC_POLY_AUTO_CODE)
#define DTC_GEOM_IS_CIRCLE(ver) (DTC_GEOM_NIBBLE(ver) == DTC_POLY_CIRCLE_CODE)
#define DTC_GEOM_FOLDS(ver)     (DTC_GEOM_IS_CIRCLE(ver) ? 1U : \
                                 (DTC_GEOM_IS_AUTO(ver) ? DTC_POLY_AUTO_CODE : \
                                  (DTC_GEOM_NIBBLE(ver) == DTC_POLY_LEGACY ? 1U : \
                                   (uint8_t)(DTC_GEOM_NIBBLE(ver) - 1U))))
#define DTC_GEOM_VALID(ver)     ((((ver) & DTC_GEOM_VERSION_MASK) == DTC_GEOM_VERSION_VALUE) && \
                                 (DTC_GEOM_NIBBLE(ver) <= DTC_MAX_FOLDS + 1U || \
                                  DTC_GEOM_IS_AUTO(ver) || DTC_GEOM_IS_CIRCLE(ver)))
/* 线字段：edges*2 + ratio 位，0 为 AUTO，1 为圆形。 */
#define DTC_EDGES_AUTO          0U
#define DTC_EDGES_CIRCLE        1U
#define DTC_EDGES_FOR_FOLDS(c)  (6U + 12U * (uint16_t)(c))
#define DTC_FOLDS_FOR_EDGES(e)  (uint8_t)(((e) - 6U) / 12U)
#define DTC_GEOM_EDGES(ver)     (DTC_GEOM_IS_CIRCLE(ver) ? DTC_EDGES_CIRCLE : \
                                 DTC_EDGES_FOR_FOLDS(DTC_GEOM_FOLDS(ver)))

/* 参考策略参数：m_field = 0.95 * 66.667 / f，m*f 固定为 63.33。 */
#define DTC_FLUX_TRACK_LIMIT_MILLI_X10  633300UL

/* 默认参数：环宽 1.1 us 采用 FIXED_US 方式，与 44.1 kHz 控制拍一致；
   采样保持与低通（0.3 s）开启，可变延迟开启（0.1 s / MODULATION），
   每秒 4 次环宽更新；曲线 Y1/Y2 为 1.1 us、指数 1.0，M-power 参数 A/Y1/Y2 为 1.0，
   X1 为 0、X2 为 1.233；曲线、M-power、平滑与预热关闭。
   几何采用 FOLD = 10 度、半径 1.0 的固定折线多边形，1/f 钳位关闭。 */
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

/* 返回默认 DTC 配置，供协议解析与 DTC 初始化共用。 */
void DTC_GetDefaultConfig(DTCConfig_t *out);

/* DTC 归一化 alpha-beta 滞环控制，坐标与基准半径均为无量纲 Q15/x1000，
 * 半径 1.000 为一个归一化单位。TIM3 提供 44.1 kHz 控制拍，TIM1 输出强制互补电平，
 * 不消耗 Vdc 与相电流 ADC 采样。 */
#define DTC_CONTROL_HZ             44100U
/* 18 边折线每 10 度 6 tick，44100/(18*6) = 408 Hz 几何上限，取 400 Hz 留 1 tick 余量；
 * 超过 408 Hz 后 10 度折段不足 1 tick。 */
#define DTC_MAX_FREQUENCY_X10     4000U
/* 环宽—频率曲线保存 17 对可自由设定的 (频率, 环宽) 节点，按频率升序排序后做三次 Hermite 插值。
 * 节点存于 DTCADV 索引 15..48：偶数位为频率 ×0.1 Hz，奇数位为环宽 ×0.01 µs。
 * 运行频率受 DTC_MAX_FREQUENCY_X10 几何上限约束。 */
#define DTC_CURVE_POINTS          17U
#define DTC_CURVE_STRIDE          2U
#define DTC_CURVE_DEFAULT_STEP_X10 250U
#define DTC_CURVE_DEFAULT_CS      110U

/* DTC 高级参数，上位机通过 DTCADV,GET / SET / RESET 读写，按固定数值索引。 */
typedef enum
{
    DTC_ADV_MUTE_FREQ_X10 = 0,   /* 低于此频率静止 */
    DTC_ADV_MUTE_RATIO,          /* 低于此 MI 静止 */
    DTC_ADV_SOFTSTART_MS,        /* 启动后保持零矢量时长 */
    DTC_ADV_MIN_SWITCH_TICKS,    /* 两次换空间隔下限 */
    DTC_ADV_FLUX_STEP_MODE,      /* 0 固定 1 ×MI 2 ×MI×f/50 */
    DTC_ADV_FLUX_STEP_GAIN,      /* 积分增益 ×1000 */
    DTC_ADV_WIDTH_SLEW,          /* 每次更新最大相对步长 ×1000 */
    DTC_ADV_MI_MODE,             /* 0 策略表 1 V/f 2 手动 */
    DTC_ADV_MI_MANUAL,           /* 手动 MI ×1000 */
    DTC_ADV_MI_GAIN,             /* MI 总增益 ×1000 */
    DTC_ADV_VF_OFFSET,           /* V/f 偏置 ×1000，0.01 */
    DTC_ADV_VF_SLOPE,            /* V/f 斜率 ×1000，1.27324 */
    DTC_ADV_VF_KNEE_X10,         /* V/f 拐点频率 ×0.1 Hz，60 Hz */
    DTC_ADV_DSC_MIN_FREQ_X10,    /* 保留参数 */
    DTC_ADV_MAX_MI,              /* MI 上限 ×1000，1.200 */
    DTC_ADV_CURVE_FIRST,         /* 环宽曲线首对：频率 ×0.1 Hz / 环宽 ×0.01 µs */
    DTC_ADV_COUNT = DTC_ADV_CURVE_FIRST + (DTC_CURVE_POINTS * DTC_CURVE_STRIDE)
} DTCAdvancedIndex_t;

uint16_t DTC_AdvancedGet(uint8_t index);
bool     DTC_AdvancedSet(uint8_t index, uint16_t value);
void     DTC_AdvancedReset(void);

void DTC_Init(void);
void DTC_SetCommand(uint32_t frequency_x10, uint16_t modulation_ratio_milli, bool phase_reverse, const DTCConfig_t *config);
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

#ifdef __cplusplus
}
#endif


#endif /* DTC_H */
