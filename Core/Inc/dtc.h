#ifndef DTC_H
#define DTC_H

#include <stdbool.h>
#include <stdint.h>
#include "modifiy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* DTC 归一化 alpha-beta 轨迹滞环控制器。坐标与基准半径均为无量纲 Q15/x1000，
 * 半径 1.000 为一个归一化单位；本模块不消耗 Vdc/相电流 ADC 采样。
 * TIM3 提供定频控制拍（TIM2 留给开关角引擎），TIM1 输出强制互补电平，
 * 不使用载波 PWM 与 CCR 占空比合成。
 * 控制拍 1/44100 s，与各每拍量（磁链步长、环宽满量程）共用同一时基。 */
#define DTC_CONTROL_HZ             44100U
/* DTC 最高基波频率 = 400 Hz
 * 18 边 × 6 tick/边 @ 44.1 kHz -> 44100/(18*6) = 408 Hz 几何上限
 * 400 Hz 留 1 tick 余量；超过 408 Hz 后 10° 折段不足 1 tick */
#define DTC_MAX_FREQUENCY_X10     4000U

/* DTC 全局高级参数（非按频段）：上位机通过 DTCADV,GET / SET / RESET 读写。
 * 数值索引使线协议与校验表驱动。 */
typedef enum
{
    DTC_ADV_MUTE_FREQ_X10 = 0,   /* 低于此频率静止      */
    DTC_ADV_MUTE_RATIO,          /* 低于此 MI 静止      */
    DTC_ADV_SOFTSTART_MS,        /* 启动后保持零矢量时长 */
    DTC_ADV_MIN_SWITCH_TICKS,    /* 两次换空间隔下限    */
    DTC_ADV_FLUX_STEP_MODE,      /* 0 固定 1 ×MI 2 ×MI×f/50 */
    DTC_ADV_FLUX_STEP_GAIN,      /* 积分增益 ×1000      */
    DTC_ADV_WIDTH_SLEW,          /* 每次更新最大相对步长 ×1000 */
    DTC_ADV_MI_MODE,             /* 0 策略表 1 V/f 2 手动 */
    DTC_ADV_MI_MANUAL,           /* 手动 MI ×1000       */
    DTC_ADV_MI_GAIN,             /* MI 总增益 ×1000     */
    DTC_ADV_VF_OFFSET,           /* V/f 偏置 ×1000，0.01 */
    DTC_ADV_VF_SLOPE,            /* V/f 斜率 ×1000，1.27324 */
    DTC_ADV_VF_KNEE_X10,         /* V/f 拐点频率 ×0.1Hz，60Hz */
    DTC_ADV_DSC_MIN_FREQ_X10,    /* 保留参数          */
    DTC_ADV_MAX_MI,              /* MI 上限 ×1000，1.200 */
    DTC_ADV_COUNT
} DTCAdvancedIndex_t;

uint16_t DTC_AdvancedGet(uint8_t index);
bool     DTC_AdvancedSet(uint8_t index, uint16_t value);
void     DTC_AdvancedReset(void);

void DTC_Init(void);
void DTC_SetCommand(uint32_t frequency_x10, uint16_t modulation_ratio_milli, bool phase_reverse, const DTCConfig_t *config);
bool DTC_Start(void);
/* 相位对齐交接：phase_q32/output_state 在 cycle_anchor 捕获；phase_valid 时
 * 用同一电气时基把相位投影到接管时刻，期间保持原桥臂状态。 */
bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                        uint32_t cycle_anchor, bool phase_valid);
/* 确定性交接：保持源矢量 hold_core_cycles 拍，不以磁链幅值/角度为交接条件。 */
bool DTC_StartFromHandover(uint32_t phase_q32, uint8_t output_state,
                           uint32_t cycle_anchor, uint32_t hold_core_cycles);
/* 捕获 DTC 相位/矢量但不关桥，仅停 DTC 时基；强制矢量保持到下一引擎 COM 锁存。 */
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
