/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : spwm.h
  * @brief          : SPWM/async/sync/square waveform generator.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __SPWM_H
#define __SPWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "modifiy.h"

/* 一致控制快照：电角度、调制比与时间锚点在同一临界区读取，
   确保属于同一载波周期。 */
typedef struct
{
    uint32_t phase_q32;      /* 快照时刻的电角度 */
    uint32_t amplitude_q16;  /* 快照时刻生效的调制比 */
    uint32_t cycle_anchor;   /* 快照时刻的 DWT->CYCCNT */
} SpwmControlState_t;

void SPWM_Init(void);
/* SPWM/THI/DPWM 的实时调制比，1.0 对应 65536，超过即过调制，方波除外。
   该值在下一个 UEV 由载波中断采用，任何上下文写入都不会改动正在合成的载波占空比；
   控制周期应先调用 SPWM_CaptureControlState() 采样，再发布计算结果。 */
void SPWM_SetAmplitudeQ16(uint32_t amplitude_q16);
/* 当前生效的调制比（最近一次写 CCR 使用的值）。 */
uint32_t SPWM_GetAmplitudeQ16(void);
bool SPWM_SetPhaseReverse(bool reverse);
void SPWM_SetFrequency(uint32_t freq_x10, const ModulationConfig_t *cfg);
void SPWM_SetFundamentalFrequency(uint32_t freq_x10);
void SPWM_PrepareFrequency(uint32_t freq_x10, const ModulationConfig_t *cfg);
void SPWM_ApplyPending(void);
void SPWM_Start(void);
void SPWM_Stop(void);
uint32_t SPWM_CapturePhaseAndStop(void);
uint32_t SPWM_CapturePhaseAndHold(uint8_t *state_mask, uint32_t *cycle_anchor);
void SPWM_ResumeHeld(void);
bool SPWM_StartHandover(uint32_t phase_q32, uint8_t held_state_mask,
                        uint32_t cycle_anchor, uint32_t freq_x10);
/* 不依赖磁链的确定性交接：由请求输出状态与源矢量剩余时间解算目标载波计数。 */
bool SPWM_StartFromHandover(uint32_t phase_q32, uint8_t state_mask,
                            uint32_t cycle_anchor, uint32_t remaining_core_cycles,
                            uint32_t freq_x10);
/* 当前载波到下一次比较边沿的剩余时间，单位 DWT 核心周期。 */
bool SPWM_GetNextEdgeCoreCycles(uint32_t *remaining_core_cycles);
uint8_t SPWM_GetOutputState(void);
/* 方波 EVENT 流状态：直接读取六路门极引脚的实际电平。
   120° 浮空拓扑把六步扇区编码为 bit3|二值矢量码，续流/死区编码为 bit3|7；
   180° 三桥臂拓扑返回三位上管电平。 */
uint8_t SPWM_CaptureEventState(void);
void SPWM_GetPhaseAndOutputState(uint32_t *phase_q32, uint8_t *state_mask,
                                 uint32_t *cycle_anchor);
uint8_t SPWM_GetPreparedStateMismatch(uint32_t phase_q32,
                                     uint8_t target_state_mask);
void SPWM_ResetPhase(void);
uint32_t SPWM_GetPhaseQ32(void);
/* 电流控制周期的快照，先调用本函数再计算电压指令，随后通过
   SPWM_SetAmplitudeQ16() 发布；无载波运行时返回 false，相位保持原值。 */
bool SPWM_CaptureControlState(SpwmControlState_t *state);
/* 当前 TIM1 更新边界已装入 CCR 的占空比所对应的相位。
   捕获代码在 SPWM_TIM1_UpdateISR 推进参考并写入下一组占空比前调用。 */
uint32_t SPWM_GetActiveDutyPhaseQ32(void);
void SPWM_SetPhaseQ32(uint32_t phase_q32);
bool SPWM_IsRunning(void);
void SPWM_TIM1_UpdateISR(void);
void SPWM_ConfigureBase(void);
/* 异步载波自由运行，跟随策略表（含随机/滑动载波段），
   不重新量化为基波频率的整数倍。 */

#ifdef __cplusplus
}
#endif

#endif /* __SPWM_H */
