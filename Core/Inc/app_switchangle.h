/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_switchangle.h
  * @brief          : Switch-angle modulation engine interface.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __APP_SWITCHANGLE_H
#define __APP_SWITCHANGLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "poly_model.h"

/* ===== 应用侧计算型策略（CP / EP）=====
 * 与查表模型数据无关，仅复用 switch-angle 引擎。定义在应用侧头文件中，
 * 不写入由 chmpwm.py 生成的 poly_model.c/h，避免模型数据与策略逻辑耦合。
 * SWITCHANGLE_STRAT_NUM 来自 poly_model.h，即查表 bank 的总数。 */
enum {
    SWITCHANGLE_COMPUTED_BASE = SWITCHANGLE_STRAT_NUM,
    SWITCHANGLE_CP15 = SWITCHANGLE_COMPUTED_BASE,
    SWITCHANGLE_CP13,
    SWITCHANGLE_CP11,
    SWITCHANGLE_CP9,
    SWITCHANGLE_CP7,
    SWITCHANGLE_CP5,
    SWITCHANGLE_CP3,
    SWITCHANGLE_EP9,
    SWITCHANGLE_EP7,
    SWITCHANGLE_EP5,
    SWITCHANGLE_EP3,
    SWITCHANGLE_TOTAL
};
#define SWITCHANGLE_COMPUTED_COUNT  ((uint16_t)(SWITCHANGLE_TOTAL - SWITCHANGLE_STRAT_NUM))

/* Exported functions prototypes ---------------------------------------------*/
void SwitchAngle_Init(void);
bool SwitchAngle_SetPhaseReverse(bool reverse);
void SwitchAngle_SetBankById(uint16_t id);
void SwitchAngle_SetTarget(uint16_t m_q16, uint32_t freq_x10);
bool SwitchAngle_StartAtPhase(uint32_t phase_q32, uint8_t held_state_mask,
                              uint32_t cycle_anchor, uint32_t freq_x10);
uint8_t SwitchAngle_GetStateAtPhase(uint32_t phase_q32);
/* Deterministic dwell checks used by the mode handover layer. Times are in
 * DWT core cycles so they can be compared directly with the carrier engine. */
bool SwitchAngle_GetNextEdgeCoreCycles(uint32_t *remaining_core_cycles);
bool SwitchAngle_TargetNextEdgeCoreCyclesAtPhase(uint32_t phase_q32,
                                                 uint32_t *remaining_core_cycles);
uint8_t SwitchAngle_GetOutputState(void);
uint32_t SwitchAngle_CapturePhaseAndHold(uint8_t *state_mask,
                                         uint32_t *cycle_anchor);
void SwitchAngle_ResumeHeld(uint32_t cycle_anchor);
void SwitchAngle_Stop(void);
uint32_t SwitchAngle_CapturePhaseAndStop(void);
void SwitchAngle_Process(void);
bool SwitchAngle_IsRunning(void);
/* 应用侧可用浮点调制比；模型查表链路全部为定点整数。 */
uint16_t SwitchAngle_M_To_Q16(float m);
uint16_t SwitchAngle_MQ_To_Q16(poly_m_t m_q);
uint32_t SwitchAngle_GetPhaseQ32(void);

/* EP 类策略的边缘角（度），由串口命令设置。属于应用状态，
   故放在这里而不是全定点化的 poly_model.h 中。 */
extern float g_computed_ep_edge_deg;

/* 计算型策略（CP / EP）名义开关角数，供策略目录上报；cid 为相对
   SWITCHANGLE_COMPUTED_BASE 的索引 (0..SWITCHANGLE_COMPUTED_COUNT-1)。 */
uint8_t SwitchAngle_ComputedAngleCount(uint16_t computed_id);

void SwitchAngle_TIM2_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SWITCHANGLE_H */
