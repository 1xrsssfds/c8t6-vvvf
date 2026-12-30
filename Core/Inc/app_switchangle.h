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

/* 计算型策略（CP / EP）复用 switch-angle 引擎，编号从 0 开始。 */
enum {
    SWITCHANGLE_COMPUTED_BASE = 0,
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
#define SWITCHANGLE_COMPUTED_COUNT  ((uint16_t)SWITCHANGLE_TOTAL)

#define SWITCHANGLE_DYNAMIC_BASE SWITCHANGLE_TOTAL

/* Exported functions prototypes ---------------------------------------------*/
/* 从 Flash 目录重新读取当前有效的动态表数量。 */
void SwitchAngle_RefreshCatalog(void);
/* 开关角表区边界：low 为固件与策略之后的表区起点，high 为数据区上界。 */
void SwitchAngle_TableRegion(uint32_t *low, uint32_t *high);
/* 取动态表在 Flash 中的地址与占用字节数（含表头）；无效索引返回 false。 */
bool SwitchAngle_DynamicBankEntry(uint16_t idx, uint32_t *addr, uint32_t *size);
uint16_t SwitchAngle_DynamicBankCount(void);
const char *SwitchAngle_DynamicBankName(uint16_t idx);
void SwitchAngle_DynamicBankDims(uint16_t idx, uint16_t *a_num, uint16_t *seg_num);
void SwitchAngle_DynamicBankLimits(uint16_t idx, uint32_t *m_min_q, uint32_t *m_max_q);
void SwitchAngle_Init(void);
bool SwitchAngle_SetPhaseReverse(bool reverse);
void SwitchAngle_SetBankById(uint16_t id);
void SwitchAngle_SetTarget(uint16_t m_q16, uint32_t freq_x10);
bool SwitchAngle_StartAtPhase(uint32_t phase_q32, uint8_t held_state_mask,
                              uint32_t cycle_anchor, uint32_t freq_x10);
uint8_t SwitchAngle_GetStateAtPhase(uint32_t phase_q32);
/* 模式交接层使用的确定性驻留判定，时间为 DWT 核心周期。 */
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
/* 应用侧可用浮点调制比；查表模型链路为定点整数。 */
uint16_t SwitchAngle_M_Scaled_To_Q16(int32_t m_scaled);
uint16_t SwitchAngle_MQ_To_Q16(poly_m_t m_q);
uint32_t SwitchAngle_GetPhaseQ32(void);

/* EP 类策略的边缘角（度），由串口命令设置，属应用状态。 */
extern uint32_t g_computed_ep_edge_deg;

/* 计算型策略名义开关角数，供策略目录上报；cid 为相对
   SWITCHANGLE_COMPUTED_BASE 的索引。 */
uint8_t SwitchAngle_ComputedAngleCount(uint16_t computed_id);
/* 计算型策略名（CP15..EP3）；越界返回 NULL。 */
const char *SwitchAngle_ComputedBankName(uint16_t computed_id);
/* 按名称查找开关角策略（计算型 CP/EP 或 Flash 动态表），成功写 bank 返回 true。 */
bool SwitchAngle_BankByName(const char *name, uint16_t *bank);

void SwitchAngle_TIM2_IRQHandler(void);

#ifdef __cplusplus
}
#endif


#endif /* __APP_SWITCHANGLE_H */
