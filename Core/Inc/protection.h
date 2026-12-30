#ifndef PROTECTION_H
#define PROTECTION_H

#include <stdint.h>
#include <stdbool.h>

/* 功率级保护与母线放电。
 * PB12（IPM_FAULT_BKIN）为 TIM1_BKIN，低电平在硬件中数十纳秒内清除 MOE，
 * 六路输出同时关断；刹车配置为低有效且不自动重启（AOE = 0），
 * 故障消失后由软件确认才能重新使能输出。
 * PB5（BUS_DISCHARGE_EN）驱动母线放电开关，仅在停机时导通，超时自动释放。 */

void Protection_Init(void);

/* 故障锁存 */

/* 刹车输入事件尚未被上位机确认时为真。 */
bool Protection_IsLatched(void);

/* PB12 当前为低电平（BKIN 低有效）时为真，反映实时输入，
   用于区分故障仍在还是已恢复但锁存未清除。 */
bool Protection_IsBkinActive(void);

/* 最近一次刹车事件的 HAL_GetTick() 值，首次事件前为 0。 */
uint32_t Protection_GetLastFaultTickMs(void);

/* 确认故障，PB12 仍为低时拒绝清除。 */
bool Protection_Clear(void);

uint32_t Protection_GetFaultCount(void);

/* TIM1_BRK_IRQHandler 入口。 */
void Protection_BreakIRQ(void);

/* 每次锁存刹车返回一次真，调用方停机并上报。 */
bool Protection_ConsumeStopRequest(void);

/* 释放消抖清除锁存时返回一次真，供上位机刷新面板。 */
bool Protection_ConsumeReleaseEvent(void);

/* 释放后重新使能的消抖窗口（毫秒，0 为严格锁存）。
   为 0 时仅由 Protection_Clear() 清除锁存。 */
void Protection_SetReleaseDebounce(uint32_t ms);
uint32_t Protection_GetReleaseDebounce(void);

/* 母线放电 */

/* 拉低 PB5 指定时长（毫秒，上限 60 秒）。 */
void Protection_DischargeRequest(uint32_t duration_ms);
void Protection_Update(uint32_t now_ms);
bool Protection_IsDischarging(void);

#endif /* PROTECTION_H */
