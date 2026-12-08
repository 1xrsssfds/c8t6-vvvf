#ifndef PROTECTION_H
#define PROTECTION_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Power stage protection and bus discharge.
 *
 * PB12 (IPM_FAULT_BKIN) is TIM1_BKIN: a low level on this pin makes the TIM1
 * break circuit clear MOE within a few tens of nanoseconds, so all six outputs
 * go inactive in hardware, without any firmware involvement. The break is
 * configured as active low and non-auto-restart (AOE = 0), which means the
 * firmware must confirm the fault is gone before the outputs may be re-enabled.
 *
 * PB5 (BUS_DISCHARGE_EN) drives the bus discharge switch. It is only asserted
 * while the stage is stopped, either after a fault or on host request, and is
 * released automatically when its timeout expires.
 */

void Protection_Init(void);

/* Fault latching ---------------------------------------------------------- */

/* True while a break input event has not been acknowledged by the host. */
bool Protection_IsLatched(void);

/* True while PB12 is physically asserted (BKIN active low, i.e. pin == 0).
   Unlike the latch this reflects the live input and is therefore safe to use
   for distinguishing "fault still present" from "recovered, latched". */
bool Protection_IsBkinActive(void);

/* HAL_GetTick() value of the most recent break event, 0 before the first one. */
uint32_t Protection_GetLastFaultTickMs(void);

/* Acknowledge the fault. Refuses while PB12 is still low. */
bool Protection_Clear(void);

uint32_t Protection_GetFaultCount(void);

/* TIM1_BRK_IRQHandler entry. */
void Protection_BreakIRQ(void);

/* Returns true once per latched break: the caller stops the engine and reports. */
bool Protection_ConsumeStopRequest(void);

/* Returns true once when the latch is dropped by the release debounce.
   Lets the host update its panel without having to poll the latch each cycle. */
bool Protection_ConsumeReleaseEvent(void);

/* Release-to-rearm debounce window (milliseconds, 0 = strict latch).
   With 0 the latch is only cleared by Protection_Clear(), so a genuine fault
   stays latched until the host explicitly acknowledges it. */
void Protection_SetReleaseDebounce(uint32_t ms);
uint32_t Protection_GetReleaseDebounce(void);

/* Bus discharge ----------------------------------------------------------- */

/* Assert PB5 for the given duration (milliseconds, capped at 60 s). */
void Protection_DischargeRequest(uint32_t duration_ms);
void Protection_Update(uint32_t now_ms);
bool Protection_IsDischarging(void);

#endif /* PROTECTION_H */
