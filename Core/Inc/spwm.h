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

/* Coherent control snapshot: angle, modulation index and time anchor are taken
 * in one masked section, so they always belong to the same carrier. */
typedef struct
{
    uint32_t phase_q32;      /* electrical angle at the snapshot instant */
    uint32_t amplitude_q16;  /* modulation index in force at that instant */
    uint32_t cycle_anchor;   /* DWT->CYCCNT of the snapshot */
} SpwmControlState_t;

void SPWM_Init(void);
/* Live modulation index for SPWM/THI/DPWM. 1.0 = 65536; values above 65536 give
 * overmodulation. Square mode is exempt.
 *
 * PUBLISH ONLY: the value is adopted by the carrier ISR at the next UEV, so a
 * write from any context - including a current-loop ISR that the carrier can
 * preempt - never changes the duty of the carrier already being synthesized.
 * A control pass must therefore sample SPWM_CaptureControlState() FIRST and
 * publish its result afterwards. */
void SPWM_SetAmplitudeQ16(uint32_t amplitude_q16);
/* Modulation index currently in force (the value the last CCR set used). */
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
/* Deterministic, flux-independent handover: the target carrier count is solved
 * from the requested output state and the source vector's remaining time. */
bool SPWM_StartFromHandover(uint32_t phase_q32, uint8_t state_mask,
                            uint32_t cycle_anchor, uint32_t remaining_core_cycles,
                            uint32_t freq_x10);
/* Remaining time to the next compare edge of the live carrier, in DWT core cycles. */
bool SPWM_GetNextEdgeCoreCycles(uint32_t *remaining_core_cycles);
uint8_t SPWM_GetOutputState(void);
void SPWM_GetPhaseAndOutputState(uint32_t *phase_q32, uint8_t *state_mask,
                                 uint32_t *cycle_anchor);
uint8_t SPWM_GetPreparedStateMismatch(uint32_t phase_q32,
                                     uint8_t target_state_mask);
void SPWM_ResetPhase(void);
uint32_t SPWM_GetPhaseQ32(void);
/* Snapshot for a current-control pass. Call it BEFORE computing the voltage
 * command and publish the result through SPWM_SetAmplitudeQ16() afterwards:
 * the published index is adopted by the carrier ISR at the next UEV, so the
 * applied vector always follows the angle it was computed from. Returns false
 * when no carrier is running (the phase is then the held phase). */
bool SPWM_CaptureControlState(SpwmControlState_t *state);
/* Phase associated with the CCR duty values already loaded at the current TIM1
   update boundary. Capture code calls this before SPWM_TIM1_UpdateISR advances
   the reference and writes the next duty set. */
uint32_t SPWM_GetActiveDutyPhaseQ32(void);
void SPWM_SetPhaseQ32(uint32_t phase_q32);
bool SPWM_IsRunning(void);
void SPWM_TIM1_UpdateISR(void);
void SPWM_ConfigureBase(void);
/* The asynchronous carrier is intentionally free-running: it follows the
   strategy table (including random/sliding carrier segments) and is never
   re-quantized to an integer multiple of the fundamental. */

#ifdef __cplusplus
}
#endif

#endif /* __SPWM_H */
