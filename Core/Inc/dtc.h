#ifndef DTC_H
#define DTC_H

#include <stdbool.h>
#include <stdint.h>
#include "modifiy.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * DTC: normalized alpha-beta trajectory hysteresis controller.
 * Internal trajectory coordinates and configured base radius are dimensionless
 * Q15 / x1000 values. A radius parameter of 1.000 means one normalized unit;
 * no Vdc or phase-current ADC samples are consumed by this module.
 * Compact runtime state uses Q-format arithmetic and bounded counters.
 * TIM3 provides the fixed-rate control tick (TIM2 is reserved for the
 * switch-angle engine); TIM1 drives forced complementary
 * output states (no carrier PWM and no CCR duty synthesis).
 */
/*
 * One control step per 1/44100 s, exactly the APK's audio-thread sample rate.
 * The REF evaluates advance() once per audio sample; running the MCU loop at
 * the same rate is what makes the hysteresis band, the tangential error per
 * step and the maximum switching rate physically comparable. Every per-tick
 * quantity below (flux step tables, loop-width full scale, AUTO edge budget)
 * is derived from this value, so the loop stays identical if it is retuned.
 */
#define DTC_CONTROL_HZ             44100U
/* Highest fundamental the DTC loop accepts.
 *
 * This used to be 200 Hz, carried over from the 20 kHz control tick: 18 edges
 * x 6 ticks per edge needed 108 of the 200 ticks available per cycle, so the
 * folded polygon stopped fitting right there. On the APK's own 44.1 kHz tick
 * the same 18 edges fit up to 44100/(18*6) = 408 Hz; past that the 10 degree
 * fold is barely one tick wide, so the reference can no longer be interpolated
 * and the locus degrades into the hexagon. 400 Hz keeps one tick of margin
 * below that geometric limit. */
#define DTC_MAX_FREQUENCY_X10     4000U

/*
 * Global DTC advanced parameters. These are NOT per-frequency-segment: they
 * describe the controller itself (startup gate, flux-integrator scaling,
 * loop-width smoothing and the modulation-index source). The host
 * reads/writes them with DTCADV,GET / DTCADV,SET,<index>,<value> /
 * DTCADV,RESET. Numeric indices keep the wire protocol and the validator
 * table-driven, which matters on a 64 KiB part.
 */
typedef enum
{
    DTC_ADV_MUTE_FREQ_X10 = 0,   /* gate DTC output below this frequency     */
    DTC_ADV_MUTE_RATIO,          /* gate DTC output below this MI (x1000)    */
    DTC_ADV_SOFTSTART_MS,        /* hold zero vector this long after start   */
    DTC_ADV_MIN_SWITCH_TICKS,    /* minimum interval between two switchings  */
    DTC_ADV_FLUX_STEP_MODE,      /* 0 fixed, 1 x MI, 2 x MI x f/50 Hz        */
    DTC_ADV_FLUX_STEP_GAIN,      /* integrator gain (x1000)                  */
    DTC_ADV_WIDTH_SLEW,          /* max relative width step per update (x1000)*/
    DTC_ADV_MI_MODE,             /* 0 strategy table, 1 V/f, 2 manual    */
    DTC_ADV_MI_MANUAL,           /* MI for mode 2 (x1000)                    */
    DTC_ADV_MI_GAIN,             /* MI master gain (x1000)                   */
    DTC_ADV_VF_OFFSET,           /* V/f MI offset (x1000), 0.01          */
    DTC_ADV_VF_SLOPE,            /* V/f MI slope (x1000), 1.27324        */
    DTC_ADV_VF_KNEE_X10,         /* V/f knee frequency (x0.1 Hz), 60 Hz  */
    DTC_ADV_DSC_MIN_FREQ_X10,    /* usesDsc() threshold, 18 Hz           */
    DTC_ADV_MAX_MI,              /* filtered MI clamp (x1000), 1.200     */
    DTC_ADV_COUNT
} DTCAdvancedIndex_t;

uint16_t DTC_AdvancedGet(uint8_t index);
bool     DTC_AdvancedSet(uint8_t index, uint16_t value);
void     DTC_AdvancedReset(void);

void DTC_Init(void);
void DTC_SetCommand(uint32_t frequency_x10, uint16_t modulation_ratio_milli, bool phase_reverse, const DTCConfig_t *config);
bool DTC_Start(void);
/* Phase-matched handover from an existing carrier or switch-angle engine.
 * phase_q32 and output_state are captured at cycle_anchor. If phase_valid is
 * true, phase is projected to the DTC takeover instant using the same
 * electrical-frequency timebase while the old bridge state is held. */
bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                        uint32_t cycle_anchor, bool phase_valid);
/* Deterministic handover entry: keeps the source vector for hold_core_cycles
 * and does not use flux magnitude/angle as a handover condition. */
bool DTC_StartFromHandover(uint32_t phase_q32, uint8_t output_state,
                           uint32_t cycle_anchor, uint32_t hold_core_cycles);
/* Capture the live DTC phase/vector without killing the bridge, and stop only
 * the DTC timebase. The forced vector remains asserted until the next engine
 * latches its own state through a COM event. */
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
