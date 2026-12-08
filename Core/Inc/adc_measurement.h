#ifndef ADC_MEASUREMENT_H
#define ADC_MEASUREMENT_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------------------------------------------------------------------
 * Sensor scaling - the single configuration point for both analog front ends
 *
 * These are physical descriptions of the board, not pre-folded conversion
 * constants. Both helpers (ADC_BusMillivolt / ADC_CurrentMilliamp) derive their
 * arithmetic from the values below, so retargeting the firmware to different
 * hardware means editing only this block.
 *
 * DC bus: a resistive divider from the rail to the ADC pin.
 *     Vadc = Vbus * Rbottom / (Rtop + Rbottom)
 *
 * Phase current: a low-side shunt followed by a fixed-gain amplifier.
 *     Vadc = Iphase * Rshunt * gain
 * ------------------------------------------------------------------------- */

/* ADC reference and resolution (12-bit, right aligned, VDDA = VREF+). */
#define ADC_VREF_MV                    3300UL
#define ADC_FULL_SCALE                 4095UL

/* DC bus divider: Rtop from the rail down to the tap, Rbottom from the tap to
   ground. Current board: 596 kOhm / 2 kOhm, i.e. a 299:1 divider -> 986.7 V
   full scale at a 3.3 V reference (241.0 mV per code). */
#define BUS_DIV_TOP_OHMS               596000UL
#define BUS_DIV_BOTTOM_OHMS            2000UL

/* Low-side shunt and the gain stage that feeds the ADC pin.
   Bench calibration: with the previous 2 mOhm / 50 V/V assumption (100 mV per
   ampere) an injected 1.000 A in the W shunt read 6.176 A, so the board's real
   transimpedance is 6.176x that, i.e. 617.6 mV per ampere. Keeping the 50 V/V
   gain and scaling only the shunt gives 12.352 mOhm, expressed here in
   micro-ohms so the correction stays exact in integer arithmetic:
     12.352 mOhm x 50 = 617.6 mV/A -> 5.34 A full scale (1.305 mA per code).
   This is a one-point gain calibration: a residual offset would show up as a
   non-zero reading with no current injected. */
#define SHUNT_RESISTOR_MICROOHM        12352UL
#define SHUNT_AMPLIFIER_GAIN           50UL

/* Derived quantities, kept in integer form so no floating point enters the
   conversion path. Transimpedance is in microvolts per ampere:
   12352 uOhm * 50 = 617600 uV/A = 617.6 mV/A. */
#define SHUNT_TRANSIMPEDANCE_UVM_PER_A (SHUNT_RESISTOR_MICROOHM * SHUNT_AMPLIFIER_GAIN)
#define BUS_DIVIDER_RATIO_NUM          (BUS_DIV_TOP_OHMS + BUS_DIV_BOTTOM_OHMS)
#define BUS_DIVIDER_RATIO_DEN          (BUS_DIV_BOTTOM_OHMS)

/* What a full-scale code means with the values above, in engineering units. */
#define ADC_BUS_FULL_SCALE_MV          ((ADC_VREF_MV * BUS_DIVIDER_RATIO_NUM) / BUS_DIVIDER_RATIO_DEN)
#define ADC_CURRENT_FULL_SCALE_MA      ((int32_t)((ADC_VREF_MV * 1000000LL) / SHUNT_TRANSIMPEDANCE_UVM_PER_A))

/* Millivolt per ADC code, Q16. Compile-time constant: the code -> volt
   conversion becomes a multiply and a shift on the interrupt path. */
#define ADC_BUS_MV_PER_CODE_Q16 \
    ((uint32_t)(((uint64_t)ADC_VREF_MV * BUS_DIVIDER_RATIO_NUM * 65536ULL) / \
                ((uint64_t)ADC_FULL_SCALE * BUS_DIVIDER_RATIO_DEN)))

/* A zero in any of these would divide by zero at run time. */
_Static_assert(SHUNT_RESISTOR_MICROOHM > 0UL, "shunt resistance must be non-zero");
_Static_assert(SHUNT_AMPLIFIER_GAIN > 0UL, "shunt amplifier gain must be non-zero");
_Static_assert(BUS_DIV_BOTTOM_OHMS > 0UL, "bus divider bottom resistor must be non-zero");
_Static_assert(BUS_DIV_TOP_OHMS > 0UL, "bus divider top resistor must be non-zero");

/*
 * Low-side shunt sampling chain.
 *
 * PA0 / PA1 / PA4 : phase U / V / W low-side shunt amplifiers
 * PA5             : DC bus resistive divider (596 k : 2 k)
 * PA6             : NTC divider
 *
 * The three phase shunts are converted by the ADC1 *injected* group, triggered
 * by the TIM1_CC4 compare event. The sample point is not the carrier peak: it
 * is computed from this period's duty values so the whole three-rank sequence
 * converts inside [max(CCR) + dead time, ARR], the only interval in which all
 * three low-side shunts conduct together. See ADC_SamplerPickTrigger().
 * Sampling stays locked to the waveform in every mode: SPWM, square wave,
 * switch-angle, DTC.
 *
 * Whether a given phase's shunt is actually carrying current is decided from
 * both pins of its leg. A phase whose leg is floating has exactly zero current;
 * a phase conducting through its upper switch is not measurable at that
 * instant. One missing phase follows from Iu+Iv+Iw = 0. A whole carrier period
 * is published as one frame, or not at all - values are never spliced across
 * periods and never carried over from an earlier sample. The DC-bus voltage and
 * NTC are slow signals and stay on the regular software-triggered group.
 * DC-link current is not digitised; the IPM fault output goes directly to
 * TIM1_BKIN for hardware over-current trip.
 *
 * The regular group also provides the zero-offset reference while the bridge is
 * disabled. It is never published as a phase current: with a low-side switch
 * open its amplifier sits against a rail, which reads as a large current.
 */

/* Regular-group channel order used by CubeMX: IN0, IN1, IN4, IN5, IN6. */
#define ADC_MEASURE_CHANNEL_COUNT 5U

void ADC_MeasurementInit(void);

/* ---------------------------------------------------------------------------
 * Synchronous (injected) sampling
 *
 * ONE trigger source, ONE timebase, ZERO TIM1 writes.
 *
 * TIM1 is the only power-stage timebase and is owned exclusively by the
 * modulation engines. In DTC / switch-angle mode it runs with CCPC = 1, where
 * CCMR1/CCMR2 and CCER are COM-latched PRELOAD registers: any read-modify-write
 * of them from the sampler could corrupt the pending three-phase levels and
 * therefore the output waveform.
 *
 * The injected group therefore listens to the TIM1_CC4 compare event. The
 * sampler selects that event in ADC1->CR2 and never writes a TIM1 register; the
 * modulation engine writes CCR4 from ADC_SamplerPickTrigger() together with
 * CCR1..3, so the sampling instant and the duty it was derived from commit on
 * the same update event. Forced-output engines change OC3M only, so CH4
 * survives every modulation change, and whoever moves ARR also keeps CCR4
 * reachable so the compare never stops firing through a carrier sweep.
 *
 * Sample validity is decided after each conversion from the real leg pins: a
 * floating leg is exactly zero, and one missing phase follows from
 * Iu + Iv + Iw = 0 - both from the same frame.
 * ------------------------------------------------------------------------- */

/* Report a real forced-output commutation edge (switch-angle and DTC).
   Used solely for the ringing blanking window, expressed as an elapsed-time
   comparison against the same DWT cycle counter. No mode flag is involved. */
void ADC_MeasurementNotifySwitchEdge(void);

/* Update the blanking budget after BDTR.DTG changes. The value is the decoded
   timer-clock count, not the encoded 8-bit DTG field. Recomputed outside the
   interrupt-off window. */
void ADC_MeasurementSetDeadTimeCounts(uint16_t counts);

/* ADC1_2_IRQHandler entry. */
void ADC_MeasurementJEOCIRQ(void);

/* Start one injected sequence without waiting for it (DTC only).
 *
 * DTC commutates asynchronously to TIM1, so its sampling is scheduled from the
 * control tick instead of the carrier compare. The conversion is collected by
 * the normal JEOC path, so the frame is still validated against the real leg
 * pins. Returns false when a sequence is still in flight, the blanking window is
 * active, or the caller must retry next tick. */
bool ADC_MeasurementRequestInjected(void);

/* Select the event that starts the injected group.
 *
 * Engines whose duty defines the sample instant use TIM1_CC4. DTC switches to
 * the software start for its whole session: it forces output levels
 * asynchronously, so a carrier-compare sample belongs to no particular vector
 * and 111 frames (no low-side conduction) would be mixed into the DTC's own
 * schedule.
 *
 * Both selections keep JEXTTRIG set. On STM32F1 the software start is itself a
 * JEXTSEL entry (111 = JSWSTART), so the enable is shared and clearing it
 * disables the injected group completely - including JSWSTART. */
void ADC_MeasurementUseCarrierTrigger(bool enable);

/* Sampler housekeeping, called unconditionally from the main loop.
 *
 * It refreshes the slow regular-group shunt snapshot, maintains the idle zero
 * offset, and takes a software-started sample if the hardware trigger has gone
 * quiet. It is deliberately NOT called from the readout path: sampling must not
 * depend on the host being connected, on telemetry being enabled, or on the TX
 * ring having room, otherwise a serial outage silently stops acquisition until
 * the mode is restarted. */
void ADC_MeasurementService(void);

/* ---------------------------------------------------------------------------
 * Measurement access
 * ------------------------------------------------------------------------- */

/* One coherent snapshot for telemetry: phase currents in mA plus
   slow_raw[0] = DC-bus code and slow_raw[1] = NTC code from the regular group.
   When two phases conducted, the third is reconstructed from Iu+Iv+Iw = 0.
   When only ONE phase conducted (180-degree drive: square mode, DTC forced
   vectors) only that phase is reported; the other two stay at exactly 0
   instead of being split from the return current, which is not observable.
   The currents are NOT rounded back into ADC codes: the old raw[] contract
   truncated twice toward zero and cost up to one ADC LSB per phase (8.06 mA
   with the old 2 mOhm assumption, 1.30 mA with the calibrated 12.352 mOhm). */
void ADC_ReadTelemetry(int32_t phase_ma[3], uint16_t slow_raw[2]);

/* Signed phase currents in mA. valid_mask returns one bit per phase:
   1 = this phase carried a real low-side sample in the published frame.
   A phase whose leg was floating (both switches off) is exactly zero and is
   reported through reconstructed_mask; a phase solved from Iu+Iv+Iw = 0 is
   also reported there - both from the same frame, never from another carrier
   period. With a single conducting phase the other two stay 0 and are neither
   valid nor reconstructed. */
bool ADC_ReadCurrents(int32_t ma[3], uint8_t *valid_mask,
                      uint8_t *reconstructed_mask);

/* Where the injected sequence must start so that all three ranks convert
   inside the common low-side conduction window of this carrier period.
   Called by the modulation engine (which owns TIM1->CCR4) with the duty values
   it is about to commit; the result is preloaded and therefore takes effect on
   the same update event as CCR1..3. Pure function: reads TIM1.PSC, never
   writes any timer register. */
uint16_t ADC_SamplerPickTrigger(uint16_t arr, uint16_t ccr1, uint16_t ccr2,
                                uint16_t ccr3);

uint32_t ADC_ReadBusMillivolt(void);

int32_t ADC_CurrentMilliamp(uint16_t raw, uint8_t phase_index);
uint32_t ADC_BusMillivolt(uint16_t raw);

/* Force a fresh zero-offset capture. Refuses unless the power stage is idle
   (MOE off) so it can only ever store a genuine no-current offset. */
void ADC_CurrentSenseRecalibrate(void);

/* True when the power stage is disabled (TIM1 MOE off): no phase current can
   flow, so any shunt reading is the true zero offset. */
bool ADC_IsOutputIdle(void);

/* Low-end (low-current-range) accuracy control. DTC is current-independent and
   never calls these; they only refine the shunt readout for the current-dependent
   modes, telemetry and protection. The NTC is the IPM temperature and is
   deliberately not involved. */
void ADC_SetLowEndDeadbandMa(int32_t ma);
int32_t ADC_GetLowEndDeadbandMa(void);
void ADC_SetEmaDivisor(uint8_t n);
uint8_t ADC_GetEmaDivisor(void);
void ADC_SetAutoCalEnabled(bool en);
bool ADC_GetAutoCalEnabled(void);

/* ---------------------------------------------------------------------------
 * Diagnostics
 * ------------------------------------------------------------------------- */

typedef struct {
    uint8_t  valid_mask;         /* last trigger: low-side conducting per phase */
    uint8_t  reconstructed_mask; /* phases filled by Iu+Iv+Iw = 0 */
    uint16_t divider;            /* carrier periods per sample */
    uint32_t sequence;           /* injected conversion counter */
    uint32_t window_low_count;   /* triggers with at least one narrow window */
    uint32_t age_ms;             /* time since the last injected conversion */
    uint16_t window_counts;      /* TIM1 counts the slowest rank needs in total */
    uint8_t  trigger_dead;       /* 1 = hardware trigger produced nothing; software fallback in use */
    uint32_t software_samples;   /* gated software conversions taken by the fallback */
    uint32_t rejected_samples;   /* conversions dropped because no low side conducted */
    uint32_t degenerate_windows; /* carrier periods where only the widest phase fit */
} ADCSampleDiagnostics_t;

void ADC_GetSampleDiagnostics(ADCSampleDiagnostics_t *diag);

/* Low-end (low-current-range) tuning state, surfaced for diagnostics. */
typedef struct {
    int32_t  deadband_ma;      /* current snap-to-zero band, mA (0 = off) */
    uint8_t  ema_divisor;      /* 0 = off; otherwise alpha = 1 / divisor */
    uint8_t  autocal_enabled;  /* idle offset self-maintenance on/off */
    uint32_t autocal_count;    /* number of idle re-zero events since boot */
    uint16_t offset_raw[3];    /* current per-phase zero offset, ADC codes */
} ADCLowEndDiagnostics_t;

void ADC_GetLowEndDiagnostics(ADCLowEndDiagnostics_t *d);

#endif /* ADC_MEASUREMENT_H */
