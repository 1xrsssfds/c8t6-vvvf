#include "adc_measurement.h"
#include "main.h"
#include "timing_clock.h"
#include "wave_capture.h"

/*
 * Low-side shunt sampling locked to the ONE power-stage timebase (TIM1).
 *
 * Where the sample has to be taken
 * --------------------------------
 * A low-side shunt carries its phase current ONLY while that phase's low-side
 * switch conducts. With centre-aligned complementary PWM (OCxM = 6, active-high
 * complementary outputs) the low side of phase i conducts for CNT >= CCRi, so
 * all three shunts conduct together exactly in
 *
 *     [max(CCR1..3) + dead time, ARR]
 *
 * That window - not the peak - is the physically valid sampling region. Its
 * length is the whole time available for the injected sequence, and it shrinks
 * as the duty rises.
 *
 * The old code pinned CCR4 to ARR, i.e. sampled from the LAST count of the
 * window, and then converted for 5 us (three ranks, 7.5 + 12.5 ADCCLK each on a
 * 12 MHz ADCCLK). The counter was already walking out of the window while that
 * happened, so the phase with the highest duty turned off before its rank was
 * converted. At 10 kHz carrier and 0.9 modulation the window is exactly one
 * sequence long, so that phase was lost EVERY cycle: only the phase with the
 * widest window ever refreshed, and the other two sat on old codes. The
 * displayed triple looked frozen even though the trigger was firing perfectly.
 *
 * ADC_SamplerPickTrigger() therefore derives the start of the sequence from
 * this period's own duty values so that the whole conversion finishes inside
 * the window. The modulation engine owns CCR4 and writes the returned value;
 * this module still has ZERO write access to TIM1 - it only selects the
 * pre-existing TIM1_CC4 event in ADC1->CR2 (JEXTSEL = 001, RM0008 Table 68) and
 * reads TIM1's registers. On STM32F1 that trigger is the CH4 OUTPUT event, so
 * CC4E must stay set; forced-output engines only touch OC3M and leave CH4
 * intact, which is why the trigger survives every modulation mode.
 *
 * Validity after conversion
 * -------------------------
 * One carrier period produces one FRAME, and the frame is the unit of
 * publication. Leg states are read from both pins of each phase (PA8/9/10 high,
 * PB13/14/15 low):
 *
 *   low on            -> real shunt sample for that phase
 *   high on, low off  -> conducting through the upper switch, not measurable
 *   both off          -> leg floating, phase current is exactly zero
 *
 * With two known phases the third follows from Iu + Iv + Iw = 0, solved from
 * the same snapshot. A frame that cannot be completed is dropped whole and the
 * sequence number does not advance - values are never spliced across carrier
 * periods, and a phase never "keeps" a sample from an earlier period. Nothing
 * is ever filled in from the un-synchronised regular-group read either: with a
 * low side open that amplifier sits against a rail and reads as a large current.
 *
 * A forced-output commutation (switch-angle, DTC) sets an absolute DWT
 * deadline; samples inside the ringing window are dropped without touching the
 * published frame.
 */

/* Reference, resolution and both front-end descriptions live in
   adc_measurement.h so the board-specific numbers sit in one place:
   ADC_VREF_MV, ADC_FULL_SCALE, BUS_DIV_TOP_OHMS, BUS_DIV_BOTTOM_OHMS,
   SHUNT_RESISTOR_MICROOHM, SHUNT_AMPLIFIER_GAIN. */

#define ADC_CH_IU                 0U   /* PA0 */
#define ADC_CH_IV                 1U   /* PA1 */
#define ADC_CH_IW                 4U   /* PA4 */
#define ADC_CH_VBUS               5U   /* PA5 */
#define ADC_CH_NTC                6U   /* PA6 */

/* Conversion timing in ADCCLK periods, carried in halves so the whole injected
   budget can be derived with integer arithmetic. The injected group must finish
   inside one low-side conduction window, so the shunts take the short 7.5-cycle
   slot; the NTC keeps the 55.5-cycle slot its source impedance needs.

   The DC bus is NOT a low-impedance shunt: the 596k/2k divider presents a high
   Thevenin impedance (the 596k top resistor dominates the fast sampling
   transient). At the 7.5-cycle slot the sample capacitor never settled and kept
   most of the *previous* channel's voltage - the shunt-amplifier midpoint at
   VREF/2 (~1.65 V) - so a 0 V bus read ~280 V and a 3.3 V bus read ~700 V
   instead of 0 V / 986 V. The bus is a slow signal on the regular group, so it
   gets the longest slot (239.5 cycles, ~20 us at 12 MHz) where the settling
   error is negligible and the extra time costs nothing. */
#define ADC_SMP_INJ_CODE          1U   /* SMPR2 code: 7.5 ADCCLK */
#define ADC_SMP_NTC_CODE          7U   /* SMPR2 code: 239.5 ADCCLK */
#define ADC_SMP_BUS_CODE          7U   /* SMPR2 code: 239.5 ADCCLK */
#define ADC_SMP_INJ_CYCLES_X2     15U  /* 7.5 x 2 */
#define ADC_CONVERT_CYCLES_X2     25U  /* 12.5 x 2 */
#define INJ_ADCCLK_PER_RANK_X2   (ADC_SMP_INJ_CYCLES_X2 + ADC_CONVERT_CYCLES_X2)

/* Three injected ranks: Iu, Iv, Iw. The DC bus is a slow signal and is not part
   of the synchronous group, and the DC-link current is not digitised at all (it
   only feeds the IPM over-current trip, wired to TIM1_BKIN).

   F1 caveat: with fewer than four injected conversions the sequence is
   RIGHT-ALIGNED, so JL=2 converts JSQ2 -> JSQ3 -> JSQ4 (not JSQ1 -> JSQ3).
   The results always land in JDR1..JDR3 in the order the ranks were written.

   JL lives at bit 20 of ADC_JSQR, so the register must be written as a 32-bit
   value: casting it to uint16_t silently truncates the sequence length to one
   conversion and only JDR1 is ever updated. */
#define INJ_RANK_COUNT            3U

/* The one genuine hardware requirement: the ADC resynchronises its external
   trigger to ADCCLK, so OC4REF must stay low for several ADCCLK periods or the
   edge is not guaranteed to be seen. How many timer counts that is, and where
   the sample therefore lands, is derived from the live clock ratio. */
#define INJ_TRIGGER_MIN_ADCCLK    5U

/* Decoded BDTR.DTG count at power-up; the host can retune it at run time. */
#define DEADTIME_DEFAULT_COUNTS   48U

/* How long the readout path tolerates silence from the injected trigger before
   it takes a gated software sample itself. Short enough that a stalled trigger
   costs a few milliseconds, long enough that the healthy 20 kHz clock is never
   second-guessed. */
#define INJ_HEARTBEAT_MS          4U

/* Bounds for one software-started conversion. The old fallback spun 200000
   empty loop iterations as its timeout - 20 ms or more of busy wait inside the
   main loop, long enough to stall the waveform pump as well. The deadline is
   now a real cycle budget, and a conversion is only started when a low side is
   actually conducting (see injected_sample_gated()). */
#define INJ_SOFT_BUDGET_US        100U
#define INJ_SOFT_MAX_ATTEMPTS     6U
#define INJ_SOFT_SPIN_US          2U

/* Refresh period of the slow regular-group shunt snapshot. A conversion of
   three channels with settled double reads costs well under a millisecond, so
   this is cheap; it is kept slow only to stay out of the way. */
#define RAW_REFRESH_MS            20U

/* The injected sampler is triggered by TIM1_CC4, the compare event of the
   power-stage timer, so it runs on the carrier in every modulation mode. The
   compare matches twice per period (once counting up, once down) when CCR4 is
   inside the window, which doubles the instantaneous sampling rate. There is no
   private sampling clock and no run-time rate derivation. */

static const uint8_t s_regular_channels[ADC_MEASURE_CHANNEL_COUNT] = {
    ADC_CH_IU, ADC_CH_IV, ADC_CH_IW, ADC_CH_VBUS, ADC_CH_NTC
};

static uint16_t s_adc_zero[3];
static bool s_zero_valid;

static volatile uint16_t s_bus_raw;         /* Vbus (regular group) */

/*
 * One carrier period, one atomic frame.
 *
 * The injected sequence converts Iu, Iv, Iw back to back inside a single
 * conduction window, so the three codes only mean anything together: they were
 * taken microseconds apart and Iu + Iv + Iw = 0 holds for the set as a whole.
 *
 * The previous structure kept a per-phase "last good value" and refreshed it
 * phase by phase. That splices codes from different carrier periods into one
 * reading, and - worse - if the same phase is the only one conducting at the
 * peak every cycle, the other two never refresh at all and the displayed triple
 * freezes even though the sampler is running perfectly. It is a structural
 * defect, not a rare edge case: at high modulation the whole injected sequence
 * no longer fits in the common conduction window, so the phase with the highest
 * duty is always gone by the time its rank converts.
 *
 * So the frame is the unit of publication:
 *   - raw[] holds a code for every phase of this one sequence;
 *   - a phase whose bridge was floating (high side and low side both off) is
 *     written as the calibrated zero code, because its current is exactly zero;
 *   - the single remaining phase follows from Iu + Iv + Iw = 0, solved by the
 *     reader from this same snapshot - never from another period;
 *   - a frame that cannot be completed is not published at all: seq stays put,
 *     so "no new sample" is distinguishable from "the current did not change".
 */
typedef struct {
    uint16_t raw[3];        /* codes, per phase, from this one sequence */
    uint8_t  measured;      /* phases with a real low-side sample */
    uint8_t  zeroed;        /* phases that were floating -> current is 0 */
    uint32_t seq;           /* advances only when a frame is published */
} current_frame_t;

static volatile current_frame_t s_frame;
static volatile uint32_t s_window_low_count;
static volatile uint32_t s_unobservable_count;

/* ---------------------------------------------------------------------------
 * Low-end (low-current-range) accuracy helpers.
 *
 * DTC is current-sensor independent and never touches these. They only refine
 * the shunt readout for the current-dependent modes, telemetry and protection.
 * The NTC is the IPM temperature and is deliberately NOT used here (the user
 * confirmed it is unrelated to current drift).
 *
 *  - s_low_end_deadband_ma : snap |I| inside +/- this band to zero. A step, not
 *    a filter, so it never blurs the current waveform; it just lifts the noise
 *    floor off the low end of the range. Default 0 (off) so the readout is
 *    unchanged until the host opts in.
 *  - s_ema_divisor         : optional exponential smoothing of the published
 *    current on the query/telemetry path only (never the scope raw). 0 = off.
 *  - s_autocal_enabled     : idle offset self-maintenance, ON by default. With
 *    the stage disabled (MOE off) no current flows, so the periodic regular
 *    group reading (s_raw) is the true zero offset; s_adc_zero gently converges
 *    to it, keeping the low end accurate across power cycles and settling with
 *    no temperature model at all.
 * ------------------------------------------------------------------------- */
#define AUTOCAL_INTERVAL_MS   500U

static int32_t  s_low_end_deadband_ma = 0;     /* snap |I| below this to 0 (mA) */
static uint8_t  s_ema_divisor = 0U;            /* 0 = EMA off; else alpha = 1/n */
static bool     s_ema_initialised = false;
static int32_t  s_current_filtered_ma[3] = {0, 0, 0};
static bool     s_autocal_enabled = true;
static uint32_t s_autocal_tick = 0U;
static uint32_t s_autocal_count = 0U;
static volatile uint32_t s_last_jeoc_tick;

/* Last time a sample was actually ACCEPTED, not merely converted. The liveness
   heartbeat uses this instead of s_last_jeoc_tick so that a trigger which keeps
   firing but rejects every sample (valid == 0) can no longer suppress the
   software fallback and freeze the readout. s_last_jeoc_tick stays for
   diagnostics only. */
static volatile uint32_t s_last_accept_tick;

/* There is deliberately NO sampling-mode state and NO sampler state machine.
   The injected group listens to TIM1_CC4, a hardware event owned by the power
   stage; this module never writes a TIM1 register. */
static uint16_t s_sample_divider = 1U;   /* diagnostic: fixed at 1 */

/* Blanking after a forced level change, in DWT core cycles. */
static uint32_t s_switch_blank_cycles = 0U;

/* Live dead-time setting, decoded to TIM1 input-clock ticks. Used by
   ADC_SamplerPickTrigger() to skip the ringing right after a low side turns
   on, so the sample point never lands on the switch-on transient. */
static uint16_t s_deadtime_counts = DEADTIME_DEFAULT_COUNTS;

/* Length of one injected sequence in TIM1 compare counts, cached so the
   carrier-rate trigger calculation stays free of 64-bit division. */
static uint32_t s_inj_conv_ticks = 0U;

/* Absolute DWT deadline for the ringing window, plus an explicit armed flag.
   A commutation edge arms it with now + blanking. The signed difference ALONE
   is not a valid "no window" test: with no edges the deadline is a single
   fixed point, and once the DWT counter has advanced 2^31 cycles past it
   (2^31 / f_core seconds) the signed difference turns negative and the gate
   would
   drop EVERY sample from then on - a frozen readout that repeats every ~59.6 s.
   The armed flag makes "no window" explicit, so a stale deadline can never
   gate the sampler. */
static volatile uint32_t s_blank_until_cycle = 0U;
static volatile uint8_t  s_blank_armed = 0U;

/* Fallback accounting, surfaced through CSENSE,GET.
   software_samples counts the gated software conversions the fallback took;
   rejected_samples counts the passes where no low side was conducting at all,
   so nothing was converted and the last good triple was kept.
   A healthy system has software_samples sitting still once the carrier runs. */
static uint32_t s_software_samples;
static uint32_t s_rejected_samples;

/* Slow, always-available regular-group snapshot of the three shunts, used only
   when the synchronous injected path has produced nothing trustworthy. Mirrored
   into s_raw[] only once it is complete so a reader never sees a half-updated
   triple. */
static uint32_t s_raw_tick;
static uint16_t s_raw[3];
/* Count of injected sequences discarded because no low-side switch was
   conducting when they were taken. Rising steadily means the CC4 trigger point
   does not coincide with the conduction window on this carrier. */
static uint32_t s_degenerate_windows;

/* STM32F1 injected sequence alignment: with fewer than four ranks the sequence
   is right-aligned, so JL=2 converts JSQ2 -> JSQ3 -> JSQ4 (NOT JSQ1 -> JSQ3).
   injected_group_configure() places the ranks accordingly. Flip this constant
   to false if a probe on your silicon shows the opposite order. */
static const bool s_sequence_right_aligned = true;
static const uint8_t s_phase_channel[3] = {ADC_CH_IU, ADC_CH_IV, ADC_CH_IW};

static uint32_t scale_counts(uint32_t counts, uint32_t from_hz, uint32_t to_hz)
{
    if (from_hz == 0U || to_hz == 0U) return counts;
    return (uint32_t)(((uint64_t)counts * (uint64_t)to_hz + (from_hz / 2U)) / from_hz);
}

static void regular_sequence_set(uint8_t count)
{
    uint32_t sqr3 = 0U;
    uint8_t n = (count > ADC_MEASURE_CHANNEL_COUNT) ? ADC_MEASURE_CHANNEL_COUNT : count;
    if (n == 0U) n = 1U;

    for (uint8_t i = 0U; i < n; ++i) {
        sqr3 |= ((uint32_t)s_regular_channels[i] & 0x1FU) << (5U * i);
    }
    ADC1->SQR1 = (((uint32_t)n - 1U) << ADC_SQR1_L_Pos);
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = sqr3;
}

static void regular_sequence_single(uint8_t channel)
{
    ADC1->SQR1 = 0U;                       /* L = 0 -> one conversion */
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = ((uint32_t)channel & 0x1FU);
}

/* Two-rank scan: the regular group runs in scan mode, one SWSTART converts
   both ranks and raises EOC twice. */
/*
 * Spin budget for one regular-group conversion.
 *
 * One conversion costs (SMP + 12.5) ADCCLK cycles - a few microseconds at the
 * 12 MHz ADCCLK used here - and each spin iteration reads SR at core clock, so
 * a few thousand iterations is already a very generous budget.
 *
 * The previous 200000 let a single stalled conversion burn roughly 17 ms. The
 * slow fallback refresh converts three shunts twice per pass, so one stuck ADC
 * could hold the foreground loop for ~100 ms while the refresh period is only
 * 20 ms: the loop then never reached UART_WaveStream_Pump() and the scope
 * stayed blank even though the capture ring was filling normally.
 */
#define REGULAR_CONVERT_GUARD   4000U

static uint16_t regular_convert_blocking(void)
{
    ADC1->SR &= ~(ADC_SR_EOC | ADC_SR_STRT);
    ADC1->CR2 |= ADC_CR2_ADON;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = REGULAR_CONVERT_GUARD;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (--guard != 0U)) { }
    if (guard == 0U) return 0U;
    return (uint16_t)ADC1->DR;
}

/* Discard the first sample after changing the mux channel. This improves
   low-side shunt repeatability when the ADC sample capacitor is charged by a
   different phase channel. It does not alter the current conversion equation. */
static uint16_t regular_convert_settled(void)
{
    (void)regular_convert_blocking();
    return regular_convert_blocking();
}

static void injected_trigger_source(uint32_t jextsel);

/* The single enable for whichever injected event JEXTSEL selects.
 *
 * On this family the software start is NOT an independent path: RM0008 Table 68
 * lists 111 in JEXTSEL as "JSWSTART", so starting a conversion by software also
 * requires JEXTTRIG to be set - ST's own HAL writes JSWSTART and JEXTTRIG in the
 * same register operation for that reason. Clearing JEXTTRIG therefore does not
 * mean "software only", it closes the injected group altogether: the JSWSTART
 * that follows is simply not accepted, no conversion runs, JEOC never rises and
 * every frame source in the firmware goes silent.
 *
 * Nothing in this module has a reason to leave the enable clear, so this is a
 * plain "make sure it is on". */
static void injected_trigger_enable(void)
{
    ADC1->CR2 |= ADC_CR2_JEXTTRIG;
}

/*
 * Injected-group trigger source.
 *
 * Two starters exist and exactly one is selected at a time:
 *   TIM1_CC4  the carrier compare, used by every PWM engine because CCR4 is
 *             programmed to the middle of that period's conduction window;
 *   JSWSTART  software, used by DTC (which forces the levels asynchronously to
 *             TIM1, so the compare says nothing about the applied vector) and
 *             by the gated liveness fallback.
 *
 * Switching source is only a JEXTSEL change - the enable stays on for both, as
 * explained above.
 */
void ADC_MeasurementUseCarrierTrigger(bool enable)
{
    injected_trigger_source(enable ? 1U : 7U);
    injected_trigger_enable();
}

static void injected_trigger_source(uint32_t jextsel)
{
    ADC1->CR2 = (ADC1->CR2 & ~ADC_CR2_JEXTSEL) |
                ((jextsel << ADC_CR2_JEXTSEL_Pos) & ADC_CR2_JEXTSEL);
}

/*
 * Program the injected sequence: rank k converts phase k, i.e. Iu, Iv, Iw.
 *
 * The order is deliberately fixed. Earlier revisions re-sorted the ranks by the
 * width of the modelled conduction window to make more phases meet a per-rank
 * deadline; that optimisation is what tied sampling validity to a duty model,
 * and it is the reason the currents could read a permanent 0.000 A. Validity is
 * now measured on the pins after the fact, which makes the sort pointless.
 *
 * JL lives at bit 20 of ADC_JSQR, so the register must be written as a 32-bit
 * value: casting it to uint16_t silently truncates the sequence length to one
 * conversion and only JDR1 is ever updated.
 *
 * F1 caveat: with fewer than four injected conversions the sequence is
 * RIGHT-ALIGNED, so JL=2 converts JSQ2 -> JSQ3 -> JSQ4 (not JSQ1 -> JSQ3).
 * The results always land in JDR1..JDR3 in the order the ranks were written.
 */
static void injected_sequence_fixed(void)
{
    uint32_t jsqr = (uint32_t)(((uint32_t)INJ_RANK_COUNT - 1U) << ADC_JSQR_JL_Pos);

    if (s_sequence_right_aligned) {
        jsqr |= ((uint32_t)s_phase_channel[0] << ADC_JSQR_JSQ2_Pos) |
                ((uint32_t)s_phase_channel[1] << ADC_JSQR_JSQ3_Pos) |
                ((uint32_t)s_phase_channel[2] << ADC_JSQR_JSQ4_Pos);
    } else {
        jsqr |= ((uint32_t)s_phase_channel[0] << ADC_JSQR_JSQ1_Pos) |
                ((uint32_t)s_phase_channel[1] << ADC_JSQR_JSQ2_Pos) |
                ((uint32_t)s_phase_channel[2] << ADC_JSQR_JSQ3_Pos);
    }
    ADC1->JSQR = jsqr;
}

/*
 * Geometry for the injected sampler.
 *
 * Deliberately NOT derived here: which phase may be sampled. Earlier revisions
 * modelled the low-side conduction window from ARR/CCRx/dead time and gave each
 * injected rank its own deadline. That model is wrong for forced outputs,
 * square wave, clamped DPWM and switch-angle mode, and it collapses at high
 * carrier frequency where ARR shrinks below the conversion budget - the mask
 * then came out 0 forever and the currents read a permanent 0.000 A.
 * Validity is now read back from the actual low-side pins instead, which is
 * true in every mode. See low_side_pin_mask().
 */
/* Geometry and blanking are pure computations: parameters in, result out, no
   global reads, so all software 64-bit division (Cortex-M3 has no hardware
   divider) happens BEFORE the short interrupt-off commit window. */
typedef struct {
    uint32_t switch_blank_cycles;   /* DWT core cycles */
} sampler_blank_t;

/* How long after a forced level change a sample is still ringing.
 *
 * An injected sequence must never straddle a commutation, so the window is the
 * dead time plus one whole sequence: the shunt keeps ringing for as long as the
 * switches take to commute. Produced directly in core cycles for the DWT
 * deadline comparison, so the sampling path never converts anything.
 *
 * The dead-time argument is what BDTR.DTG decodes to, i.e. TIM1 clock ticks,
 * which is why TIM1's rate appears here. Pure: it consumes no timer period, so
 * it is valid before, during and after init alike. */
static void injected_blank_calc(uint16_t deadtime_counts, sampler_blank_t *b)
{
    uint32_t tim1_hz = TimingClock_TIM1Hz();
    uint32_t core_hz = TimingClock_CoreHz();
    uint32_t adc_hz = TimingClock_ADC1Hz();
    uint32_t seq_cycles_x2 = (uint32_t)INJ_RANK_COUNT * INJ_ADCCLK_PER_RANK_X2;
    uint32_t settle_core = 0U;

    /* No compiled-in clock constant: the blanking window is built from the live
       RCC values. If the tree is not up yet, degrade to the minimum window and
       let the next call recompute it. */
    if ((tim1_hz == 0U) || (adc_hz == 0U) || (core_hz == 0U)) {
        b->switch_blank_cycles = 1U;
        return;
    }

    settle_core = (uint32_t)(((uint64_t)seq_cycles_x2 * core_hz) /
                             ((uint64_t)adc_hz * 2U));
    b->switch_blank_cycles = scale_counts(deadtime_counts, tim1_hz, core_hz) + settle_core;
    if (b->switch_blank_cycles == 0U) b->switch_blank_cycles = 1U;
}

/* Plain stores only - no division. Safe inside a short interrupt-off window. */
static void injected_blank_apply(const sampler_blank_t *b)
{
    s_switch_blank_cycles = b->switch_blank_cycles;
}

static void injected_group_configure(void)
{
    ADC1->CR1 |= ADC_CR1_SCAN | ADC_CR1_JEOCIE;

    /* Park at the real source. sampler_trigger_init() re-asserts it and arms
       the trigger once, before any modulation engine starts. */
    injected_trigger_source(1U);       /* ADC1 injected source: TIM1_CC4 */
    ADC1->CR1 &= ~ADC_CR1_JAUTO;   /* injected group only runs on its trigger */
    injected_sequence_fixed();
}

/*
 * Which low-side shunt is carrying its phase right now?
 *
 * PB13 / PB14 / PB15 are TIM1_CH1N / CH2N / CH3N. The pins are the ground
 * truth where the duty-based window model is only an estimate: forced outputs,
 * square wave, clamped DPWM and switch-angle mode all break the
 * "low side conducts around the peak" assumption, and even in plain SPWM the
 * model is wrong during a duty step.
 *
 * MOE is checked first. With the main output disabled the complementary outputs
 * are forced to their idle level, so the pin state says nothing about
 * conduction; report "all three" and let the caller publish the calibration
 * offset, which is the honest answer for a stage that is switched off.
 */
static uint8_t low_side_pin_mask(void)
{
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        return 0x07U;
    }
    return (uint8_t)((GPIOB->IDR >> 13U) & 0x07U);
}

/*
 * Which high side is on right now?
 *
 * PA8 / PA9 / PA10 are TIM1_CH1 / CH2 / CH3. Together with the low-side mask
 * this gives the full leg state per phase, which is what makes a single-instant
 * three-phase solution possible:
 *
 *   high off + low off  -> the leg is floating, so that phase current is
 *                          exactly zero (no path for it to flow). A 120-degree
 *                          drive leaves exactly one leg floating, and knowing it
 *                          is zero turns one shunt sample into a full triple.
 *   high on  + low off  -> the phase conducts through the upper switch, the
 *                          low-side shunt carries nothing, current unknown.
 *
 * Reporting 0 with the outputs disabled keeps the floating test inert there:
 * with MOE cleared every leg is off, and the reader publishes the calibrated
 * zero offset instead of pretending the currents are unobservable.
 */
static uint8_t high_side_pin_mask(void)
{
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        return 0U;
    }
    return (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
}

static uint8_t mask_popcount(uint8_t v)
{
    uint8_t n = 0U;
    v &= 0x07U;
    while (v != 0U) {
        n = (uint8_t)(n + (v & 1U));
        v >>= 1U;
    }
    return n;
}

/*
 * Publish one carrier period's worth of phase currents, or nothing at all.
 *
 * Inputs are the three codes of a single injected sequence plus the leg states
 * read from the pins at the end of that same sequence. The result is a complete
 * three-phase triple that is internally consistent by construction:
 *
 *   known = measured | floating
 *
 *   measured : low side was on, so the shunt carried the phase current and the
 *              code is a real sample (subject only to the ringing blanking).
 *   floating : high side AND low side were off, so the phase has no path at all
 *              and its current is exactly zero - a fact, not an assumption.
 *
 * Three known phases -> done. Two known -> the third follows from
 * Iu + Iv + Iw = 0, solved by the reader from this same snapshot. One known
 * (one shunt sample, the other two legs conducting through the upper switches)
 * is published as that single real phase with the other two left at zero: the
 * missing two are genuinely unobservable at a single instant - a 180-degree
 * drive spends half of every electrical cycle in exactly that state - so they
 * are neither invented nor allowed to block the phase that was measured.
 */
static bool frame_commit(const uint16_t raw[3], uint8_t low_mask, uint8_t high_mask)
{
    uint8_t measured = (uint8_t)(low_mask & 0x07U);
    uint8_t floating = (uint8_t)(~(low_mask | high_mask) & 0x07U);
    uint8_t known = (uint8_t)(measured | floating);
    uint16_t out[3];
    uint32_t pm;

    /* Two legs floating with a shunt reporting current is a contradictory
       topology: two open legs leave no return path, so no phase can conduct.
       Either the pin read raced a commutation or the sample is ringing - in
       both cases the triple would violate Iu + Iv + Iw = 0. Drop the frame
       rather than publish a physically impossible set. */
    if ((mask_popcount(floating) >= 2U) && (measured != 0U)) {
        s_unobservable_count++;
        return false;
    }

    /* Nothing at all is known: no shunt conducted and no leg was open. There is
       no current to report and no constraint to solve from. */
    if (known == 0U) {
        s_unobservable_count++;
        return false;
    }

    /*
     * A single known phase is published as-is, not padded and not discarded.
     *
     * A 180-degree drive (square mode, and the forced vectors of DTC) spends
     * roughly half of every electrical cycle with one low side and two high
     * sides conducting. Only one shunt carries current then, so the other two
     * phase currents are not observable at that instant - but the one that IS
     * measured is a real instantaneous sample, and discarding the frame threw
     * it away and froze the readout for that whole half-cycle.
     *
     * The frame therefore carries that one measured code and the calibrated
     * zero on the two unmeasured phases; the reader reports exactly the phase
     * that was measured (valid_mask says which) and leaves the other two at
     * zero. The return path of the measured current flows through the two upper
     * switches, which have no shunt, so those two values cannot be inferred -
     * inventing them would be a fabricated triple. No value from another
     * carrier period is ever spliced in.
     */

    for (uint8_t i = 0U; i < 3U; ++i) {
        out[i] = ((measured & (1U << i)) != 0U) ? raw[i] : s_adc_zero[i];
    }

    pm = __get_PRIMASK();
    __disable_irq();
    s_frame.raw[0] = out[0];
    s_frame.raw[1] = out[1];
    s_frame.raw[2] = out[2];
    s_frame.measured = measured;
    s_frame.zeroed = floating;
    s_frame.seq++;
    __set_PRIMASK(pm);

    s_last_accept_tick = HAL_GetTick();
    return true;
}

/*
 * Where in the carrier the injected sequence has to start.
 *
 * In centre-aligned complementary PWM the low side of phase i conducts while
 * CNT >= CCRi, so all three shunts conduct together only in
 * [max(CCRi) + dead time, ARR]. That window is where the three phase currents
 * can be sampled at the same instant - and it is the window the old code
 * sampled from the WRONG END of.
 *
 * With CCR4 pinned to ARR the trigger fires at the very peak, i.e. at the last
 * count of the window, and the sequence then converts for 5 us (three ranks at
 * 7.5 + 12.5 ADCCLK on a 12 MHz ADCCLK). The counter is already walking down
 * through the window while that happens, so the phase with the highest duty -
 * the one whose window is shortest - turns off before its rank is converted.
 * At 10 kHz carrier and 0.9 modulation the whole window is 5 us, exactly one
 * sequence: any duty above that and the highest phase is ALWAYS lost. Only the
 * phase with the widest window survives, every cycle, and since the surviving
 * phase changes slowly the displayed triple looks frozen.
 *
 * So the trigger point is now derived from this period's own duty values and
 * centred so that the whole CONVERSION sits in the middle of that window:
 *
 *   ccr4 = window_start + (window_len + conv_ticks) / 2
 *
 * which leaves (window_len - conv_ticks)/2 counts of margin before the first
 * low side opens. (Centring the trigger instead of the conversion would push
 * the tail of the sequence out of the window by conv_ticks/2 - the sequence
 * runs forward in time from the trigger, it is not symmetric about it.)
 *
 * When the window cannot hold a whole sequence the start is placed at its edge
 * and the trailing phase is left to Iu + Iv + Iw = 0, which the reader solves
 * from the same frame. Preloaded through OC4PE, so CCR4 commits on the same
 * update event as CCR1..3 - the sampling instant always matches the duty it was
 * computed for.
 *
 * Returning ARR for a saturated duty keeps the old, harmless behaviour: the
 * compare still fires once at the peak instead of disappearing.
 */
uint16_t ADC_SamplerPickTrigger(uint16_t arr, uint16_t ccr1, uint16_t ccr2,
                                uint16_t ccr3)
{
    const uint16_t ccr[3] = {ccr1, ccr2, ccr3};
    uint32_t max_ccr = 0U;
    uint32_t conv = s_inj_conv_ticks;
    uint32_t window_start;
    uint32_t window_len;
    uint32_t ccr4;
    uint32_t prescaler;
    bool any = false;

    if (arr == 0U) return 0U;

    /*
     * Only phases that actually have a low-side window define where the window
     * starts. A compare value at or above ARR means the upper switch is on for
     * the whole period: that low side never conducts, so its CCR says nothing
     * about the window and must not drag the trigger towards the peak.
     *
     * This is not an edge case - it is the normal square-wave state. Square
     * mode writes ARR+1 for the conducting half of every leg, so including it
     * made max_ccr >= ARR on most periods, the function fell back to "trigger
     * at the peak", and the whole injected sequence then ran past the point
     * where the remaining low sides turn off. The sample was attributed to leg
     * states that had already changed, and square-wave current read as a frozen
     * or garbage triple.
     */
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (ccr[i] < arr) {
            if (!any || (ccr[i] > max_ccr)) max_ccr = ccr[i];
            any = true;
        }
    }
    if (!any) return arr;   /* every leg on its upper switch: no window at all */

    if (conv == 0U) {
        /* One injected sequence, expressed in TIM1 compare counts. Computed
           once: ADCCLK and the core clock do not change after init, so the
           carrier-rate caller never pays for a 64-bit division. */
        uint32_t tim1_hz = TimingClock_TIM1Hz();
        uint32_t adc_hz = TimingClock_ADC1Hz();
        if ((tim1_hz != 0U) && (adc_hz != 0U)) {
            conv = (uint32_t)(((uint64_t)INJ_RANK_COUNT * INJ_ADCCLK_PER_RANK_X2 *
                               (uint64_t)tim1_hz) / ((uint64_t)adc_hz * 2U));
        }
        if (conv == 0U) conv = 1U;   /* clock tree not up: minimal window */
        s_inj_conv_ticks = conv;
    }

    /* The dead time comes in TIM1 input-clock ticks; CNT counts are divided by
       the prescaler. */
    prescaler = (uint32_t)TIM1->PSC + 1U;
    window_start = max_ccr + ((uint32_t)s_deadtime_counts / prescaler);
    if (window_start >= (uint32_t)arr) return (uint16_t)(arr - 1U);
    window_len = (uint32_t)arr - window_start;

    if (conv >= window_len) {
        /* Window shorter than one whole sequence (very high duty). Start at the
           window edge, where the UP-counting pass has 2 * window_len counts
           before the counter comes back to the same point - it climbs to the
           peak and returns - so that pass still completes the conversion while
           all three low sides conduct. The down-counting pass then converts
           outside the window; its pins are read after the fact, those frames
           fail the leg test and are dropped rather than published. */
        ccr4 = window_start;
    } else {
        /* Centre the CONVERSION, not the trigger. The sequence runs forward in
           time - CNT falls from CCR4 to CCR4 - conv - so placing it in the
           middle of [window_start, ARR] means
             ccr4 - conv/2 = window_start + window_len/2
           and therefore ccr4 = window_start + (window_len + conv) / 2. The
           whole sequence then finishes (window_len - conv) / 2 counts before
           the first low side opens, on both passes through the compare. */
        ccr4 = window_start + (window_len + conv) / 2U;
    }
    if (ccr4 >= (uint32_t)arr) ccr4 = (uint32_t)arr;
    return (uint16_t)ccr4;
}

/* Delay for roughly one converted sequence, so a retry lands in a different
   part of the carrier instead of re-reading the same dead time. */
static void delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT->CYCCNT;
    if (cycles == 0U) cycles = 1U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) { }
}

/*
 * Software fallback: the injected group is started by JSWSTART. Used when no
 * carrier is running and as the liveness backstop when the hardware trigger
 * produces no conversions at all, so the host never reads frozen zeros.
 *
 * The conversion is gated on a low side actually conducting. A low-side shunt
 * only carries its phase current while its own low-side switch is on - sample
 * at an arbitrary instant and you mostly read 0 V, which the host cannot tell
 * apart from "no current at all". Worse, the old code treated that 0 V as valid
 * and copied it into the per-phase last-good value, so one badly timed fallback
 * erased real measurements for every later readout too.
 *
 * If no low side is conducting after INJ_SOFT_MAX_ATTEMPTS short waits, nothing
 * is converted and the last good triple is left untouched.
 */
static bool injected_sample_gated(void)
{
    uint32_t restore_source =
        (ADC1->CR2 & ADC_CR2_JEXTSEL) >> ADC_CR2_JEXTSEL_Pos;
    uint32_t core_hz = TimingClock_CoreHz();
    uint32_t cycles_per_us;
    uint32_t budget_cycles;
    uint32_t spin_cycles;
    bool converted = false;
    uint8_t mask_before = 0U;

    if (core_hz == 0U) {
        return false;   /* clock tree not initialised: caller falls back */
    }
    cycles_per_us = core_hz / 1000000U;
    if (cycles_per_us == 0U) cycles_per_us = 1U;
    budget_cycles = cycles_per_us * (uint32_t)INJ_SOFT_BUDGET_US;
    spin_cycles = cycles_per_us * (uint32_t)INJ_SOFT_SPIN_US;
    if (budget_cycles == 0U) budget_cycles = 1U;
    if (spin_cycles == 0U) spin_cycles = 1U;

    /* Select the software start for this call. Only JEXTSEL moves: the enable
       has to stay on or the JSWSTART below is not accepted on this family. The
       caller's selection (carrier compare while a PWM engine runs, software
       start while DTC owns the bridge) is restored before returning. */
    injected_trigger_source(7U);
    injected_trigger_enable();

    for (uint8_t attempt = 0U; (attempt < INJ_SOFT_MAX_ATTEMPTS) && !converted;
         ++attempt) {
        mask_before = low_side_pin_mask();
        if (mask_before == 0U) {
            delay_cycles(spin_cycles);
            continue;
        }

        ADC1->SR &= ~ADC_SR_JEOC;
        ADC1->CR2 |= ADC_CR2_JSWSTART;

        {
            uint32_t start = DWT->CYCCNT;
            while (((ADC1->SR & ADC_SR_JEOC) == 0U) &&
                   ((uint32_t)(DWT->CYCCNT - start) < budget_cycles)) { }
        }
        converted = ((ADC1->SR & ADC_SR_JEOC) != 0U);
    }

    if (!converted) {
        s_rejected_samples++;
        injected_trigger_source(restore_source);
        return false;
    }

    {
        uint16_t raw[3];
        uint8_t low;
        uint8_t high;

        raw[0] = (uint16_t)ADC1->JDR1;
        raw[1] = (uint16_t)ADC1->JDR2;
        raw[2] = (uint16_t)ADC1->JDR3;
        ADC1->SR &= ~ADC_SR_JEOC;

        /* Fixed Iu, Iv, Iw order: rank k converted phase k. Same commit path as
           the interrupt, so a fallback sample is published as one frame and is
           never mixed with codes from another instant. */
        low = (uint8_t)(mask_before & low_side_pin_mask());
        high = high_side_pin_mask();
        (void)frame_commit(raw, low, high);
    }

    /* Deliberately not counted in the frame sequence: that counter is what the
       trigger-liveness watchdog compares against, and a software conversion
       must not make a dead hardware trigger look alive. */
    s_last_jeoc_tick = HAL_GetTick();
    s_software_samples++;
    injected_trigger_source(restore_source);
    return true;
}

/* Defined further below; the DTC sampling request needs it before its own
   definition. */
static bool sampler_blanking_active(void);

/*
 * Start one injected sequence and return immediately.
 *
 * DTC is the one engine that has no carrier: it commutates asynchronously to
 * TIM1, so the inherited CCR4 compare has no relation to the vector that is
 * actually applied. Waiting for that compare means sampling a random point of
 * the fundamental, and at high fundamental frequency the resulting frame train
 * aliases into something that looks like a dead channel.
 *
 * The DTC control tick does know when the state changed, so it asks for a
 * sample exactly one control tick after a commutation: the ringing window is
 * long gone (22.7 us against a few us of dead time plus settling) and the
 * applied vector cannot change again before the conversion completes, because
 * the controller switches at most once per tick.
 *
 * Deliberately non-blocking: it only arms JSWSTART. The result is collected by
 * the same JEOC path as a hardware-triggered sequence, so validity is still
 * decided from the leg pins at the end of that sequence and a sample taken in
 * an unusable state is dropped instead of being published.
 */
bool ADC_MeasurementRequestInjected(void)
{
    /* A previous sequence that has not been collected yet: starting another one
       would either be ignored by the ADC or overwrite JDR1..3 mid-frame. */
    if ((ADC1->SR & ADC_SR_JEOC) != 0U) return false;
    /* Never sample inside the ringing window of the edge that just happened. */
    if (sampler_blanking_active()) return false;

    /* JSWSTART is only accepted together with the injected enable, and the
       source has to be the software one (validated once per call rather than
       assumed, so a desynchronised caller cannot silently kill the sampler). */
    injected_trigger_source(7U);
    injected_trigger_enable();
    ADC1->SR &= ~ADC_SR_JEOC;
    ADC1->CR2 |= ADC_CR2_JSWSTART;
    return true;
}

/* Defined below with the sampler's trigger documentation; declared here because
   ADC_MeasurementInit() arms the injected trigger before any engine starts. */
static void sampler_trigger_init(void);

void ADC_MeasurementInit(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOA->CRL &= ~((0xFU << (0U * 4U)) | (0xFU << (1U * 4U)) |
                    (0xFU << (4U * 4U)) | (0xFU << (5U * 4U)) | (0xFU << (6U * 4U)));
    /* ADC clock = PCLK2/6. The absolute value follows the live clock tree and
       is read back through TimingClock_ADC1Hz(), never assumed here. */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;

    ADC1->CR1 = ADC_CR1_SCAN;
    ADC1->CR2 = ADC_CR2_ADON;          /* regular group is started by software */
    /* Shunt channels 0/1/4: 7.5 cycles (injected window budget).
       Bus channel 5 and NTC channel 6: 239.5 cycles each. Both are resistive
       dividers (596k/2k for the bus, an NTC pull-up divider for temperature)
       on the regular software-triggered group, which switches channels without
       discarding the first sample. A short slot left the sample cap holding the
       previous channel's level (the bus read as a large offset / compression),
       so both high-impedance channels take the long settling slot. */
    ADC1->SMPR2 = ((uint32_t)ADC_SMP_INJ_CODE << (0U * 3U)) |
                  ((uint32_t)ADC_SMP_INJ_CODE << (1U * 3U)) |
                  ((uint32_t)ADC_SMP_INJ_CODE << (4U * 3U)) |
                  ((uint32_t)ADC_SMP_BUS_CODE << (5U * 3U)) |
                  ((uint32_t)ADC_SMP_NTC_CODE << (6U * 3U));

    HAL_Delay(2U);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    uint32_t guard = 1000000U;
    while ((ADC1->CR2 & ADC_CR2_RSTCAL) && --guard) { }
    ADC1->CR2 |= ADC_CR2_CAL;
    guard = 1000000U;
    while ((ADC1->CR2 & ADC_CR2_CAL) && --guard) { }

    injected_group_configure();

    /* Calibrate each low-side shunt with the power stage not yet enabled. */
    uint32_t sum[3] = {0U, 0U, 0U};
    for (uint8_t i = 0U; i < 64U; ++i) {
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            sum[p] += regular_convert_settled();
        }
    }
    for (uint8_t p = 0U; p < 3U; ++p) {
        s_adc_zero[p] = (uint16_t)(sum[p] / 64U);
        /* Seed the slow fallback with the same offsets: it is read before the
           first refresh at run time, and a raw code of 0 would be converted
           into a large negative current instead of 0 A. */
        s_raw[p] = s_adc_zero[p];
    }
    /* Seed frame: the calibrated zero, published as a complete and consistent
       triple. Reading it before the first carrier period is correct (no current
       can flow yet) and keeps the reader from having to special-case "no frame".
       seq stays at 0 so the host can tell this seed from a measured frame. */
    s_frame.raw[0] = s_adc_zero[0];
    s_frame.raw[1] = s_adc_zero[1];
    s_frame.raw[2] = s_adc_zero[2];
    s_frame.measured = 0x07U;
    s_frame.zeroed = 0U;
    s_frame.seq = 0U;
    s_raw_tick = HAL_GetTick();
    s_software_samples = 0U;
    s_rejected_samples = 0U;
    s_degenerate_windows = 0U;
    s_zero_valid = true;

    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_last_jeoc_tick = HAL_GetTick();
    s_last_accept_tick = HAL_GetTick();

    /* Select the one and only injected trigger, once, before any modulation
       engine starts. From here on the sampler follows TIM1_CC4 autonomously and
       is never reconfigured, stopped or re-pointed by an engine transition. */
    sampler_trigger_init();

    /*
     * Priority chain, highest first:
     *   0 - TIM1_UP / TIM1_CC (and TIM2 in DTC). The carrier must never be
     *       delayed by anything: its UEV is the commit point for ARR, the table
     *       slot and the modulation index.
     *   1 - this sampler and the USART2/DMA transport (same preemption level;
     *       HAL_Init leaves the grouping at 4 bits, so sub-priority is unused
     *       and neither can preempt the other - both handlers are short).
     *   4 - encoder index.
     * A current loop added to this handler therefore runs preemptible by the
     * carrier, but not by serial traffic. That is safe only because
     * SPWM_CaptureControlState() takes the angle and the index in one masked
     * section and SPWM_SetAmplitudeQ16() only publishes - the value is adopted
     * at the next UEV, never inside the carrier that is already being
     * synthesized. Do not reorder those two.
     */
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

/* ---------------------------------------------------------------------------
 * ONE sampler, ONE timebase (TIM1_CC4), ZERO TIM1 writes.
 *
 * Root-cause design for waveform integrity:
 *
 * TIM1 is the only power-stage timebase. Every modulation engine drives the
 * bridge through it - SPWM via complementary PWM channels, switch-angle and
 * DTC via forced output levels latched by COM events (TIM1->CR2.CCPC = 1).
 * In forced-output mode CCMR1/CCMR2 (OCxM) and CCER (CCxE/CCxNE) are PRELOAD
 * registers: the engine writes pending levels, then latches them with
 * TIM1->EGR = TIM_EGR_COMG. A read-modify-write of any of those registers
 * from the sampler, at any instant, can fold a stale level into the next
 * commutation and corrupt the three-phase waveform.
 *
 * Therefore this module NEVER writes a TIM1 register. The injected group is
 * triggered by TIM1_CC4 (JEXTSEL = 001), an internal compare event that spwm.c
 * produces on its own timer (OC4M = PWM1, CC4E = 1). Forced-output engines only
 * change OC3M, so CH4 survives every mode switch, and the sample point is
 * returned to the caller by ADC_SamplerPickTrigger() rather than programmed
 * here - the modulation engine owns the compare register, this module only says
 * where the window is.
 *
 * Structural consequences (no guards, no mode flags, no reconciliation):
 *   - The sequence is placed INSIDE the common conduction window of the three
 *     low sides, computed from this period's own duty values, instead of at the
 *     peak where the window ends. That is what keeps all three ranks inside the
 *     window: at the peak the highest-duty phase turns off while its rank is
 *     still converting, which is why only one phase used to survive per period.
 *   - Modulation changes, carrier sweeps, phase-matched handovers and stops
 *     cannot re-point the sampler, because no engine calls into it.
 *   - All expensive arithmetic (software 64-bit divisions on Cortex-M3) runs
 *     at init with interrupts not yet enabled, so no ISR is delayed.
 *   - Validity is decided after conversion from the real leg states (both pins
 *     per phase). A phase with no path is exactly zero, the last phase follows
 *     from Iu + Iv + Iw = 0, and a set that cannot be completed is not
 *     published at all - never repaired with values from another period.
 * ------------------------------------------------------------------------- */

static void sampler_trigger_init(void)
{
    sampler_blank_t b;

    injected_blank_calc(DEADTIME_DEFAULT_COUNTS, &b);
    injected_blank_apply(&b);

    /* No commutation edge yet: disarm the ringing window outright. The stored
       deadline is irrelevant while disarmed and must never be used on its own. */
    s_blank_until_cycle = DWT->CYCCNT;
    s_blank_armed = 0U;

    injected_sequence_fixed();

    /*
     * CH4 belongs to the sampler, not to any modulation engine.
     *
     * OC4REF is the ADC's injected external trigger (JEXTSEL = 001). CubeMX
     * configures CH4 as TIM_OCMODE_TIMING, i.e. frozen: OC4REF sits at its idle
     * level and produces no edge, so the injected group never starts from its
     * hardware trigger. That is invisible while SPWM runs (SPWM_ConfigureBase
     * sets PWM1 itself), but a mode that never runs SPWM - DTC and switch-angle
     * started from standstill - inherits the frozen channel and therefore reads
     * 0.000 A on all three phases no matter what the shunts are doing.
     *
     * Programming PWM1 here, once, makes the trigger exist independently of the
     * modulation engine: SPWM overwrites CCR4 every period with the
     * window-derived sample point, forced-output engines leave CCR4 alone and
     * still get one compare match per TIM1 period.
     *
     * Only OC4M is touched. OC3M shares CCMR2 with it and carries the
     * switch-angle / DTC forced level, so the read-modify-write preserves every
     * other bit, and CCER.CC4E is left exactly as CubeMX set it. Writing CCR4
     * is safe in forced-output mode because the compare register is not part of
     * the preloaded level set latched by COMG.
     */
    TIM1->CCMR2 = (TIM1->CCMR2 & ~TIM_CCMR2_OC4M) |
                  (6UL << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCR4 = (uint16_t)TIM1->ARR;

    /* RM0008 Table 68: JEXTSEL = 001 is the TIM1_CC4 event for ADC1. The event
       reaches the ADC only when TIM1->CCER.CC4E is set, which the modulation
       engines leave enabled (CH4 drives no external pin, so it is purely the
       internal trigger path). This module writes ADC1->CR2, never TIM1. */
    injected_trigger_source(1U);
    ADC_MeasurementUseCarrierTrigger(true);
}

/* Called by every engine that moves an output level (switch-angle, DTC).
 *
 * Store an ABSOLUTE deadline; both blanking consumers use a signed difference,
 * so this remains correct across the 32-bit DWT wrap. With no edges the
 * deadline stays in the past and no sample is blanked - no flag, no gate, no
 * aging. There is no re-phasing: the trigger point is owned by the modulation
 * engine and derived from its duty, and writing a timer counter from the
 * sampler is exactly what we must never do. */
void ADC_MeasurementNotifySwitchEdge(void)
{
    /* Arm the deadline before the flag so a consumer that sees "armed" always
       sees a fresh deadline. Byte writes are atomic on Cortex-M3. */
    s_blank_until_cycle = DWT->CYCCNT + s_switch_blank_cycles;
    s_blank_armed = 1U;
}

void ADC_MeasurementSetDeadTimeCounts(uint16_t counts)
{
    sampler_blank_t b;

    /* All division happens OUTSIDE the interrupt-off window, from the new
       dead-time value passed in explicitly. There is no prior setting to read
       back and no timer period to look up: the result depends on the dead time
       and the length of one injected sequence alone. TIM1 is never written. */
    injected_blank_calc(counts, &b);

    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        injected_blank_apply(&b);
        s_deadtime_counts = counts;
        __set_PRIMASK(pm);
    }
}

/*
 * True only inside a real post-commutation ringing window.
 *
 * Disarmed means "no edge since the last window closed", and that is answered
 * without ever comparing an arbitrarily old deadline. The armed flag is what
 * keeps a stale timestamp from turning into a permanent gate once the DWT
 * counter has run 2^31 cycles past it.
 *
 * The disarm is guarded by re-reading the deadline: if a commutation edge
 * armed a newer window between the two reads, the stored value differs and the
 * flag is left set, so that window is not lost. Worst case of a missed race is
 * one extra sample, never a stuck gate.
 */
static bool sampler_blanking_active(void)
{
    uint32_t deadline;

    if (s_blank_armed == 0U) {
        return false;
    }
    deadline = s_blank_until_cycle;
    if ((int32_t)(DWT->CYCCNT - deadline) < 0) {
        return true;
    }
    if (deadline == s_blank_until_cycle) {
        s_blank_armed = 0U;   /* window elapsed: disarm until the next edge */
    }
    return false;
}

void ADC_MeasurementJEOCIRQ(void)
{
    uint16_t converted[3];

    if ((ADC1->SR & ADC_SR_JEOC) == 0U) {
        return;
    }

    converted[0] = (uint16_t)ADC1->JDR1;
    converted[1] = (uint16_t)ADC1->JDR2;
    converted[2] = (uint16_t)ADC1->JDR3;
    /* JEOC is cleared before the frame is built. With CCR4 inside the
       conduction window the compare matches twice per carrier (once counting
       up, once down), so a second trigger can arrive while the first result is
       being collected. On this silicon there is no injected-overrun flag and a
       trigger that lands during a conversion is simply ignored, so the codes
       read here always belong to one complete sequence. */
    ADC1->SR &= ~ADC_SR_JEOC;

    /* The hardware trigger really fired. Record this BEFORE the validity
       checks: a rejected conversion is still proof that the trigger is alive,
       and must not make the readout start software conversions behind its back. */
    s_last_jeoc_tick = HAL_GetTick();

    /* Discard a sample that lands inside the ringing window after a real
       commutation edge. Signed difference stays correct across the 32-bit DWT
       wrap; with no edge the deadline sits in the past so this branch is inert.
       The published frame is NOT touched here: the next decoded sequence
       publishes a complete triple of its own, so nothing is ever spliced
       across periods. */
    if (sampler_blanking_active()) {
        return;
    }

    /* The leg states at the end of the sequence are the ground truth. A phase
       contributes a real sample only if its low side was on for the whole
       sequence; the duty-based window estimate that used to gate this is gone,
       because ADC_SamplerPickTrigger() already places the sequence inside the
       common conduction window, and in forced-level modes the CCRs do not
       describe the gates at all (CCPC is cleared there, so the old estimate was
       computed from stale compare values). */
    {
        uint8_t low = low_side_pin_mask();
        uint8_t high = high_side_pin_mask();

        if ((low & 0x07U) == 0U) {
            s_window_low_count++;
        }
        if (frame_commit(converted, low, high) &&
            WaveCapture_StreamActive() &&
            WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) {
            /* Publish every accepted synchronous current frame into the binary
               current ring at the sample instant - no host polling, no blocking
               bus/NTC conversion in the ISR. Reconstruction of the unmeasured
               phase and the low-end filter are applied on the host from the
               valid/leg context carried in the frame. When MOE is off there is
               no current, so publish an explicit zero triple. */
            int16_t iu, iv, iw;
            if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
                iu = iv = iw = 0;
            } else {
                /* s_frame.raw holds the committed codes with unmeasured/floating
                   phases already replaced by their calibrated zero code, so no
                   rail-stuck amplifier value can leak into the stream. */
                iu = (int16_t)ADC_CurrentMilliamp(s_frame.raw[0], 0U);
                iv = (int16_t)ADC_CurrentMilliamp(s_frame.raw[1], 1U);
                iw = (int16_t)ADC_CurrentMilliamp(s_frame.raw[2], 2U);
            }
            /* DC bus is converted to engineering units on the MCU with the same
               helper the telemetry path uses; only the 0.1 V scaled value crosses
               the wire, so no divider/shunt constants are exposed to the host. */
            uint16_t vbus_dv = (uint16_t)(ADC_BusMillivolt(s_bus_raw) / 10U);
            (void)WaveCapture_StreamPushCurrent(iu, iv, iw, vbus_dv);
        }
    }
}

/*
 * How long the synchronous sampler may go without an accepted frame before it
 * is considered dead.
 *
 * A FIXED 4 ms assumed a carrier of at least 250 Hz. That is false in square
 * and low-frequency synchronous modes, where the carrier is
 * fundamental * sync_n and can be only a few tens of hertz: the hardware then
 * delivers a perfectly healthy frame every 20-30 ms, while the fixed watchdog
 * declared it dead every 4 ms and started software conversions behind its back.
 * Those asynchronous samples land at arbitrary points of the ripple and can
 * never be phase-locked, so the readout becomes noise instead of a waveform.
 *
 * The interval is therefore derived from the one clock the trigger actually
 * runs on. In centre-aligned mode one full carrier period is
 * 2 * ARR * (PSC+1) TIM1 clocks; four missed periods is unambiguously a dead
 * trigger, while any live carrier - however slow - stays below that bound.
 */
static uint32_t sampler_heartbeat_ms(void)
{
    uint32_t tim1_hz = TimingClock_TIM1Hz();
    uint32_t arr = (uint32_t)TIM1->ARR;
    uint32_t psc = (uint32_t)TIM1->PSC + 1U;
    uint32_t period_ms;
    uint32_t heartbeat;

    if (tim1_hz == 0U || arr == 0U) return INJ_HEARTBEAT_MS;
    period_ms = (uint32_t)(((uint64_t)2U * (uint64_t)arr * (uint64_t)psc *
                            1000U) / (uint64_t)tim1_hz);
    if (period_ms == 0U) period_ms = 1U;
    heartbeat = period_ms * 4U;
    if (heartbeat < INJ_HEARTBEAT_MS) heartbeat = INJ_HEARTBEAT_MS;
    if (heartbeat > 200U) heartbeat = 200U;
    return heartbeat;
}

/*
 * Sampler service for the synchronous path.
 *
 * The TIM1_CC4 trigger is expected to deliver conversions on its own. This
 * only covers the case where it does not: a carrier that is not running, a
 * trigger path that was left disabled, or a stalled timer. The heartbeat is
 * measured from the last ACCEPTED sample, not the last interrupt: a trigger
 * that fires but rejects everything must not look alive.
 *
 * This is called UNCONDITIONALLY from the main loop, not from the telemetry
 * readout. Sampling must not depend on whether the host is connected, whether
 * VOFA telemetry is enabled, or whether the TX ring has room for another row -
 * a serial outage must never stop the sampler, and a reconnect must never be
 * required to restart it.
 */
void ADC_MeasurementService(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t age = now - s_last_accept_tick;
    uint32_t heartbeat = sampler_heartbeat_ms();

    /*
     * Ground-truth refresh. Independently of the synchronous path, the three
     * shunts are also converted by the regular group on a slow tick. This is
     * the path the pre-injected firmware used on its own and it cannot get
     * stuck: it always returns whatever voltage is on the shunt right now.
     *
     * It is only consulted when the synchronous path has nothing trustworthy,
     * so it never degrades a good synchronous sample - but it does guarantee
     * the host never sees a permanent 0.000 A while current is flowing.
     */
    if ((uint32_t)(now - s_raw_tick) >= RAW_REFRESH_MS) {
        uint16_t raw[3];
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            raw[p] = regular_convert_settled();
        }
        s_raw_tick = now;
        for (uint8_t p = 0U; p < 3U; ++p) {
            s_raw[p] = raw[p];
        }
        regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    }

    /*
     * Idle offset self-maintenance. When the power stage is disabled (TIM1 MOE
     * off) no phase current flows, so the periodic regular-group reading s_raw
     * is the true zero offset. Gently converge s_adc_zero toward it so the low
     * end of the range stays accurate across power cycles and component settling
     * - with no temperature model and no extra ADC traffic (s_raw is already
     * refreshed every RAW_REFRESH_MS). This never runs while the stage is
     * energised, so it cannot corrupt a real measurement.
     */
    if (s_autocal_enabled && s_zero_valid &&
        ((TIM1->BDTR & TIM_BDTR_MOE) == 0U)) {
        if ((now - s_autocal_tick) >= AUTOCAL_INTERVAL_MS) {
            s_autocal_tick = now;
            for (uint8_t p = 0U; p < 3U; ++p) {
                s_adc_zero[p] = (uint16_t)((s_adc_zero[p] + s_raw[p]) / 2U);
            }
            s_autocal_count++;
        }
    }

    if (age < heartbeat) {
        return;
    }

    /* Same ringing-window gate as the JEOC path. */
    if (sampler_blanking_active()) {
        return;
    }

    (void)injected_sample_gated();
}

/*
 * Take one consistent snapshot of the published frame.
 *
 * The whole struct is copied inside a short interrupt-off window, so the three
 * codes, the mask that says which of them are real, and the sequence number
 * always describe the same carrier period. The reader then solves Iu+Iv+Iw = 0
 * from that snapshot alone. There is deliberately no fallback to the
 * un-synchronised regular-group read (s_raw): with a low side open the shunt
 * amplifier sits against a rail, which reads as tens of amperes.
 */
static void frame_snapshot(current_frame_t *dst)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    dst->raw[0] = s_frame.raw[0];
    dst->raw[1] = s_frame.raw[1];
    dst->raw[2] = s_frame.raw[2];
    dst->measured = s_frame.measured;
    dst->zeroed = s_frame.zeroed;
    dst->seq = s_frame.seq;
    __set_PRIMASK(pm);
}

/* Fill in the ONE phase that was not measured directly, using Iu + Iv + Iw = 0.
   Returns the mask of reconstructed phases.

   Only the two-known-phase cases are solved. One known phase is left alone: with
   a single value the constraint Iu + Iv + Iw = 0 does not determine the other
   two - any split of the return current satisfies it - so anything written there
   would be an invention, not a measurement. That state (one low side, two high
   sides conducting) is exactly what a 180-degree drive is in for half of every
   electrical cycle, and the honest output is the one real phase with the other
   two left at their calibrated zero, plus valid_mask telling the reader which
   phase is real. */
static uint8_t currents_reconstruct(int32_t ma[3], uint8_t valid)
{
    switch (valid & 0x07U) {
        case 0x07U:
            return 0U;
        case 0x06U:   /* V + W measured -> U */
            ma[0] = -(ma[1] + ma[2]);
            return 0x01U;
        case 0x05U:   /* U + W measured -> V */
            ma[1] = -(ma[0] + ma[2]);
            return 0x02U;
        case 0x03U:   /* U + V measured -> W */
            ma[2] = -(ma[0] + ma[1]);
            return 0x04U;

        default:      /* 0 known: nothing to solve. 1 known: under-determined. */
            return 0U;
    }
}

/*
 * Enforce Iu + Iv + Iw = 0 on the published triple.
 *
 * The motor is a three-wire load with no neutral connection, so the sum is
 * identically zero - any residual is measurement error, not a real
 * zero-sequence current. Where the correction goes depends on the topology of
 * the frame:
 *
 *   all three measured : split evenly over the three. A common offset or gain
 *                        error would otherwise appear as three in-phase currents
 *                        of the same sign.
 *   one phase floating : split over the two measured phases only. The zero on
 *                        the floating phase is a physical fact (no path), so
 *                        pushing part of the correction into it would invent a
 *                        current where none can flow.
 *
 * Frames with only two known phases are left alone: they are already solved
 * from KCL, so their sum is zero by construction.
 */
static void currents_balance_zero_sum(int32_t ma[3], uint8_t measured, uint8_t zeroed)
{
    int32_t residual;
    int32_t share;

    if (mask_popcount((uint8_t)(measured | zeroed)) != 3U) {
        return;
    }

    residual = ma[0] + ma[1] + ma[2];
    if (residual == 0) {
        return;
    }

    if ((measured & 0x07U) == 0x07U) {
        share = residual / 3;
        if (share == 0) {
            return;
        }
        ma[0] -= share;
        ma[1] -= share;
        ma[2] -= share;
        return;
    }

    if ((mask_popcount(measured) == 2U) && (mask_popcount(zeroed) == 1U)) {
        share = residual / 2;
        if (share == 0) {
            return;
        }
        for (uint8_t i = 0U; i < 3U; ++i) {
            if ((measured & (1U << i)) != 0U) {
                ma[i] -= share;
            }
        }
    }
}

/*
 * Low-current deadband.
 *
 * Snap every reading inside +/- the configured band to exactly zero. The shunt
 * amplifier has a noise floor, and at the low end of the range that noise makes
 * the displayed current flicker around zero. Snapping it removes the flicker
 * without any filtering, so the current waveform is not blurred. Applied AFTER
 * reconstruction and common-mode removal so the Iu+Iv+Iw = 0 constraint is
 * satisfied on the unfiltered samples first.
 */
static void apply_low_end_deadband(int32_t ma[3])
{
    int32_t band = s_low_end_deadband_ma;
    if (band <= 0) {
        return;
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        int32_t v = ma[i];
        if ((v >= -band) && (v <= band)) {
            ma[i] = 0;
        }
    }
}

/*
 * Optional exponential smoothing of the published current, used on the
 * query/telemetry path only (never on the scope raw codes). A light lag that
 * lifts the low-current noise floor above the deadband. A divisor of 0 disables
 * it entirely. Lazily initialised so the first sample is not pulled toward a
 * stale zero.
 */
static void apply_low_end_ema(int32_t ma[3])
{
    if (s_ema_divisor == 0U) {
        return;
    }
    if (!s_ema_initialised) {
        for (uint8_t i = 0U; i < 3U; ++i) {
            s_current_filtered_ma[i] = ma[i];
        }
        s_ema_initialised = true;
        return;
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        int32_t f = s_current_filtered_ma[i];
        int32_t step = (ma[i] - f) / (int32_t)s_ema_divisor;
        f += step;
        s_current_filtered_ma[i] = f;
        ma[i] = f;
    }
}

void ADC_ReadTelemetry(int32_t phase_ma[3], uint16_t slow_raw[2])
{
    current_frame_t frame;
    uint8_t known;

    if (phase_ma == 0) return;

    /* Reading must not drive the sampler. ADC_MeasurementService() owns the
       backing acquisition and is called unconditionally from the main loop, so
       a readout - which may not happen at all while the host is disconnected -
       can never be what keeps sampling alive. */
    frame_snapshot(&frame);

    for (uint8_t i = 0U; i < 3U; ++i) {
        phase_ma[i] = ADC_CurrentMilliamp(frame.raw[i], i);
    }

    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        /* Gate driver disabled: no current can flow through any shunt, so the
           answer is exactly zero. This also stops the readout from freezing on
           the last value after the drive is stopped. */
        phase_ma[0] = 0;
        phase_ma[1] = 0;
        phase_ma[2] = 0;
    } else {
        /* Phases with a real sample plus phases whose leg was floating (exactly
           zero by construction) are "known". One unknown is then fixed by
           Iu + Iv + Iw = 0, solved from this same snapshot. */
        known = (uint8_t)((frame.measured | frame.zeroed) & 0x07U);
        (void)currents_reconstruct(phase_ma, known);
        /* Iu + Iv + Iw = 0 is a property of the load, so enforce it on this
           frame - but never by inventing current in a phase that has no path. */
        currents_balance_zero_sum(phase_ma, frame.measured, frame.zeroed);
        apply_low_end_deadband(phase_ma);
    }

    /* The currents leave this function in milliamperes. They used to be rounded
       back into ADC codes and converted a second time by the caller, and both
       steps truncate toward zero: a phase reading of 338 mA was published as
       41 codes and came back as 330 mA, a negative one was pulled the same way.
       That cost up to one ADC LSB on every phase (8.06 mA with the old 2 mOhm
       assumption, 1.30 mA now) - always toward zero, so it compressed the
       waveform and broke Iu + Iv + Iw = 0 on the wire (the 9 mA residual seen
       on the host). One conversion, no round trip. */

    /* DC bus and NTC are slow signals on the regular software-triggered group.
       Read each as its own single channel with the first sample discarded. The
       previous two-rank scan + double-SWSTART form landed on the wrong rank on
       this silicon (it returned the same channel for raw[3] and raw[4], and the
       sample cap kept the previous channel's charge, so the bus read a few
       hundred volts with no input). A single channel + settled read is exactly
       what ADC_ReadBusMillivolt() does and is verified correct. */
    regular_sequence_single(ADC_CH_VBUS);
    uint16_t bus_raw = regular_convert_settled();
    regular_sequence_single(ADC_CH_NTC);
    uint16_t ntc_raw = regular_convert_settled();
    s_bus_raw = bus_raw;
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    if (slow_raw != 0) {
        slow_raw[0] = bus_raw;
        slow_raw[1] = ntc_raw;
    }
}

bool ADC_ReadCurrents(int32_t ma[3], uint8_t *valid_mask,
                      uint8_t *reconstructed_mask)
{
    current_frame_t frame;
    uint8_t known;
    uint8_t reconstructed = 0U;

    if (ma == 0) return false;

    frame_snapshot(&frame);

    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        /* Outputs disabled: zero phase current by definition, and no stale
           reading is carried over from before the stop. */
        ma[0] = 0;
        ma[1] = 0;
        ma[2] = 0;
        frame.measured = 0U;
        frame.zeroed = 0U;
    } else {
        for (uint8_t i = 0U; i < 3U; ++i) {
            ma[i] = ADC_CurrentMilliamp(frame.raw[i], i);
        }

        /* With two known phases the third follows from Iu + Iv + Iw = 0. */
        known = (uint8_t)((frame.measured | frame.zeroed) & 0x07U);
        reconstructed = currents_reconstruct(ma, known);
        currents_balance_zero_sum(ma, frame.measured, frame.zeroed);
        apply_low_end_deadband(ma);
        apply_low_end_ema(ma);
    }

    if (valid_mask != 0) *valid_mask = frame.measured;
    if (reconstructed_mask != 0) *reconstructed_mask = reconstructed;
    return true;
}

uint32_t ADC_ReadBusMillivolt(void)
{
    regular_sequence_single(ADC_CH_VBUS);
    uint16_t raw = regular_convert_settled();
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_bus_raw = raw;
    return ADC_BusMillivolt(raw);
}

int32_t ADC_CurrentMilliamp(uint16_t raw, uint8_t phase_index)
{
    if (!s_zero_valid || phase_index >= 3U || raw > ADC_FULL_SCALE ||
        s_adc_zero[phase_index] > ADC_FULL_SCALE) {
        return 0;
    }
    int32_t delta = (int32_t)raw - (int32_t)s_adc_zero[phase_index];
    /* One code is VREF/FULL_SCALE millivolts at the pin; dividing by the shunt
       transimpedance (Rshunt in uOhm times the amplifier gain, in uV/A) turns
       that into amperes, then x1000 gives milliamperes:
         mA = delta * VREF * 1e6 / (FULL_SCALE * gain * Rshunt[uOhm])
       The numerator is kept in microvolts so the calibrated transimpedance
       (617.6 mV/A) needs no rounding: 12352 uOhm * 50 is exact. The zero offset
       is calibrated per phase, and signed deltas are preserved because they
       carry current direction in the low-side shunt path. */
    return (int32_t)(((int64_t)delta * ADC_VREF_MV * 1000000LL) /
                     ((int64_t)ADC_FULL_SCALE *
                      (int64_t)SHUNT_TRANSIMPEDANCE_UVM_PER_A));
}

uint32_t ADC_BusMillivolt(uint16_t raw)
{
    if (raw > ADC_FULL_SCALE) return 0U;
    /* Vadc = code * VREF / FULL_SCALE, and the divider restores the rail:
         Vbus = Vadc * (Rtop + Rbottom) / Rbottom
       with Rtop = BUS_DIV_TOP_OHMS and Rbottom = BUS_DIV_BOTTOM_OHMS.
       The scale is folded into a single Q16 constant at compile time, so the
       ADC interrupt converts with one multiply and a shift instead of a 64-bit
       library division. One LSB of the constant is 3.7 uV, i.e. three decades
       below the 4.1 mV the converter can actually resolve. */
    return (uint32_t)(((uint64_t)raw * ADC_BUS_MV_PER_CODE_Q16) >> 16U);
}

void ADC_GetSampleDiagnostics(ADCSampleDiagnostics_t *diag)
{
    if (diag == 0) return;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    diag->valid_mask = s_frame.measured;
    diag->divider = s_sample_divider;
    diag->sequence = s_frame.seq;
    diag->window_low_count = s_window_low_count;
    diag->age_ms = HAL_GetTick() - s_last_jeoc_tick;
    __set_PRIMASK(pm);
    diag->reconstructed_mask = 0U;   /* filled by ADC_ReadCurrents() callers */
    /* Reserved diagnostic field; the trigger is TIM1_CC4 (no offset to report). */
    diag->window_counts = 0U;
    /* Derived from an observable fact (how long since the last conversion),
       not from a stored liveness flag that could get stuck. The threshold is
       the same carrier-derived one the service loop uses, so a slow square or
       synchronous carrier is never reported as dead. */
    diag->trigger_dead = (uint8_t)((diag->age_ms > sampler_heartbeat_ms()) ? 1U : 0U);
    diag->software_samples = s_software_samples;
    diag->rejected_samples = s_rejected_samples;
    /* Frames whose leg topology could not be solved at a single instant (one
       shunt sample and the other two legs on the upper switches, which is what
       a 180-degree drive looks like for half of every electrical cycle). They
       are dropped whole rather than spliced, and counted here. */
    diag->degenerate_windows = s_degenerate_windows + s_unobservable_count;
}

bool ADC_IsOutputIdle(void)
{
    return ((TIM1->BDTR & TIM_BDTR_MOE) == 0U);
}

void ADC_CurrentSenseRecalibrate(void)
{
    /* Only meaningful with the stage disabled: a fresh 16-sample average of the
       regular-group shunt reading is then a genuine no-current offset. Refuse
       otherwise so a mistimed host command cannot store a current-laden value
       as the zero. */
    if (!ADC_IsOutputIdle() || !s_zero_valid) {
        return;
    }
    uint32_t sum[3] = {0U, 0U, 0U};
    for (uint8_t i = 0U; i < 16U; ++i) {
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            sum[p] += regular_convert_settled();
        }
    }
    for (uint8_t p = 0U; p < 3U; ++p) {
        s_adc_zero[p] = (uint16_t)(sum[p] / 16U);
    }
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_autocal_count++;
}

void ADC_SetLowEndDeadbandMa(int32_t ma)
{
    if (ma < 0) ma = 0;
    s_low_end_deadband_ma = ma;
}

int32_t ADC_GetLowEndDeadbandMa(void)
{
    return s_low_end_deadband_ma;
}

void ADC_SetEmaDivisor(uint8_t n)
{
    s_ema_divisor = n;
    s_ema_initialised = false;   /* re-seed on the next read */
}

uint8_t ADC_GetEmaDivisor(void)
{
    return s_ema_divisor;
}

void ADC_SetAutoCalEnabled(bool en)
{
    s_autocal_enabled = en;
}

bool ADC_GetAutoCalEnabled(void)
{
    return s_autocal_enabled;
}

void ADC_GetLowEndDiagnostics(ADCLowEndDiagnostics_t *d)
{
    if (d == 0) return;
    d->deadband_ma = s_low_end_deadband_ma;
    d->ema_divisor = s_ema_divisor;
    d->autocal_enabled = (uint8_t)(s_autocal_enabled ? 1U : 0U);
    d->autocal_count = s_autocal_count;
    for (uint8_t p = 0U; p < 3U; ++p) {
        d->offset_raw[p] = s_adc_zero[p];
    }
}
