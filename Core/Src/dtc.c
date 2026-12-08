#include "main.h"
#include "dtc.h"
#include "timing_clock.h"
#include "adc_measurement.h"
#include <limits.h>
#include <stddef.h>

/*
 * DTC normalized-trajectory hysteresis controller.
 *
 * Reference locus is NOT a polygon we draw: it is the integral of the applied
 * voltage space vectors, psi_s = integral(u_s dt). The inverter has only SIX
 * active vectors (0/60/120/180/240/300 deg), so EVERY edge of the locus is
 * parallel to one of them, the edge length is proportional to the time that
 * vector is applied, and a corner ("fold", 折角) exists exactly where the
 * controller SWITCHES vector. Consecutive edge directions may therefore only
 * step by +/-60 deg: 0 deg is not a corner and 120/180 deg is a degenerate
 * back-track (the flux retraces itself). This is the constraint that any
 * 12c+6 locus must satisfy, for every c.
 *
 *   N = 12*c + 6 = 6*(2c+1),  c = fold pairs per 60-degree side.
 *   c=0 -> 6, c=1 -> 18, c=2 -> 30, c=3 -> 42, c=4 -> 54, c=5 -> 66.
 * A simple closed locus with N edges and +/-60 deg steps needs exactly
 * (N-6)/2 = 6c concave (fold) corners and (N+6)/2 = 6c+6 convex corners;
 * 6 of the folds sit at the hexagon vertices (the paper's inward fold) and
 * the remaining 6(c-1) are the PWM zig-zag reversals between two adjacent
 * voltage vectors. Trying to put ALL folds at the hexagon vertices is only
 * possible for c <= 1 - which is why the paper defines just the folded polygon.
 *
 * Within one 60-degree sector the applied vector therefore zig-zags between
 * adjacent vectors around the long hexagon-parallel edge (j == c), and steps
 * BACK by 60 deg at the sector boundary (hexagon vertex). See
 * build_fold_pattern() for the switching rule. For c=1 it yields exactly
 *   vector(s,0..2) = [s+4, s+5, s], turns [+1,+1,-1]
 * which is the paper / PolyFluxController folded polygon, and the widths
 * are [FOLD, 60000-2*FOLD, FOLD] (initializeSector: 10/40/10 deg).
 *
 * Paper (Ni et al., 2008): hexagon-aligned edges use psi_th, folded edges use
 * psi_thz = K * psi_th; both are derived from the actual edge lengths.
 *
 * 1/f feed-forward is optional (DTC_CFG_RATIO_LIMIT_1F, OFF by default).
 * Without it the active-duty accumulator saturates near 66 Hz for m=1.0 and
 * the output naturally collapses into a 6-pulse square wave - explicitly
 * allowed by the user. Enabling the flag keeps the ~96 % duty tracking.
 */
#define DTC_NORM_RADIUS_SCALE       1000U
#define DTC_NORM_Q15_ONE            32768L
/* Reference-locus calibration. The APK's reference is psi = integral of
 * (w3(theta)+1) * mi*pi/4/cos15, whose fundamental is 0.9848*mi when the
 * six-step flux (2/sqrt3) is taken as 1.1547 and a fully-modulated sine as 1.0.
 * This firmware walks its 18-gon with cursor += dir * width/60deg, i.e. it
 * normalises by ARC LENGTH, which makes the fundamental only 0.8808*mi - a
 * polygon's perimeter is shorter than the circle it is inscribed in. The 10.6 %
 * deficit is not a tuning knob: it is why the same MI produced a weaker flux
 * than the APK, and why the reference could never be pushed past the hexagon at
 * MI = 1.2 (the APK's does at MI > 1.172, which is what collapses the output
 * into the three-pulse pattern at high frequency). 0.9848 / 0.8808 = 1.11799. */
#define DTC_REF_GAIN_Q15            36634U   /* 1.11799 x 32768 */
/* The hysteresis band IS the loopIntegral threshold, and it is a pure TIME
   width: loop_width_us only. No electrical frequency enters the band law
   anywhere - no band endpoints, no rate gain table, no falloff exponent, no
   reference-frequency calibration constant. The switching behaviour follows
   entirely from the tangential-error integrator, which normalises by the
   ACTUAL |T| of each control tick. This mirrors the REF's
   PolyFluxController::loopThresholdForMicroseconds(width_us). */
#define DTC_LOOP_THRESHOLD_MIN_Q15  1U     /* floor so the threshold never -> 0 */
#define DTC_MIN_FOLD_MDEG          1000U
#define DTC_MAX_FOLD_MDEG          20000U
#define DTC_MIN_FLUX_RADIUS_X1000     1U
#define DTC_MAX_FLUX_RADIUS_X1000  4000U
#define DTC_PHASE_DENOMINATOR       (DTC_CONTROL_HZ * 10U)
/* TIM3 drives the DTC control loop. TIM2 is reserved exclusively for the
   switch-angle engine; separating the two timers lets each own its own time
   base without the handover-time PSC/ARR reconfiguration. TIM3 shares TIM2's
   APB1 kernel clock, so its period is derived at run time from the actual
   clock instead of being compiled for one PCLK1 value:
       divider = round(f_tim3 / DTC_CONTROL_HZ),  ARR = divider - 1
   The loop therefore stays at 44.1 kHz whatever the clock tree is (72 MHz
   gives divider 1633 / ARR 1632, 150 MHz gives 3401 / 3400), and the per-tick
   duration that scales the width law is recomputed from the same divider. */
#define DTC_TIM3_PRESCALER          0U
#define DTC_ACTIVE_VECTOR_COUNT     6U
/* General 12c+6 family. DTC_MAX_FOLDS is the single tunable RAM/CPU bound;
 * the arrays below and DTC_VERTEX_MAX scale from it automatically. */
#define DTC_VERTEX_MAX              (DTC_EDGES_FOR_FOLDS(DTC_MAX_FOLDS))
/* Largest per-side segment count: 2*c + 1 at c = DTC_MAX_FOLDS. Holds the
   derived voltage-vector offset pattern (one int8_t per sub-segment). */
#define DTC_SEGMENTS_PER_SIDE_MAX   (2U * DTC_MAX_FOLDS + 1U)
/* Ticks per electrical cycle = DTC_CONTROL_HZ * 10 / freq_x10. The old fixed
 * AUTO thresholds 108 / 180 ticks were exactly 18*6 and 30*6 at 20 kHz, so 6
 * ticks per edge was the legacy resolution - 300 us of conductor time. Express
 * it as that physical 300 us instead of a tick count, otherwise the AUTO
 * geometry would collapse to a hexagon 2.2x earlier once the tick shortened. */
#define DTC_MIN_TICKS_PER_EDGE      ((6U * DTC_CONTROL_HZ) / 20000U)
/* APK loopThresholdForMicroseconds(w_us) returns w_us * 1e-6 SECONDS, and
   advance() accumulates loopIntegral += e_t * dt with that same dt. The test
       |Sigma(e_t * dt)| >= w_us * 1e-6
   folds dt into the accumulator: the controller runs on one TIM3 tick, so
   full scale is ONE CONTROL TICK and the integer form is
       |Sigma(e_q15)| >= (w_us / tick_us) * Q15
   No fundamental-frequency term enters the band law. */
#define DTC_LOOP_WIDTH_FULL_SCALE_X1000  (s_dtc_tick_ns)
#define DTC_FORCE_ACTIVE            (0x5U << 4U) /* OCxM = 101 */
#define DTC_FORCE_INACTIVE           (0x4U << 4U) /* OCxM = 100 */
#define DTC_OUTPUT_ENABLE_MASK      (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                                       TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                                       TIM_CCER_CC3E | TIM_CCER_CC3NE)

/*
 * Host-adjustable advanced parameters. Defaults reproduce the APK's
 * DSC18PolygonFluxController: the applied vector is the full bus state (u is
 * never scaled by MI), the reference radius is the commanded MI clamped to
 * MAXIMUM_TRACKABLE_HEXAGON_FLUX_MI, and the hysteresis band is a pure time
 * width and the vector is latched between crossings.
 *
 * The loop now runs on the APK's own tick (1/44100 s, see DTC_CONTROL_HZ), so
 * the band width transfers unchanged: the APK's 1.1 us is 1.1 us here too.
 * The old 8 us workaround existed only because a 50 us tick made one tick of
 * tangential growth wider than the band (measured 0.5 us -> 3912 Hz,
 * 8 us -> 1838 Hz, 20 us -> 2058 Hz). With dt matched that mismatch is gone.
 * Loop width is generated either by the fixed per-segment base or by the
 * power-law frequency curve normalised to the active segment [fs,fe].
 */
static const uint16_t s_adv_default[DTC_ADV_COUNT] = {
    5U,      /* MUTE_FREQ_X10      0.5 Hz  */
    20U,     /* MUTE_RATIO         0.020  */
    5U,      /* SOFTSTART_MS       5 ms   */
    1U,      /* MIN_SWITCH_TICKS   APK advances once per sample    */
    0U,      /* FLUX_STEP_MODE     full bus; APK never scales u by MI */
    1000U,   /* FLUX_STEP_GAIN              */
    250U,    /* WIDTH_SLEW         25 %    */
    0U,      /* MI_MODE            strategy table */
    1000U,   /* MI_MANUAL                   */
    1000U,   /* MI_GAIN                     */
    10U,     /* VF_OFFSET          0.01     */
    1273U,   /* VF_SLOPE           1.27324  */
    600U,    /* VF_KNEE_X10        60.0 Hz  */
    180U,    /* DSC_MIN_FREQ_X10   18.0 Hz  */
    DTC_MAX_HEX_MI_X1000  /* MAX_MI  filtered MI clamp = 1.200      */
};
static const uint16_t s_adv_min[DTC_ADV_COUNT] = {
    0U, 0U, 0U, 1U, 0U, 0U, 1U, 0U, 0U, 0U, 0U, 0U, 1U, 0U, 1U
};
static const uint16_t s_adv_max[DTC_ADV_COUNT] = {
    2000U, 2000U, 1000U, 200U, 2U, 4000U, 1000U, 2U, 2000U,
    2000U, 1000U, 4000U, 2000U, 2000U, 2000U
};
static uint16_t s_adv[DTC_ADV_COUNT];
/* ISR tick, last committed switching and soft-start horizon. Kept outside
   DTC_State_t so the 168 B RAM-budget assertion still holds. */
static uint32_t s_tick_count;
static uint32_t s_last_switch_tick;
static uint32_t s_softstart_ticks;
static uint32_t s_handover_hold_ticks;

uint16_t DTC_AdvancedGet(uint8_t index)
{
    return (index < DTC_ADV_COUNT) ? s_adv[index] : 0U;
}

bool DTC_AdvancedSet(uint8_t index, uint16_t value)
{
    if (index >= DTC_ADV_COUNT) return false;
    if (value < s_adv_min[index] || value > s_adv_max[index]) return false;
    s_adv[index] = value;
    return true;
}

void DTC_AdvancedReset(void)
{
    for (uint8_t i = 0U; i < DTC_ADV_COUNT; ++i) s_adv[i] = s_adv_default[i];
}

/* VvvfFormula.modulationIndex(f) = 0.01 + 1.27324*f/60, monotonically
   rising and clamped to MAX_MI=1.233. MI never decreases with frequency. */
static uint16_t commanded_modulation_milli(uint16_t frequency_x10,
                                           uint16_t requested_milli)
{
    uint32_t mi;
    uint8_t mode = (uint8_t)s_adv[DTC_ADV_MI_MODE];
    if (mode == 1U) {
        mi = (uint32_t)s_adv[DTC_ADV_VF_OFFSET] +
             ((uint32_t)s_adv[DTC_ADV_VF_SLOPE] * (uint32_t)frequency_x10) /
             (uint32_t)s_adv[DTC_ADV_VF_KNEE_X10];
    } else if (mode == 2U) {
        mi = s_adv[DTC_ADV_MI_MANUAL];
    } else {
        mi = requested_milli;
    }
    mi = (mi * (uint32_t)s_adv[DTC_ADV_MI_GAIN]) / 1000U;
    if (mi > s_adv[DTC_ADV_MAX_MI]) mi = s_adv[DTC_ADV_MAX_MI];
    return (uint16_t)mi;
}

/* Runtime geometry. Built once per configuration change (never in the ISR).
 * No static initializers: dropping the four 18-entry seed tables saves flash
 * because every table is now derived from FOLD + per_side. */
static int16_t s_vertex_x_q15[DTC_VERTEX_MAX];
static int16_t s_vertex_y_q15[DTC_VERTEX_MAX];
/* Region tests use cross products of the raw vertices: the sign is length
   independent, so the two normalized Q14 ray tables (and their isqrt work)
   are unnecessary. Saves both flash and SRAM at high c. */
static uint8_t s_segment_vector[DTC_VERTEX_MAX];
static uint8_t s_vertex_count = 18U;
static uint8_t s_per_side = 3U;
static uint16_t s_fold_width_mdeg = DTC_FOLD_MDEG;
static uint16_t s_straight_width_mdeg = 40000U;
static uint32_t s_fold_inverse_q32;
static uint32_t s_straight_inverse_q32;
/* j of the single straight sub-segment within each 60-degree side:
   (per_side - 1) / 2. Set by build_geometry; read by the threshold
   classifier, the ISR edge loop and reference_flux_at_phase. */
static uint8_t s_center_index = 1U;
/* Vector offsets relative to the sector's hexagon-parallel vector (s+5).
   Derived once per geometry change by build_fold_pattern(); NOT a shape
   table, it encodes which of the six voltage vectors is applied at each
   sub-segment (see the switching rule in that function). */
static int8_t s_vector_offset[DTC_SEGMENTS_PER_SIDE_MAX] = {-1, 0, 1};
static uint32_t s_perimeter_q15;
static uint32_t s_flux_threshold_fold_q15;
static uint32_t s_flux_threshold_main_q15;
/* loopIntegral threshold in Q15 x tick. Fixed by loop_width_us alone; the
   hysteresis band is produced by the integrator, not by a frequency gain. */
static uint32_t s_loop_threshold_q15;
/* Modulation ratio used for the current threshold. The ISR only recomputes
   the MODULATION-scaled threshold when the slewed ratio actually moves, so the
   steady-state 20 kHz path costs one comparison instead of two 64-bit divides. */
static uint16_t s_loop_threshold_ratio_milli;

/* Logical upper-switch states: V1=100, V2=110, V3=010, V4=011, V5=001, V6=101. */
static const uint8_t s_active_states[DTC_ACTIVE_VECTOR_COUNT] = {
    0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x05U
};

/* Unit voltage-vector directions. The per-tick flux increment is NOT a
 * constant: the APK integrates psi = integral(u dtheta), where
 * dtheta = 2*pi*f*dt, so one sample advances the flux by |u|*dtheta - it scales
 * with the electrical frequency. A constant step (the old 400/44 100) is the
 * same increment only at the single frequency where 400/44 100 happens to equal
 * 2*pi*f/44 100, i.e. 63.7 Hz: below that the flux advances too fast for the
 * reference, above it too slow, and past ~70 Hz the locus can no longer reach
 * the reference at all (measured: |psi| drops 0.86 -> 0.49 at 90 Hz and 0.09 at
 * 400 Hz, so the loop stops tracking and only the forced 18-edge schedule is
 * left). Scaling the step by f reproduces the APK exactly:
 *     step_q15 = dir * 2*pi * (4/3) / 44 100 * f * 32768
 *              = dir * 0.000 189 97 * f            -> dir * 6.226e-3 * f_x10
 * The 4/3 is the APK's clarke gain for a gate state; this table carries unit
 * directions, so it folds into the scale. */
static const int16_t s_vector_direction_alpha_q15[DTC_ACTIVE_VECTOR_COUNT] = {
    32767, 16384, -16384, -32767, -16384, 16384
};
static const int16_t s_vector_direction_beta_q15[DTC_ACTIVE_VECTOR_COUNT] = {
    0, 28378, 28378, 0, -28378, -28378
};
/* 0.6226 * f_x10 in Q15 (f_x10 = 500 -> 311, i.e. 0.0095 of full scale per
   tick at 50 Hz, the same increment the APK's clarke(state)*dtheta gives). */
#define DTC_FLUX_STEP_SCALE_Q15(f_x10)  ((uint32_t)(6226U * (uint32_t)(f_x10)) / 10000U)

typedef struct {
    /* Keep 32-bit arithmetic state first to avoid padding on Cortex-M3. */
    uint32_t phase_q32;
    uint32_t phase_step_q32;
    int32_t virtual_flux_alpha_norm_q15;
    int32_t virtual_flux_beta_norm_q15;
    DTCConfig_t config;
    uint16_t frequency_x10;              /* DTC is limited to 400.0 Hz. */
    uint16_t modulation_ratio_milli;     /* filtered active ratio, 0..2000 */
    uint16_t target_modulation_ratio_milli; /* latest AUTO/FIXED command */
    uint16_t active_fold_angle_mdeg;
    uint16_t active_flux_radius_norm_x1000;
    /* loopIntegral: signed (e.T)/|T| accumulated each tick, in Q15 x tick.
       |T| is the ACTUAL reference-locus advance of this tick, so the accumulator
       is frequency-independent by construction. Reaching +/- the loop threshold
       flips the active/zero decision and resets it. No frequency term anywhere. */
    int64_t loop_integral_q15;
    int32_t prev_ref_alpha_q15;          /* previous reference flux, for tangent */
    int32_t prev_ref_beta_q15;
    uint8_t subinterval;                 /* APK subinterval, 1..per_side */
    uint8_t previous_subinterval;        /* APK previousSubinterval */
    uint8_t flux_sector;                 /* APK sector, 0..5 */
    uint8_t switch_state;
    volatile bool running;
    bool phase_reverse;
} DTC_State_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(DTC_State_t) <= 168U, "DTC_State_t RAM budget regression");
#endif

static DTC_State_t s_dtc;

static void reference_flux_at_phase(uint32_t phase_q32,
                                    int32_t *alpha_norm_q15,
                                    int32_t *beta_norm_q15,
                                    uint32_t *position_out,
                                    uint8_t *sector_out,
                                    uint8_t *subinterval_out);

static int32_t clamp_i64_to_i32(int64_t value)
{
    if (value > INT32_MAX) return INT32_MAX;
    if (value < INT32_MIN) return INT32_MIN;
    return (int32_t)value;
}

/*
 * Round-to-nearest division for the vertex centroid. With truncating division
 * the plain hexagon (c=0) gets centre_x = 98301/6 = 16383 and its right-most
 * vertex lands at 49151-16383 = 32768, exactly ONE past INT16_MAX. The plain
 * C cast to int16_t wraps that to -32768, which tears the hexagon open (two
 * self-crossings, a 65535-long bogus edge, half the region tests wrong, and a
 * corrupted hysteresis threshold). Rounding puts the centre at 16384 instead.
 */
static int32_t divide_round_nearest_i64(int64_t value, int64_t denom)
{
    int64_t half = denom / 2;
    if (value >= 0LL) return (int32_t)((value + half) / denom);
    return (int32_t)(-(((-value) + half) / denom));
}

/* Saturating commit of a centred Q15 vertex. The direction table is scaled by
   32767/32768, so +-32768 is reachable; saturating costs <= 1 Q15 unit while
   wrapping costs the whole locus. Also protects every future c / FOLD pair. */
static int16_t saturate_q15_to_i16(int32_t value)
{
    if (value > 32767L) return (int16_t)32767;
    if (value < -32768L) return (int16_t)(-32768);
    return (int16_t)value;
}

/* Integer square root. Called only when a DTC configuration is changed. */
static uint32_t isqrt_u64(uint64_t value)
{
    uint64_t bit = 1ULL << 62U;
    uint64_t result = 0ULL;
    while (bit > value) bit >>= 2U;
    while (bit != 0ULL) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1U) + bit;
        } else {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return (uint32_t)result;
}

/* 32-bit ISR variant. loopIntegral needs sqrt(tangent_sq) EVERY 20 kHz tick;
   tangent_sq is Q30 and stays far below 2^32 for all legal radius/ratio/frequency
   combinations, so the 16-iteration integer root is enough (no FPU, no soft
   float, no 64-bit divide in the ISR). */
static uint32_t isqrt_u32(uint32_t value)
{
    uint32_t bit = 1UL << 30U;
    uint32_t result = 0UL;
    while (bit > value) bit >>= 2U;
    while (bit != 0UL) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1U) + bit;
        } else {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return result;
}

/* Widths for the 12c+6 family (paper: +12 edges / +6 fold corners per step).
 *
 * DSC18PolygonFluxController.initializeSector() splits one 60-degree sector at
 * exactly FOLD and PI/3 - FOLD, i.e. 10 / 40 / 10 degrees for the 18-gon. The
 * phase budget of a sector must therefore add up to 60000 mdeg whatever c is:
 *     straight_w = 60000 - 2c * fold_w
 * so every sub-segment owns the phase span the region tracker assigns to it
 * (region_from_phase walks the very same table) and the reference advances at
 * a uniform rate. The polygon radius becomes POLYGON_K = 1 - FOLD/60deg of the
 * plain hexagon, which is exactly the constant the APK uses.
 *
 * The fold width is capped at 30000/c so the straight segment never collapses
 * to 0. c = 0 is the plain hexagon: one 60-degree edge, no fold sub-segment. */
static void segment_widths(uint16_t fold_mdeg, uint8_t folds,
                           uint32_t *fold_width, uint32_t *straight_width)
{
    uint32_t c;
    uint32_t limit;
    uint32_t delta;

    if (folds == 0U) {
        *fold_width = 0U;
        *straight_width = 60000U;
        return;
    }
    c = (uint32_t)folds;
    limit = 30000U / c;
    delta = (uint32_t)fold_mdeg;
    if (delta > limit) delta = limit;
    if (delta == 0U) delta = 1U;
    *fold_width = delta;
    /* 2c*delta <= 60000 for the clamped delta, so no underflow. */
    *straight_width = 60000U - 2U * c * delta;
}

/*
 * Voltage-vector offsets for the 12c+6 family, derived from psi_s = int(u_s dt).
 *
 * Each 60-degree sector has 2c+1 sub-segments; the offset relative to the
 * hexagon-parallel vector V_(s+5) is only -1 / 0 / +1 (units of 60 deg):
 *     j < c   : -1 when (c-j) is odd, else 0    (leading zig-zag)
 *     j == c  :  0                              (long straight segment)
 *     j > c   : +1 when (j-c) is odd, else 0    (trailing zig-zag, mirrored)
 * Adjacent directions therefore differ by exactly +/-60 deg, only the six
 * active vectors are ever used, and the closed locus has exactly 6c concave
 * fold corners (+6 folds / +12 edges per step) for EVERY c. This matches the
 * host PC/dtc_geometry.py exactly.
 *
 * Computed once per geometry change, never in the ISR.
 */
static void build_fold_pattern(uint8_t c)
{
    uint8_t j;
    uint8_t i;

    for (j = 0U; j < c; ++j) {
        s_vector_offset[j] = (int8_t)((((c - j) & 1U) != 0U) ? -1 : 0);
    }
    s_vector_offset[c] = 0;
    for (i = 1U; i <= c; ++i) {
        s_vector_offset[c + i] = (int8_t)(((i & 1U) != 0U) ? 1 : 0);
    }
}

/* Segment geometry shared by both passes. sector/j are walked incrementally
   so no runtime divide is needed on the geometric build path.
   vector(sector,j) = (sector + 5 + s_vector_offset[j]) mod 6, where the
   offset table comes from the voltage-vector switching rule above.
   The centre sub-segment (j == c) carries the long straight width; all other
   sub-segments are short folds of width fold_w. c == 0 is the plain hexagon
   (one 60-degree edge per side, original orientation). */
static uint32_t segment_at(uint8_t sector, uint8_t j, uint8_t per_side,
                           uint32_t fold_w, uint32_t straight_w,
                           uint8_t *vector)
{
    uint8_t c = (uint8_t)((per_side - 1U) / 2U);   /* folds per hexagon vertex */
    if (c == 0U) {
        *vector = (uint8_t)((sector + 4U) % 6U);
    } else {
        int32_t off = (int32_t)sector + 5 + (int32_t)s_vector_offset[j];
        *vector = (uint8_t)((off % 6 + 6) % 6);
    }
    if (j == c) return straight_w;
    return fold_w;
}

/*
 * Build the general 12c+6 folded hexagon straight into the runtime tables.
 * Vertices are accumulated in Q15 using the very same direction table the ISR
 * uses for flux integration, so the Q30 intermediate and its 64-bit divides
 * disappear. Two passes (centroid, commit) need no scratch arrays - the
 * Cortex-M3 stack is only 1536 B while c can reach 5 (66 edges).
 */
static bool build_geometry(uint16_t fold_mdeg, uint8_t folds)
{
    uint8_t per_side = (uint8_t)(2U * folds + 1U);
    uint8_t total = (uint8_t)(6U * per_side);
    uint32_t fold_w;
    uint32_t straight_w;
    int32_t cursor_x = 0;
    int32_t cursor_y = 0;
    int64_t sum_x = 0LL;
    int64_t sum_y = 0LL;
    int32_t center_x;
    int32_t center_y;
    uint8_t sector;
    uint8_t j;

    if (folds > DTC_MAX_FOLDS) return false;
    if (folds != 0U &&
        (fold_mdeg < DTC_MIN_FOLD_MDEG || fold_mdeg > DTC_MAX_FOLD_MDEG)) {
        return false;
    }
    segment_widths(fold_mdeg, folds, &fold_w, &straight_w);
    /* 2c fold segments must fit inside one 60-degree sector. Higher c means
       a smaller admissible FOLD; reject rather than silently changing shape. */
    if (folds != 0U &&
        (2U * (uint32_t)folds) * (uint32_t)fold_mdeg >= 60000U) return false;
    if (straight_w == 0U || (folds != 0U && fold_w == 0U)) return false;
    if (total > DTC_VERTEX_MAX) return false;

    /* Derive WHICH voltage vector is applied at each sub-segment from the
       switching rule. Must be done before either pass reads segment_at(). */
    if (folds != 0U) build_fold_pattern(folds);

    /* Pass 1: centroid of the uncentred vertex walk. */
    sector = 0U; j = 0U;
    for (uint8_t i = 0U; i < total; ++i) {
        uint8_t vector;
        uint32_t width = segment_at(sector, j, per_side, fold_w, straight_w, &vector);
        sum_x += cursor_x;
        sum_y += cursor_y;
        cursor_x += ((int32_t)s_vector_direction_alpha_q15[vector] *
                     (int32_t)width) / 60000;
        cursor_y += ((int32_t)s_vector_direction_beta_q15[vector] *
                     (int32_t)width) / 60000;
        if (++j == per_side) { j = 0U; ++sector; }
    }
    center_x = divide_round_nearest_i64(sum_x, (int64_t)total);
    center_y = divide_round_nearest_i64(sum_y, (int64_t)total);

    /* Pass 2: commit. Argument checks above guarantee a representable locus,
       so this pass never fails and never leaves a half-written table. */
    cursor_x = 0; cursor_y = 0; sector = 0U; j = 0U;
    for (uint8_t i = 0U; i < total; ++i) {
        uint8_t vector;
        uint32_t width = segment_at(sector, j, per_side, fold_w, straight_w, &vector);
        s_vertex_x_q15[i] = saturate_q15_to_i16(cursor_x - center_x);
        s_vertex_y_q15[i] = saturate_q15_to_i16(cursor_y - center_y);
        s_segment_vector[i] = vector;
        cursor_x += ((int32_t)s_vector_direction_alpha_q15[vector] *
                     (int32_t)width) / 60000;
        cursor_y += ((int32_t)s_vector_direction_beta_q15[vector] *
                     (int32_t)width) / 60000;
        if (++j == per_side) { j = 0U; ++sector; }
    }
    s_vertex_count = total;
    s_per_side = per_side;
    s_center_index = (uint8_t)((per_side - 1U) / 2U);
    return true;
}

/* Paper psi_th / psi_thz: average the two symmetric edge-length classes. */
static bool build_flux_threshold_parameters(uint8_t count, uint8_t per_side)
{
    uint64_t fold_sum = 0ULL;
    uint64_t main_sum = 0ULL;
    uint64_t perimeter = 0ULL;
    uint32_t fold_count = 0U;
    uint32_t main_count = 0U;

    for (uint8_t segment = 0U; segment < count; ++segment) {
        uint8_t next = (uint8_t)((segment + 1U) % count);
        int32_t dx = (int32_t)s_vertex_x_q15[next] - s_vertex_x_q15[segment];
        int32_t dy = (int32_t)s_vertex_y_q15[next] - s_vertex_y_q15[segment];
        uint32_t length_q15 = isqrt_u64((uint64_t)((int64_t)dx * dx) +
                                        (uint64_t)((int64_t)dy * dy));
        perimeter += length_q15;
        if ((segment % per_side) == s_center_index) {
            main_sum += length_q15;
            ++main_count;
        } else {
            fold_sum += length_q15;
            ++fold_count;
        }
    }
    if (fold_count == 0U && main_count == 0U) return false;
    if (fold_count == 0U) {
        s_flux_threshold_fold_q15 = (uint32_t)(main_sum / main_count);
    } else {
        s_flux_threshold_fold_q15 =
            (uint32_t)((fold_sum + fold_count / 2U) / fold_count);
    }
    if (main_count == 0U) {
        s_flux_threshold_main_q15 = s_flux_threshold_fold_q15;
    } else {
        s_flux_threshold_main_q15 =
            (uint32_t)((main_sum + main_count / 2U) / main_count);
    }
    s_perimeter_q15 = (uint32_t)perimeter;
    return (s_flux_threshold_fold_q15 > 0U) &&
           (s_flux_threshold_main_q15 > 0U);
}

/*
 * loop-width path. loopThreshold is still a TIME (width_us / 1e6) and the
 * hysteresis integrator compares (e.T)/|T| against it. The held BASE width is
 * the per-strategy power-law frequency curve normalised to the active segment
 * (or a fixed per-strategy value), optionally shaped by the M-power curve and
 * low-pass / smoothing / delay, then slew-limited every control tick. No fixed
 * 50 Hz reference is used: everything reads the live commanded frequency.
 */
static uint16_t s_loop_update_ticks;
static uint16_t s_loop_update_counter;
static uint16_t s_loop_delay_ticks;
static uint16_t s_loop_delay_left;
static uint16_t s_loop_prev_frequency_x10;
static uint16_t s_loop_prev_ratio_milli;
static uint32_t s_loop_lpf_alpha_q15;
static uint32_t s_loop_width_x1000;          /* held BASE, before MI scaling */
static uint32_t s_loop_width_pending_x1000;

/* TIM3 timing resolved from the live clock tree. Both values stay at 1 until
   the resolver runs, which keeps every divisor finite if a caller asks for a
   threshold before DTC_Init(). */
static uint16_t s_dtc_tim3_arr = 1U;
static uint32_t s_dtc_tick_ns = 1U;

static void dtc_tim3_timing_resolve(void)
{
    uint32_t tim3_hz = TimingClock_TIM3Hz();
    uint32_t divider;

    if (tim3_hz == 0U) {
        s_dtc_tim3_arr = 1U;
        s_dtc_tick_ns = 1U;
        return;
    }
    divider = (tim3_hz + (DTC_CONTROL_HZ / 2U)) / DTC_CONTROL_HZ;
    if (divider < 2U) divider = 2U;
    if (divider > 65536U) divider = 65536U;

    s_dtc_tim3_arr = (uint16_t)(divider - 1U);
    s_dtc_tick_ns = (uint32_t)(((uint64_t)divider * 1000000000ULL) / tim3_hz);
    if (s_dtc_tick_ns == 0U) s_dtc_tick_ns = 1U;
}

static uint32_t width_to_threshold_q15(uint32_t width_x1000)
{
    uint64_t threshold = ((uint64_t)width_x1000 * (uint64_t)DTC_NORM_Q15_ONE) /
                         DTC_LOOP_WIDTH_FULL_SCALE_X1000;
    return (threshold < (uint64_t)DTC_LOOP_THRESHOLD_MIN_Q15) ?
           (uint32_t)DTC_LOOP_THRESHOLD_MIN_Q15 : (uint32_t)threshold;
}

/* REF's pow(t, a) curve, mapped from lo to hi. Reuse the shared Q16 log2/exp2
   helper already linked for the V/f curves instead of a second approximation;
   this is both closer to the and smaller than a private bend function. */
static uint16_t shape_q15(uint16_t t, uint16_t a_x1000, uint16_t lo, uint16_t hi)
{
    uint32_t v = Modifiy_FixedPowQ16((uint32_t)t << 1U, a_x1000) >> 1U;
    if (v > (uint32_t)DTC_NORM_Q15_ONE) v = (uint32_t)DTC_NORM_Q15_ONE;
    return (uint16_t)((int32_t)lo +
                     (((int32_t)hi - (int32_t)lo) * (int32_t)v >> 15));
}

/* Factor in Q15 instead of a 64-bit divide by 1000. */
static uint32_t scale_by_milli(uint32_t value, uint32_t milli)
{
    uint32_t factor_q15 = (milli * (uint32_t)DTC_NORM_Q15_ONE) / 1000U;
    return (uint32_t)(((uint64_t)value * factor_q15) >> 15);
}

/* Shaped BASE width. The MODULATION source is deliberately NOT applied here:
   it is re-applied to the held base every tick by refresh_loop_threshold().
   The power-law frequency curve is the primary width source; the per-segment
   fixed width is the fallback. */
static uint32_t loop_width_target_x1000(void)
{
    const DTCConfig_t *cfg = &s_dtc.config;
    uint32_t width = cfg->loop_width_us_x1000;
    uint16_t ratio = s_dtc.modulation_ratio_milli;

    /* Curve normalises to the ACTIVE strategy segment [fs, fe], not a hard-coded
       0..400 Hz: t=(f-fs)/(fe-fs), so Y1 lands on the segment start and Y2 on its
       end and the same Y1/Y2/exp reproduce the same sweep in every segment.
       Degenerate/absent bounds (fe<=fs) keep the fixed width as fallback. */
    if ((cfg->flags & DTC_CFG_CURVE_ENABLE) != 0U &&
        cfg->curve_f_end_x10 > cfg->curve_f_start_x10) {
        uint32_t f = s_dtc.frequency_x10;
        uint32_t fs = cfg->curve_f_start_x10;
        uint32_t fe = cfg->curve_f_end_x10;
        uint16_t t;
        if (f < fs) f = fs;
        else if (f > fe) f = fe;
        t = (uint16_t)(((f - fs) << 15) / (fe - fs));
        width = shape_q15(t, cfg->ref[DTC_P_CURVE_EXP],
                          cfg->ref[DTC_P_CURVE_Y1], cfg->ref[DTC_P_CURVE_Y2]);
    }
    if ((cfg->flags & DTC_CFG_MPOW_ENABLE) != 0U) {
        uint32_t x1 = cfg->ref[DTC_P_MPOW_X1];
        uint32_t x2 = cfg->ref[DTC_P_MPOW_X2];
        uint32_t x = ratio;
        uint16_t t;
        uint16_t gain;
        if (x < x1) x = x1;
        if (x > x2) x = x2;
        t = (x2 > x1) ? (uint16_t)(((x - x1) << 15) / (x2 - x1)) : 0U;
        gain = shape_q15(t, cfg->ref[DTC_P_MPOW_A],
                         cfg->ref[DTC_P_MPOW_Y1], cfg->ref[DTC_P_MPOW_Y2]);
        width = scale_by_milli(width, gain);
    }
    return width;
}

/* per-tick delta compensation: re-scale the held base by the live ratio.
   Runs even with sample-hold enabled, so a slewed modulation ratio always
   moves loopThreshold. */
static void refresh_loop_threshold(void)
{
    uint32_t width = s_loop_width_x1000;
    /* MODULATION source scales the held base by the live ratio every tick. */
    if (s_dtc.config.source == DTC_LOOP_SOURCE_MODULATION)
        width = scale_by_milli(width, s_dtc.modulation_ratio_milli);
    s_loop_threshold_q15 = width_to_threshold_q15(width);
    /* Snapshot the ratio so the threshold and its marker describe one tick. */
    s_loop_threshold_ratio_milli = s_dtc.modulation_ratio_milli;
}

static void apply_loop_width(uint32_t base_x1000)
{
    /* second-order loop-width smoother, linearised as a bounded relative
       step per scheduled update. Host-adjustable; the first commit is direct
       so a fresh command is not ramped up from zero. */
    uint32_t current = s_loop_width_x1000;
    uint32_t step;
    if (current != 0U) {
        step = (current * (uint32_t)s_adv[DTC_ADV_WIDTH_SLEW]) / 1000U;
        if (step == 0U) step = 1U;
        if (base_x1000 > current + step) base_x1000 = current + step;
        else if (base_x1000 + step < current) base_x1000 = current - step;
    }
    s_loop_width_x1000 = base_x1000;
    refresh_loop_threshold();
}

/* Called on each command / geometry rebuild, never in the ISR hot path. */
static void update_loop_threshold(void)
{
    const DTCConfig_t *cfg = &s_dtc.config;
    uint16_t ups = cfg->ref[DTC_P_UPDATES];
    uint32_t target;

    if (ups == 0U) ups = 4U;
    if (ups > 100U) ups = 100U;
    s_loop_update_ticks = (uint16_t)(DTC_CONTROL_HZ / ups);
    if (s_loop_update_ticks == 0U) s_loop_update_ticks = 1U;
    s_loop_delay_ticks = (uint16_t)(((uint32_t)cfg->ref[DTC_P_DELAY_MS] *
                                      DTC_CONTROL_HZ) / 1000U);
    /* alpha = dt/(tau+dt), dt = 1/ups [s], tau = lowpass_ms/1000 [s]. */
    s_loop_lpf_alpha_q15 = (uint32_t)((1000UL * DTC_NORM_Q15_ONE) /
        ((uint32_t)cfg->ref[DTC_P_LOWPASS_MS] * ups + 1000U));
    if (s_loop_lpf_alpha_q15 > (uint32_t)DTC_NORM_Q15_ONE)
        s_loop_lpf_alpha_q15 = (uint32_t)DTC_NORM_Q15_ONE;
    s_loop_update_counter = 0U;
    s_loop_delay_left = 0U;
    s_loop_prev_frequency_x10 = s_dtc.frequency_x10;
    s_loop_prev_ratio_milli = s_dtc.modulation_ratio_milli;
    target = loop_width_target_x1000();
    s_loop_width_pending_x1000 = target;
    /* PREWARM applies the shaped target immediately; otherwise the filter
       starts from the unshaped base width and converges to it. */
    apply_loop_width((cfg->flags & DTC_CFG_PREWARM) ? target :
                     cfg->loop_width_us_x1000);
}

/* One call per 20 kHz tick. Steady state with sample-hold is one comparison;
   shaping, LPF and delay only run at a scheduled update. */
static void service_loop_width_scheduler(void)
{
    const DTCConfig_t *cfg = &s_dtc.config;
    uint8_t flags = cfg->flags;
    uint32_t target;
    uint8_t trigger;

    if (s_loop_delay_left > 0U && --s_loop_delay_left == 0U)
        apply_loop_width(s_loop_width_pending_x1000);
    if ((flags & DTC_CFG_SAMPLE_HOLD) == 0U) {
        /* No hold: the shaped base itself is re-sampled every tick. */
        apply_loop_width(loop_width_target_x1000());
        return;
    }
    /* Held base, but still compensates loopThreshold for the live ratio. */
    if (cfg->source == DTC_LOOP_SOURCE_MODULATION &&
        s_loop_threshold_ratio_milli != s_dtc.modulation_ratio_milli)
        refresh_loop_threshold();
    if (++s_loop_update_counter < s_loop_update_ticks) return;
    s_loop_update_counter = 0U;

    target = loop_width_target_x1000();
    if ((flags & (DTC_CFG_LOW_PASS | DTC_CFG_SMOOTHING)) != 0U) {
        int64_t diff = (int64_t)target - (int64_t)s_loop_width_x1000;
        int64_t step = (diff * (int64_t)s_loop_lpf_alpha_q15) /
                       DTC_NORM_Q15_ONE;
        if ((flags & DTC_CFG_SMOOTHING) != 0U) step += step / 2;
        target = (uint32_t)((int64_t)s_loop_width_x1000 + step);
    }
    /* DTCDelayMode_t values double as a trigger mask: FREQUENCY=bit0,
       MODULATION=bit1, BOTH=both, OFF=never. */
    trigger = 0U;
    if (s_loop_prev_frequency_x10 != s_dtc.frequency_x10) trigger |= 1U;
    if (s_loop_prev_ratio_milli != s_dtc.modulation_ratio_milli) trigger |= 2U;
    s_loop_prev_frequency_x10 = s_dtc.frequency_x10;
    s_loop_prev_ratio_milli = s_dtc.modulation_ratio_milli;
    if ((flags & DTC_CFG_VARIABLE_DELAY) != 0U &&
        (cfg->delay_mode & trigger) != 0U && s_loop_delay_ticks > 0U &&
        target != s_loop_width_x1000) {
        s_loop_width_pending_x1000 = target;
        s_loop_delay_left = s_loop_delay_ticks;
    } else {
        apply_loop_width(target);
    }
}

static void update_geometry_reciprocals(uint16_t fold_mdeg, uint8_t per_side)
{
    uint32_t fold_w;
    uint32_t straight_w;
    /* Never pass uint16_t* as uint32_t*: the writer stores 32-bit values and
       would clobber the adjacent static. Use real 32-bit locals instead. */
    segment_widths(fold_mdeg, (uint8_t)((per_side - 1U) / 2U),
                   &fold_w, &straight_w);
    s_fold_width_mdeg = (uint16_t)fold_w;
    s_straight_width_mdeg = (uint16_t)straight_w;
    s_fold_inverse_q32 = (fold_w == 0U) ? 0U :
        (uint32_t)((1ULL << 32U) / fold_w);
    s_straight_inverse_q32 = (straight_w == 0U) ? 0U :
        (uint32_t)((1ULL << 32U) / straight_w);
}

static uint16_t slew_u16_1_over_64(uint16_t current, uint16_t target)
{
    int32_t error = (int32_t)target - (int32_t)current;
    if (error != 0) {
        int32_t step = error / 64L;
        if (step == 0L) step = (error > 0L) ? 1L : -1L;
        current = (uint16_t)((int32_t)current + step);
    }
    return current;
}

static void update_dynamic_targets(void)
{
    s_dtc.modulation_ratio_milli = slew_u16_1_over_64(
        s_dtc.modulation_ratio_milli, s_dtc.target_modulation_ratio_milli);
}

/*
 * APK region tracking. initializeSector(theta) and updatePolygonRegion() walk
 * sector / subinterval along the reference locus, one sub-segment per
 * 60-degree sector: the folded 18-gon splits it FOLD / 60-2*FOLD / FOLD, i.e.
 * subinterval 1..per_side. Deriving the pair from the commanded phase - never
 * from the integrated flux - reproduces the APK's one-step-per-sample advance
 * and makes a run-away vector schedule impossible: the phase ramp is monotone,
 * so at most one sub-segment boundary is crossed per control tick.
 */
static void region_from_phase(uint32_t phase_q32, uint8_t *sector,
                              uint8_t *subinterval)
{
    uint64_t sector_phase = (uint64_t)phase_q32 * 6ULL;
    uint32_t within = (uint32_t)sector_phase;
    uint32_t angle_mdeg = (uint32_t)(((uint64_t)within * 60000ULL) >> 32U);
    uint32_t accumulated = 0U;
    uint8_t sub = s_per_side;

    *sector = (uint8_t)(sector_phase >> 32U);
    for (uint8_t j = 0U; j < s_per_side; ++j) {
        uint32_t width = (j == s_center_index) ? s_straight_width_mdeg
                                              : s_fold_width_mdeg;
        if (angle_mdeg < accumulated + width) {
            sub = (uint8_t)(j + 1U);
            break;
        }
        accumulated += width;
    }
    *subinterval = sub;
}

/* Active vector of one sub-segment. s_segment_vector[] is already the
   voltage-vector schedule built by build_fold_pattern(). */
static uint8_t active_vector_for_region(uint8_t sector, uint8_t subinterval)
{
    uint16_t vertex = (uint16_t)sector * (uint16_t)s_per_side +
                      (uint16_t)(subinterval - 1U);
    uint8_t vector_index;

    if (vertex >= s_vertex_count) vertex = 0U;
    vector_index = s_segment_vector[vertex];
    if (s_dtc.phase_reverse) {
        vector_index = (uint8_t)((vector_index + 3U) % DTC_ACTIVE_VECTOR_COUNT);
    }
    return vector_index;
}

/* advance() picks the zero vector with the fewest simultaneous transitions:
   the three vectors that assert two legs (indices 3/5/6 in the APK's bit
   order, the odd entries here) pair with 111, the other three with 000. */
static uint8_t zero_state_for_active(uint8_t vector_index)
{
    return ((vector_index & 1U) != 0U) ? 0x07U : 0x00U;
}

/* DSC18PolygonFluxController.advance(): the hysteresis decision itself.
 *
 *   T = reference(t) - reference(t-1)      locus advance of THIS tick
 *   e = integrated flux - reference
 *   loopIntegral += (e . T) / |T|          signed, Q15 x tick
 *
 * |loopIntegral| >= loopThreshold flips the output to the zero vector when the
 * flux leads and to the scheduled active vector when it lags, then clears the
 * accumulator. Inside the band advance() leaves vectorIndex untouched, so the
 * output is HELD - except when the sub-interval changed, where the active
 * vector is forced so the locus keeps tracing the polygon. There is no minimum
 * dwell time: the APK switches at most once per sample and so does this loop.
 */
#define DTC_GATE_HOLD    0U
#define DTC_GATE_ZERO    1U
#define DTC_GATE_ACTIVE  2U

static uint8_t advance_gate(int32_t reference_alpha_q15,
                            int32_t reference_beta_q15,
                            uint8_t subinterval)
{
    int32_t err_alpha_q15 = s_dtc.virtual_flux_alpha_norm_q15 - reference_alpha_q15;
    int32_t err_beta_q15  = s_dtc.virtual_flux_beta_norm_q15  - reference_beta_q15;
    int32_t tan_alpha_q15 = reference_alpha_q15 - s_dtc.prev_ref_alpha_q15;
    int32_t tan_beta_q15  = reference_beta_q15  - s_dtc.prev_ref_beta_q15;
    int64_t tangent_sq;
    uint32_t tangent_mag_q15;
    int64_t dot;
    int32_t dot_q15;
    int64_t integral;

    s_dtc.prev_ref_alpha_q15 = reference_alpha_q15;
    s_dtc.prev_ref_beta_q15  = reference_beta_q15;

    tangent_sq = (int64_t)tan_alpha_q15 * tan_alpha_q15 +
                 (int64_t)tan_beta_q15  * tan_beta_q15;      /* Q30 */

    /* Near-stationary reference: |T| carries no direction, so this tick adds
       nothing to the integral. */
    if (tangent_sq >= ((int64_t)1 << 6)) {
        /* sqrt(Q30) = Q15; Q30 exceeds 32 bits only for an out-of-range radius,
           in which case the saturated root is still monotone. */
        tangent_mag_q15 = isqrt_u32((uint32_t)((tangent_sq > (int64_t)UINT32_MAX) ?
                                               (int64_t)UINT32_MAX : tangent_sq));
        if (tangent_mag_q15 != 0U) {
            dot = (int64_t)err_alpha_q15 * tan_alpha_q15 +
                  (int64_t)err_beta_q15  * tan_beta_q15;     /* Q30 */
            /* The quotient is Q15 and the C runtime's 64-bit divide costs
               several hundred cycles per tick. In every reachable state both
               factors are far inside 32 bits (the tangent is one tick of the
               reference ramp, the error stays near the band), so the division
               is done in 32 bits; the saturation only guards transients. */
            if (dot > (int64_t)INT32_MAX) dot_q15 = INT32_MAX;
            else if (dot < (int64_t)INT32_MIN) dot_q15 = INT32_MIN;
            else dot_q15 = (int32_t)dot;
            s_dtc.loop_integral_q15 += dot_q15 / (int32_t)tangent_mag_q15;
        }
    }

    integral = s_dtc.loop_integral_q15;
    if (integral < 0LL) integral = -integral;
    if (integral >= (int64_t)s_loop_threshold_q15) {
        uint8_t decision = (s_dtc.loop_integral_q15 > 0LL) ?
                           (uint8_t)DTC_GATE_ZERO : (uint8_t)DTC_GATE_ACTIVE;
        s_dtc.loop_integral_q15 = 0LL;
        return decision;                            /* ahead -> zero, behind -> active */
    }
    if (s_dtc.previous_subinterval != subinterval) {
        s_dtc.previous_subinterval = subinterval;
        return (uint8_t)DTC_GATE_ACTIVE;
    }
    return (uint8_t)DTC_GATE_HOLD;
}

/* DTC shunt sampling.
 *
 * Every other engine is sampled from the TIM1_CC4 compare, which is programmed
 * from the duty it belongs to. DTC has no duty - the vector changes
 * asynchronously - so that compare lands at an arbitrary point of the
 * fundamental, and the vector applied at that instant may be 111, where no
 * low-side shunt conducts and the frame is meaningless. The trigger source is
 * therefore switched to the software start while DTC runs (DTC_StartAtPhase ->
 * ADC_MeasurementUseCarrierTrigger(false)) and this schedule is the only source
 * of conversions.
 *
 * The request is issued every DTC_SAMPLE_DECIMATION ticks (44.1 kHz / 8 =
 * 5.5 kHz) rather than only after a commutation: DTC holds a vector for many
 * ticks near the polygon vertices, and a commutation-gated trigger stopped
 * sampling exactly there, which looked like a frozen channel.
 *
 * A frame is only requested while at least TWO low-side shunts conduct. The
 * applied state has one bit per phase (1 = upper switch on), so the low-side
 * mask is its complement: 000 conducts all three, an active vector with one
 * upper switch on conducts two, and the three vectors with two upper switches
 * on leave a single shunt. One shunt determines one phase - the other two are
 * unobservable at that instant and the frame would carry them as zero, which is
 * exactly the chopped waveform the readout used to show. Two shunts are enough:
 * the third follows from Iu + Iv + Iw = 0 in the reader.
 *
 * Two situations are retried on the next tick instead of being reported:
 *   - the blanking window after a commutation edge, where the shunt is ringing;
 *   - a state that does not expose two shunts (111 exposes none at all).
 * The retry is free because ADC_MeasurementRequestInjected() refuses to start a
 * sequence while the previous result is unread. */
#define DTC_SAMPLE_DECIMATION  8U
static uint8_t s_sample_div;

static uint8_t dtc_low_shunt_mask(uint8_t state)
{
    return (uint8_t)(~state & 0x07U);
}

static uint8_t dtc_shunt_count(uint8_t mask)
{
    uint8_t n = 0U;
    mask &= 0x07U;
    while (mask != 0U) {
        n = (uint8_t)(n + (mask & 1U));
        mask >>= 1U;
    }
    return n;
}

static void dtc_sampling_tick(void)
{
    if (++s_sample_div < DTC_SAMPLE_DECIMATION) return;
    if (dtc_shunt_count(dtc_low_shunt_mask(s_dtc.switch_state)) < 2U) return;
    if (ADC_MeasurementRequestInjected()) s_sample_div = 0U;
}

static void set_output_state(uint8_t state, bool force)
{
    uint32_t ccmr1;
    uint32_t ccmr2;

    state &= 0x07U;
    if (state == s_dtc.switch_state) return;
    /* Hard ceiling on the switching rate. Even with a correctly scaled flux
       integrator a sector flip can demand two transitions inside one control
       tick; refusing the second one keeps the bridge out of the audible
       near-Nyquist region. */
    if (!force &&
        (uint32_t)(s_tick_count - s_last_switch_tick) <
        (uint32_t)s_adv[DTC_ADV_MIN_SWITCH_TICKS]) return;
    s_last_switch_tick = s_tick_count;

    ccmr1 = TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    ccmr2 = TIM1->CCMR2 & ~TIM_CCMR2_OC3M;
    ccmr1 |= (state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;
    ccmr1 |= (state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) : (DTC_FORCE_INACTIVE << 8U);
    ccmr2 |= (state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE;

    TIM1->CCMR1 = ccmr1;
    TIM1->CCMR2 = ccmr2;
    TIM1->EGR = TIM_EGR_COMG;
    /* The shunts have just been commutated: the low-side branch that was
       carrying current is now open and the one that takes over is still
       ringing. Samples inside the blanking window after this edge are dropped,
       which is why the hysteresis edge has to be reported at all - DTC switches
       asynchronously to the carrier, so nothing else can tell the sampler where
       the edges are. */
    ADC_MeasurementNotifySwitchEdge();
    s_dtc.switch_state = state;
}

static int32_t s_flux_step_a;
static int32_t s_flux_step_b;
static uint8_t s_flux_step_state = 0xFFU;
static int32_t s_flux_step_gain = -1;
static int32_t s_flux_step_scale = -1;

/*
 * Current-sampling schedule for DTC.
 *
 * Every other engine is sampled from the TIM1_CC4 compare, which is programmed
 * from the duty it belongs to. DTC has no duty: the vector changes
 * asynchronously, so a carrier-compare sample can land anywhere in the
 * fundamental and the frame train aliases into a flat line at high frequency.
 *
 * The commutation itself is the only meaningful time reference. One control
 * tick (22.7 us) after a vector is applied, the ringing of the edge is over and
 * the state cannot change again before the conversion finishes, because the
 * controller switches at most once per tick. The sample is therefore taken
 * there, and decimated so the extra conversions stay a small fraction of the
 * ISR budget. See DTC_SAMPLE_DECIMATION / dtc_sampling_tick() above
 * set_output_state(), which raises the commutation event they consume.
 */

static void integrate_virtual_flux(void)
{
    uint8_t state = s_dtc.switch_state;
    uint8_t mode = (uint8_t)s_adv[DTC_ADV_FLUX_STEP_MODE];
    int32_t gain_q15 = (int32_t)DTC_NORM_Q15_ONE;
    int32_t scale_q15;
    if (state == 0U || state == 7U) return;

    /*
     * psi_s = integral(u_s dt). The APK applies the raw inverter state: its
     * clarkeAlpha()/clarkeBeta() take the gate pattern only, so the voltage
     * vector magnitude (4/3 in its units, the full bus here) never carries the
     * modulation index. Only the reference locus is scaled by MI. Mode 0 is
     * therefore the APK behaviour; modes 1/2 remain for hosts that still want
     * the legacy tapered integrator.
     */
    if (mode == 1U || mode == 2U) {
        gain_q15 = (int32_t)(((uint32_t)s_dtc.modulation_ratio_milli *
                              (uint32_t)DTC_NORM_Q15_ONE) / 1000U);
        if (mode == 2U && s_dtc.frequency_x10 < 500U) {
            gain_q15 = (int32_t)(((int64_t)gain_q15 *
                                  (int32_t)s_dtc.frequency_x10) / 500L);
        }
    }
    gain_q15 = (int32_t)(((int64_t)gain_q15 *
                          (int32_t)s_adv[DTC_ADV_FLUX_STEP_GAIN]) / 1000L);
    if (gain_q15 > 131072L) gain_q15 = 131072L;

    /* dtheta per tick, in the same Q15 flux units as the reference: this is the
       frequency term the APK folds into its integrator. Recomputed only when
       the commanded frequency moves (the ramp is slewed, so it changes a few
       times per second, not per tick). */
    scale_q15 = (int32_t)DTC_FLUX_STEP_SCALE_Q15(s_dtc.frequency_x10);

    /* Resolve the direction entry and both gains once per change instead of
       scanning and scaling on every 44.1 kHz tick. */
    if (state != s_flux_step_state || gain_q15 != s_flux_step_gain ||
        scale_q15 != s_flux_step_scale) {
        int32_t da = 0;
        int32_t db = 0;
        int32_t scale_gain = (int32_t)(((int64_t)scale_q15 * gain_q15) >> 15);
        for (uint8_t index = 0U; index < DTC_ACTIVE_VECTOR_COUNT; ++index) {
            if (s_active_states[index] == state) {
                da = ((int32_t)s_vector_direction_alpha_q15[index] * scale_gain) >> 15;
                db = ((int32_t)s_vector_direction_beta_q15[index] * scale_gain) >> 15;
                break;
            }
        }
        s_flux_step_a = da;
        s_flux_step_b = db;
        s_flux_step_state = state;
        s_flux_step_gain = gain_q15;
        s_flux_step_scale = scale_q15;
    }
    s_dtc.virtual_flux_alpha_norm_q15 = clamp_i64_to_i32(
        (int64_t)s_dtc.virtual_flux_alpha_norm_q15 + s_flux_step_a);
    s_dtc.virtual_flux_beta_norm_q15 = clamp_i64_to_i32(
        (int64_t)s_dtc.virtual_flux_beta_norm_q15 + s_flux_step_b);
}

static int32_t s_ref_ax, s_ref_ay, s_ref_dx, s_ref_dy;
static uint8_t s_ref_cached_seg = 0xFFU;
static uint16_t s_ref_cached_ratio;
static uint32_t s_ref_cached_radius;

static void reference_flux_at_phase(uint32_t phase_q32,
                                    int32_t *alpha_norm_q15,
                                    int32_t *beta_norm_q15,
                                    uint32_t *position_out,
                                    uint8_t *sector_out,
                                    uint8_t *subinterval_out)
{
    uint64_t sector_phase = (uint64_t)phase_q32 * 6ULL;
    uint8_t group = (uint8_t)(sector_phase >> 32U); /* 0..5 */
    uint8_t segment = 0U;
    uint32_t position_q32 = 0U;
    uint8_t next;
    uint16_t ratio_milli = s_dtc.modulation_ratio_milli;
    uint32_t flux_radius_norm_q15 =
        ((uint32_t)s_dtc.active_flux_radius_norm_x1000 * (uint32_t)DTC_NORM_Q15_ONE) /
        DTC_NORM_RADIUS_SCALE;
    /* Same MI must mean the same flux as the APK (see DTC_REF_GAIN_Q15). */
    flux_radius_norm_q15 = (flux_radius_norm_q15 * (uint32_t)DTC_REF_GAIN_Q15) >> 15U;
    uint32_t within_sector_q32 = (uint32_t)sector_phase;
    uint32_t angle_in_sector_mdeg =
        (uint32_t)(((uint64_t)within_sector_q32 * 60000ULL) >> 32U);
    uint32_t accumulated = 0U;

    for (uint8_t j = 0U; j < s_per_side; ++j) {
        bool is_straight = (j == s_center_index);
        uint32_t width = is_straight ? s_straight_width_mdeg : s_fold_width_mdeg;
        uint32_t inverse = is_straight ? s_straight_inverse_q32 : s_fold_inverse_q32;
        if (angle_in_sector_mdeg < accumulated + width ||
            j == (uint8_t)(s_per_side - 1U)) {
            uint32_t offset = angle_in_sector_mdeg - accumulated;
            segment = (uint8_t)(group * s_per_side + j);
            position_q32 = (uint32_t)((uint64_t)offset * inverse);
            break;
        }
        accumulated += width;
    }
    next = (uint8_t)((segment + 1U) % s_vertex_count);
    if (position_out != NULL) *position_out = position_q32;
    /* Same segment walk as region_from_phase(); the ISR needs the pair on the
       same tick as the reference point, so both come out of one search
       instead of two identical 9-step loops at 44.1 kHz. */
    if (sector_out != NULL) *sector_out = group;
    if (subinterval_out != NULL) {
        *subinterval_out = (uint8_t)(segment - group * s_per_side + 1U);
    }

    /* The four scaled segment vectors only change when the segment, the
       modulation ratio or the flux radius changes. At 30-90 Hz a segment lasts
       tens of ticks, so caching them removes four multiplies and four divides
       from almost every 44.1 kHz tick. */
    if (segment != s_ref_cached_seg || ratio_milli != s_ref_cached_ratio ||
        flux_radius_norm_q15 != s_ref_cached_radius) {
        /* Vertices and the radius are both Q15, so each product stays below
           2^30: these scalings fit in 32 bits. */
        int32_t base_ax = ((int32_t)s_vertex_x_q15[segment] *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_ay = ((int32_t)s_vertex_y_q15[segment] *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_dx = ((int32_t)(s_vertex_x_q15[next] - s_vertex_x_q15[segment]) *
                           (int32_t)flux_radius_norm_q15) >> 15U;
        int32_t base_dy = ((int32_t)(s_vertex_y_q15[next] - s_vertex_y_q15[segment]) *
                           (int32_t)flux_radius_norm_q15) >> 15U;

        s_ref_ax = (base_ax * (int32_t)ratio_milli) / 1000;
        s_ref_ay = (base_ay * (int32_t)ratio_milli) / 1000;
        s_ref_dx = (base_dx * (int32_t)ratio_milli) / 1000;
        s_ref_dy = (base_dy * (int32_t)ratio_milli) / 1000;
        s_ref_cached_seg = segment;
        s_ref_cached_ratio = ratio_milli;
        s_ref_cached_radius = flux_radius_norm_q15;
    }

    *alpha_norm_q15 = clamp_i64_to_i32((int64_t)s_ref_ax +
                                       (((int64_t)s_ref_dx * position_q32) >> 32U));
    *beta_norm_q15 = clamp_i64_to_i32((int64_t)s_ref_ay +
                                      (((int64_t)s_ref_dy * position_q32) >> 32U));
}

/*
 * AUTO edge count for the whole 12c+6 family. The controller has
 * (DTC_CONTROL_HZ * 10) / freq_x10 ticks per electrical cycle and each
 * geometric edge needs DTC_MIN_TICKS_PER_EDGE of them. Step-up uses the raw
 * threshold (the old firmware's 108/180 ticks are exactly 18*6 and 30*6);
 * step-down uses a 15 % hysteresis band (old 90/150 ticks), so a frequency
 * ramp cannot chatter. At high frequency AUTO reaches c=0 -> the plain
 * 6-pulse hexagon, i.e. the collapse the user explicitly allows.
 */
static uint8_t resolve_folds(const DTCConfig_t *cfg, uint16_t frequency_x10,
                             uint8_t current)
{
    uint32_t ticks;
    uint8_t c;

    /* An EXPLICIT edge count (geometry_version != AUTO) is a hard geometry
       choice: honour it regardless of geometry_mode or frequency. Previously
       only c==0 (plain hexagon) was treated as hard, so every other explicit
       count (30/42/54/66) was silently overwritten to 6/18 by the AUTO branch
       below. That made the host's "edge count" field appear to have no effect
       and is the reason every setting looked like an 18-gon. */
    if (!DTC_GEOM_IS_AUTO(cfg->geometry_version)) {
        c = DTC_GEOM_FOLDS(cfg->geometry_version);
        return (c > DTC_MAX_FOLDS) ? (uint8_t)DTC_MAX_FOLDS : c;
    }

    /* geometry_version == AUTO: defer to the selected geometry_mode. */
    /* usesDsc(): below 18 Hz the plain hexagon is used, at/above 18 Hz
       the folded polygon. This is the geometry mode the host can select explicitly. */
    if (cfg->geometry_mode == DTC_GEOM_MODE_AUTO) {
        return (frequency_x10 < s_adv[DTC_ADV_DSC_MIN_FREQ_X10]) ? 0U : 1U;
    }
    if (cfg->geometry_mode == DTC_GEOM_MODE_FIXED) {
        return 1U;  /* AUTO version + FIXED mode: legacy folded 18-gon */
    }
    if (frequency_x10 == 0U) return current;
    if (current > DTC_MAX_FOLDS) current = (uint8_t)DTC_MAX_FOLDS;
    ticks = ((uint32_t)DTC_CONTROL_HZ * 10U) / frequency_x10;

    c = 0U;
    for (uint8_t k = 1U; k <= DTC_MAX_FOLDS; ++k) {
        if ((uint32_t)DTC_EDGES_FOR_FOLDS(k) * DTC_MIN_TICKS_PER_EDGE > ticks) {
            break;
        }
        c = k;
    }
    /* 15 % down-hysteresis: hold the current shape while it still fits. */
    if (c < current &&
        (uint32_t)DTC_EDGES_FOR_FOLDS(current) * DTC_MIN_TICKS_PER_EDGE * 85UL <=
            ticks * 100UL) {
        c = current;
    }
    return c;
}

/*
 * Install a new geometry. build_geometry() validates before committing, so
 * the IRQ-masked window only writes consistent tables and, when running,
 * re-seeds the virtual flux onto the new reference locus.
 */
static bool apply_geometry(uint16_t fold_mdeg, uint8_t folds)
{
    uint32_t pm;
    uint8_t count;

    pm = __get_PRIMASK();
    __disable_irq();
    /* Never fall back to a different edge count. All argument checks run
       before the first table write, so a rejected FOLD/c pair leaves the
       currently installed geometry completely untouched. */
    if (!build_geometry(fold_mdeg, folds)) {
        __set_PRIMASK(pm);
        return false;
    }
    count = s_vertex_count;
    s_dtc.active_fold_angle_mdeg = fold_mdeg;
    update_geometry_reciprocals(fold_mdeg, s_per_side);
    if (!build_flux_threshold_parameters(count, s_per_side)) {
        __set_PRIMASK(pm);
        return false;
    }
    if (s_dtc.running) {
        int32_t alpha;
        int32_t beta;
        uint8_t sector;
        uint8_t subinterval;
        reference_flux_at_phase(s_dtc.phase_q32, &alpha, &beta, NULL, NULL, NULL);
        s_dtc.virtual_flux_alpha_norm_q15 = alpha;
        s_dtc.virtual_flux_beta_norm_q15 = beta;
        region_from_phase(s_dtc.phase_q32, &sector, &subinterval);
        s_dtc.flux_sector = sector;
        s_dtc.subinterval = subinterval;
        s_dtc.previous_subinterval = subinterval;
    }
    __set_PRIMASK(pm);
    update_loop_threshold();
    return true;
}

void DTC_Init(void)
{
    DTCConfig_t defaults; Modifiy_GetDefaultDtcConfig(&defaults);
    DTC_AdvancedReset();
    /* TIM3 is the DTC-only control timer. Enable its clock here so DTC owns
     * the whole peripheral lifecycle; TIM2 stays free for the switch-angle
     * engine. TIM3 shares APB1 with TIM2, so the resolved kernel clock is the
     * same and the 44.1 kHz loop timing is unchanged. */
    __HAL_RCC_TIM3_CLK_ENABLE();
    /* Resolve TIM3 period/tick from the live clock tree, never a constant. */
    dtc_tim3_timing_resolve();
    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = 0U;
    s_handover_hold_ticks = 0U;
    s_dtc.running = false;
    s_dtc.frequency_x10 = 0U;
    s_dtc.modulation_ratio_milli = 1000U;
    s_dtc.target_modulation_ratio_milli = 1000U;
    s_dtc.loop_integral_q15 = 0LL;
    s_dtc.prev_ref_alpha_q15 = 0;
    s_dtc.prev_ref_beta_q15 = 0;
    s_dtc.subinterval = 0U;
    s_dtc.previous_subinterval = 0U;
    s_dtc.phase_reverse = false;
    s_dtc.phase_q32 = 0U;
    s_dtc.phase_step_q32 = 0U;
    s_dtc.config = defaults;
    s_dtc.active_fold_angle_mdeg = defaults.fold_angle_mdeg;
    s_dtc.active_flux_radius_norm_x1000 = defaults.flux_radius_norm_x1000;
    s_dtc.virtual_flux_alpha_norm_q15 = 0;
    s_dtc.virtual_flux_beta_norm_q15 = 0;
    s_dtc.flux_sector = 0U;
    s_dtc.switch_state = 0U;
    (void)apply_geometry(defaults.fold_angle_mdeg,
                         DTC_GEOM_FOLDS(defaults.geometry_version));
}

void DTC_SetCommand(uint32_t frequency_x10, uint16_t modulation_ratio_milli,
                      bool phase_reverse, const DTCConfig_t *config)
{
    uint32_t pm;
    uint32_t new_phase_step_q32;
    DTCConfig_t next_config;
    uint8_t current_folds;
    uint8_t target_folds;

    if (config != NULL) next_config = *config;
    else {
        DTCConfig_t defaults; Modifiy_GetDefaultDtcConfig(&defaults);
        next_config = defaults;
    }
    if (modulation_ratio_milli > 2000U) modulation_ratio_milli = 2000U;
    if (frequency_x10 > UINT16_MAX) frequency_x10 = UINT16_MAX;
    /* modulation index source. Mode 0 keeps the strategy-table ratio;
       mode 1 replaces it with VvvfFormula.modulationIndex(f), which is what
       actually sets the REF's DTC pitch contour. */
    modulation_ratio_milli = commanded_modulation_milli(
        (uint16_t)frequency_x10, modulation_ratio_milli);
    if (next_config.fold_angle_mdeg < DTC_MIN_FOLD_MDEG ||
        next_config.fold_angle_mdeg > DTC_MAX_FOLD_MDEG) {
        next_config.fold_angle_mdeg = DTC_FOLD_MDEG;
    }
    if (next_config.flux_radius_norm_x1000 < DTC_MIN_FLUX_RADIUS_X1000 ||
        next_config.flux_radius_norm_x1000 > DTC_MAX_FLUX_RADIUS_X1000) {
        next_config.flux_radius_norm_x1000 = DTC_NORM_RADIUS_SCALE;
    }
    if (!DTC_GEOM_VALID(next_config.geometry_version)) {
        next_config.geometry_version = DTC_GEOM_CODE(1U);
    }
    current_folds = (uint8_t)((s_per_side - 1U) / 2U);
    target_folds = resolve_folds(&next_config,
                                 (uint16_t)frequency_x10, current_folds);
    if (target_folds == 0U) {
        /* A plain hexagon has no fold segment; the FOLD field is ignored. */
        next_config.fold_angle_mdeg = DTC_FOLD_MDEG;
    } else {
        /* c+1 folded segments share one 60-degree sector, so the admissible
           FOLD shrinks as the edge count grows. Clamp the angle to keep THIS
           edge count buildable - never drop back to a smaller polygon. */
        uint16_t max_fold = (uint16_t)(59999U /
                                       (2U * (uint16_t)target_folds));
        if (max_fold > DTC_MAX_FOLD_MDEG) max_fold = DTC_MAX_FOLD_MDEG;
        if (max_fold < DTC_MIN_FOLD_MDEG) max_fold = DTC_MIN_FOLD_MDEG;
        if (next_config.fold_angle_mdeg > max_fold) {
            next_config.fold_angle_mdeg = max_fold;
        }
    }

    /* Optional 1/f feed-forward. Off by default: the duty is free to
       saturate near 66 Hz, so high frequency naturally collapses into the
       6-pulse hexagon as the user allows. */
    if ((next_config.flags & DTC_CFG_RATIO_LIMIT_1F) != 0U &&
        s_adv[DTC_ADV_MI_MODE] == 0U && frequency_x10 > 0U) {
        /* Host-settable clamp numerator K: limit_milli = K / frequency_x10, so
           K controls the knee frequency where the 1/f ratio reduction starts
           (smaller K -> earlier, larger K -> later). No 50 Hz reference. */
        uint32_t limit_milli = (uint32_t)(next_config.flux_track_limit_milli_x10 /
                                          frequency_x10);
        if (limit_milli < modulation_ratio_milli) {
            modulation_ratio_milli = (uint16_t)limit_milli;
        }
    }

    if (target_folds != current_folds ||
        next_config.fold_angle_mdeg != s_dtc.active_fold_angle_mdeg ||
        s_vertex_count == 0U) {
        if (!apply_geometry(next_config.fold_angle_mdeg, target_folds)) {
            return;
        }
    }

    if (!s_dtc.running) {
        s_dtc.active_flux_radius_norm_x1000 = next_config.flux_radius_norm_x1000;
    }
    pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.config = next_config;
    s_dtc.target_modulation_ratio_milli = modulation_ratio_milli;
    if (!s_dtc.running) {
        s_dtc.modulation_ratio_milli = modulation_ratio_milli;
    }
    s_dtc.phase_reverse = phase_reverse;
    s_dtc.frequency_x10 = (uint16_t)frequency_x10;
    new_phase_step_q32 = (frequency_x10 == 0U) ? 0U :
        (uint32_t)(((uint64_t)frequency_x10 << 32U) / DTC_PHASE_DENOMINATOR);
    s_dtc.phase_step_q32 = new_phase_step_q32;
    __set_PRIMASK(pm);

    /* Re-arm the loop-width scheduler for the new command: refresh rate,
       low-pass alpha, delay ticks and the held base are rebuilt here. There is
       no 50 Hz anchor; the frequency curve reads the live commanded frequency. */
    update_loop_threshold();
}

bool DTC_Start(void)
{
    return DTC_StartAtPhase(0U, 0U, DWT->CYCCNT, false);
}

bool DTC_StartAtPhase(uint32_t phase_q32, uint8_t output_state,
                        uint32_t cycle_anchor, bool phase_valid)
{
    uint32_t pm;
    bool outputs_were_enabled;
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t reference_region;
    uint8_t reference_subinterval;

    dtc_tim3_timing_resolve();

    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.frequency_x10 > DTC_MAX_FREQUENCY_X10 ||
        s_dtc.target_modulation_ratio_milli == 0U) return false;

    if (s_vertex_count == 0U &&
        !apply_geometry(s_dtc.config.fold_angle_mdeg,
                        (uint8_t)((s_per_side - 1U) / 2U))) return false;

    if (!phase_valid) output_state = 0U;
    output_state &= 0x07U;

    if (!build_flux_threshold_parameters(s_vertex_count, s_per_side)) return false;
    s_dtc.active_flux_radius_norm_x1000 = s_dtc.config.flux_radius_norm_x1000;
    s_dtc.modulation_ratio_milli = s_dtc.target_modulation_ratio_milli;
    update_loop_threshold();

    pm = __get_PRIMASK();
    __disable_irq();
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    TIM3->PSC = DTC_TIM3_PRESCALER;
    TIM3->ARR = s_dtc_tim3_arr;
    TIM3->CNT = 0U;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;

    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->DIER = 0U;
    outputs_were_enabled = ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) &&
        ((TIM1->CCER & DTC_OUTPUT_ENABLE_MASK) == DTC_OUTPUT_ENABLE_MASK);
    if (!outputs_were_enabled) {
        TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    } else {
        TIM1->BDTR &= ~TIM_BDTR_AOE;
    }
    TIM1->CR2 |= TIM_CR2_CCPC;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                  TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  ((output_state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE) |
                  ((output_state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) :
                                            (DTC_FORCE_INACTIVE << 8U));
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  ((output_state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE);
    TIM1->EGR = TIM_EGR_COMG;
    /* Entry forces a new vector too; treat it as a commutation edge so the
       first carrier-peak sample after entering DTC is not taken mid-ringing. */
    ADC_MeasurementNotifySwitchEdge();
    if (!outputs_were_enabled) {
        TIM1->CCER |= DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~TIM_BDTR_AOE;
        TIM1->BDTR |= TIM_BDTR_MOE;
    }

    if (phase_valid) {
        uint32_t elapsed_cycles = (uint32_t)(DWT->CYCCNT - cycle_anchor);
        uint32_t phase_advance = TimingClock_PhaseAdvanceQ32(
            elapsed_cycles, (uint16_t)s_dtc.frequency_x10);
        if (s_dtc.phase_reverse) phase_q32 -= phase_advance;
        else phase_q32 += phase_advance;
    }

    s_dtc.phase_q32 = phase_q32;
    s_dtc.switch_state = output_state;
    reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha, &reference_beta,
                            NULL, NULL, NULL);
    s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
    s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
    s_dtc.prev_ref_alpha_q15 = reference_alpha;
    s_dtc.prev_ref_beta_q15 = reference_beta;
    s_dtc.loop_integral_q15 = 0LL;
    region_from_phase(s_dtc.phase_q32, &reference_region, &reference_subinterval);
    s_dtc.flux_sector = reference_region;
    s_dtc.subinterval = reference_subinterval;
    /* advance() keeps previousSubinterval at 0 until the first transition, so
       the very first tick after start forces the scheduled active vector. */
    s_dtc.previous_subinterval = 0U;

    /* The carrier compare means nothing while the levels are forced, so the
       injected group must not be started by it: one frame in three would land
       on 111 and read no shunt current at all. Switching the source to the
       software start keeps the injected group enabled (F1 gates JSWSTART with
       the same JEXTTRIG bit) and DTC drives its own schedule through it. */
    ADC_MeasurementUseCarrierTrigger(false);

    TIM1->CNT = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;

    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = (uint32_t)s_adv[DTC_ADV_SOFTSTART_MS] *
                        (DTC_CONTROL_HZ / 1000U);
    s_dtc.running = true;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* Priority hierarchy: TIM1/PWM = 0 (must win), USART2 = 1 (command/telemetry
       must never be starved), DTC timer = 2. Running TIM3 at the same priority as
       USART2 (1) let the 44.1 kHz DTC ISR block the UART RX/TX interrupt, filling
       the RX ring and stalling the foreground blocking-send — serial died in DTC
       mode. Dropping TIM3 below USART2 lets every UART byte be serviced promptly;
       the few-microsecond jitter this adds to DTC sampling is inaudible. */
    HAL_NVIC_SetPriority(TIM3_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;

    __set_PRIMASK(pm);
    return true;
}

bool DTC_CaptureForHandover(uint32_t *phase_q32, uint8_t *output_state,
                            uint32_t *cycle_anchor)
{
    if (!s_dtc.running) return false;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    if (phase_q32 != 0) *phase_q32 = s_dtc.phase_q32;
    if (output_state != 0) *output_state = s_dtc.switch_state;
    if (cycle_anchor != 0) *cycle_anchor = DWT->CYCCNT;
    s_dtc.running = false;
    __set_PRIMASK(pm);
    return true;
}

void DTC_StopHold(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_dtc.running = false;
    s_handover_hold_ticks = 0U;
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* TIM2 is no longer touched here: the switch-angle engine owns it and
     * configures its own prescaler/period on start. */
    /* Deliberately keep MOE/CCER and the forced vector: the next engine will
     * latch its own state through COM before the bridge changes level. */
    ADC_MeasurementUseCarrierTrigger(true);
    __set_PRIMASK(pm);
}

bool DTC_StartFromHandover(uint32_t phase_q32, uint8_t output_state,
                           uint32_t cycle_anchor, uint32_t hold_core_cycles)
{
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t reference_region;
    uint8_t reference_subinterval;
    uint32_t pm;

    dtc_tim3_timing_resolve();

    if (s_dtc.frequency_x10 == 0U ||
        s_dtc.frequency_x10 > DTC_MAX_FREQUENCY_X10 ||
        s_dtc.target_modulation_ratio_milli == 0U) return false;
    if (s_vertex_count == 0U &&
        !apply_geometry(s_dtc.config.fold_angle_mdeg,
                        (uint8_t)((s_per_side - 1U) / 2U))) return false;
    if (!build_flux_threshold_parameters(s_vertex_count, s_per_side)) return false;
    s_dtc.active_flux_radius_norm_x1000 = s_dtc.config.flux_radius_norm_x1000;
    s_dtc.modulation_ratio_milli = s_dtc.target_modulation_ratio_milli;
    update_loop_threshold();

    output_state &= 0x07U;
    pm = __get_PRIMASK();
    __disable_irq();
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    TIM3->PSC = DTC_TIM3_PRESCALER;
    TIM3->ARR = s_dtc_tim3_arr;
    TIM3->CNT = 0U;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;

    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->DIER = 0U;
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        TIM1->CCER |= DTC_OUTPUT_ENABLE_MASK;
        TIM1->BDTR &= ~TIM_BDTR_AOE;
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
    TIM1->BDTR &= ~TIM_BDTR_AOE;
    TIM1->CR2 |= TIM_CR2_CCPC;
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M |
                                  TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) |
                  ((output_state & 0x01U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE) |
                  ((output_state & 0x02U) ? (DTC_FORCE_ACTIVE << 8U) :
                                            DTC_FORCE_INACTIVE);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) |
                  ((output_state & 0x04U) ? DTC_FORCE_ACTIVE : DTC_FORCE_INACTIVE);
    TIM1->EGR = TIM_EGR_COMG;
    ADC_MeasurementNotifySwitchEdge();

    if (cycle_anchor != 0U) {
        uint32_t advance = TimingClock_PhaseAdvanceQ32(
            (uint32_t)(DWT->CYCCNT - cycle_anchor),
            (uint16_t)s_dtc.frequency_x10);
        phase_q32 += s_dtc.phase_reverse ? (0U - advance) : advance;
    }
    s_dtc.phase_q32 = phase_q32;
    s_dtc.switch_state = output_state;
    reference_flux_at_phase(phase_q32, &reference_alpha, &reference_beta,
                            NULL, NULL, NULL);
    s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
    s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
    s_dtc.prev_ref_alpha_q15 = reference_alpha;
    s_dtc.prev_ref_beta_q15 = reference_beta;
    s_dtc.loop_integral_q15 = 0LL;
    region_from_phase(phase_q32, &reference_region, &reference_subinterval);
    s_dtc.flux_sector = reference_region;
    s_dtc.subinterval = reference_subinterval;
    /* No forced first active vector: the source vector is already latched. */
    s_dtc.previous_subinterval = reference_subinterval;

    ADC_MeasurementUseCarrierTrigger(false);
    TIM1->CNT = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;
    s_tick_count = 0U;
    s_last_switch_tick = 0U;
    s_sample_div = 0U;
    s_softstart_ticks = (uint32_t)s_adv[DTC_ADV_SOFTSTART_MS] *
                        (DTC_CONTROL_HZ / 1000U);
    {
        uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
        s_handover_hold_ticks = (core_hz != 0U) ?
            (uint32_t)(((uint64_t)hold_core_cycles * DTC_CONTROL_HZ + core_hz / 2U) /
                       core_hz) : 0U;
    }
    s_dtc.running = true;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    HAL_NVIC_SetPriority(TIM3_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;
    __set_PRIMASK(pm);
    return true;
}

void DTC_Stop(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();

    s_dtc.running = false;
    s_sample_div = 0U;
    s_handover_hold_ticks = 0U;
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->DIER = 0U;
    TIM3->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    /* TIM2 is no longer touched here: the switch-angle engine owns it and
     * configures its own prescaler/period on start. */

    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    TIM1->CCER &= ~DTC_OUTPUT_ENABLE_MASK;
    TIM1->CR2 &= ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
    TIM1->CCMR1 = (TIM1->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M)) |
                  DTC_FORCE_INACTIVE | (DTC_FORCE_INACTIVE << 8U);
    TIM1->CCMR2 = (TIM1->CCMR2 & ~TIM_CCMR2_OC3M) | DTC_FORCE_INACTIVE;

    /* Hand sampling back to the carrier compare: whichever engine starts next
       programs CCR4 with its own conduction-window instant, and that trigger
       has to be armed again or it would read 0 A forever. */
    ADC_MeasurementUseCarrierTrigger(true);

    __set_PRIMASK(pm);
}

/*
 * One control tick = one DSC18PolygonFluxController.advance() call, in the same
 * order the APK uses it:
 *   1. advance the reference angle,
 *   2. integrate the vector that is CURRENTLY applied,
 *   3. locate the (sector, sub-interval) of the reference locus,
 *   4. resolve that sub-interval's scheduled active vector and its zero partner,
 *   5. run the tangential hysteresis, which latches the applied vector.
 */
void DTC_TIM3_IRQHandler(void)
{
    int32_t reference_alpha;
    int32_t reference_beta;
    uint8_t active_index;
    uint8_t active_state;
    uint8_t zero_state;
    uint8_t decision;

    if (!s_dtc.running) return;

    if (s_dtc.phase_reverse) s_dtc.phase_q32 -= s_dtc.phase_step_q32;
    else s_dtc.phase_q32 += s_dtc.phase_step_q32;
    ++s_tick_count;

    /* Handover hold: keep the source vector and only integrate it. The flux
     * value is controller state, never a handover condition; no hysteresis
     * decision is taken until the source vector's remaining volt-seconds
     * have been delivered. */
    if (s_handover_hold_ticks != 0U) {
        --s_handover_hold_ticks;
        integrate_virtual_flux();
        dtc_sampling_tick();
        return;
    }

    /*
     * shouldRenderPwm(): non-asynchronous modulation is silent when the
     * frequency or the modulation index is essentially zero, and
     * ZeroFrequencyModulationTransition blanks the first 5 ms. Reproducing
     * that gate here removes the power-on high-frequency squeal: the bridge is
     * held at the zero vector and the integrated flux is reseeded onto the
     * reference every tick, so no error can accumulate before release.
     */
    if (s_dtc.frequency_x10 < s_adv[DTC_ADV_MUTE_FREQ_X10] ||
        s_dtc.target_modulation_ratio_milli < s_adv[DTC_ADV_MUTE_RATIO] ||
        s_tick_count < s_softstart_ticks) {
        reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha,
                                &reference_beta, NULL, NULL, NULL);
        s_dtc.virtual_flux_alpha_norm_q15 = reference_alpha;
        s_dtc.virtual_flux_beta_norm_q15 = reference_beta;
        s_dtc.prev_ref_alpha_q15 = reference_alpha;
        s_dtc.prev_ref_beta_q15 = reference_beta;
        s_dtc.loop_integral_q15 = 0LL;
        s_dtc.subinterval = 0U;
        s_dtc.previous_subinterval = 0U;
        if (s_dtc.switch_state != 0U) set_output_state(0U, true);
        dtc_sampling_tick();
        return;
    }

    update_dynamic_targets();
    /* loop-width scheduler: sample-hold / updates-per-second / low-pass /
       smoothing / delay-mode / curve / M-power are all host-adjustable here. */
    service_loop_width_scheduler();

    reference_flux_at_phase(s_dtc.phase_q32, &reference_alpha, &reference_beta,
                            NULL, &s_dtc.flux_sector, &s_dtc.subinterval);
    integrate_virtual_flux();

    active_index = active_vector_for_region(s_dtc.flux_sector,
                                            s_dtc.subinterval);
    active_state = s_active_states[active_index];
    zero_state = zero_state_for_active(active_index);

    decision = advance_gate(reference_alpha, reference_beta, s_dtc.subinterval);
    if (decision == DTC_GATE_ACTIVE) {
        set_output_state(active_state, false);
    } else if (decision == DTC_GATE_ZERO) {
        set_output_state(zero_state, false);
    }
    dtc_sampling_tick();
}

bool DTC_IsRunning(void)
{
    return s_dtc.running;
}

uint32_t DTC_GetPhaseQ32(void)
{
    return s_dtc.phase_q32;
}
