#include "wave_capture.h"

/* Waveform-display reference (from the working baseline): the scope's initial
   phase is the RISING zero crossing of the U-V LINE voltage, i.e. 0 degrees of
   the displayed line-voltage waveform. In U-phase Q32 coordinates that instant
   is 330 deg forward / 30 deg reverse (U-V = sqrt(3)*sin(theta+30 deg)).
   This is a fixed electrical reference - it does NOT depend on the modulation
   strategy, the switching-angle count or the number of pulses per cycle, and
   no strategy name is embedded here. Every real gate edge is still recorded
   verbatim; the marker is only the scope's phase anchor. */
#define WAVE_CAPTURE_UV_RISING_ZERO_FORWARD_Q32  (0xEAAAAAABUL) /* 330 deg U = 0 deg U-V */
#define WAVE_CAPTURE_UV_RISING_ZERO_REVERSE_Q32  (0x15555555UL) /*  30 deg U = 0 deg U-V */
#include "stm32f1xx_hal.h"
#include "timing_clock.h"

/* Original EVENT records are 16-bit words with a 1-us delta, a per-cycle
   phase-marker bit, and the complete U/V/W bridge state. Long gaps are split
   with same-state heartbeat records so the 11-bit delta never loses elapsed time. */
/* Event words now carry a 3-bit gate state (U/V/W) instead of 2 bits so the
   host can reconstruct the full stator flux linkage for ANY modulation.  With
   a 16-bit word the layout is: delta(11 bits) | marker(1) | state(3).  The 11-bit
   delta still splits long idle plateaus into heartbeat words, so no edge is lost. */
#define EVENT_MAX_DELTA_TICKS  2047U

/* Event-mode and PWM-mode capture are mutually exclusive. Reuse one shared
   SRAM region: event words or 256 three-phase PWM samples, never both. */
typedef union {
    volatile uint8_t events[WAVE_CAPTURE_STORAGE_BYTES];
    volatile WaveCapturePwmRecord_t pwm_samples[WAVE_CAPTURE_PWM_CAPACITY];
    volatile WaveCaptureCurrentRecord_t current_samples[WAVE_CAPTURE_CURRENT_CAPACITY];
} WaveCaptureStorage_t;

_Static_assert(sizeof(WaveCapturePwmRecord_t) == 5U,
               "PWM record must be exactly 5 bytes (U/V/W duty + period word)");
_Static_assert(sizeof(WaveCapturePwmRecord_t) * WAVE_CAPTURE_PWM_CAPACITY ==
               WAVE_CAPTURE_STORAGE_BYTES,
               "PWM capture storage must exactly fit the shared SRAM buffer");

static WaveCaptureStorage_t s_capture_storage;
#define s_events       (s_capture_storage.events)
#define s_pwm_samples  (s_capture_storage.pwm_samples)
#define s_current_samples (s_capture_storage.current_samples)
_Static_assert(sizeof(WaveCaptureCurrentRecord_t) * WAVE_CAPTURE_CURRENT_CAPACITY <=
               WAVE_CAPTURE_STORAGE_BYTES,
               "current stream must fit inside the shared SRAM union");
/* The current stream overlays the SAME union as PWM/EVENT (the modes are
   mutually exclusive), so it consumes NO extra SRAM. Its producer is the ADC
   JEOC ISR; the head/tail below are the only additional state. */
#define STREAM_CURRENT_CAPACITY WAVE_CAPTURE_CURRENT_CAPACITY
#define STREAM_CURRENT_MASK (STREAM_CURRENT_CAPACITY - 1U)
_Static_assert(sizeof(WaveCaptureCurrentRecord_t) == 8U,
               "current record must be exactly 8 bytes");
_Static_assert((STREAM_CURRENT_CAPACITY & STREAM_CURRENT_MASK) == 0U,
               "current stream ring capacity must be a power of two");
static volatile uint16_t s_current_head = 0U;
static volatile uint16_t s_current_tail = 0U;
static volatile uint16_t s_current_dropped = 0U;
static uint32_t s_pwm_us_per_count_q24;
/* PWM and DTC/CHM phase services are ISR producers; the foreground UART pump consumes. */
#define STREAM_PWM_MASK   (WAVE_CAPTURE_PWM_CAPACITY - 1U)
/* 1024 event words = 2048 bytes (doubled from the baseline's 512). The event
   ring is the ONLY buffer between the ISR edge producer and the UART pump; a
   deeper ring absorbs short foreground stalls without ever dropping a real
   edge. Must stay a power of two and fit WAVE_CAPTURE_STORAGE_BYTES (2560). */
#define STREAM_EVENT_CAPACITY 1024U
#define STREAM_EVENT_MASK (STREAM_EVENT_CAPACITY - 1U)
_Static_assert((WAVE_CAPTURE_PWM_CAPACITY & STREAM_PWM_MASK) == 0U,
               "PWM stream ring capacity must be a power of two");
_Static_assert((STREAM_EVENT_CAPACITY & STREAM_EVENT_MASK) == 0U,
               "event stream ring capacity must be a power of two");
_Static_assert(STREAM_EVENT_CAPACITY * 2U <= WAVE_CAPTURE_STORAGE_BYTES,
               "event stream must fit inside the shared SRAM buffer");
static volatile bool s_stream_active = false;
static volatile WaveCaptureMode_t s_stream_mode = WAVE_CAPTURE_NONE;
static volatile uint16_t s_stream_head = 0U;
static volatile uint16_t s_stream_tail = 0U;
static volatile uint16_t s_stream_dropped = 0U;
static volatile bool s_stream_reset_pending = false;
static volatile WaveCaptureMode_t s_stream_reset_mode = WAVE_CAPTURE_NONE;
static volatile bool s_stream_prev_pwm_valid = false;
static volatile uint32_t s_stream_prev_phase = 0U;
static volatile uint32_t s_stream_prev_phase_cycles = 0U;
static volatile uint32_t s_stream_last_event_cycles = 0U;
static volatile uint8_t s_stream_last_state = 0U;
static volatile bool s_stream_phase_reverse = false;
/* When enabled, interpolate a real MCU electrical-angle crossing into the
   event timeline. DTC, switch-angle, and square modes all use this marker. */
static volatile bool s_stream_marker_enabled = true;

static uint32_t stream_uv_rising_zero_phase(void)
{
    return s_stream_phase_reverse ? WAVE_CAPTURE_UV_RISING_ZERO_REVERSE_Q32 :
                                    WAVE_CAPTURE_UV_RISING_ZERO_FORWARD_Q32;
}

/* Phase is Q32 modulo one electrical turn. Use direction-aware modular
   distances so forward and reverse samples, including wraparound, detect the
   same electrical marker without relying on switching edges. */
static bool phase_crossed_target(uint32_t previous_phase, uint32_t current_phase,
                                 uint32_t target_phase, uint32_t *phase_span_out,
                                 uint32_t *target_delta_out)
{
    /* Q32 phase increases in forward direction and decreases in reverse.
       Compute both span and target distance in the active direction; a plain
       current-previous subtraction turns every reverse sample into ~2^32 and
       silently disables the per-cycle marker. */
    const uint32_t phase_span = s_stream_phase_reverse ?
        (uint32_t)(previous_phase - current_phase) :
        (uint32_t)(current_phase - previous_phase);
    const uint32_t target_delta = s_stream_phase_reverse ?
        (uint32_t)(previous_phase - target_phase) :
        (uint32_t)(target_phase - previous_phase);

    if ((phase_span == 0U) || (phase_span > 0xF0000000UL) ||
        (target_delta > phase_span)) {
        return false;
    }
    if (phase_span_out != NULL) *phase_span_out = phase_span;
    if (target_delta_out != NULL) *target_delta_out = target_delta;
    return true;
}

static uint32_t capture_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void capture_unlock(uint32_t primask)
{
    __DMB();
    __set_PRIMASK(primask);
}

/* Read the three TRUE PWM duty fractions (TIM1 CCR1/CCR2/CCR3 -> U/V/W) and
   the carrier period into a compact 5-byte record. This is pure register
   sampling/transport; no waveform processing is done on the MCU. */
static void read_pwm_sample(WaveCapturePwmRecord_t *sample)
{
    uint16_t arr = (uint16_t)TIM1->ARR;
    uint16_t psc = (uint16_t)TIM1->PSC;
    uint16_t ccr_u = (uint16_t)TIM1->CCR1;
    uint16_t ccr_v = (uint16_t)TIM1->CCR2;
    uint16_t ccr_w = (uint16_t)TIM1->CCR3;
    uint64_t timer_counts;
    uint64_t period_us;
    uint8_t du = 0U;
    uint8_t dv = 0U;
    uint8_t dw = 0U;

    if (arr != 0U) {
        if (ccr_u >= arr) du = 255U;
        else du = (uint8_t)(((uint32_t)ccr_u * 255U + (arr / 2U)) / arr);
        if (ccr_v >= arr) dv = 255U;
        else dv = (uint8_t)(((uint32_t)ccr_v * 255U + (arr / 2U)) / arr);
        if (ccr_w >= arr) dw = 255U;
        else dw = (uint8_t)(((uint32_t)ccr_w * 255U + (arr / 2U)) / arr);
    }
    timer_counts = 2ULL * (uint64_t)(arr == 0U ? 1U : arr) * ((uint64_t)psc + 1ULL);
    if (s_pwm_us_per_count_q24 == 0U) period_us = 1ULL;
    else period_us = (timer_counts * (uint64_t)s_pwm_us_per_count_q24 + (1ULL << 23U)) >> 24U;
    if (period_us == 0ULL) period_us = 1ULL;
    if (period_us > 65535ULL) period_us = 65535ULL;

    sample->duty_u_x255 = du;
    sample->duty_v_x255 = dv;
    sample->duty_w_x255 = dw;
    sample->period_us = (uint16_t)period_us;
}

static bool stream_push_event_word(uint16_t delta_ticks, uint8_t state_mask,
                                   bool marker, bool critical)
{
    uint16_t head = s_stream_head;
    uint16_t tail = s_stream_tail;
    uint16_t used = (uint16_t)(head - tail);
    uint16_t word;
    if (used >= STREAM_EVENT_CAPACITY) {
        /* A real gate edge (critical) must never be lost to ring pressure:
           dropping it makes the host hold one level through a whole missing
           pulse. A phase marker or same-state filler (non-critical) is only a
           display anchor, so discarding it does NOT break waveform integrity
           and must not bump s_stream_dropped (which the host reads as an
           acquisition gap). This keeps the dropped counter meaningful - it
           only climbs when a REAL edge is genuinely lost. */
        if (!critical) return false;
        if (s_stream_dropped != UINT16_MAX) s_stream_dropped++;
        return false;
    }
    if (delta_ticks > EVENT_MAX_DELTA_TICKS) delta_ticks = EVENT_MAX_DELTA_TICKS;
    word = (uint16_t)(((delta_ticks & 0x7FFU) << 5U) | (marker ? 0x0010U : 0U) |
                      (state_mask & 0x07U));
    s_events[(uint16_t)((head & STREAM_EVENT_MASK) * 2U)] = (uint8_t)(word & 0xFFU);
    s_events[(uint16_t)((head & STREAM_EVENT_MASK) * 2U + 1U)] = (uint8_t)(word >> 8U);
    __DMB();
    s_stream_head = (uint16_t)(head + 1U);
    return true;
}

static bool stream_event_at(uint32_t cycles_now, uint8_t state_mask, bool marker)
{
    const uint32_t cycles_per_tick = TimingClock_CoreCyclesPerUs();
    uint32_t delta_cycles;
    uint32_t delta_ticks;
    if (cycles_per_tick == 0U) return false;
    /* Timeline monotonicity guard (data-integrity, NOT a retry/timeout heal).
       The interpolated U-V zero marker is deliberately timestamped slightly in
       the past. If an ISR edge is serviced out of order and carries an even
       older timestamp, subtracting it would wrap to ~2^32 us and the splitting
       loop below would try to emit tens of thousands of filler words, filling
       the ring and losing real edges. Re-anchor on that real sample instead. */
    if ((int32_t)(cycles_now - s_stream_last_event_cycles) < 0) {
        s_stream_last_event_cycles = cycles_now;
    }
    delta_cycles = (uint32_t)(cycles_now - s_stream_last_event_cycles);
    delta_ticks = (delta_cycles + cycles_per_tick / 2U) / cycles_per_tick;
    while (delta_ticks > EVENT_MAX_DELTA_TICKS) {
        if (!stream_push_event_word(EVENT_MAX_DELTA_TICKS, s_stream_last_state,
                                    false, false)) {
            /* Filler is non-critical; if the ring is full we simply re-anchor
               the time base and carry on. No data-integrity loss. */
            s_stream_last_event_cycles = cycles_now;
            return false;
        }
        s_stream_last_event_cycles += EVENT_MAX_DELTA_TICKS * cycles_per_tick;
        delta_cycles = (uint32_t)(cycles_now - s_stream_last_event_cycles);
        delta_ticks = (delta_cycles + cycles_per_tick / 2U) / cycles_per_tick;
    }
    if (!stream_push_event_word((uint16_t)delta_ticks, state_mask, marker,
                                !marker)) {
        /* A real edge (marker == false) is critical and its loss must bump
           s_stream_dropped so the host marks an acquisition gap. We re-anchor the
           time base AND latch the new state: at high carrier rates (SQUARE samples
           at 60x fundamental) a full ring would otherwise re-detect the same
           transition on every following carrier tick and retry the push thousands
           of times per second, saturating s_stream_dropped to 65535 and hiding the
           genuine edge count. Latching acknowledges the swallowed edge once and
           lets the host draw the level change from the dropped flag instead. */
        s_stream_last_event_cycles = cycles_now;
        s_stream_last_state = (uint8_t)(state_mask & 0x07U);
        return false;
    }
    s_stream_last_event_cycles = cycles_now;
    s_stream_last_state = (uint8_t)(state_mask & 0x07U);
    return true;
}

bool WaveCapture_StreamStart(WaveCaptureMode_t mode, uint32_t phase_q32,
                             uint8_t state_mask, bool align_to_uv_duty_zero)
{
    uint32_t primask = capture_lock();
    if (s_stream_active) {
        capture_unlock(primask);
        return false;
    }
    s_stream_head = 0U;
    s_stream_tail = 0U;
    s_stream_dropped = 0U;
    s_current_head = 0U;
    s_current_tail = 0U;
    s_current_dropped = 0U;
    s_stream_mode = mode;
    s_stream_reset_mode = mode;
    s_stream_reset_pending = true;
    /* The legacy flag is retained in the API, but phase-domain triggering is
       now used for every PWM strategy so low-amplitude CCR quantization cannot
       suppress the U-V zero-cross marker. */
    (void)align_to_uv_duty_zero;
    s_stream_prev_pwm_valid = false;
    s_stream_prev_phase = phase_q32;
    s_stream_prev_phase_cycles = DWT->CYCCNT;
    s_stream_last_event_cycles = DWT->CYCCNT;
    s_stream_last_state = (uint8_t)(state_mask & 0x07U);
    s_stream_active = true;
    s_stream_marker_enabled = (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE);
    if (mode == WAVE_CAPTURE_PWM) {
        uint32_t timer_hz = TimingClock_TIM1Hz();
        s_pwm_us_per_count_q24 = (timer_hz != 0U) ?
            (uint32_t)(((1000000ULL << 24U) + (timer_hz / 2U)) / timer_hz) : 0U;
        s_stream_prev_pwm_valid = true;
    } else if (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
        (void)stream_push_event_word(0U, state_mask, false, true);
    }
    __DMB();
    capture_unlock(primask);
    return true;
}

void WaveCapture_StreamSetPhaseReverse(bool reverse)
{
    uint32_t primask = capture_lock();
    if (s_stream_phase_reverse != reverse) {
        s_stream_phase_reverse = reverse;
        /* Direction is changed only at zero frequency. Discard the old phase
           baseline so the first sample after restart cannot be mistaken for a
           wrap across the previous direction's U-V reference. The stream buffer
           is intentionally retained; this is a timing re-arm, not a trace clear. */
        s_stream_prev_phase = 0U;
        s_stream_prev_phase_cycles = DWT->CYCCNT;
        s_stream_prev_pwm_valid = false;
        s_stream_last_event_cycles = DWT->CYCCNT;
        s_stream_last_state = 0U;
    }
    capture_unlock(primask);
}

void WaveCapture_StreamStop(void)
{
    uint32_t primask = capture_lock();
    s_stream_active = false;
    s_stream_mode = WAVE_CAPTURE_NONE;
    s_stream_head = 0U;
    s_stream_tail = 0U;
    s_current_head = 0U;
    s_current_tail = 0U;
    s_stream_reset_pending = false;
    s_stream_prev_pwm_valid = false;
    capture_unlock(primask);
}

bool WaveCapture_StreamActive(void) { return s_stream_active; }
WaveCaptureMode_t WaveCapture_StreamMode(void) { return s_stream_mode; }

void WaveCapture_SetMarkerEnabled(bool enabled)
{
    s_stream_marker_enabled = enabled;
}

void WaveCapture_StreamSetMode(WaveCaptureMode_t mode, uint32_t phase_q32,
                               uint8_t state_mask, bool align_to_uv_duty_zero,
                               uint32_t cycles_now)
{
    uint32_t primask;
    if (!s_stream_active || mode == s_stream_mode) return;
    primask = capture_lock();
    if (s_stream_active && mode != s_stream_mode) {
        s_stream_head = 0U;
        s_stream_tail = 0U;
        s_current_head = 0U;
        s_current_tail = 0U;
        s_stream_mode = mode;
        s_stream_reset_mode = mode;
        s_stream_reset_pending = true;
        s_stream_marker_enabled = (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE);
        (void)align_to_uv_duty_zero;
        s_stream_prev_pwm_valid = false;
        s_stream_prev_phase = phase_q32;
        s_stream_prev_phase_cycles = cycles_now;
        s_stream_last_event_cycles = cycles_now;
        s_stream_last_state = (uint8_t)(state_mask & 0x07U);
        if (mode == WAVE_CAPTURE_PWM) {
            uint32_t timer_hz = TimingClock_TIM1Hz();
            s_pwm_us_per_count_q24 = (timer_hz != 0U) ?
                (uint32_t)(((1000000ULL << 24U) + (timer_hz / 2U)) / timer_hz) : 0U;
            s_stream_prev_pwm_valid = true;
        } else if (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
            (void)stream_push_event_word(0U, state_mask, false, true);
        }
    }
    capture_unlock(primask);
}

bool WaveCapture_StreamConsumeReset(WaveCaptureMode_t *mode)
{
    uint32_t primask = capture_lock();
    bool pending = s_stream_active && s_stream_reset_pending;
    if (pending) {
        if (mode != NULL) *mode = s_stream_reset_mode;
        s_stream_reset_pending = false;
    }
    capture_unlock(primask);
    return pending;
}

uint16_t WaveCapture_StreamAvailable(void)
{
    uint16_t available = (uint16_t)(s_stream_head - s_stream_tail);
    WaveCaptureMode_t mode = s_stream_mode;
    uint16_t capacity;
    if (mode == WAVE_CAPTURE_CURRENT) {
        return WaveCapture_CurrentAvailable();
    }
    capacity = (mode == WAVE_CAPTURE_PWM) ? WAVE_CAPTURE_PWM_CAPACITY :
                                                       STREAM_EVENT_CAPACITY;
    return available > capacity ? capacity : available;
}

uint16_t WaveCapture_StreamDropped(void) { return s_stream_dropped; }

/* ---- High-rate current ring -------------------------------------------- */

bool WaveCapture_StreamPushCurrent(int16_t iu_ma, int16_t iv_ma,
                                   int16_t iw_ma, uint16_t vbus_dv)
{
    uint16_t head;
    uint16_t tail;
    uint32_t primask;

    if (!s_stream_active || s_stream_mode != WAVE_CAPTURE_CURRENT) return false;
    primask = capture_lock();
    head = s_current_head;
    tail = s_current_tail;
    if ((uint16_t)(head - tail) < STREAM_CURRENT_CAPACITY) {
        WaveCaptureCurrentRecord_t *slot =
            (WaveCaptureCurrentRecord_t *)&s_current_samples[(uint16_t)(head & STREAM_CURRENT_MASK)];
        slot->iu_ma = iu_ma;
        slot->iv_ma = iv_ma;
        slot->iw_ma = iw_ma;
        slot->vbus_dv = vbus_dv;
        __DMB();
        s_current_head = (uint16_t)(head + 1U);
        capture_unlock(primask);
        return true;
    }
    if (s_current_dropped != UINT16_MAX) s_current_dropped++;
    capture_unlock(primask);
    return false;
}

bool WaveCapture_StreamPopCurrentRecord(WaveCaptureCurrentRecord_t *record)
{
    uint16_t tail;
    uint16_t head;
    if (record == NULL || !s_stream_active ||
        s_stream_mode != WAVE_CAPTURE_CURRENT) return false;
    tail = s_current_tail;
    head = s_current_head;
    if (tail == head) return false;
    __DMB();
    record->iu_ma = s_current_samples[(uint16_t)(tail & STREAM_CURRENT_MASK)].iu_ma;
    record->iv_ma = s_current_samples[(uint16_t)(tail & STREAM_CURRENT_MASK)].iv_ma;
    record->iw_ma = s_current_samples[(uint16_t)(tail & STREAM_CURRENT_MASK)].iw_ma;
    record->vbus_dv = s_current_samples[(uint16_t)(tail & STREAM_CURRENT_MASK)].vbus_dv;
    s_current_tail = (uint16_t)(tail + 1U);
    return true;
}

uint16_t WaveCapture_CurrentAvailable(void)
{
    uint16_t available = (uint16_t)(s_current_head - s_current_tail);
    return available > STREAM_CURRENT_CAPACITY ? STREAM_CURRENT_CAPACITY : available;
}

uint16_t WaveCapture_CurrentDropped(void) { return s_current_dropped; }

bool WaveCapture_StreamPopPwmRecord(WaveCapturePwmRecord_t *record)
{
    uint16_t tail;
    uint16_t head;
    if (record == NULL || !s_stream_active || s_stream_mode != WAVE_CAPTURE_PWM) return false;
    tail = s_stream_tail;
    head = s_stream_head;
    if (tail == head) return false;
    __DMB();
    record->duty_u_x255 = s_pwm_samples[(uint16_t)(tail & STREAM_PWM_MASK)].duty_u_x255;
    record->duty_v_x255 = s_pwm_samples[(uint16_t)(tail & STREAM_PWM_MASK)].duty_v_x255;
    record->duty_w_x255 = s_pwm_samples[(uint16_t)(tail & STREAM_PWM_MASK)].duty_w_x255;
    record->period_us = s_pwm_samples[(uint16_t)(tail & STREAM_PWM_MASK)].period_us;
    s_stream_tail = (uint16_t)(tail + 1U);
    return true;
}

bool WaveCapture_StreamPopEventWord(uint16_t *word)
{
    uint16_t tail;
    uint16_t head;
    uint16_t index;
    if (word == NULL || !s_stream_active || s_stream_mode != WAVE_CAPTURE_SWITCHANGLE_PHASE) return false;
    tail = s_stream_tail;
    head = s_stream_head;
    if (tail == head) return false;
    index = (uint16_t)((tail & STREAM_EVENT_MASK) * 2U);
    __DMB();
    *word = (uint16_t)((uint16_t)s_events[index] | ((uint16_t)s_events[index + 1U] << 8U));
    s_stream_tail = (uint16_t)(tail + 1U);
    return true;
}

/* PWM records correspond to duties active for each complete carrier interval.
   Anchor every strategy at the same electrical U-V rising-zero phase. The old
   CCR1-CCR2 sign test failed at low modulation depths because timer quantization
   can hold both compares equal across the crossing; phase advances independently
   of the voltage magnitude and therefore remains a reliable trigger. The marked
   record is still the actual U/V/W duty triple active at this carrier boundary. */
void WaveCapture_PwmService(uint32_t phase_q32, uint32_t cycles_now)
{
    WaveCapturePwmRecord_t current_sample;
    bool marker = false;
    uint16_t head;
    uint16_t tail;

    if (!s_stream_active || s_stream_mode != WAVE_CAPTURE_PWM) return;
    read_pwm_sample(&current_sample);
    if (s_stream_prev_pwm_valid) {
        marker = phase_crossed_target(s_stream_prev_phase, phase_q32,
            stream_uv_rising_zero_phase(), NULL, NULL);
    }
    current_sample.period_us &= 0x7FFFU;
    if (current_sample.period_us == 0U) current_sample.period_us = 1U;
    if (marker) current_sample.period_us |= 0x8000U;
    head = s_stream_head;
    tail = s_stream_tail;
    if ((uint16_t)(head - tail) < WAVE_CAPTURE_PWM_CAPACITY) {
        s_pwm_samples[(uint16_t)(head & STREAM_PWM_MASK)].duty_u_x255 = current_sample.duty_u_x255;
        s_pwm_samples[(uint16_t)(head & STREAM_PWM_MASK)].duty_v_x255 = current_sample.duty_v_x255;
        s_pwm_samples[(uint16_t)(head & STREAM_PWM_MASK)].duty_w_x255 = current_sample.duty_w_x255;
        s_pwm_samples[(uint16_t)(head & STREAM_PWM_MASK)].period_us = current_sample.period_us;
        __DMB();
        s_stream_head = (uint16_t)(head + 1U);
    } else if (s_stream_dropped != UINT16_MAX) {
        s_stream_dropped++;
    }
    s_stream_prev_phase = phase_q32;
    s_stream_prev_phase_cycles = cycles_now;
    s_stream_prev_pwm_valid = true;
}

/* Interval beyond which the phase-service baseline is considered unusable.
   EVENT phase service is called at the DTC 20-kHz control tick (and by the
   switching-angle edge/foreground watchers). A longer gap means the source was
   stopped or paused, so re-arm rather than interpolate across an unknown span. */
static uint32_t stream_phase_rearm_cycles(void)
{
    uint32_t core_hz = TimingClock_CoreHz();
    return (core_hz != 0U) ? (core_hz / 2U) : 0xFFFFFFFFU;
}

static void stream_phase_service_locked(uint32_t phase_q32, uint8_t state_mask,
                                        uint32_t cycles_now)
{
    uint32_t previous_phase;
    uint32_t previous_cycles;
    uint32_t elapsed_cycles;
    uint8_t state_uv = (uint8_t)(state_mask & 0x07U);

    if (!s_stream_active || s_stream_mode != WAVE_CAPTURE_SWITCHANGLE_PHASE) return;
    previous_phase = s_stream_prev_phase;
    previous_cycles = s_stream_prev_phase_cycles;
    elapsed_cycles = (uint32_t)(cycles_now - previous_cycles);
    /* A stale foreground sample must not move the ISR-owned phase baseline
       backward - but this service must never latch itself off either. Bailing out
       while keeping the old baseline meant that once the interval grew past the
       signed range (an output held at a zero modulation ratio produces no edges
       at all) every later call returned as well, so the switching-angle event
       stream stayed dead until a capture-mode change re-armed the baseline, which
       is why only switching to a carrier strategy brought the trace back.
       Re-arm from the current sample instead and carry on. The event time base is
       re-armed with it: the level did not change during the plateau, so replaying
       it would only flood the link with filler events and push the host timeline
       forward by seconds. */
    if ((int32_t)elapsed_cycles < 0 || elapsed_cycles > stream_phase_rearm_cycles()) {
        s_stream_prev_phase = phase_q32;
        s_stream_prev_phase_cycles = cycles_now;
        s_stream_last_event_cycles = cycles_now;
        /* The gate state did not change during a stale sampling gap; simply
           re-arm time/phase baselines without inventing a transition. */
        return;
    }

    /* Emit the real gate edge BEFORE the interpolated U-V marker. A ring that is
       about to fill must never lose the real transition to a display-only anchor
       word; the marker is best-effort and can be skipped under pressure. */
    if (state_uv != s_stream_last_state) {
        (void)stream_event_at(cycles_now, state_uv, false);
    }

    if (s_stream_marker_enabled) {
        uint32_t phase_span;
        uint32_t target_delta;
        if (phase_crossed_target(previous_phase, phase_q32,
                                 stream_uv_rising_zero_phase(),
                                 &phase_span, &target_delta) && phase_span != 0U) {
        uint64_t offset = ((uint64_t)elapsed_cycles * target_delta) / phase_span;
        /* Only a zero crossing that really falls inside this interval may be
           timestamped. Interpolating across a phase wrap yields an instant far
           ahead of the current one, which would push the event time base into the
           future and make every following edge look like a huge backward delta. */
        if (offset <= elapsed_cycles) {
            (void)stream_event_at(previous_cycles + (uint32_t)offset,
                                  s_stream_last_state, true);
        }
        }
    }
    s_stream_prev_phase = phase_q32;
    s_stream_prev_phase_cycles = cycles_now;
}

/* Called by the DTC control-tick ISR, CHM edge ISR, and foreground watcher. */
void WaveCapture_PhaseService(uint32_t phase_q32, uint8_t state_mask,
                              uint32_t cycles_now)
{
    uint32_t primask = capture_lock();
    stream_phase_service_locked(phase_q32, state_mask, cycles_now);
    capture_unlock(primask);
}

uint32_t WaveCapture_TickCycles(void)
{
    return TimingClock_CoreCyclesPerUs();
}

uint8_t WaveCapture_TimerGateState(void)
{
    /* The true gate level is "counter still below the compare value", NOT
       "compare value above midpoint". For centre-aligned PWM the output pin is
       high while CNT < CCR and low while CNT >= CCR; comparing CCR to ARR/2
       only reflects which HALF of the electrical cycle the compare sits in, and
       at the square-wave transition the preloaded next-CCR lags the actual pin
       by one carrier, inventing a bogus edge every switch. Reading CNT<CCR
       yields the real instantaneous level and eliminates the fake-edge flood
       that saturated the EVENT ring at high fundamental frequencies. */
    const uint16_t cnt = (uint16_t)TIM1->CNT;
    return (uint8_t)(((cnt < (uint16_t)TIM1->CCR1) ? 1U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR2) ? 2U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR3) ? 4U : 0U));
}
