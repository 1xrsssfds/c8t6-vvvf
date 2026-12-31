#include "wave_capture.h"

/* 波形显示参考相位取 U-V 线电压上升过零点（显示 0 度）。
   在 U 相 Q32 坐标中对应正向 330 度或反向 30 度，U-V = sqrt(3)*sin(theta+30 度)。
   该电角度基线固定，与调制方式无关。 */
#define WAVE_CAPTURE_UV_RISING_ZERO_FORWARD_Q32  (0xEAAAAAABUL) /* U 相 330 度对应 U-V 的 0 度 */
#define WAVE_CAPTURE_UV_RISING_ZERO_REVERSE_Q32  (0x15555555UL) /* U 相 30 度对应 U-V 的 0 度 */
#include "stm32f1xx_hal.h"
#include "timing_clock.h"

/* EVENT 记录为 16 位字：1 us 增量、周期相位标记位与 U/V/W 桥臂状态。
   长间隔以同状态心跳字切分，保证 11 位增量不丢失时间。 */
/* 事件字携带 4 位状态（bits0..3），供上位机重建任意调制下的磁链。
   16 位布局：delta(11) | marker(1) | state(4)。
   bits0..2 为 U/V/W 上管电平；bit3 置位表示方波 120° 浮空拓扑的扇区编码。 */
#define EVENT_STATE_MASK       0x0FU
#define EVENT_MAX_DELTA_TICKS  2047U

/* EVENT 与 PWM 采集互斥，共用一块 SRAM：事件字或 256 组三相 PWM 采样。 */
typedef union {
    volatile uint8_t events[WAVE_CAPTURE_STORAGE_BYTES];
    volatile WaveCapturePwmRecord_t pwm_samples[WAVE_CAPTURE_PWM_CAPACITY];
    volatile WaveCaptureCurrentRecord_t current_samples[WAVE_CAPTURE_CURRENT_CAPACITY];
    WaveCaptureScratch_t provision;
} WaveCaptureStorage_t;

_Static_assert(sizeof(WaveCapturePwmRecord_t) == 5U,
               "PWM record must be exactly 5 bytes (U/V/W duty + period word)");
_Static_assert(sizeof(WaveCapturePwmRecord_t) * WAVE_CAPTURE_PWM_CAPACITY <=
               WAVE_CAPTURE_STORAGE_BYTES,
               "PWM capture storage must fit inside the shared SRAM buffer");
_Static_assert(sizeof(WaveCaptureScratch_t) <= WAVE_CAPTURE_STORAGE_BYTES,
               "provision scratch must fit inside the shared SRAM buffer");

static WaveCaptureStorage_t s_capture_storage;

/* 供给阶段独占捕获存储区；调用时捕获流必须尚未启动。 */
WaveCaptureScratch_t *WaveCapture_ProvisionScratch(void)
{
    return &s_capture_storage.provision;
}
#define s_events       (s_capture_storage.events)
#define s_pwm_samples  (s_capture_storage.pwm_samples)
#define s_current_samples (s_capture_storage.current_samples)
_Static_assert(sizeof(WaveCaptureCurrentRecord_t) * WAVE_CAPTURE_CURRENT_CAPACITY <=
               WAVE_CAPTURE_STORAGE_BYTES,
               "current stream must fit inside the shared SRAM union");
/* 电流流复用同一联合存储，由 ADC JEOC 中断生产，头尾指针为额外状态。 */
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
/* PWM 与 DTC/SWAngle 相位服务为中断生产者，前台 UART 泵为消费者。 */
#define STREAM_PWM_MASK   (WAVE_CAPTURE_PWM_CAPACITY - 1U)
/* 512 个事件字占 1024 B，是中断边沿生产者与 UART 泵之间的唯一缓冲；
   深度取 2 的幂并落在 WAVE_CAPTURE_STORAGE_BYTES(1536) 内。 */
#define STREAM_EVENT_CAPACITY 512U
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
/* 启用后将 MCU 电角度过零插值到事件时间轴，DTC、开关角与方波共用该标记。 */
static volatile bool s_stream_marker_enabled = true;

static uint32_t stream_uv_rising_zero_phase(void)
{
    return s_stream_phase_reverse ? WAVE_CAPTURE_UV_RISING_ZERO_REVERSE_Q32 :
                                    WAVE_CAPTURE_UV_RISING_ZERO_FORWARD_Q32;
}

/* 相位为 Q32 模一个电周期；正反向均按方向感知的模距判定过零标记。 */
static bool phase_crossed_target(uint32_t previous_phase, uint32_t current_phase,
                                 uint32_t target_phase, uint32_t *phase_span_out,
                                 uint32_t *target_delta_out)
{
/* 正向 Q32 相位递增，反向递减；按当前方向计算跨度与目标距离，
   直接相减会在反向时得到约 2^32 并使标记失效。 */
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

/* 读取 TIM1 CCR1/CCR2/CCR3 与载波周期，打包为 5 字节记录，MCU 不做波形处理。 */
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
/* 真实桥臂边沿（关键）不得因环形缓冲满而丢弃；相位标记与同状态填充
   仅用于显示，丢弃时不影响波形完整性，也不计入 s_stream_dropped。 */
        if (!critical) return false;
        if (s_stream_dropped != UINT16_MAX) s_stream_dropped++;
        return false;
    }
    if (delta_ticks > EVENT_MAX_DELTA_TICKS) delta_ticks = EVENT_MAX_DELTA_TICKS;
    word = (uint16_t)(((delta_ticks & 0x7FFU) << 5U) | (marker ? 0x0010U : 0U) |
                      (state_mask & EVENT_STATE_MASK));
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
/* 时间轴单调性保护：插值得到的 U-V 过零标记略早于当前时刻，
   若乱序中断携带更早时间戳，相减会回绕到约 2^32 us 并产生大量填充字。 */
    if ((int32_t)(cycles_now - s_stream_last_event_cycles) < 0) {
        s_stream_last_event_cycles = cycles_now;
    }
    delta_cycles = (uint32_t)(cycles_now - s_stream_last_event_cycles);
    delta_ticks = (delta_cycles + cycles_per_tick / 2U) / cycles_per_tick;
    while (delta_ticks > EVENT_MAX_DELTA_TICKS) {
        if (!stream_push_event_word(EVENT_MAX_DELTA_TICKS, s_stream_last_state,
                                    false, false)) {
/* 填充字可丢弃，缓冲满时重锚时基即可。 */
            s_stream_last_event_cycles = cycles_now;
            return false;
        }
        s_stream_last_event_cycles += EVENT_MAX_DELTA_TICKS * cycles_per_tick;
        delta_cycles = (uint32_t)(cycles_now - s_stream_last_event_cycles);
        delta_ticks = (delta_cycles + cycles_per_tick / 2U) / cycles_per_tick;
    }
    if (!stream_push_event_word((uint16_t)delta_ticks, state_mask, marker,
                                !marker)) {
/* 真实边沿丢弃须计入 s_stream_dropped 供上位机标记采集缺口；
   重锚时基同时锁存新状态，避免高载波率下反复重试同一跳变。 */
        s_stream_last_event_cycles = cycles_now;
        s_stream_last_state = (uint8_t)(state_mask & EVENT_STATE_MASK);
        return false;
    }
    s_stream_last_event_cycles = cycles_now;
    s_stream_last_state = (uint8_t)(state_mask & EVENT_STATE_MASK);
    return true;
}

bool WaveCapture_StreamStart(WaveCaptureMode_t mode, uint32_t phase_q32,
                             uint8_t state_mask)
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
    s_stream_prev_pwm_valid = false;
    s_stream_prev_phase = phase_q32;
    s_stream_prev_phase_cycles = DWT->CYCCNT;
    s_stream_last_event_cycles = DWT->CYCCNT;
    s_stream_last_state = (uint8_t)(state_mask & EVENT_STATE_MASK);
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
/* 仅在零频时换向；丢弃旧相位基线，保留流缓冲，仅重新武装时序。 */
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
        s_stream_last_state = (uint8_t)(state_mask & EVENT_STATE_MASK);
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

/* 高速电流环形缓冲 */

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

/* PWM 记录对应每个完整载波区间的占空比，按 U-V 上升过零相位对齐。
   以相位作为触发，低调制深度下仍稳定。 */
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

/* 相位服务基线失效阈值：44.1 kHz DTC 控制拍（以及开关角边沿/前台监视）
 * 调用 EVENT 相位服务。间隔超过半个内核时钟周期说明源已停止或暂停，
 * 此时直接重新锚定。 */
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
    uint8_t state_uv = (uint8_t)(state_mask & EVENT_STATE_MASK);

    if (!s_stream_active || s_stream_mode != WAVE_CAPTURE_SWITCHANGLE_PHASE) return;
    previous_phase = s_stream_prev_phase;
    previous_cycles = s_stream_prev_phase_cycles;
    elapsed_cycles = (uint32_t)(cycles_now - previous_cycles);
/* 前台陈旧样本不得使中断维护的相位基线倒退，也不得使服务自锁。
   调制比为零时无边沿，若间隔超过有符号范围而直接退出，后续所有调用都会失效。 */
    if ((int32_t)elapsed_cycles < 0 || elapsed_cycles > stream_phase_rearm_cycles()) {
        s_stream_prev_phase = phase_q32;
        s_stream_prev_phase_cycles = cycles_now;
        s_stream_last_event_cycles = cycles_now;
/* 陈旧采样间隙内桥臂状态未变，仅重锚时基与相位基线。 */
        return;
    }

/* 插值标记带边沿前状态且时间戳早于本次边沿，须先入队以保持事件时间轴单调。
   缓冲将满时非关键标记可丢弃，真实边沿始终优先保留。 */
    if (s_stream_marker_enabled) {
        uint32_t phase_span;
        uint32_t target_delta;
        if (phase_crossed_target(previous_phase, phase_q32,
                                 stream_uv_rising_zero_phase(),
                                 &phase_span, &target_delta) && phase_span != 0U) {
            uint64_t offset = ((uint64_t)elapsed_cycles * target_delta) / phase_span;
            /* 仅落在本区间内的过零可打时间戳，跨回绕插值会产生未来时刻。 */
            if (offset <= elapsed_cycles) {
                (void)stream_event_at(previous_cycles + (uint32_t)offset,
                                      s_stream_last_state, true);
            }
        }
    }
    if (state_uv != s_stream_last_state) {
        (void)stream_event_at(cycles_now, state_uv, false);
    }
    s_stream_prev_phase = phase_q32;
    s_stream_prev_phase_cycles = cycles_now;
}

/* 由 DTC 控制拍 ISR、SWAngle 边沿 ISR 与前台监视调用。 */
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
/* 真实门极电平由 CNT < CCR 决定；
   中心对齐 PWM 在 CNT < CCR 时输出高，CNT >= CCR 时输出低。 */
    const uint16_t cnt = (uint16_t)TIM1->CNT;
    return (uint8_t)(((cnt < (uint16_t)TIM1->CCR1) ? 1U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR2) ? 2U : 0U) |
                     ((cnt < (uint16_t)TIM1->CCR3) ? 4U : 0U));
}
