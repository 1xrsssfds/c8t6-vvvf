#include "uart_wave_stream.h"
#include "main.h"
#include "spwm.h"
#include "app_switchangle.h"
#include "dtc.h"
#include "modifiy.h"
#include "usart2_io.h"
#include "wave_capture.h"

/* Binary waveform transport v2. Frame layout (little endian where numeric):
 * A5 5A | type | seq16 | count | dropped16 | payload | CRC16-CCITT.
 * Type 1: PWM samples (5 bytes each: U/V/W duty + period word, all three
 * duties read straight from TIM1 CCR1/CCR2/CCR3 - nothing inferred on host);
 * type 2: original 16-bit EVENT words (delta-us, MCU phase marker, U/V/W state);
 * type 0x7F: reset marker. DTC uses type 2 as well, including one MCU marker
 * per electrical cycle, so all event-driven scopes share the same phase-locked path.
 * Each packet is queued atomically. */

/* TX headroom kept free for one numeric VOFA row (<= 72 bytes, see
   UART_TELEMETRY_FRAME_MAX) plus command ACKs. The pump sizes EVERY frame to
   "free - reserve" instead of demanding a fixed-size frame plus a fixed reserve:
   with a 256-byte TX ring, the old scheme needed >= 208 free bytes for a full
   EVENT frame, so a single queued VOFA row (about 55 bytes) stranded the pump
   completely - the waveform froze while the numeric panels kept updating. */
/* Reserve raised from 80 to 128 bytes. The reserve is what a control reply
   finds free when it is queued behind a waveform burst: with 80 bytes a reply
   longer than a short ACK (OK,FREQ,SET,....) still had to wait for the ring to
   drain, and the wait was proportional to the ring content rather than to the
   reply. 128 bytes covers every runtime control acknowledgement with room to
   spare while still leaving 384 bytes for a full waveform frame. */
#define WAVESTREAM_TX_RESERVE_BYTES 128U
#define WAVESTREAM_FRAME_OVERHEAD   10U  /* 8-byte header + CRC16 */
#define WAVESTREAM_TYPE_CURRENT     4U
#define WAVESTREAM_CURRENT_REC_SIZE 8U
/* Fixed EVENT batch. A frame carries 10 bytes of header/CRC plus 2 bytes per
   event word, so 32 words cost 74 bytes on the wire (2.31 B/event). At
   3657 edge/s that is ~8.5 kB/s,
   leaving headroom at 115200 8-N-1 while remaining equally valid at any
   higher baud rate. No timer, no baud-dependent timing: the batch is the only
   flow-control knob. */
#define WAVESTREAM_EVENT_BATCH      32U

static uint16_t UART_WaveStreamCRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) :
                                     (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

void UART_WaveStream_Pump(bool parameter_transaction_active)
{
    static uint16_t sequence = 0U;
    /* Largest frame: 8-byte header + 32*8 current bytes + CRC16 = 170. */
    uint8_t frame[170];
    uint8_t type;
    uint8_t count = 0U;
    size_t payload_length = 0U;
    WaveCaptureMode_t mode;
    uint16_t dropped;
    uint16_t available;
    uint16_t free_bytes;
    size_t budget;      /* bytes this frame may occupy, after the VOFA/ACK reserve */
    size_t max_count;

    if (!WaveCapture_StreamActive()) return;
    /* Hard control-command priority: while ANY command reply is still waiting
       in the deferred FIFO the waveform emits nothing at all. The reserve below
       already keeps room for a reply, but a reply is only guaranteed to be
       prompt if the pump stops competing for the ring while it drains - that
       is what turns "the ACK was eventually sent" into "the ACK is sent now".
       The pump resumes on the first pass after the FIFO empties, so the scope
       loses at most a few milliseconds of frames and never a whole batch: the
       capture ring keeps buffering and backpressure (not drop) is retained. */
    if (UART_ControlReplyPending()) return;
    if (parameter_transaction_active) return;

    /* Adaptive frame sizing (root fix for a frozen waveform on a busy link):
       determine how many WHOLE records fit the space that is actually free,
       instead of always attempting a full-size frame and abandoning the whole
       batch when a VOFA row or command ACK has consumed part of the 256-byte
       TX ring. A small frame still drains the capture ring, so the ring can
       never back up into s_stream_dropped and the host never sees a
       discontinuity. Every record stays in the ring until its frame is known
       to fit - this is backpressure, not data loss. */
    free_bytes = USART2_GetTxFreeBytes();
    if (free_bytes <= (uint16_t)(WAVESTREAM_TX_RESERVE_BYTES +
                                WAVESTREAM_FRAME_OVERHEAD + 1U)) return;
    /* Keep the reserve free for command replies. The earlier version computed
       budget = free - overhead and therefore consumed the reserve as well,
       leaving free_bytes at ~0 after every frame: a control reply then had to
       wait for the whole ring to drain instead of finding room immediately.
       The early return above guarantees free_bytes > reserve + overhead, so the
       subtraction cannot wrap. */
    budget = (size_t)(free_bytes - WAVESTREAM_FRAME_OVERHEAD -
                      WAVESTREAM_TX_RESERVE_BYTES);

    if (WaveCapture_StreamConsumeReset(&mode)) {
        /* Reset marker: 8-byte header + 1 payload + 2 CRC. The budget check
           above already guarantees at least one payload byte is available. */
        type = 0x7FU;
        count = 1U;
        payload_length = 1U;
        frame[8] = (uint8_t)mode;
    } else {
        mode = WaveCapture_StreamMode();
        if (mode == WAVE_CAPTURE_PWM) {
            available = WaveCapture_StreamAvailable();
            /* Amortise the 10-byte frame header over a few records. With the
               redundant EVENT filler flood removed, a short wait of a few ms is
               harmless, and the adaptive count below still lets a small frame
               through when the TX ring is busy instead of dropping the batch. */
            if (available < 4U) return;
            type = 1U;
            max_count = budget / 5U;                 /* 5 bytes per PWM record */
            if (max_count > 32U) max_count = 32U;
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            if (count == 0U) return;
            for (uint8_t i = 0U; i < count; ++i) {
                WaveCapturePwmRecord_t record;
                if (!WaveCapture_StreamPopPwmRecord(&record)) return;
                frame[8U + payload_length++] = record.duty_u_x255;
                frame[8U + payload_length++] = record.duty_v_x255;
                frame[8U + payload_length++] = record.duty_w_x255;
                frame[8U + payload_length++] = (uint8_t)(record.period_us & 0xFFU);
                frame[8U + payload_length++] = (uint8_t)(record.period_us >> 8U);
            }
        } else if (mode == WAVE_CAPTURE_CURRENT) {
            /* Binary current stream: each record is 8 bytes (Iu/Iv/Iw in mA,
               plus the raw DC-bus code). Produced in the ADC JEOC ISR at the
               full synchronous sample rate, consumed here through the same DMA
               TX ring as the other stream types - no ASCII telemetry overhead. */
            available = WaveCapture_CurrentAvailable();
            if (available == 0U) return;
            type = WAVESTREAM_TYPE_CURRENT;
            max_count = budget / WAVESTREAM_CURRENT_REC_SIZE;
            if (max_count > 16U) max_count = 16U;   /* 16 * 8 = 128 B payload */
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            if (count == 0U) return;
            for (uint8_t i = 0U; i < count; ++i) {
                WaveCaptureCurrentRecord_t record;
                if (!WaveCapture_StreamPopCurrentRecord(&record)) return;
                frame[8U + payload_length++] = (uint8_t)record.iu_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iu_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.iv_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iv_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.iw_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iw_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.vbus_dv;
                frame[8U + payload_length++] = (uint8_t)(record.vbus_dv >> 8U);
            }
        } else if (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
            available = WaveCapture_StreamAvailable();
            if (available == 0U) return;
            type = 2U;
            /* WAVESTREAM_EVENT_BATCH is the UPPER BOUND of a frame, not a
               quota that has to be filled before anything is sent. Requiring a
               full batch starved slow event sources completely: the square
               strategy emits only six edges per electrical revolution, so at
               20 Hz the ring needed 267 ms to reach 32 words and at 1 Hz it
               needed 32 s - the scope simply stopped updating, which looks
               exactly like "misread" data.
               Sending what is available, capped at the same fixed 32, keeps
               the property the batch was introduced for (a fixed, baud- and
               timer-independent count) while no longer depending on how fast
               edges arrive: dense sources still fill every frame and amortise
               the 10-byte header, sparse sources go out immediately. */
            max_count = budget / 2U;                 /* 2 bytes per EVENT word */
            if (max_count > WAVESTREAM_EVENT_BATCH) {
                max_count = WAVESTREAM_EVENT_BATCH;
            }
            if (max_count == 0U) return;
            /* The capture ring is only read when the frame is known to fit, and
               the loop stops early (never returns) if the ring runs dry
               mid-frame: returning there would discard the words already
               popped out of the ring, which is the "swallowed edge" symptom. */
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            for (uint8_t i = 0U; i < count; ++i) {
                uint16_t word;
                if (!WaveCapture_StreamPopEventWord(&word)) {
                    count = i;
                    break;
                }
                frame[8U + payload_length++] = (uint8_t)(word & 0xFFU);
                frame[8U + payload_length++] = (uint8_t)(word >> 8U);
            }
            if (count == 0U) return;
        } else {
            return;
        }
    }

    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = type;
    frame[3] = (uint8_t)(sequence & 0xFFU);
    frame[4] = (uint8_t)(sequence >> 8U);
    frame[5] = count;
    dropped = (mode == WAVE_CAPTURE_CURRENT)
                  ? WaveCapture_CurrentDropped()
                  : WaveCapture_StreamDropped();
    frame[6] = (uint8_t)(dropped & 0xFFU);
    frame[7] = (uint8_t)(dropped >> 8U);
    {
        size_t crc_offset = 8U + payload_length;
        uint16_t crc = UART_WaveStreamCRC16(&frame[2], 6U + payload_length);
        frame[crc_offset] = (uint8_t)(crc & 0xFFU);
        frame[crc_offset + 1U] = (uint8_t)(crc >> 8U);
        /* VESC-only transport: the A5 5A record is carried verbatim inside a
         * COMM_CUSTOM_APP_DATA frame, so no second wire format remains. */
        if (VescComm_SendCustomData(frame, (uint16_t)(crc_offset + 2U))) {
            sequence++;
        }
        /* With the free-byte pre-check above, QueueWrite cannot fail here: only the
           foreground drains TX into the wire, so free space only grows between the
           check and the write. The old code popped records first and treated a
           failed send as data loss; that path is now unreachable, and we never
           pre-pop-and-discard on transient contention. */
    }
}

bool UART_WaveStream_StartCurrent(void)
{
    if (WaveCapture_StreamActive()) {
        /* Only another current stream is "ours" to restart; a PWM/phase stream
           must be stopped explicitly first so the host controls the mode. */
        return WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT;
    }
    return WaveCapture_StreamStart(WAVE_CAPTURE_CURRENT, 0U, 0U, false);
}

void UART_WaveStream_StopCurrent(void)
{
    if (WaveCapture_StreamActive() &&
        WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) {
        WaveCapture_StreamStop();
    }
}

bool UART_WaveStream_IsCurrentActive(void)
{
    return WaveCapture_StreamActive() &&
           WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT;
}

void UART_WaveStream_UpdateMode(void)
{
    WaveCaptureMode_t mode = WAVE_CAPTURE_NONE;
    uint32_t phase_q32 = 0U;
    uint8_t state_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
    bool align_uv = true;
    bool timer_running = ((TIM1->CR1 & TIM_CR1_CEN) != 0U);

    if (!WaveCapture_StreamActive()) return;
    /* The binary current stream is an explicit host-selected mode that is not
       derived from the running modulation engine. Do not let the engine-driven
       mode inference below overwrite it while it is active. */
    if (WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) return;
    /* The switch-angle engine drives the TIM1 channel pins through forced
       output levels scheduled by TIM2; the pin waveform does not need the
       TIM1 counter. After a coast/suppress stop (modulation ratio held at
       zero) SPWM_Stop() has cleared TIM1 CEN, and SwitchAngle_StartAtPhase()
       never sets it back, so gating this branch on timer_running would latch
       the stream mode at NONE forever - real switching on the pins, but a
       flat zero line on the host. The engine's own running flag is the
       correct condition here. */
    if (DTC_IsRunning()) {
        /* DTC uses native EVENT words and phase markers from its Q32 angle.
           PhaseService is called from every 20-kHz DTC tick in TIM2_IRQHandler. */
        mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
        phase_q32 = DTC_GetPhaseQ32();
        align_uv = false;
        WaveCapture_SetMarkerEnabled(true);
    } else if (SwitchAngle_IsRunning()) {
        mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
        phase_q32 = SwitchAngle_GetPhaseQ32();
        align_uv = false;
        WaveCapture_SetMarkerEnabled(true);
    } else if (timer_running && SPWM_IsRunning()) {
        WaveCapture_SetMarkerEnabled(true);
        const ModulationConfig_t *cfg = Modifiy_GetConfig();
        phase_q32 = SPWM_GetActiveDutyPhaseQ32();
        if (cfg != NULL && cfg->mode == MOD_SQUARE) {
            /* 方波不在 MCU 上采样：开关序列由上位机按 BLHeli 换向表重建
               （PC/square_wave_model.py），MCU 只负责生成 PWM。这里必须报
               NONE，否则流模式停在 SWITCHANGLE_PHASE 却永远没有事件，上位机
               会误判成"输出已停止"，同时白占一条帧通道。
               旧实现在这里用电角度阈值合成 state，看不到载波斩波；改成按
               6N*f 载波采样又需要每电周期 12N 个事件，超出 115200 的承载
               能力约 13 倍，截断后同样失真。 */
            mode = WAVE_CAPTURE_NONE;
            align_uv = false;
            WaveCapture_SetMarkerEnabled(false);
        } else {
            mode = WAVE_CAPTURE_PWM;
            align_uv = (cfg != NULL);
        }
    }
    WaveCapture_StreamSetMode(mode, phase_q32, state_mask, align_uv, DWT->CYCCNT);
}

