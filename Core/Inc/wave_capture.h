#ifndef WAVE_CAPTURE_H
#define WAVE_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Capture depth is the largest power-of-two ring that still fits the 20 KiB
 * SRAM budget alongside the strategy tables. A PWM record is 5 bytes
 * (U/V/W duty + period), so 256 records use 1280 bytes; the event path still
 * uses 512 16-bit words (1024 bytes) of the same shared region. The stream
 * protocol reports its own capacity and drop counter, so both clients adapt.
 * The extra 256 bytes are well inside the ~2.6 KiB RAM headroom reported by
 * build/Debug/c8t6_vvvf.map.
 */
/* Doubled from the original 1280/256: a deeper capture ring is the root-cause
   fix for silent data loss during waveform/flux display. At 115200 baud the link
   can drain only ~11 KB/s, so whenever the foreground is briefly held by a
   command/parameter transaction the producers (PWM/phase ISRs) must have room to
   buffer the burst instead of dropping it. 512 PWM records (2560 B) and 1024
   event words (2048 B) fit inside the ~2.6 KiB SRAM headroom reported by
   build/Debug/c8t6_vvvf.map - confirm with your own build if you added tables. */
#define WAVE_CAPTURE_STORAGE_BYTES 2560U
#define WAVE_CAPTURE_PWM_CAPACITY 512U
/* Current stream overlays the SAME shared SRAM (mutually exclusive with the
   PWM/EVENT modes): 256 records x 8 bytes = 2048 bytes, within the 2560-byte
   union. No extra SRAM is consumed. */
#define WAVE_CAPTURE_CURRENT_CAPACITY 256U

typedef enum {
    WAVE_CAPTURE_NONE = 0,
    WAVE_CAPTURE_SWITCHANGLE_PHASE = 1,
    WAVE_CAPTURE_PWM = 2,
    WAVE_CAPTURE_CURRENT = 3,
} WaveCaptureMode_t;

/* High-rate phase-current record for the binary current stream (type 4).
   Every field is already an ENGINEERING value computed on the MCU with the
   existing ADC conversion helpers - no sensor/shunt/divider constants are sent
   to or re-derived on the host:
     iu_ma/iv_ma/iw_ma : mA, from ADC_CurrentMilliamp()
     vbus_dv           : 0.1 V units, from ADC_BusMillivolt() / 10
   Packed to exactly 8 bytes so a frame's payload is a whole number of records. */
typedef struct __attribute__((packed)) {
    int16_t iu_ma;
    int16_t iv_ma;
    int16_t iw_ma;
    uint16_t vbus_dv;
} WaveCaptureCurrentRecord_t;

/* Packed so 3 duty bytes + 1 period word occupy exactly 5 bytes with no
   trailing alignment padding (the shared ring must stay byte-exact). All three
   phase duties are read straight from TIM1 CCR1/CCR2/CCR3: no phase is inferred
   on the host. This is raw data acquisition only - no waveform processing. */
typedef struct __attribute__((packed)) {
    uint8_t duty_u_x255;
    uint8_t duty_v_x255;
    uint8_t duty_w_x255;
    uint16_t period_us;
} WaveCapturePwmRecord_t;

/* Continuous waveform stream; reuses a single 1 KiB SRAM region. */
bool WaveCapture_StreamStart(WaveCaptureMode_t mode, uint32_t phase_q32,
                             uint8_t state_mask, bool align_to_uv_duty_zero);
void WaveCapture_StreamStop(void);
void WaveCapture_StreamSetPhaseReverse(bool reverse);
bool WaveCapture_StreamActive(void);
WaveCaptureMode_t WaveCapture_StreamMode(void);
void WaveCapture_StreamSetMode(WaveCaptureMode_t mode, uint32_t phase_q32,
                               uint8_t state_mask, bool align_to_uv_duty_zero,
                               uint32_t cycles_now);
bool WaveCapture_StreamConsumeReset(WaveCaptureMode_t *mode);
uint16_t WaveCapture_StreamAvailable(void);
uint16_t WaveCapture_StreamDropped(void);
bool WaveCapture_StreamPopPwmRecord(WaveCapturePwmRecord_t *record);
bool WaveCapture_StreamPopEventWord(uint16_t *word);
/* Push one current sample from the ADC ISR. Returns true if queued, false if
   the ring was full (the drop counter is incremented internally). */
bool WaveCapture_StreamPushCurrent(int16_t iu_ma, int16_t iv_ma,
                                   int16_t iw_ma, uint16_t vbus_dv);
bool WaveCapture_StreamPopCurrentRecord(WaveCaptureCurrentRecord_t *record);
uint16_t WaveCapture_CurrentAvailable(void);
uint16_t WaveCapture_CurrentDropped(void);
void WaveCapture_PwmService(uint32_t phase_q32, uint32_t cycles_now);
void WaveCapture_PhaseService(uint32_t phase_q32, uint8_t state_mask,
                              uint32_t cycles_now);
/* Enable/disable the MCU electrical-phase marker in EVENT streams. DTC
   uses the same per-electrical-cycle marker as the other event-driven modes. */
void WaveCapture_SetMarkerEnabled(bool enabled);
uint32_t WaveCapture_TickCycles(void);
/* Deterministic three-phase gate level taken from the TIM1 compare values.
   For table-driven modes (square) the GPIO input register aliases the
   centre-aligned PWM carrier when sampled once per UPDATE, inventing tens of
   thousands of bogus state edges per second and saturating the EVENT ring. */
uint8_t WaveCapture_TimerGateState(void);

#ifdef __cplusplus
}
#endif
#endif
