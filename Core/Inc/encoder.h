#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Quadrature encoder on TIM4 (CubeMX: EncoderMode TI12).
 *   PB6 = ENC_A -> TIM4_CH1 (TI1)
 *   PB7 = ENC_B -> TIM4_CH2 (TI2)
 *   PB9 = ENC_Z -> EXTI9, rising edge (index pulse)
 *
 * TI12 counts on both edges of both inputs, so one revolution produces
 * 4 * pulses_per_revolution counts.
 */

void Encoder_Init(uint16_t pulses_per_revolution);

/* Call once per main-loop pass: folds the 16-bit counter into a 32-bit position
   and refreshes the speed estimate. */
void Encoder_Update(uint32_t now_ms);

int32_t Encoder_GetPosition(void);   /* accumulated signed count */
int32_t Encoder_GetSpeedRpm(void);   /* signed, rpm */
uint32_t Encoder_GetIndexCount(void);

uint16_t Encoder_GetPulsesPerRevolution(void);

/* Set the encoder line count (pulses per revolution, 1..20000).
   Returns false for an out-of-range value. The new value affects the very next
   speed update; accumulated position/counts are kept (they are hardware counts,
   independent of the scaling factor). */
bool Encoder_SetPulsesPerRevolution(uint16_t pulses_per_revolution);

/* True once a speed sample has been produced since Init (position/index are
   always valid; this only qualifies the RPM reading). */
bool Encoder_IsSpeedValid(void);

/* Re-zero the software position accumulator. The hardware counter keeps
   running, so edges arriving around the reset are not lost. */
void Encoder_ResetPosition(void);

/* EXTI9_5_IRQHandler entry for the ENC_Z index pulse. */
void Encoder_IndexIRQ(void);

#endif /* ENCODER_H */
