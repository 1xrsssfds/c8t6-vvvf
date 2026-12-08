#ifndef UART_WAVE_STREAM_H
#define UART_WAVE_STREAM_H

#include <stdbool.h>
#include <stdint.h>

void UART_WaveStream_Pump(bool parameter_transaction_active);
void UART_WaveStream_UpdateMode(void);

/* Start/stop the high-rate binary current stream. Returns false if a different
   stream is already active (callers should stop it first). */
bool UART_WaveStream_StartCurrent(void);
void UART_WaveStream_StopCurrent(void);
bool UART_WaveStream_IsCurrentActive(void);

#endif /* UART_WAVE_STREAM_H */
