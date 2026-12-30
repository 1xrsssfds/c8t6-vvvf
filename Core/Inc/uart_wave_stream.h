#ifndef UART_WAVE_STREAM_H
#define UART_WAVE_STREAM_H

#include <stdbool.h>
#include <stdint.h>

void UART_WaveStream_Pump(bool parameter_transaction_active);
void UART_WaveStream_UpdateMode(void);

/* 启停高速二进制电流流，其他流已激活时返回 false。 */
bool UART_WaveStream_StartCurrent(void);
void UART_WaveStream_StopCurrent(void);
bool UART_WaveStream_IsCurrentActive(void);

#endif /* UART_WAVE_STREAM_H */
