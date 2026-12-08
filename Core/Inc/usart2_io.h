#ifndef USART2_IO_H
#define USART2_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* STM32F103C8T6 USART2 mapping: PA2=TX, PA3=RX, 8-N-1. Runtime default is
 * USART2_IO_BAUDRATE (115200 unless overridden at compile time). */
void USART2_PortInit(void);

/*
 * Runtime baud-rate control (host "BAUD" command).
 *
 * RequestBaudrate() only records the target; the switch is applied by
 * ProcessPendingBaudrate() once the TX ring is empty and the last frame has
 * finished shifting, so the acknowledgement is always sent at the old rate.
 *
 * After a switch the module arms a short trial window: if the host never
 * confirms the new rate (a HELLO handshake) before it expires, the port falls
 * back to the previous rate so a failed PC-side switch cannot brick the link.
 */
uint32_t USART2_GetBaudrate(void);
bool USART2_IsBaudrateSupported(uint32_t baud);
void USART2_RequestBaudrate(uint32_t baud);
void USART2_ProcessPendingBaudrate(void);
void USART2_ConfirmBaudrate(void);
void USART2_PollBaudrateTrial(uint32_t now_ms);

/*
 * Atomically enqueue a complete block for interrupt-driven TX.
 * Single foreground producer; ISR is the only consumer. Length may be 1..256.
 */
bool USART2_QueueWrite(const uint8_t *data, uint16_t length);

/* Non-blocking byte receive API consumed by the main-loop line parser. */
bool USART2_TryRead(uint8_t *data);

/* Approximate queued TX bytes; used to keep best-effort telemetry below command replies. */
uint16_t USART2_GetRxQueuedBytes(void);
uint16_t USART2_GetTxQueuedBytes(void);
/* Free space in the TX ring; lets callers test "is there room for one frame"
   instead of guessing from the queued count. */
uint16_t USART2_GetTxFreeBytes(void);

/* Call from void USART2_IRQHandler(void) in stm32f1xx_it.c. */
void USART2_IO_IRQHandler(void);

/*
 * TX is streamed by DMA1 channel 7, the hardware USART2_TX request line, so
 * the wire keeps the programmed baud rate even while the 20 kHz PWM ISRs
 * preempt the CPU. Call this from void DMA1_Channel7_IRQHandler(void) in
 * stm32f1xx_it.c. No other DMA channel is used anywhere in this firmware and
 * no other module may claim channel 7. When built with
 * USART2_TX_USE_DMA == 0 the handler is compiled out and the vector can stay
 * on the default handler.
 */
void USART2_TX_DMA_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* USART2_IO_H */
