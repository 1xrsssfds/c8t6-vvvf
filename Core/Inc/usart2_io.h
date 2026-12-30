#ifndef USART2_IO_H
#define USART2_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* STM32F103C8T6 USART2 引脚：PA2=TX，PA3=RX，8-N-1；
   运行时默认波特率为 USART2_IO_BAUDRATE（未覆盖时为 115200）。 */
void USART2_PortInit(void);

/* 运行时波特率控制（上位机 BAUD 命令）。
 * RequestBaudrate() 只记录目标值；发送环形队列清空且末帧移出后由
 * ProcessPendingBaudrate() 切换，确认帧始终按切换前波特率发出。
 * 切换后启动试运行窗口，超时未收到 HELLO 确认则回退到原波特率。 */
uint32_t USART2_GetBaudrate(void);
bool USART2_IsBaudrateSupported(uint32_t baud);
void USART2_RequestBaudrate(uint32_t baud);
void USART2_ProcessPendingBaudrate(void);
void USART2_ConfirmBaudrate(void);
void USART2_PollBaudrateTrial(uint32_t now_ms);

/* 原子入队完整数据块供中断发送，前台单生产者、ISR 单消费者，长度 1..256。 */
bool USART2_QueueWrite(const uint8_t *data, uint16_t length);

/* 主循环命令行解析使用的非阻塞字节接收接口。 */
bool USART2_TryRead(uint8_t *data);

/* 发送队列近似字节数，用于让遥测让位于命令应答。 */
uint16_t USART2_GetRxQueuedBytes(void);
uint16_t USART2_GetTxQueuedBytes(void);
/* 发送环形缓冲空闲空间，供调用方判断能否容纳一帧。 */
uint16_t USART2_GetTxFreeBytes(void);

/* 由 stm32f1xx_it.c 中的 USART2_IRQHandler 调用。 */
void USART2_IO_IRQHandler(void);

/* 发送使用 DMA1 通道 7（USART2_TX 硬件请求），PWM 中断抢占时仍维持波特率。
   由 stm32f1xx_it.c 的 DMA1_Channel7_IRQHandler 调用，本固件独占该通道。
   USART2_TX_USE_DMA 为 0 时不编译该处理函数。 */
void USART2_TX_DMA_IRQHandler(void);

/* 接收使用 DMA1 通道 6 半传/全传中断扫描 "BOOT,UPDATE" 字符序列，
   匹配后写备份寄存器并系统复位进入 bootloader，扫描不依赖主循环。
   向量入口 DMA1_Channel6_IRQHandler 定义于 usart2_io.c。 */
void USART2_RX_DMA_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* USART2_IO_H */
