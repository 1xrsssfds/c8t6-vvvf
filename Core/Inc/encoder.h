#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>

/* TIM4 正交编码器（EncoderMode TI12）：
 * PB6 = ENC_A -> TIM4_CH1（TI1）
 * PB7 = ENC_B -> TIM4_CH2（TI2）
 * PB9 = ENC_Z -> EXTI9 上升沿（索引脉冲）
 * TI12 对两路输入双边沿计数，每转产生 4 × 线数个计数。 */

void Encoder_Init(uint16_t pulses_per_revolution);

/* 每个主循环调用一次，将 16 位计数器折叠为 32 位位置并刷新转速估算。 */
void Encoder_Update(uint32_t now_ms);

int32_t Encoder_GetPosition(void);   /* 累计有符号计数 */
int32_t Encoder_GetSpeedRpm(void);   /* 有符号转速，rpm */
uint32_t Encoder_GetIndexCount(void);

uint16_t Encoder_GetPulsesPerRevolution(void);

/* 设置编码器线数（每转脉冲数，1..20000），越界返回 false。
   新值从下一次转速更新生效，已累计的位置计数保持不变。 */
bool Encoder_SetPulsesPerRevolution(uint16_t pulses_per_revolution);

/* 初始化后是否已产生有效转速样本，位置与索引计数始终有效。 */
bool Encoder_IsSpeedValid(void);

/* 软件位置累加器清零，硬件计数器继续运行，清零前后的边沿不丢失。 */
void Encoder_ResetPosition(void);

/* ENC_Z 索引脉冲的 EXTI9_5_IRQHandler 入口。 */
void Encoder_IndexIRQ(void);

#endif /* ENCODER_H */
