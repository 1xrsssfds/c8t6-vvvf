#ifndef TIMING_CLOCK_H
#define TIMING_CLOCK_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <limits.h>

/* PWM 生成、捕获与时间保护共用的运行时时钟推导。
   内核时钟取自 SystemCoreClock，TIM1 输入时钟为 PCLK2（APB2 分频非 1 时加倍）。 */
static inline uint32_t TimingClock_CoreHz(void)
{
    return (SystemCoreClock != 0U) ? SystemCoreClock : HAL_RCC_GetSysClockFreq();
}

/* 事件时间戳按运行时 DWT 核心周期量化，不重复定义时钟常量。 */
static inline uint32_t TimingClock_CoreCyclesPerUs(void)
{
    uint32_t core_hz = TimingClock_CoreHz();
    uint32_t cycles = (core_hz + 500000U) / 1000000U;
    return (cycles != 0U) ? cycles : 1U;
}

static inline uint32_t TimingClock_APBTimerHz(uint32_t pclk_hz, uint32_t apb_divider)
{
    if (apb_divider != RCC_HCLK_DIV1 && pclk_hz <= (UINT32_MAX / 2U)) {
        pclk_hz *= 2U;
    }
    return pclk_hz;
}

static inline uint32_t TimingClock_TIM1Hz(void)
{
    RCC_ClkInitTypeDef clocks = {0};
    uint32_t flash_latency = 0U;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    return TimingClock_APBTimerHz(HAL_RCC_GetPCLK2Freq(), clocks.APB2CLKDivider);
}

static inline uint32_t TimingClock_TIM2Hz(void)
{
    RCC_ClkInitTypeDef clocks = {0};
    uint32_t flash_latency = 0U;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    return TimingClock_APBTimerHz(HAL_RCC_GetPCLK1Freq(), clocks.APB1CLKDivider);
}

static inline uint32_t TimingClock_TIM3Hz(void)
{
    RCC_ClkInitTypeDef clocks = {0};
    uint32_t flash_latency = 0U;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    return TimingClock_APBTimerHz(HAL_RCC_GetPCLK1Freq(), clocks.APB1CLKDivider);
}

/* ADC1/2 时钟为 PCLK2 按 ADCPRE 分频（00 -> /2，01 -> /4，10 -> /6，11 -> /8），从 RCC 读回。 */
static inline uint32_t TimingClock_ADC1Hz(void)
{
    uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    uint32_t pre = (RCC->CFGR & RCC_CFGR_ADCPRE) >> RCC_CFGR_ADCPRE_Pos;
    uint32_t div = 2U * (pre + 1U);
    if (pclk2 == 0U) return 0U;
    return pclk2 / div;
}

/* 返回使计数器每 tick 约为 1 微秒的运行时预分频值。 */
static inline uint16_t TimingClock_PrescalerForUsTicks(uint32_t timer_hz)
{
    uint32_t counts_per_us = (timer_hz + 500000U) / 1000000U;
    if (counts_per_us < 1U) counts_per_us = 1U;
    if (counts_per_us > 65536U) counts_per_us = 65536U;
    return (uint16_t)(counts_per_us - 1U);
}

static inline uint16_t TimingClock_TIM2PrescalerForUsTicks(void)
{
    return TimingClock_PrescalerForUsTicks(TimingClock_TIM2Hz());
}

static inline uint32_t TimingClock_CoreCyclesToUs(uint32_t cycles)
{
    uint32_t core_hz = TimingClock_CoreHz();
    if (core_hz == 0U) return 0U;
    return (uint32_t)(((uint64_t)cycles * 1000000ULL) / core_hz);
}

/* 按经过的 DWT 周期与 0.1 Hz 单位频率推进电角度，
   相位交接不依赖固定 CPU 时钟常量，仅在原相位上累加 Q32 一圈内的增量。 */
static inline uint32_t TimingClock_PhaseAdvanceQ32(uint32_t elapsed_core_cycles,
                                                    uint16_t frequency_x10)
{
    uint64_t cycles_per_turn_x10 = (uint64_t)TimingClock_CoreHz() * 10ULL;
    uint64_t scaled_cycles;
    uint64_t whole_turns;
    uint64_t remainder;
    if (cycles_per_turn_x10 == 0ULL || frequency_x10 == 0U) return 0U;

    scaled_cycles = (uint64_t)elapsed_core_cycles * frequency_x10;
    whole_turns = scaled_cycles / cycles_per_turn_x10;
    remainder = scaled_cycles % cycles_per_turn_x10;
    return (uint32_t)((whole_turns << 32U) +
                      ((remainder << 32U) / cycles_per_turn_x10));
}

#endif /* TIMING_CLOCK_H */
