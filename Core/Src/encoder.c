#include "encoder.h"
#include "main.h"

/* 正交编码器测速。
 * 主循环可能远快于 1 kHz，而 HAL_GetTick() 分辨率为 1 ms，
 * 若每次循环按 dt < 5 ms 直接返回，计数增量会被位置累加吞掉而不进入转速估算，
 * 导致高速循环下转速读数偏低数倍。
 * 这里在固定测量窗口内累计有符号计数增量与经过时间，再由累计总量计算转速；
 * 位置每拍折叠一次，与转速估算相互独立。 */

#define ENCODER_DEFAULT_PPR   1000U
#define ENCODER_MIN_PPR       1U
#define ENCODER_MAX_PPR       20000U
#define ENCODER_SPEED_WINDOW_MS 50U   /* 20 Hz 更新，1 ms 时基分辨率 */

static uint16_t s_ppr = ENCODER_DEFAULT_PPR;
static uint16_t s_last_count;
static int32_t  s_position;
static int32_t  s_delta_accum;        /* 当前窗口内有符号计数 */
static uint32_t s_time_accum_ms;      /* 当前窗口内毫秒数 */
static int32_t  s_rpm;
static uint32_t s_last_ms;
static uint32_t s_index_count;
static bool     s_speed_valid;

static int32_t Encoder_DivRound(int64_t numerator, int64_t denominator)
{
    /* 四舍五入并保留符号，整数除法向零截断。 */
    if (denominator <= 0) return 0;
    if (numerator >= 0) {
        return (int32_t)((numerator + denominator / 2) / denominator);
    }
    return (int32_t)((numerator - denominator / 2) / denominator);
}

void Encoder_Init(uint16_t pulses_per_revolution)
{
    GPIO_InitTypeDef gpio = {0};

    if ((pulses_per_revolution >= ENCODER_MIN_PPR) &&
        (pulses_per_revolution <= ENCODER_MAX_PPR)) {
        s_ppr = pulses_per_revolution;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* PB6 / PB7 正交输入，编码器多为开集电极输出，使能内部上拉。 */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB9 索引脉冲，上升沿，无上下拉。 */
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB9 映射到 EXTI9 并使能上升沿中断。 */
    AFIO->EXTICR[2] &= ~(0xFU << 4U);
    AFIO->EXTICR[2] |= (1U << 4U);          /* PORTB 端口 */
    EXTI->FTSR &= ~(1U << 9U);
    EXTI->RTSR |= (1U << 9U);
    EXTI->PR = (1U << 9U);
    EXTI->IMR |= (1U << 9U);
    /* 编码器与串口命令同级(2)，低于控制环(0/1)，高于波形数据(3)。 */
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    /* TIM4 编码器接口：TI1 -> IC1，TI2 -> IC2，双边沿计数。 */
    TIM4->PSC = 0U;
    TIM4->ARR = 0xFFFFU;
    TIM4->CNT = 0U;
    TIM4->CCMR1 = (1U << 0U) | (1U << 8U) |          /* CC1S/CC2S = TI1/TI2 */
                  (2U << 4U) | (2U << 12U);          /* IC1F/IC2F = 4 时钟滤波 */
    TIM4->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P |
                    TIM_CCER_CC1NP | TIM_CCER_CC2NP);
    TIM4->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;    /* SMS = 011，编码器模式 3 */
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 = TIM_CR1_CEN;

    s_last_count = (uint16_t)TIM4->CNT;
    s_position = 0;
    s_delta_accum = 0;
    s_time_accum_ms = 0U;
    s_rpm = 0;
    s_index_count = 0U;
    s_speed_valid = false;
    s_last_ms = HAL_GetTick();
}

void Encoder_Update(uint32_t now_ms)
{
    /* 16 位回绕安全的差值，每拍都累加计数增量，即使毫秒时基尚未推进。 */
    uint16_t count = (uint16_t)TIM4->CNT;
    int16_t delta = (int16_t)(count - s_last_count);
    s_last_count = count;
    s_position += (int32_t)delta;
    s_delta_accum += (int32_t)delta;

    uint32_t dt = now_ms - s_last_ms;
    s_last_ms = now_ms;
    s_time_accum_ms += dt;

    if (s_time_accum_ms < ENCODER_SPEED_WINDOW_MS) {
        return;
    }

    uint32_t window_ms = s_time_accum_ms;
    int32_t window_counts = s_delta_accum;
    s_delta_accum = 0;
    s_time_accum_ms = 0U;

    /* rpm = counts / (4 * ppr) * (60000 / window_ms) */
    int64_t counts_per_rev = (int64_t)4 * (int64_t)s_ppr;
    int64_t numerator = (int64_t)window_counts * 60000LL;
    int32_t rpm = Encoder_DivRound(numerator, counts_per_rev * (int64_t)window_ms);

    /* 轻度低通使转速读数稳定，四舍五入避免低速被量化为零。 */
    if (!s_speed_valid) {
        s_rpm = rpm;
        s_speed_valid = true;
    } else {
        s_rpm = (int32_t)Encoder_DivRound(
            (int64_t)s_rpm * 3LL + (int64_t)rpm, 4LL);
    }
}

int32_t Encoder_GetPosition(void)
{
    return s_position;
}

int32_t Encoder_GetSpeedRpm(void)
{
    return s_rpm;
}

uint32_t Encoder_GetIndexCount(void)
{
    return s_index_count;
}

uint16_t Encoder_GetPulsesPerRevolution(void)
{
    return s_ppr;
}

bool Encoder_SetPulsesPerRevolution(uint16_t pulses_per_revolution)
{
    if ((pulses_per_revolution < ENCODER_MIN_PPR) ||
        (pulses_per_revolution > ENCODER_MAX_PPR)) {
        return false;
    }
    s_ppr = pulses_per_revolution;
    return true;
}

bool Encoder_IsSpeedValid(void)
{
    return s_speed_valid;
}

void Encoder_ResetPosition(void)
{
    /* 两变量仅由前台主循环访问，无需临界区，直接与硬件计数器重新基线对齐。 */
    s_last_count = (uint16_t)TIM4->CNT;
    s_position = 0;
    s_delta_accum = 0;
}

void Encoder_IndexIRQ(void)
{
    if ((EXTI->PR & (1U << 9U)) == 0U) {
        return;
    }
    EXTI->PR = (1U << 9U);
    s_index_count++;
}
