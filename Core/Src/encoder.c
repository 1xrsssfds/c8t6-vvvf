#include "encoder.h"
#include "main.h"

/*
 * Quadrature speed measurement.
 *
 * The main loop can run far faster than 1 kHz and HAL_GetTick() has 1 ms
 * resolution, so a per-pass "dt < 5 ms -> return" check (the previous
 * implementation) silently consumed count deltas into the position without
 * ever feeding them to the RPM estimator. At a fast loop rate this biased the
 * reported speed low by several times.
 *
 * The estimator below accumulates signed count deltas AND elapsed time across
 * a fixed measurement window, then derives RPM from the accumulated totals.
 * Position is still folded once per pass and is independent of the estimator.
 */

#define ENCODER_DEFAULT_PPR   1000U
#define ENCODER_MIN_PPR       1U
#define ENCODER_MAX_PPR       20000U
#define ENCODER_SPEED_WINDOW_MS 50U   /* 20 Hz update, 1 ms tick resolution */

static uint16_t s_ppr = ENCODER_DEFAULT_PPR;
static uint16_t s_last_count;
static int32_t  s_position;
static int32_t  s_delta_accum;        /* signed counts in the current window */
static uint32_t s_time_accum_ms;      /* ms in the current window */
static int32_t  s_rpm;
static uint32_t s_last_ms;
static uint32_t s_index_count;
static bool     s_speed_valid;

static int32_t Encoder_DivRound(int64_t numerator, int64_t denominator)
{
    /* Round to nearest, preserving sign (integer division truncates toward 0). */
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

    /* PB6 / PB7: quadrature inputs. Encoder outputs are usually open collector,
       so the internal pull-up is enabled. */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB9: index pulse, rising edge, no pull (CubeMX: GPIO_NOPULL). */
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Route PB9 to EXTI9 and enable the rising-edge interrupt. */
    AFIO->EXTICR[2] &= ~(0xFU << 4U);
    AFIO->EXTICR[2] |= (1U << 4U);          /* PORTB */
    EXTI->FTSR &= ~(1U << 9U);
    EXTI->RTSR |= (1U << 9U);
    EXTI->PR = (1U << 9U);
    EXTI->IMR |= (1U << 9U);
    /* 编码器与串口命令同级(2)，低于控制环(0/1)，高于波形数据(3)。 */
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    /* TIM4 encoder interface: TI1 -> IC1, TI2 -> IC2, count on both edges. */
    TIM4->PSC = 0U;
    TIM4->ARR = 0xFFFFU;
    TIM4->CNT = 0U;
    TIM4->CCMR1 = (1U << 0U) | (1U << 8U) |          /* CC1S/CC2S = TI1/TI2 */
                  (2U << 4U) | (2U << 12U);          /* IC1F/IC2F = 4-clock filter */
    TIM4->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P |
                    TIM_CCER_CC1NP | TIM_CCER_CC2NP);
    TIM4->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;    /* SMS = 011, encoder mode 3 */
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
    /* 16-bit wrap-safe difference. Count deltas are accumulated on EVERY pass,
       including passes where the millisecond tick has not advanced yet. */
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

    /* Light low-pass so the reported speed stays readable. Rounded division
       keeps slow rotation from being quantised permanently to zero. */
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
    /* Both variables are foreground-only (Encoder_Update runs in the main
       loop), so no critical section is needed: just resynchronise the baseline
       with the live hardware counter. */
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
