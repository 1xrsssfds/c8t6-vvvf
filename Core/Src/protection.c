#include "protection.h"
#include "main.h"

#define DISCHARGE_MAX_MS   60000U
#define BKIN_PIN           GPIO_PIN_12
#define DISCHARGE_PIN      GPIO_PIN_5
/* 默认释放后重新使能延时。刹车线常接 IPM 开漏 /FO 输出，功率级未上电时
   可能抖动或悬空为高；默认消抖避免锁存变成永久封锁。
   消抖设为 0 时仅由上位机 FAULT,CLEAR 清除锁存。 */
#define BKIN_RELEASE_DEBOUNCE_MS 200U

static volatile bool     s_fault_latched;
static volatile bool     s_stop_requested;
static volatile bool     s_release_event;
static volatile uint32_t s_fault_count;
static volatile uint32_t s_fault_release_mark_ms;
static volatile uint32_t s_last_fault_tick_ms;
static volatile uint32_t s_release_debounce_ms = BKIN_RELEASE_DEBOUNCE_MS;
static uint32_t s_discharge_until_ms;
static bool     s_discharging;

void Protection_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PB12 = TIM1_BKIN，低有效；未接 IPM 故障线时内部上拉保持无效。 */
    gpio.Pin = BKIN_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB5 = BUS_DISCHARGE_EN，推挽输出，空闲低电平。 */
    gpio.Pin = DISCHARGE_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, DISCHARGE_PIN, GPIO_PIN_RESET);

    /* 刹车使能、低有效、不自动恢复输出。
 * BKP = 0 使 BRK/BKIN 低有效，匹配 IPM 开漏 /FO 与 PB12 内部上拉；
 * BKP 保持 1 会使上拉电平本身成为永久刹车，MOE 无法置位，FREQ 命令全部失败。
 * OSSR/OSSI 保持 0，刹车时输出驱动为无效电平。
 * 仅修改 BKE/BKP/AOE，保留 MX_TIM1_Init() 写入的死区时间字段。 */
    TIM1->BDTR &= ~(TIM_BDTR_AOE | TIM_BDTR_BKP);
    TIM1->BDTR |= TIM_BDTR_BKE;

    /* 刹车中断，NVIC 已由 HAL_TIM1_MspInit() 使能。 */
    TIM1->SR &= ~TIM_SR_BIF;
    TIM1->DIER |= TIM_DIER_BIE;

    s_fault_latched = false;
    s_stop_requested = false;
    s_release_event = false;
    s_fault_count = 0U;
    s_fault_release_mark_ms = 0U;
    s_last_fault_tick_ms = 0U;
    s_release_debounce_ms = BKIN_RELEASE_DEBOUNCE_MS;
    s_discharge_until_ms = 0U;
    s_discharging = false;
}

bool Protection_IsLatched(void)
{
    return s_fault_latched;
}

bool Protection_IsBkinActive(void)
{
    /* 低有效：引脚为 0 表示 IPM 拉低 /FO。 */
    return (GPIOB->IDR & BKIN_PIN) == 0U;
}

uint32_t Protection_GetLastFaultTickMs(void)
{
    return s_last_fault_tick_ms;
}

bool Protection_Clear(void)
{
    /* IPM 故障线仍有效时拒绝重新使能。 */
    if (Protection_IsBkinActive()) {
        return false;
    }
    if (s_fault_latched) {
        s_release_event = true;
    }
    s_fault_latched = false;
    s_stop_requested = false;
    s_fault_release_mark_ms = 0U;
    /* 重新使能刹车锁存，MOE 由正常启动流程恢复。 */
    TIM1->SR &= ~TIM_SR_BIF;
    return true;
}

uint32_t Protection_GetFaultCount(void)
{
    return s_fault_count;
}

void Protection_BreakIRQ(void)
{
    if ((TIM1->SR & TIM_SR_BIF) == 0U) {
        return;
    }
    /* 写 0 清除 BIF，输出已由硬件关断。 */
    TIM1->SR &= ~TIM_SR_BIF;
    s_fault_count++;
    s_last_fault_tick_ms = HAL_GetTick();
    s_release_event = false;
    s_fault_release_mark_ms = 0U;
    s_fault_latched = true;
    s_stop_requested = true;
}

bool Protection_ConsumeStopRequest(void)
{
    if (!s_stop_requested) {
        return false;
    }
    s_stop_requested = false;
    return true;
}

bool Protection_ConsumeReleaseEvent(void)
{
    if (!s_release_event) {
        return false;
    }
    s_release_event = false;
    return true;
}

void Protection_SetReleaseDebounce(uint32_t ms)
{
    s_release_debounce_ms = ms;
    s_fault_release_mark_ms = 0U;
}

uint32_t Protection_GetReleaseDebounce(void)
{
    return s_release_debounce_ms;
}

void Protection_DischargeRequest(uint32_t duration_ms)
{
    if (duration_ms == 0U) {
        s_discharge_until_ms = 0U;
        s_discharging = false;
        HAL_GPIO_WritePin(GPIOB, DISCHARGE_PIN, GPIO_PIN_RESET);
        return;
    }
    if (duration_ms > DISCHARGE_MAX_MS) duration_ms = DISCHARGE_MAX_MS;
    s_discharge_until_ms = HAL_GetTick() + duration_ms;
    s_discharging = true;
    HAL_GPIO_WritePin(GPIOB, DISCHARGE_PIN, GPIO_PIN_SET);
}

void Protection_Update(uint32_t now_ms)
{
    /* 刹车锁存自动恢复。
 * 锁存用于让上位机观测到故障发生，但在故障线未接入的板上不能变成永久封锁。
 * IPM_FAULT_BKIN 恢复高电平后经可配置消抖（默认 200 ms，0 为严格锁存）清除锁存，
 * 并发布一次释放事件供上位机刷新状态面板。 */
    if (s_fault_latched && (s_release_debounce_ms != 0U)) {
        if (!Protection_IsBkinActive()) {
            if (s_fault_release_mark_ms == 0U) {
                s_fault_release_mark_ms = now_ms;
            } else if ((uint32_t)(now_ms - s_fault_release_mark_ms) >=
                       s_release_debounce_ms) {
                s_fault_latched = false;
                s_fault_release_mark_ms = 0U;
                s_release_event = true;
            }
        } else {
            s_fault_release_mark_ms = 0U;
        }
    }

    if (!s_discharging) {
        return;
    }
    if ((int32_t)(now_ms - s_discharge_until_ms) >= 0) {
        s_discharging = false;
        HAL_GPIO_WritePin(GPIOB, DISCHARGE_PIN, GPIO_PIN_RESET);
    }
}

bool Protection_IsDischarging(void)
{
    return s_discharging;
}
