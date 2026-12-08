#include "protection.h"
#include "main.h"

#define DISCHARGE_MAX_MS   60000U
#define BKIN_PIN           GPIO_PIN_12
#define DISCHARGE_PIN      GPIO_PIN_5
/* Default release-to-rearm delay. The break line is often wired to an open-drain
   IPM /FO output, so it can glitch or simply float high when the power stage is
   not powered; with the default debounce the latch does not become a permanent
   lock-out. Set the debounce to 0 for a strict latch that only a host
   FAULT,CLEAR acknowledges. */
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

    /* PB12 = TIM1_BKIN, active low. The internal pull-up keeps the input
       inactive when no IPM fault line is wired. */
    gpio.Pin = BKIN_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB5 = BUS_DISCHARGE_EN, push-pull, idles low. */
    gpio.Pin = DISCHARGE_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, DISCHARGE_PIN, GPIO_PIN_RESET);

    /*
     * Break: enabled, ACTIVE LOW, no automatic output re-enable.
     *   BKP = 0 -> the BRK/BKIN input is active low, which is what an IPM
     *   (open-drain /FO) line needs and what the internal pull-up on PB12
     *   provides when nothing is wired. Leaving BKP at 1 would make the
     *   pull-up level itself a permanent break: TIM1 would be braked from
     *   reset, MOE could never be set and every FREQ command would fail.
     * OSSR/OSSI are left at 0 so the outputs are driven inactive on break.
     * Only BKE/BKP/AOE are touched: the dead-time generator field written by
     * MX_TIM1_Init() must survive.
     */
    TIM1->BDTR &= ~(TIM_BDTR_AOE | TIM_BDTR_BKP);
    TIM1->BDTR |= TIM_BDTR_BKE;

    /* Break interrupt: NVIC is already enabled by HAL_TIM1_MspInit(). */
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
    /* Active low: pin == 0 means the IPM is asserting /FO. */
    return (GPIOB->IDR & BKIN_PIN) == 0U;
}

uint32_t Protection_GetLastFaultTickMs(void)
{
    return s_last_fault_tick_ms;
}

bool Protection_Clear(void)
{
    /* Refuse to re-arm while the IPM fault line is still asserted. */
    if (Protection_IsBkinActive()) {
        return false;
    }
    if (s_fault_latched) {
        s_release_event = true;
    }
    s_fault_latched = false;
    s_stop_requested = false;
    s_fault_release_mark_ms = 0U;
    /* Re-enable the break latch; MOE is restored by the normal start path. */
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
    /* Writing 0 clears BIF; the outputs are already disabled by hardware. */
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
    /*
     * Auto-recovery for the break latch.
     *
     * The latch exists so the host can observe that a fault happened; it must
     * never become a lock-out on a board whose fault line is unconnected. If
     * IPM_FAULT_BKIN is high again the latch is dropped after a configurable
     * debounce (200 ms by default, 0 = strict host-acknowledged latch). A
     * release event is published so the host can refresh its status panel.
     */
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
