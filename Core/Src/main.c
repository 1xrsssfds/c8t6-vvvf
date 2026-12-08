/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "modifiy.h"
#include "spwm.h"
#include "dtc.h"
#include "app_switchangle.h"
#include "usart2_io.h"
#include "wave_capture.h"
#include "timing_clock.h"
#include "adc_measurement.h"
#include "protection.h"
#include "encoder.h"
#include "poly_model.h"
#include "uart_wave_stream.h"
#include <limits.h>
#include <stdarg.h>
#include <string.h>
/* USER CODE END Includes */

/* VESC-only transport. Every reply and every waveform batch is emitted as a
 * standard VESC frame; there is no raw ASCII or compact wire dialect. */
static uint16_t Vesc_Crc16(const uint8_t *data, uint16_t length);
static bool Vesc_SendPrintRaw(const uint8_t *data, uint16_t length);
bool VescComm_SendCustomData(const uint8_t *data, uint16_t length);

/* USER CODE BEGIN PD */
#define KEY_PORT            GPIOB
#define KEY_UP_Pin          GPIO_PIN_10
#define KEY_DOWN_Pin        GPIO_PIN_8
#define KEY_ACTIVE_LEVEL    GPIO_PIN_RESET
#define KEY_REPEAT_MS       25U
#define MAIN_SERVICE_INTERVAL_MS 10U
#define BASE_FREQ_MIN_X10   1U
/*
 * Frequency ceilings. Values are in 0.1-Hz units so a 20 kHz fundamental needs
 * 200000, which no longer fits a uint16; every freq_x10 variable is uint32.
 */
#define APP_FREQ_MAX_X10          ((uint32_t)(MODIFIY_FUNDAMENTAL_MAX_HZ * 10.0f))
#define APP_CARRIER_MAX_X10       ((uint32_t)(MODIFIY_CARRIER_MAX_HZ * 10.0f))
#define APP_RANDOM_AMP_MAX_X10    ((uint32_t)(MODIFIY_RANDOM_AMPLITUDE_MAX_HZ * 10.0f))
#define APP_RANDOM_INTERVAL_MIN_US MODIFIY_RANDOM_INTERVAL_MIN_US
#define APP_RANDOM_INTERVAL_MAX_US MODIFIY_RANDOM_INTERVAL_MAX_US

/*
 * Frequency reference ramp. Inlined here deliberately: the ramp is part of
 * the application state machine, not a separate module.
 * Units: 0.1 Hz for frequency, 0.1 Hz/s for rate.
 */
typedef struct
{
    int32_t frequency_x10;
    int32_t maximum_frequency_x10;
    int32_t rate_x10_per_s;
    int64_t fractional_x10_ms;
    uint32_t last_update_ms;
} VVVF_FrequencyRamp;

#define VVVF_RAMP_RATE_LIMIT_X10_PER_S 20000L

static int32_t Ramp_ClampFrequency(const VVVF_FrequencyRamp *ramp, int64_t value)
{
    if (value > ramp->maximum_frequency_x10) return ramp->maximum_frequency_x10;
    return (int32_t)value;
}

static void VVVF_FrequencyRamp_Init(VVVF_FrequencyRamp *ramp,
                                    int32_t initial_frequency_x10,
                                    int32_t maximum_frequency_x10,
                                    uint32_t now_ms)
{
    if (ramp == NULL) return;
    if (maximum_frequency_x10 < 0) maximum_frequency_x10 = 0;
    ramp->maximum_frequency_x10 = maximum_frequency_x10;
    ramp->frequency_x10 = Ramp_ClampFrequency(ramp, initial_frequency_x10);
    ramp->rate_x10_per_s = 0;
    ramp->fractional_x10_ms = 0;
    ramp->last_update_ms = now_ms;
}

static int32_t VVVF_FrequencyRamp_Update(VVVF_FrequencyRamp *ramp, uint32_t now_ms)
{
    if (ramp == NULL) return 0;
    uint32_t elapsed_ms = (uint32_t)(now_ms - ramp->last_update_ms);
    ramp->last_update_ms = now_ms;
    if (elapsed_ms == 0U || ramp->rate_x10_per_s == 0) return ramp->frequency_x10;

    int64_t accumulated = ((int64_t)ramp->rate_x10_per_s * (int64_t)elapsed_ms) +
                          ramp->fractional_x10_ms;
    int64_t delta_x10 = accumulated / 1000;
    ramp->fractional_x10_ms = accumulated % 1000;

    if ((ramp->frequency_x10 > 0) && (ramp->rate_x10_per_s < 0) &&
        ((int64_t)ramp->frequency_x10 + delta_x10 < 0)) {
        ramp->frequency_x10 = 0;
        ramp->fractional_x10_ms = 0;
        return 0;
    }
    ramp->frequency_x10 = Ramp_ClampFrequency(
        ramp, (int64_t)ramp->frequency_x10 + delta_x10);
    if ((ramp->frequency_x10 == ramp->maximum_frequency_x10) &&
        (ramp->rate_x10_per_s > 0)) {
        ramp->rate_x10_per_s = 0;
        ramp->fractional_x10_ms = 0;
    }
    return ramp->frequency_x10;
}

static bool VVVF_FrequencyRamp_SetRate(VVVF_FrequencyRamp *ramp,
                                       int32_t rate_x10_per_s, uint32_t now_ms)
{
    if (ramp == NULL) return false;
    if ((rate_x10_per_s < -VVVF_RAMP_RATE_LIMIT_X10_PER_S) ||
        (rate_x10_per_s > VVVF_RAMP_RATE_LIMIT_X10_PER_S)) return false;
    (void)VVVF_FrequencyRamp_Update(ramp, now_ms);
    ramp->rate_x10_per_s = rate_x10_per_s;
    ramp->fractional_x10_ms = 0;
    ramp->last_update_ms = now_ms;
    return true;
}

static bool VVVF_FrequencyRamp_SetFrequency(VVVF_FrequencyRamp *ramp,
                                            int32_t frequency_x10, uint32_t now_ms)
{
    if (ramp == NULL) return false;
    if ((frequency_x10 < 0) || (frequency_x10 > ramp->maximum_frequency_x10)) return false;
    ramp->frequency_x10 = frequency_x10;
    ramp->rate_x10_per_s = 0;
    ramp->fractional_x10_ms = 0;
    ramp->last_update_ms = now_ms;
    return true;
}

static int32_t VVVF_FrequencyRamp_GetRate(const VVVF_FrequencyRamp *ramp)
{
    return (ramp == NULL) ? 0 : ramp->rate_x10_per_s;
}

/* Modulation-ratio coast/restore ramp, inlined for the same reason. */
#define RATIO_SCALE_MAX_MILLI 1000U
#define RATIO_RATE_MIN_MILLI  1U
#define RATIO_RATE_MAX_MILLI  5000U
#define RATIO_RATE_DEFAULT_DOWN 500U
#define RATIO_RATE_DEFAULT_UP   250U

static uint16_t s_current_scale_milli = RATIO_SCALE_MAX_MILLI;
static uint16_t s_target_scale_milli = RATIO_SCALE_MAX_MILLI;
static uint16_t s_down_rate_milli_per_s = RATIO_RATE_DEFAULT_DOWN;
static uint16_t s_up_rate_milli_per_s = RATIO_RATE_DEFAULT_UP;
static uint32_t s_last_tick_ms;
static uint32_t s_fractional_numerator;
static bool s_coast_active;

static void RatioRamp_Init(uint32_t now_ms)
{
    s_current_scale_milli = RATIO_SCALE_MAX_MILLI;
    s_target_scale_milli = RATIO_SCALE_MAX_MILLI;
    s_down_rate_milli_per_s = RATIO_RATE_DEFAULT_DOWN;
    s_up_rate_milli_per_s = RATIO_RATE_DEFAULT_UP;
    s_last_tick_ms = now_ms;
    s_fractional_numerator = 0U;
    s_coast_active = false;
}

static bool RatioRamp_SetRates(uint16_t down_rate_milli_per_s,
                               uint16_t up_rate_milli_per_s, uint32_t now_ms)
{
    if (down_rate_milli_per_s < RATIO_RATE_MIN_MILLI ||
        down_rate_milli_per_s > RATIO_RATE_MAX_MILLI ||
        up_rate_milli_per_s < RATIO_RATE_MIN_MILLI ||
        up_rate_milli_per_s > RATIO_RATE_MAX_MILLI) return false;
    s_down_rate_milli_per_s = down_rate_milli_per_s;
    s_up_rate_milli_per_s = up_rate_milli_per_s;
    s_last_tick_ms = now_ms;
    s_fractional_numerator = 0U;
    return true;
}

static bool RatioRamp_SetCoast(bool coast_active, uint32_t now_ms)
{
    s_coast_active = coast_active;
    s_target_scale_milli = coast_active ? 0U : RATIO_SCALE_MAX_MILLI;
    s_last_tick_ms = now_ms;
    s_fractional_numerator = 0U;
    return true;
}

static bool RatioRamp_Update(uint32_t now_ms)
{
    uint32_t elapsed_ms = (uint32_t)(now_ms - s_last_tick_ms);
    s_last_tick_ms = now_ms;
    if (elapsed_ms == 0U || s_current_scale_milli == s_target_scale_milli) {
        if (s_current_scale_milli == s_target_scale_milli) s_fractional_numerator = 0U;
        return false;
    }
    const bool decreasing = s_target_scale_milli < s_current_scale_milli;
    const uint16_t rate = decreasing ? s_down_rate_milli_per_s : s_up_rate_milli_per_s;
    uint64_t numerator = (uint64_t)rate * (uint64_t)elapsed_ms + s_fractional_numerator;
    uint32_t step_milli = (uint32_t)(numerator / 1000ULL);
    s_fractional_numerator = (uint32_t)(numerator % 1000ULL);
    if (step_milli == 0U) return false;
    uint16_t old_scale = s_current_scale_milli;
    if (decreasing) {
        uint16_t difference = (uint16_t)(s_current_scale_milli - s_target_scale_milli);
        s_current_scale_milli = (step_milli >= difference) ? s_target_scale_milli :
                                (uint16_t)(s_current_scale_milli - step_milli);
    } else {
        uint16_t difference = (uint16_t)(s_target_scale_milli - s_current_scale_milli);
        s_current_scale_milli = (step_milli >= difference) ? s_target_scale_milli :
                                (uint16_t)(s_current_scale_milli + step_milli);
    }
    if (s_current_scale_milli == s_target_scale_milli) s_fractional_numerator = 0U;
    return old_scale != s_current_scale_milli;
}

static uint32_t RatioRamp_GetScaleMilli(void) { return (uint32_t)s_current_scale_milli; }
static float RatioRamp_GetScale(void) { return (float)s_current_scale_milli / 1000.0f; }

static void RatioRamp_GetRates(uint16_t *down_rate_milli_per_s,
                               uint16_t *up_rate_milli_per_s)
{
    if (down_rate_milli_per_s != 0) *down_rate_milli_per_s = s_down_rate_milli_per_s;
    if (up_rate_milli_per_s != 0) *up_rate_milli_per_s = s_up_rate_milli_per_s;
}

static bool RatioRamp_IsCoasting(void) { return s_coast_active; }
/* USER CODE END PD */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
typedef enum
{
    ENGINE_SPWM = 0,
    ENGINE_SWITCHANGLE,
    ENGINE_DTC
} EngineState_t;

typedef struct
{
    uint16_t pin;
    bool last_state;
    uint32_t last_trigger;
} KeyState_t;

static volatile SysCommand_t g_command = CMD_STOP;
static volatile EngineState_t g_engine_state = ENGINE_SPWM;
static volatile uint32_t g_freq_x10 = 0U;
static uint32_t g_main_service_last_tick;
static volatile bool g_switchangle_enter_pending = false;
static volatile bool g_switchangle_leave_pending = false;
/* Generic signed frequency ramp only: no traction-notch/P/B-level state exists in firmware. */
static VVVF_FrequencyRamp g_frequency_ramp;
static uint32_t g_frequency_rate_last_tick_ms;
static uint32_t g_random_carrier_last_cycles;
static volatile uint16_t g_ratio_gain_x100 = 100U; /* user gain 0.00..2.00 */
static volatile bool g_output_suppressed = false;
/* Zero-Hz PWM hold and power-stage cutoff are different output states. */
static volatile bool g_output_cutoff = true;
static volatile bool g_zero_hold_chm = false;
static uint32_t g_zero_held_phase_q32 = 0U;
static uint8_t g_zero_held_state_mask = 0xFFU;
static volatile bool g_phase_reverse = false; /* false=U-V-W, true=U-W-V */
static KeyState_t g_key_up = {KEY_UP_Pin, true, 0U};
static KeyState_t g_key_down = {KEY_DOWN_Pin, true, 0U};
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void Key_ScanHandler(void);
static void StateMachine_Process(void);
static void Engine_EnterSwitchAngle(const ModulationConfig_t *cfg);
static void Engine_EnterDTC(const ModulationConfig_t *cfg);
static void Engine_LeaveSwitchAngle(const ModulationConfig_t *cfg);
static void Engine_TryLeaveSwitchAngle(void);
static void Engine_ApplySPWM(const ModulationConfig_t *cfg);
static void CycleCounter_Init(void);
static bool App_SetFrequencyX10(uint32_t requested_freq_x10);
static uint32_t App_ElapsedUs(void);
static void App_StopOutput(void);
static void App_EnterZeroFrequencyState(bool reset_phase, bool reset_ramp);
static void App_DisableOutputKeepFrequency(void);
static float App_UserRatioMultiplier(void);
static bool App_RatioControlDisabled(void);
static void App_ApplyRatioControls(void);
static void App_ApplySelectedOutputConfig(void);
static void App_RefreshEffectiveRatio(void);
static void FrequencyRate_UpdateElapsed(void);
static void UART_Protocol_ProcessByte(uint8_t byte);
static bool UART_QueueTelemetry(void);
static void App_UpdateRatioRamp(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
/* Declared before the main-loop state machine, which also honours the pause. */
static bool s_uart_parameter_output_paused;

static void Key_ScanHandler(void)
{
    uint32_t now = HAL_GetTick();
    bool up = (HAL_GPIO_ReadPin(KEY_PORT, KEY_UP_Pin) == KEY_ACTIVE_LEVEL);
    bool dn = (HAL_GPIO_ReadPin(KEY_PORT, KEY_DOWN_Pin) == KEY_ACTIVE_LEVEL);

    if (up != g_key_up.last_state) {
        g_key_up.last_state = up;
        if (up) {
            g_key_up.last_trigger = now;
            g_command = CMD_FREQ_UP_STEP;
        } else if (g_command == CMD_FREQ_UP_STEP) {
            g_command = CMD_KEEP;
        }
    } else if (up && ((now - g_key_up.last_trigger) >= KEY_REPEAT_MS)) {
        g_key_up.last_trigger = now;
        g_command = CMD_FREQ_UP_STEP;
    }

    if (dn != g_key_down.last_state) {
        g_key_down.last_state = dn;
        if (dn) {
            g_key_down.last_trigger = now;
            g_command = CMD_FREQ_DOWN_STEP;
        } else if (g_command == CMD_FREQ_DOWN_STEP) {
            g_command = CMD_KEEP;
        }
    } else if (dn && ((now - g_key_down.last_trigger) >= KEY_REPEAT_MS)) {
        g_key_down.last_trigger = now;
        g_command = CMD_FREQ_DOWN_STEP;
    }
}

static uint32_t App_CoreCyclesFromUs(uint32_t microseconds)
{
    uint64_t core_hz = (uint64_t)TimingClock_CoreHz();
    if (core_hz == 0U) return 0U;
    return (uint32_t)(((uint64_t)microseconds * core_hz + 500000ULL) / 1000000ULL);
}

static uint32_t App_CoreCyclesDiff(uint32_t a, uint32_t b)
{
    return (a > b) ? (a - b) : (b - a);
}

static void Engine_ApplySPWM(const ModulationConfig_t *cfg)
{
    if (cfg == NULL || cfg->mode == MOD_Switchangle || cfg->mode == MOD_DTC) {
        return;
    }

    /* DTC exit is a handover, not a stop: keep the DTC vector asserted and
     * carry its phase/time into the carrier solver. No flux value is consulted. */
    uint32_t dtc_phase = 0U;
    uint32_t dtc_anchor = DWT->CYCCNT;
    uint32_t dtc_hold_cycles = App_CoreCyclesFromUs(1000000U / DTC_CONTROL_HZ);
    uint8_t dtc_state = 0U;
    bool from_dtc = false;
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        from_dtc = DTC_CaptureForHandover(&dtc_phase, &dtc_state, &dtc_anchor);
        DTC_StopHold();
        g_engine_state = ENGINE_SPWM;
        g_output_suppressed = false;
    }

    g_switchangle_enter_pending = false;

    if ((g_engine_state == ENGINE_SWITCHANGLE) && !SwitchAngle_IsRunning() && g_zero_hold_chm) {
        SwitchAngle_Stop();
        g_engine_state = ENGINE_SPWM;
        g_zero_hold_chm = false;
        if (!SPWM_IsRunning()) SPWM_SetPhaseQ32(g_zero_held_phase_q32);
    } else if (g_engine_state == ENGINE_SWITCHANGLE || SwitchAngle_IsRunning()) {
        Engine_LeaveSwitchAngle(cfg);
        return;
    }
    g_switchangle_leave_pending = false;

    /*
     * SPWM 已经运行时，绝不重新初始化 TIM1。
     * 频率/载波/调制方式变化由 SPWM_SetFrequency() 做成硬件更新边界上的
     * pending 配置；这样连续升频不会反复改写 CMS/RCR/CCMR/DIER。
     */
    if (!SPWM_IsRunning()) {
        SPWM_ConfigureBase();
        SPWM_SetFrequency(g_freq_x10, cfg);
        SPWM_ApplyPending();
        if (from_dtc && SPWM_StartFromHandover(dtc_phase, dtc_state, dtc_anchor,
                                               dtc_hold_cycles, g_freq_x10)) {
            g_engine_state = ENGINE_SPWM;
        } else {
            SPWM_Start();
        }
    } else {
        SPWM_SetFrequency(g_freq_x10, cfg);
    }
}

static void Engine_EnterSwitchAngle(const ModulationConfig_t *cfg)
{
    if (cfg == NULL || cfg->mode != MOD_Switchangle) {
        return;
    }

    /* DTC also owns TIM2/TIM1. Capture its phase/vector before CHM takes over;
     * the bridge stays enabled through the COM handover. */
    uint32_t dtc_phase = 0U;
    uint32_t dtc_anchor = DWT->CYCCNT;
    uint8_t dtc_state = 0U;
    bool from_dtc = false;
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        from_dtc = DTC_CaptureForHandover(&dtc_phase, &dtc_state, &dtc_anchor);
        DTC_StopHold();
        g_engine_state = ENGINE_SPWM;
    }

    /* 新目标仍是开关角时取消尚未完成的退出请求。 */
    g_switchangle_leave_pending = false;

    /* 已经处于开关角：只更新目标，不重新启动 TIM1。 */
    if (g_engine_state == ENGINE_SWITCHANGLE && SwitchAngle_IsRunning()) {
        SwitchAngle_SetBankById(cfg->switchangle_bank);
        SwitchAngle_SetTarget(SwitchAngle_M_To_Q16(cfg->modulation_ratio),
                              g_freq_x10);
        return;
    }

    SwitchAngle_SetBankById(cfg->switchangle_bank);
    SwitchAngle_SetTarget(SwitchAngle_M_To_Q16(cfg->modulation_ratio),
                          g_freq_x10);

    if (SPWM_IsRunning()) {
        /* A capture cannot span SPWM and switch-angle engines as one valid cycle. */
        SPWM_SetFundamentalFrequency(g_freq_x10);
        g_switchangle_enter_pending = true;
        return;
    }

    uint32_t phase_q32 = from_dtc ? dtc_phase :
                         (g_zero_hold_chm ? g_zero_held_phase_q32 : 0U);
    uint8_t held = from_dtc ? dtc_state :
                   (g_zero_hold_chm ? g_zero_held_state_mask : 0xFFU);
    uint32_t cycle_anchor = from_dtc ? dtc_anchor : DWT->CYCCNT;
    bool started = SwitchAngle_StartAtPhase(phase_q32, held, cycle_anchor, g_freq_x10);
    if (SwitchAngle_IsRunning()) {
        g_engine_state = ENGINE_SWITCHANGLE;
        g_zero_hold_chm = false;
    } else if (started) {
        g_engine_state = ENGINE_SWITCHANGLE;
        g_zero_hold_chm = false;
    }
}

static void Engine_EnterDTC(const ModulationConfig_t *cfg)
{
    uint32_t phase_q32 = 0U;
    uint32_t cycle_anchor = DWT->CYCCNT;
    uint8_t held_state = 0U;
    bool phase_valid = false;
    uint32_t hold_cycles = App_CoreCyclesFromUs(1000000U / DTC_CONTROL_HZ);

    if (cfg == NULL || cfg->mode != MOD_DTC) return;

    g_switchangle_enter_pending = false;
    g_switchangle_leave_pending = false;

    /* An already-running DTC instance keeps its phase/timebase and only
       updates its command. Do not restart it merely because the state machine
       revisits the same strategy row. */
    if (g_engine_state == ENGINE_DTC && DTC_IsRunning()) {
        DTC_SetCommand(g_freq_x10,
            (uint16_t)(cfg->modulation_ratio * 1000.0f + 0.5f),
            g_phase_reverse, &cfg->dtc);
        return;
    }

    /*
     * Phase-matched transfer from the currently active engine. Capture phase
     * and the instantaneous logical upper-switch state atomically, then stop
     * the old timebase without disabling the bridge outputs. DTC_StartAtPhase
     * projects the captured angle from cycle_anchor to its takeover instant
     * and replaces PWM/CHM compare behavior with forced states in one COM event.
     */
    if (SwitchAngle_IsRunning()) {
        (void)SwitchAngle_GetNextEdgeCoreCycles(&hold_cycles);
        phase_q32 = SwitchAngle_CapturePhaseAndHold(&held_state, &cycle_anchor);
        phase_valid = true;
    } else if (SPWM_IsRunning()) {
        (void)SPWM_GetNextEdgeCoreCycles(&hold_cycles);
        phase_q32 = SPWM_CapturePhaseAndHold(&held_state, &cycle_anchor);
        phase_valid = true;
    } else if (g_zero_hold_chm) {
        phase_q32 = g_zero_held_phase_q32;
        held_state = g_zero_held_state_mask;
        cycle_anchor = DWT->CYCCNT;
        phase_valid = true;
    }

    /* The source engines keep a forward-running base phase and implement
       reverse sequence by swapping V/W. DTC represents reverse sequence as
       a decreasing alpha-beta reference angle, so reflect the captured phase
       about zero before handing it over. This preserves the same physical
       electrical angle, not merely the same unsigned phase counter. */
    if (phase_valid && g_phase_reverse) phase_q32 = 0U - phase_q32;

    DTC_SetCommand(g_freq_x10,
        (uint16_t)(cfg->modulation_ratio * 1000.0f + 0.5f),
        g_phase_reverse, &cfg->dtc);

    if (phase_valid && DTC_StartFromHandover(phase_q32, held_state,
                                             cycle_anchor, hold_cycles)) {
        g_engine_state = ENGINE_DTC;
        g_zero_hold_chm = false;
        g_output_suppressed = false;
        /* No sampler call. DTC currents are telemetry only (the flux loop never
           reads them); the injected sampler is triggered by TIM1_CC4 inside the
           common low-side conduction window and covers DTC exactly as it covers
           every other mode, without any engine-side configuration. DTC reports
           its commutation edges so the ringing window is respected. */
    } else {
        /* Keep failure handling explicit: never claim DTC owns the bridge
           when its frequency/command is outside the supported control range.
           The sampler needs no cleanup: it is unaffected by engine transitions. */
        DTC_Stop();
        g_engine_state = ENGINE_SPWM;
        g_output_suppressed = true;
    }
}

static uint8_t Engine_StateMismatch(uint8_t a, uint8_t b)
{
    uint8_t bits = (uint8_t)(a ^ b);
    return (uint8_t)((bits & 1U) + ((bits >> 1U) & 1U) +
                     ((bits >> 2U) & 1U));
}

static void Engine_TryEnterSwitchAngle(void)
{
    if (!g_switchangle_enter_pending || !SPWM_IsRunning()) return;

    /*
     * 只保留真正与“不能制造额外脉冲”有关的条件：在目标电角度上，
     * 旧 PWM 的三相电平必须与预先构建好的开关角计划一致。
     * 不再检查固定交接时长、最小边沿间隔或人为安全窗口。
     */
    uint32_t phase_q32;
    uint8_t live_state;
    uint32_t cycle_anchor;
    SPWM_GetPhaseAndOutputState(&phase_q32, &live_state, &cycle_anchor);
    if (Engine_StateMismatch(live_state,
            SwitchAngle_GetStateAtPhase(phase_q32)) != 0U) {
        return;
    }

    /* Deterministic dwell alignment: the CHM plan's next edge must land at the
     * same instant as the carrier vector's next edge. No candidate list, no
     * score, no flux threshold; if it does not align yet, keep the carrier. */
    uint32_t carrier_edge_cycles = 0U;
    uint32_t chm_edge_cycles = 0U;
    uint32_t projected_phase = phase_q32 + TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor), g_freq_x10);
    if (!SPWM_GetNextEdgeCoreCycles(&carrier_edge_cycles) ||
        !SwitchAngle_TargetNextEdgeCoreCyclesAtPhase(projected_phase,
                                                     &chm_edge_cycles)) {
        return;
    }
    uint32_t dwell_tolerance = (carrier_edge_cycles < chm_edge_cycles) ?
                               (carrier_edge_cycles / 16U) : (chm_edge_cycles / 16U);
    uint32_t floor_tolerance = App_CoreCyclesFromUs(2U);
    if (dwell_tolerance < floor_tolerance) dwell_tolerance = floor_tolerance;
    if (App_CoreCyclesDiff(carrier_edge_cycles, chm_edge_cycles) > dwell_tolerance) {
        return;
    }

    bool started = SwitchAngle_StartAtPhase(phase_q32, live_state,
                                            cycle_anchor, g_freq_x10);
    if (started && SwitchAngle_IsRunning()) {
        g_engine_state = ENGINE_SWITCHANGLE;
        g_switchangle_enter_pending = false;
        g_switchangle_leave_pending = false;
    }
}

static void Engine_LeaveSwitchAngle(const ModulationConfig_t *cfg)
{
    if (cfg == NULL || cfg->mode == MOD_Switchangle) return;

    /* Do not join a switch-angle capture to the following SPWM handover. */
    SwitchAngle_SetTarget(SwitchAngle_M_To_Q16(cfg->modulation_ratio),
                          g_freq_x10);
    SPWM_PrepareFrequency(g_freq_x10, cfg);
    g_switchangle_leave_pending = true;
}

static void Engine_TryLeaveSwitchAngle(void)
{
    if (!g_switchangle_leave_pending) return;
    if (!SwitchAngle_IsRunning()) return;

    uint8_t held_state = SwitchAngle_GetOutputState();
    uint32_t source_edge_cycles = 0U;
    if (!SwitchAngle_GetNextEdgeCoreCycles(&source_edge_cycles)) return;

    uint32_t cycle_anchor = DWT->CYCCNT;
    uint32_t phase_q32 = SwitchAngle_CapturePhaseAndHold(&held_state, &cycle_anchor);
    bool started = SPWM_StartFromHandover(phase_q32, held_state, cycle_anchor,
                                         source_edge_cycles, g_freq_x10);
    if (started && SPWM_IsRunning()) {
        g_engine_state = ENGINE_SPWM;
        g_switchangle_leave_pending = false;
        g_switchangle_enter_pending = false;
    } else {
        SwitchAngle_ResumeHeld(cycle_anchor);
    }
}

static void StateMachine_Process(void)
{
    /* Ignore local frequency-step events while a parameter table is staged;
       the transaction owns the output/frequency until commit or abort. */
    if (s_uart_parameter_output_paused) {
        g_command = CMD_KEEP;
        return;
    }

    /* Local PCB +/- keys create one frequency-step event, not traction levels. */
    SysCommand_t command = g_command;
    g_command = CMD_KEEP;

    if (command == CMD_KEEP) {
        return;
    }

    uint32_t next_freq = g_freq_x10;

    switch (command) {
        case CMD_FREQ_UP_STEP:
            {
                if (next_freq < APP_FREQ_MAX_X10) {
                    next_freq++;
                }
            }
            break;

        case CMD_FREQ_DOWN_STEP:
            if (next_freq > BASE_FREQ_MIN_X10) {
                next_freq--;
            } else if (next_freq > 0U) {
                next_freq = 0U;
            } else {
                command = CMD_STOP;
            }
            break;

        case CMD_STOP:
            break;

        case CMD_KEEP:
        default:
            break;
    }

    /*
     * 先提交“下一频率”，再决定模式。
     * 因而 30.9 -> 31.0 Hz 这一拍会严格得到 MOD_Switchangle。
     *
     * 最高频率来自 modifiy.c 的用户配置，main.c 不再保存第二份上限。
     */
    if (command == CMD_STOP) {
        App_StopOutput();
        return;
    }
    if (next_freq == 0U) {
        App_EnterZeroFrequencyState(false, true);
        return;
    }

    uint32_t previous_freq = g_freq_x10;
    g_freq_x10 = Modifiy_Select(next_freq);
    /* Local PCB +/- keys set one discrete frequency step and cancel any host ramp. */
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, HAL_GetTick());
    if ((command == CMD_FREQ_UP_STEP) && (g_freq_x10 == previous_freq)) {
        return;
    }
    App_ApplySelectedOutputConfig();

}

/* ---------------------- USART2 text protocol ----------------------------- */
/*
 * Worst-case protocol line is a DTC segment row (full ratio block, optional
 * HFI block, DTCFG), measured at roughly 250 characters;
 * cascade tier and state frames are shorter. 384 leaves ~35% headroom while
 * reclaiming 128 B from each of the two line buffers.
 */
#define UART_PROTOCOL_LINE_SIZE      384U
/* One text row per COMM_PRINT frame. This part carries 20 KB of RAM, so the
   frame buffer stays at 255 payload bytes: a row longer than this can never be
   delivered and is reported instead of being retried until the host times out. */
#define UART_VESC_TEXT_MAX           254U
#define UART_PROTOCOL_FIELD_COUNT    64U
#define UART_PROTOCOL_SEGMENT_COUNT  MODIFIY_PARAMETER_CAPACITY
#define UART_PROTOCOL_CASCADE_TIER_COUNT MODIFIY_CASCADE_TIER_CAPACITY
#define UART_VOFA_SAMPLE_INTERVAL_MS 10U /* default 100 Hz; host can retune it */
#define UART_VOFA_INTERVAL_MIN_MS     1U
#define UART_VOFA_INTERVAL_MAX_MS  1000U
/*
 * Waveform-display schedule from the working baseline: numeric VOFA telemetry
 * stays ON while the binary waveform/flux stream owns the link, throttled to
 * 5 Hz. The main-window numeric fields, the three-phase current scope and the
 * speed model all read those rows; suppressing VOFA entirely during a stream
 * blanks them, while a faster rate competes with the binary stream for 115200
 * baud. The waveform pump reserves TX headroom (WAVESTREAM_TX_RESERVE_BYTES)
 * and sizes each frame to the free TX space, so neither channel starves.
 * When no stream runs, the host-selected period applies.
 */
#define UART_STREAM_TELEMETRY_INTERVAL_MS 100U
/* DTC has no current/bus ADC telemetry; 100 Hz CSV rows are wasteful. */
#define UART_DTC_TELEMETRY_INTERVAL_MS    100U
/* A telemetry row is at most ~64 bytes. Telemetry is skipped only when the TX
   ring cannot take one more frame, instead of the old "> 32 bytes queued"
   test that let a running waveform stream starve it completely. */
#define UART_TELEMETRY_FRAME_MAX      72U
#define UART_PROTOCOL_FREQ_SCALE     10L
#define UART_PROTOCOL_RATIO_SCALE    1000000L
#define UART_PROTOCOL_EXP_SCALE      1000L
#define UART_PROTOCOL_RATIO_MAX      MODIFIY_RATIO_WIRE_MAX_SCALED
/* 20000 Hz fundamental in 0.1-Hz units. */
#define UART_PROTOCOL_FREQ_MAX       ((long)APP_FREQ_MAX_X10)
/* 100000 Hz carrier / random-carrier amplitude ceiling, 0.1-Hz units. */
#define UART_PROTOCOL_CARRIER_MAX    ((long)APP_CARRIER_MAX_X10)
#define UART_PROTOCOL_RANDOM_AMP_MAX ((long)APP_RANDOM_AMP_MAX_X10)
/* Random-carrier interval is carried in microseconds (0.05 ms .. 65.535 s). */
#define UART_PROTOCOL_RANDOM_INTERVAL_MIN_US ((long)APP_RANDOM_INTERVAL_MIN_US)
#define UART_PROTOCOL_RANDOM_INTERVAL_MAX_US ((long)APP_RANDOM_INTERVAL_MAX_US)
/*
 * Link self-healing timeouts.
 *
 * UART_LINE_IDLE_TIMEOUT_MS: a command line whose terminator never arrived
 * (lost to a RX overrun, a Bluetooth SPP glitch, or a half-duplex host that
 * died mid-line) used to stay in the receive buffer forever. Because
 * s_uart_command_in_progress was already true, the parameter dump service and
 * the numeric telemetry were gated off permanently and every following command
 * was appended to the stale fragment until the 384-byte limit finally
 * produced ERR,LINE_TOO_LONG. Several uploads in a row then failed, which is
 * what "the parameters only go through after a reconnect" looks like from the
 * host. An idle gap longer than this discards the fragment and re-arms the
 * parser. 250 ms is far above the ~22 ms a worst-case row takes to arrive.
 *
 * UART_PARAM_TRANSACTION_TIMEOUT_MS: an abandoned PARAM,BEGIN locked
 * s_uart_dual_transaction_active forever, so every later upload was answered
 * with ERR,PARAM,TRANSACTION_ACTIVE and the only cure was a reset. A host that
 * stops feeding the transaction now gets it dropped automatically.
 */
#define UART_LINE_IDLE_TIMEOUT_MS           250U
#define UART_PARAM_TRANSACTION_TIMEOUT_MS   8000U

static char s_uart_line[UART_PROTOCOL_LINE_SIZE];
static uint16_t s_uart_line_length;
/*
 * One shared 256-byte frame buffer for every outgoing row.
 *
 * These rows used to be stack arrays (256 B in UART_QueueLineWithTimeout(),
 * 200 B in UART_QueueFormat(), 256 B in UART_HandleGetParameterGroup(), ...).
 * Their sum exceeded the 1 KB stack reserved by the linker script, so any
 * incoming command pushed the main-loop stack past _estack and the firmware
 * died in HardFault - which looks exactly like "the MCU stopped answering on
 * the serial port". Only the foreground loop builds rows, and a row is always
 * finished before the next one is started, so a single shared buffer is safe.
 * It must NOT be s_uart_line: UART_HandleCommand() still points its parsed
 * field pointers into the receive buffer while replies are being formatted.
 */
static char s_uart_tx_frame[UART_PROTOCOL_LINE_SIZE];
static bool s_uart_line_overflow;
static bool s_uart_vofa_stream_enabled;
static uint32_t s_uart_vofa_last_tick;
static uint32_t s_uart_vofa_interval_ms = UART_VOFA_SAMPLE_INTERVAL_MS;
/* Only one direction is staged at a time. This removes 2.3 KiB of duplicated
 * packed SRAM tables while retaining up to 24 parent rows and 24 cascade rows
 * per direction. The inverter output is stopped during the multi-step upload. */
static ModifiyPackedParameter_t s_uart_staged_parameters[UART_PROTOCOL_SEGMENT_COUNT];
static ModifiyPackedCascadeTier_t s_uart_staged_tiers[UART_PROTOCOL_CASCADE_TIER_COUNT];
static uint16_t s_uart_expected_acceleration_tier_count;
static uint16_t s_uart_expected_deceleration_tier_count;
static uint16_t s_uart_expected_acceleration_count;
static uint16_t s_uart_expected_deceleration_count;
static uint32_t s_uart_staged_segment_mask;
static uint32_t s_uart_staged_tier_mask;
static volatile bool s_uart_command_in_progress;
static uint32_t s_uart_line_last_rx_tick;
static uint32_t s_uart_transaction_last_tick;
static bool s_uart_dual_transaction_active;
/* Protocol is VESC-only. The line buffer is retained as the VESC RX assembly
 * buffer and for the command parser reached through COMM_TERMINAL_CMD. */
/* Protocol lines that cannot fit the 256-byte TX ring are deferred here.
   USART2 drains TX from its IRQ, so blocking the foreground with HAL_Delay
   while waiting for room only starved the waveform pump and RX handling. */
#define UART_PENDING_REPLY_SIZE 256U
#define UART_PENDING_REPLY_MASK (UART_PENDING_REPLY_SIZE - 1U)
static uint8_t s_uart_pending[UART_PENDING_REPLY_SIZE];
static uint16_t s_uart_pending_head;
static uint16_t s_uart_pending_tail;
static uint16_t s_uart_pending_count;
static bool s_uart_same_direction_strategy;
static char s_uart_stage_group;
static bool s_uart_acceleration_group_committed;
static bool s_uart_deceleration_group_committed;
static bool s_uart_transaction_has_applied_group;
static uint32_t s_uart_saved_freq_x10;
static int32_t s_uart_saved_freq_rate_x10_s;
static bool s_uart_saved_output_cutoff;


static uint32_t UART_CountMask(uint16_t count)
{
    if (count >= 32U) return UINT32_MAX;
    if (count == 0U) return 0U;
    return ((uint32_t)1U << count) - 1U;
}

/* Local population count. The only call site checks cascade tier ordering, and
   the mask never carries more than MODIFIY_CASCADE_TIER_CAPACITY bits, so this
   loop is faster in practice than linking __popcountsi2 out of libgcc. */
static uint16_t UART_PopCount32(uint32_t mask)
{
    uint16_t count = 0U;
    while (mask != 0U) {
        mask &= mask - 1U;
        count++;
    }
    return count;
}

/* Tiny decimal formatter: avoid pulling newlib printf/vsnprintf into 64-KiB flash. */
static bool UART_PutChar(char *buffer, size_t capacity, size_t *position, char ch)
{
    if (*position + 1U >= capacity) return false;
    buffer[(*position)++] = ch;
    buffer[*position] = '\0';
    return true;
}

static bool UART_PutText(char *buffer, size_t capacity, size_t *position,
                         const char *text)
{
    if (text == NULL) text = "(null)";
    while (*text != '\0') {
        if (!UART_PutChar(buffer, capacity, position, *text++)) return false;
    }
    return true;
}

static bool UART_PutUnsigned(char *buffer, size_t capacity, size_t *position,
                             unsigned long value)
{
    char digits[10U * sizeof(unsigned long) + 1U];
    size_t n = 0U;
    do {
        digits[n++] = (char)('0' + (value % 10UL));
        value /= 10UL;
    } while (value != 0UL && n < sizeof(digits));
    while (n > 0U) {
        if (!UART_PutChar(buffer, capacity, position, digits[--n])) return false;
    }
    return true;
}

static bool UART_PutSigned(char *buffer, size_t capacity, size_t *position, long value)
{
    unsigned long magnitude;
    if (value < 0L) {
        if (!UART_PutChar(buffer, capacity, position, '-')) return false;
        magnitude = (unsigned long)(-(value + 1L)) + 1UL;
    } else {
        magnitude = (unsigned long)value;
    }
    return UART_PutUnsigned(buffer, capacity, position, magnitude);
}

static bool UART_VFormat(char *buffer, size_t capacity, size_t *position,
                         const char *format, va_list args)
{
    if (buffer == NULL || capacity == 0U || position == NULL || format == NULL ||
        *position >= capacity) return false;
    buffer[*position] = '\0';
    while (*format != '\0') {
        if (*format != '%') {
            if (!UART_PutChar(buffer, capacity, position, *format++)) return false;
            continue;
        }
        format++;
        if (*format == '%') {
            if (!UART_PutChar(buffer, capacity, position, '%')) return false;
            format++;
        } else {
            bool is_long = false;
            char conversion;
            if (*format == 'l') { is_long = true; format++; }
            conversion = *format++;
            if (conversion == 's' && !is_long) {
                if (!UART_PutText(buffer, capacity, position, va_arg(args, const char *))) return false;
            } else if (conversion == 'u') {
                unsigned long value = is_long ? va_arg(args, unsigned long) : (unsigned long)va_arg(args, unsigned int);
                if (!UART_PutUnsigned(buffer, capacity, position, value)) return false;
            } else if (conversion == 'd') {
                long value = is_long ? va_arg(args, long) : (long)va_arg(args, int);
                if (!UART_PutSigned(buffer, capacity, position, value)) return false;
            } else {
                return false;
            }
        }
    }
    return true;
}

/* Queue complete protocol lines without enlarging the 256-byte TX ring. A full
 * ring used to park the foreground loop here for up to 120 ms (HAL_Delay(1) in
 * a spin), stalling the waveform pump and producing the ~48 ms frame-arrival
 * spikes seen as a "jumping" trace. Deferred bytes are drained by
 * UART_PollPendingReplies() on each main-loop pass instead, and only a short
 * control acknowledgement is allowed a bounded wait (see UART_ReplyWrite) so it
 * can never be silently dropped when the FIFO is momentarily full. */
static bool UART_PendingAppend(const uint8_t *data, uint16_t length)
{
    uint16_t i;
    if ((uint32_t)s_uart_pending_count + length > UART_PENDING_REPLY_SIZE) return false;
    for (i = 0U; i < length; ++i) {
        s_uart_pending[s_uart_pending_head & UART_PENDING_REPLY_MASK] = data[i];
        s_uart_pending_head = (uint16_t)(s_uart_pending_head + 1U);
    }
    s_uart_pending_count = (uint16_t)(s_uart_pending_count + length);
    return true;
}

/* True while a command reply is still waiting for room in the TX ring.
 * uart_wave_stream.c uses this to stop emitting waveform frames outright: a
 * reply that only has "reserve" to look forward to can still be delayed by the
 * frames already queued ahead of it, and control latency is what the operator
 * feels. Defined as a real function (not a macro) so the stream module does not
 * need access to the deferred-reply state. */
bool UART_ControlReplyPending(void)
{
    return (s_uart_pending_count != 0U);
}

/* Called before telemetry and waveform frames, so replies win the free bytes. */
static void UART_PollPendingReplies(void)
{
    uint16_t free_bytes = USART2_GetTxFreeBytes();
    while ((s_uart_pending_count != 0U) && (free_bytes != 0U)) {
        const uint16_t index = (uint16_t)(s_uart_pending_tail & UART_PENDING_REPLY_MASK);
        uint16_t chunk = s_uart_pending_count;
        const uint16_t room = (uint16_t)(UART_PENDING_REPLY_SIZE - index);
        if (chunk > room) chunk = room;
        if (chunk > free_bytes) chunk = free_bytes;
        if (!USART2_QueueWrite(&s_uart_pending[index], chunk)) break;
        s_uart_pending_tail = (uint16_t)(s_uart_pending_tail + chunk);
        s_uart_pending_count = (uint16_t)(s_uart_pending_count - chunk);
        free_bytes = (uint16_t)(free_bytes - chunk);
    }
}

static bool UART_ReplyWrite(const uint8_t *data, uint16_t length)
{
    const uint32_t start = HAL_GetTick();
    /* Only short lines (control acknowledgements) are allowed to wait. A long
       parameter row is retried by its dump service on the next pass, and
       spinning for it here would stop the RX parser long enough for the 512-byte
       input ring to overflow at high baud rates. */
    const uint32_t wait_ms = (length <= 64U) ? 4U : 0U;

    for (;;) {
        /* Drain the deferred FIFO into the ring first. A parameter row (up to
           261 bytes on the wire) can never fit a 256-byte FIFO that still holds
           a tail, and the old ordering then rejected it outright even though the
           TX ring was empty - the dump saw a failure, aborted, and the host
           reported a timeout with zero rows and no error line. */
        if (s_uart_pending_count != 0U) UART_PollPendingReplies();

        /* A non-empty FIFO keeps wire order: newer replies must not overtake it.
           Reordering a control ACK ahead of a pending parameter row would also
           desynchronise the host, whose dump loop matches rows by prefix. */
        if (s_uart_pending_count == 0U) {
            if (USART2_QueueWrite(data, length)) return true;
        } else if (UART_PendingAppend(data, length)) {
            return true;
        }

        /* Both stores are full; they only drain onto the wire. Wait a bounded
           time instead of dropping the line. A dropped acknowledgement looked
           to the operator like a dead button, and for a control command it left
           the host blocked for its whole response timeout even though the
           command had been executed. 8 ms is well under one control timeout and
           is only ever spent when a 250-byte parameter row and the reply FIFO
           are both saturated. */
        if (wait_ms == 0U) return false;
        if ((uint32_t)(HAL_GetTick() - start) >= wait_ms) return false;
        UART_PollPendingReplies();
    }
}

static bool UART_QueueLineWithTimeout(const char *line, uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (line == NULL) return false;
    /* One line, one COMM_PRINT frame. The old raw-CRLF path let text cross a
     * VESC packet boundary and desynchronise a binary-only host. */
    return Vesc_SendPrintRaw((const uint8_t *)line, (uint16_t)strlen(line));
}

static bool UART_QueueLine(const char *line)
{
    return UART_QueueLineWithTimeout(line, 120U);
}

/* Longer timeout retained for parameter-table rows and transactional reads. */
static bool UART_QueueLineWait(const char *line, uint32_t timeout_ms)
{
    return UART_QueueLineWithTimeout(line, timeout_ms);
}

static bool UART_QueueFormat(const char *format, ...)
{
    /* Shared frame buffer, see s_uart_tx_frame: the 200-byte stack array here
       was one of the contributors to the stack overflow. */
    char *line = s_uart_tx_frame;
    size_t position = 0U;
    bool ok;
    va_list args;
    va_start(args, format);
    ok = UART_VFormat(line, sizeof(s_uart_tx_frame), &position, format, args);
    va_end(args);
    if (!ok) return false;
    return UART_QueueLine(line);
}

static int32_t UART_ScaleFloat(float value, int32_t scale)
{
    float scaled = value * (float)scale;
    if (scaled >= 0.0f) {
        scaled += 0.5f;
    } else {
        scaled -= 0.5f;
    }
    if (scaled > 2147483000.0f) return INT32_MAX;
    if (scaled < -2147483000.0f) return INT32_MIN;
    return (int32_t)scaled;
}

static bool UART_ParseLong(const char *token, long minimum, long maximum, long *value)
{
    const char *p = token;
    bool negative = false;
    unsigned long magnitude = 0UL;
    unsigned long limit;
    long parsed;
    if (p == NULL || *p == '\0' || value == NULL) return false;
    if (*p == '-') { negative = true; p++; }
    else if (*p == '+') { p++; }
    if (*p == '\0') return false;
    limit = negative ? ((unsigned long)LONG_MAX + 1UL) : (unsigned long)LONG_MAX;
    for (; *p != '\0'; ++p) {
        unsigned long digit;
        if (*p < '0' || *p > '9') return false;
        digit = (unsigned long)(*p - '0');
        if (magnitude > (limit - digit) / 10UL) return false;
        magnitude = magnitude * 10UL + digit;
    }
    if (negative) {
        parsed = (magnitude == ((unsigned long)LONG_MAX + 1UL)) ? LONG_MIN : -(long)magnitude;
    } else {
        parsed = (long)magnitude;
    }
    if (parsed < minimum || parsed > maximum) return false;
    *value = parsed;
    return true;
}

static size_t UART_SplitFields(char *line, char *fields[], size_t field_capacity)
{
    size_t count = 0U;
    char *p;
    if (line == NULL || fields == NULL || field_capacity == 0U) return field_capacity + 1U;
    fields[count++] = line;
    for (p = line; *p != '\0'; ++p) {
        if (*p == ',') {
            *p = '\0';
            if (count >= field_capacity) return field_capacity + 1U;
            fields[count++] = p + 1;
        }
    }
    return count;
}

static bool UART_ParseRatio(char *fields[], size_t count, size_t *position,
                            ModifiyParameter_t *parameter)
{
    long value;
    if (*position >= count) return false;

    if (strcmp(fields[*position], "FIXED") == 0) {
        long fixed_m, limit_m;
        (*position)++;
        if (count - *position < 3U ||
            !UART_ParseLong(fields[*position], 0L, UART_PROTOCOL_RATIO_MAX, &fixed_m) ||
            !UART_ParseLong(fields[*position + 1U], 0L, UART_PROTOCOL_RATIO_MAX, &limit_m)) {
            return false;
        }
        parameter->ratio_mode = MOD_RATIO_FIXED;
        parameter->modulation_ratio = (float)fixed_m / (float)UART_PROTOCOL_RATIO_SCALE;
        parameter->modulation_ratio_start = parameter->modulation_ratio;
        parameter->modulation_ratio_end = parameter->modulation_ratio;
        parameter->modulation_ratio_exponent = 1.0f;
        parameter->modulation_ratio_limit = (float)limit_m / (float)UART_PROTOCOL_RATIO_SCALE;
        (*position) += 2U;
    } else if (strcmp(fields[*position], "AUTO") == 0) {
        long start_m, end_m, exponent, limit_m;
        (*position)++;
        if (count - *position < 4U ||
            !UART_ParseLong(fields[*position], 0L, UART_PROTOCOL_RATIO_MAX, &start_m) ||
            !UART_ParseLong(fields[*position + 1U], 0L, UART_PROTOCOL_RATIO_MAX, &end_m) ||
            !UART_ParseLong(fields[*position + 2U], 1L, 100000L, &exponent) ||
            !UART_ParseLong(fields[*position + 3U], 0L, UART_PROTOCOL_RATIO_MAX, &limit_m)) {
            return false;
        }
        parameter->ratio_mode = MOD_RATIO_AUTO;
        parameter->modulation_ratio = (float)start_m / (float)UART_PROTOCOL_RATIO_SCALE;
        parameter->modulation_ratio_start = (float)start_m / (float)UART_PROTOCOL_RATIO_SCALE;
        parameter->modulation_ratio_end = (float)end_m / (float)UART_PROTOCOL_RATIO_SCALE;
        parameter->modulation_ratio_exponent = (float)exponent / (float)UART_PROTOCOL_EXP_SCALE;
        parameter->modulation_ratio_limit = (float)limit_m / (float)UART_PROTOCOL_RATIO_SCALE;
        *position += 4U;
    } else {
        return false;
    }

    if (*position >= count ||
        !UART_ParseLong(fields[*position], -UART_PROTOCOL_RATIO_MAX,
                        UART_PROTOCOL_RATIO_MAX, &value)) {
        return false;
    }
    parameter->modulation_ratio_compensation =
        (float)value / (float)UART_PROTOCOL_RATIO_SCALE;
    (*position)++;
    return true;
}

/* 调制比块的首字段只可能是 FIXED / AUTO；方波斩波块用 ASYNC / SYNC，
   两组词元不重叠，因此"有无斩波块"可以一眼判定，不需要回溯。 */
static bool UART_IsRatioModeToken(const char *token)
{
    return (token != NULL) &&
        ((strcmp(token, "FIXED") == 0) || (strcmp(token, "AUTO") == 0));
}

/* 方波 ASYNC 斩波块有两种长度：ASYNC,<hz> 与 ASYNC,<start>,<end>,<exp>。
   第二个字段是不是纯数字，就是这两种形式的唯一区别（恒定形式的后面
   跟调制比块或行尾，都不会是数字）。 */
static bool UART_IsNumberToken(const char *token)
{
    if (token == NULL || *token == '\0') return false;
    const char *p = token;
    bool digit = false;
    if (*p == '+' || *p == '-') p++;
    while (*p != '\0') {
        if (*p < '0' || *p > '9') return false;
        digit = true;
        p++;
    }
    return digit;
}

static bool UART_ParseModeToken(const char *token, ModMode_t *mode)
{
    if (token == NULL || mode == NULL) return false;
    if (strcmp(token, "ASYNC") == 0) *mode = MOD_ASYN;
    else if (strcmp(token, "SYNC") == 0) *mode = MOD_SYNC;
    else if (strcmp(token, "SQUARE") == 0) *mode = MOD_SQUARE;
    else if (strcmp(token, "CHM") == 0) *mode = MOD_Switchangle;
    else if (strcmp(token, "DTC") == 0) *mode = MOD_DTC;
    else return false;
    return true;
}

static bool UART_AppendFormat(char *buffer, size_t capacity, size_t *position,
                                 const char *format, ...);

static bool UART_ParseHfiSettings(char *fields[], size_t count, size_t *position,
                                  bool *enabled, float *frequency_hz, float *amplitude,
                                  bool *harmonic_proportional, bool *amplitude_proportional)
{
    long en, frequency_x10, amplitude_x1e6, harmonic, amplitude_ratio;
    if (position == NULL || enabled == NULL || frequency_hz == NULL || amplitude == NULL ||
        harmonic_proportional == NULL || amplitude_proportional == NULL) return false;
    if (*position >= count) {
        *enabled = false; *frequency_hz = 350.0f; *amplitude = 0.2f;
        *harmonic_proportional = false; *amplitude_proportional = false;
        return true; /* Backward-compatible row from older upper-computer versions. */
    }
    if (strcmp(fields[*position], "HFI") != 0 || count - *position < 6U) return false;
    (*position)++;
    if (!UART_ParseLong(fields[*position], 0L, 1L, &en) ||
        !UART_ParseLong(fields[*position + 1U], -10000000L, 10000000L, &frequency_x10) ||
        !UART_ParseLong(fields[*position + 2U], -10000000L, 10000000L, &amplitude_x1e6) ||
        !UART_ParseLong(fields[*position + 3U], 0L, 1L, &harmonic) ||
        !UART_ParseLong(fields[*position + 4U], 0L, 1L, &amplitude_ratio)) return false;
    *enabled = en == 1L;
    *frequency_hz = (float)frequency_x10 / 10.0f;
    *amplitude = (float)amplitude_x1e6 / 1000000.0f;
    *harmonic_proportional = harmonic == 1L;
    *amplitude_proportional = amplitude_ratio == 1L;
    *position += 5U;
    return true;
}

static bool UART_AppendHfiSettings(char *line, size_t cap, size_t *position,
                                  bool enabled, float frequency_hz, float amplitude,
                                  bool harmonic_proportional, bool amplitude_proportional)
{
    return UART_AppendFormat(line, cap, position, ",HFI,%u,%ld,%ld,%u,%u",
        enabled ? 1U : 0U,
        (long)UART_ScaleFloat(frequency_hz, 10),
        (long)UART_ScaleFloat(amplitude, 1000000),
        harmonic_proportional ? 1U : 0U, amplitude_proportional ? 1U : 0U);
}

/* DTCFG column -> DTCConfig_t.ref[] index; 0xFF marks a non-parameter column
   (source, width, option bits, delay mode, prewarm). Shared by parse + echo so
   the 19-column wire table exists exactly once. */
static const uint8_t dtc_col_param[19] = {
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, DTC_P_DELAY_MS,
    0xFFU, DTC_P_CURVE_Y1, DTC_P_CURVE_Y2, DTC_P_CURVE_EXP,
    0xFFU, DTC_P_MPOW_A, DTC_P_MPOW_X1, DTC_P_MPOW_X2,
    DTC_P_MPOW_Y1, DTC_P_MPOW_Y2, 0xFFU};
/* Option-bit map indexed by DTCFG column; 0 marks a non-flag column. Sharing
   one 19-entry table between parse and echo removes both 7-entry tables and
   one extra loop. */
static const uint8_t dtc_flag_bit[19] = {
    0U, 0U, DTC_CFG_SMOOTHING, DTC_CFG_LOW_PASS, DTC_CFG_SAMPLE_HOLD,
    DTC_CFG_VARIABLE_DELAY, 0U, 0U, DTC_CFG_CURVE_ENABLE, 0U, 0U, 0U,
    DTC_CFG_MPOW_ENABLE, 0U, 0U, 0U, 0U, 0U, DTC_CFG_PREWARM};
/* Minima all fit in a byte; column 1 (width) alone needs the wide 1e8 upper
   bound, so maxima stay 16-bit. */
static const uint8_t dtc_min8[19] = {0U, 1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
                                     0U, 50U, 0U, 50U, 0U, 1U, 0U, 0U, 0U};
static const uint16_t dtc_max16[19] = {1U, 0U, 1U, 1U, 1U, 1U, 3U, 600U,
                                       1U, 65535U, 65535U, 8000U, 1U, 8000U,
                                       2000U, 2000U, 65535U, 65535U, 1U};
/* Optional DTCGEONORM tail: [4] K, [5] lowpass ms, [6] updates/s, [7] mode. */
static const uint8_t dtc_ext_min[4] = {1U, 0U, 1U, 0U};
static const uint16_t dtc_ext_max[4] = {0U, 600U, 100U, 2U};

static bool UART_ParseDtcConfig(char *fields[], size_t count, size_t *position,
                                  DTCConfig_t *config)
{
    /* All 19 DTCFG columns are real REF settings. They are validated here and
       stored in DTCConfig_t; dtc.c consumes each of them in the loop-width
       scheduler. Nothing is silently discarded any more. */
    long v[19];
    uint8_t options = 0U;
    if (fields == NULL || position == NULL || config == NULL) return false;
    Modifiy_GetDefaultDtcConfig(config);
    if (*position >= count || strcmp(fields[*position], "DTCFG") != 0) {
        return true; /* Backward-compatible DTC rows from older hosts. */
    }
    if (count - *position < 20U) return false;
    (*position)++;
    for (uint8_t i = 0U; i < 19U; ++i) {
        long hi = (i == 1U) ? 100000000L : (long)dtc_max16[i];
        if (!UART_ParseLong(fields[*position + i], (long)dtc_min8[i], hi, &v[i]))
            return false;
        if (dtc_col_param[i] != 0xFFU)
            config->ref[dtc_col_param[i]] = (uint16_t)v[i];
        if (dtc_flag_bit[i] != 0U && v[i] != 0L) options |= dtc_flag_bit[i];
    }
    if (v[15] <= v[14]) return false; /* M-power X2 must exceed X1. */
    config->flags = (uint8_t)(options |
                    (config->flags & DTC_CFG_RATIO_LIMIT_1F));
    config->source = (DTCLoopWidthSource_t)v[0];
    config->loop_width_us_x1000 = (uint32_t)v[1];
    config->delay_mode = (uint8_t)v[6];
    *position += 19U;

    /* Geometry extension, dimensionless x1000 radius. Legacy DTCGEO rows
       (0.1-mWb ticks) are migrated by the host editor before upload; the
       stored packed-record migration in modifiy.c is kept separately.
       Optional trailing field (old hosts stop after the radius):
         [3] shape = edges*2 + options, where edges is 0 (AUTO) or an actual
             12c+6 count (6/18/30/42/54/66 ...) and options bit0 enables the
             REF 1/f modulation-ratio limit.
       Counts above the compiled DTC_MAX_FOLDS are clamped to the largest
       build-supported shape, so hosts can extend the family without a
       firmware protocol change. Keeping the field optional preserves rows
       written by earlier hosts. */
    if (*position < count && strcmp(fields[*position], "DTCGEONORM") == 0) {
        long fold_mdeg, radius_encoded;
        if (count - *position < 3U ||
            !UART_ParseLong(fields[*position + 1U], 1000L, 20000L, &fold_mdeg) ||
            !UART_ParseLong(fields[*position + 2U], 1L, 4000L, &radius_encoded)) {
            return false;
        }
        config->fold_angle_mdeg = (uint16_t)fold_mdeg;
        config->flux_radius_norm_x1000 = (uint16_t)radius_encoded;
        config->geometry_version = DTC_GEOM_CODE(1U); /* legacy default: 18 */
        *position += 3U;
        if (count - *position >= 1U) {
            long shape;
            long edges;
            /* Every host appends an HFI group after the segment payload, so a
               non-numeric token here is the HFI tag (or a legacy 3-field row),
               not a shape value. Keep the geometry already parsed and let the
               caller consume the remaining HFI fields. This also leaves the
               default "1/f limit OFF / 18 edges" behaviour untouched. */
            if (!UART_ParseLong(fields[*position], 0L, 65535L, &shape)) {
                return true;
            }
            edges = shape >> 1;
            if (edges == (long)DTC_EDGES_AUTO) {
                config->geometry_version = DTC_GEOM_CODE_AUTO();
            } else if (edges >= 6L && ((edges - 6L) % 12L) == 0L) {
                long folds = (edges - 6L) / 12L;
                if (folds > (long)DTC_MAX_FOLDS) folds = (long)DTC_MAX_FOLDS;
                config->geometry_version = DTC_GEOM_CODE((uint8_t)folds);
            }
            if ((shape & 1L) != 0L) config->flags |= DTC_CFG_RATIO_LIMIT_1F;
            else config->flags &= (uint8_t)~DTC_CFG_RATIO_LIMIT_1F;
            *position += 1U;
            /* Optional tail, in order: [4] host-settable 1/f clamp numerator
               K, [5] lowpass ms, [6] updates/s, [7] geometry mode. Old hosts
               stop after shape; a non-numeric tag (the HFI group) ends the
               extension and the DTC_CONFIG_DEFAULT values stay in effect. */
            long ext[4] = {
                (long)config->flux_track_limit_milli_x10,
                (long)config->lowpass_ms,
                (long)config->updates_per_second,
                (long)config->geometry_mode};
            for (uint8_t i = 0U; i < 4U; ++i) {
                long hi = (i == 0U) ? 100000000L : (long)dtc_ext_max[i];
                if (count - *position < 1U ||
                    !UART_ParseLong(fields[*position], (long)dtc_ext_min[i],
                                    hi, &ext[i])) break;
                *position += 1U;
            }
            config->flux_track_limit_milli_x10 = (uint32_t)ext[0];
            config->lowpass_ms = (uint16_t)ext[1];
            config->updates_per_second = (uint16_t)ext[2];
            config->geometry_mode = (uint8_t)ext[3];
        }
    }
    return true;
}

/* 可选的随机载波块：,<enabled>[,<amp_x10>,<interval_us>]，与异步调制同格式。
   直接跟 HFI 或行尾表示"不启用"，便于手写参数行。 */
static bool UART_ParseRandomCarrier(char *fields[], size_t count, size_t *position,
                                    ModifiyParameter_t *parameter)
{
    long rnd, amp, interval;
    if (*position >= count || strcmp(fields[*position], "HFI") == 0) return true;
    if (!UART_ParseLong(fields[*position], 0L, 1L, &rnd)) return false;
    (*position)++;
    parameter->random_carrier_enabled = (rnd == 1L);
    if (!parameter->random_carrier_enabled) return true;
    if (count - *position < 2U ||
        !UART_ParseLong(fields[*position], 0L, UART_PROTOCOL_RANDOM_AMP_MAX, &amp) ||
        !UART_ParseLong(fields[*position + 1U], UART_PROTOCOL_RANDOM_INTERVAL_MIN_US,
                        UART_PROTOCOL_RANDOM_INTERVAL_MAX_US, &interval)) return false;
    parameter->random_carrier_amplitude_hz = (float)amp / 10.0f;
    parameter->random_carrier_interval_us = (uint32_t)interval;
    *position += 2U;
    return true;
}

static bool UART_ParseSegment(char *fields[], size_t count,
                              ModifiyParameter_t *parameter, uint16_t expected_index)
{
    long index, fs_x10, fe_x10;
    size_t pos = 7U;
    const char *mode;
    if (count < 7U || strcmp(fields[0],"PARAM") != 0 || strcmp(fields[1],"SEG") != 0 ||
        (strcmp(fields[2],"A") != 0 && strcmp(fields[2],"D") != 0) ||
        !UART_ParseLong(fields[3],0L,(long)UART_PROTOCOL_SEGMENT_COUNT-1L,&index) ||
        (uint16_t)index != expected_index ||
        !UART_ParseLong(fields[5],0L,UART_PROTOCOL_FREQ_MAX,&fs_x10) ||
        !UART_ParseLong(fields[6],0L,UART_PROTOCOL_FREQ_MAX,&fe_x10) || fe_x10 <= fs_x10) return false;
    memset(parameter,0,sizeof(*parameter));
    Modifiy_GetDefaultDtcConfig(&parameter->dtc);
    parameter->freq_start_hz=(float)fs_x10/(float)UART_PROTOCOL_FREQ_SCALE;
    parameter->freq_end_hz=(float)fe_x10/(float)UART_PROTOCOL_FREQ_SCALE;
    parameter->carrier_seg_freq_start_hz=parameter->freq_start_hz;
    parameter->carrier_seg_freq_end_hz=parameter->freq_end_hz;
    parameter->carrier_slope_exponent=1.0f; parameter->modulation_ratio_exponent=1.0f;
    parameter->modulation_ratio_limit=MODIFIY_RATIO_WIRE_MAX;
    parameter->random_carrier_interval_us=MODIFIY_RANDOM_INTERVAL_DEFAULT_US;
    parameter->waveform=MOD_WAVEFORM_SPWM; parameter->ratio_mode=MOD_RATIO_AUTO;
    parameter->switchangle_bank=MODIFIY_SWITCHANGLE_AUTO_BANK; parameter->sync_carrier_ratio=15U;
    parameter->high_frequency_injection_enabled=false; parameter->hfi_frequency_hz=350.0f;
    parameter->hfi_amplitude=0.2f; parameter->hfi_harmonic_proportional=false;
    parameter->hfi_amplitude_proportional=false;
    mode=fields[4];
    if (strcmp(mode,"ASYNC")==0) {
        long cs,ce,exp,wave,random_enabled;
        if (pos>=count) return false;
        if (strcmp(fields[pos],"FIXED")==0) {
            pos++; if(pos>=count || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs)) return false;
            ce=cs; parameter->carrier_auto_enabled=false; pos++;
        } else if (strcmp(fields[pos],"AUTO")==0) {
            pos++; if(count-pos<3U || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs) ||
                !UART_ParseLong(fields[pos+1U],1L,UART_PROTOCOL_CARRIER_MAX,&ce) || !UART_ParseLong(fields[pos+2U],1L,100000L,&exp)) return false;
            parameter->carrier_auto_enabled=true; parameter->carrier_slope_exponent=(float)exp/(float)UART_PROTOCOL_EXP_SCALE; pos+=3U;
        } else return false;
        parameter->carrier_seg_carrier_start_hz=(float)cs/10.0f; parameter->carrier_seg_carrier_end_hz=(float)ce/10.0f;
        if(pos>=count || !UART_ParseLong(fields[pos],0L,7L,&wave)) return false;
        parameter->waveform=(ModulationWaveform_t)wave; pos++;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
        if(pos>=count || !UART_ParseLong(fields[pos],0L,1L,&random_enabled)) return false;
        parameter->random_carrier_enabled=(random_enabled==1L); pos++;
        if(parameter->random_carrier_enabled) {
            long amp,interval;
            if(count-pos<2U || !UART_ParseLong(fields[pos],0L,UART_PROTOCOL_RANDOM_AMP_MAX,&amp) ||
               !UART_ParseLong(fields[pos+1U],UART_PROTOCOL_RANDOM_INTERVAL_MIN_US,
                               UART_PROTOCOL_RANDOM_INTERVAL_MAX_US,&interval)) return false;
            parameter->random_carrier_amplitude_hz=(float)amp/10.0f;
            parameter->random_carrier_interval_us=(uint32_t)interval; pos+=2U;
        }
        parameter->mode=MOD_ASYN;
    } else if(strcmp(mode,"SYNC")==0) {
        long ratio,wave; if(count-pos<2U || !UART_ParseLong(fields[pos],2L,65535L,&ratio) || !UART_ParseLong(fields[pos+1U],0L,7L,&wave)) return false;
        parameter->mode=MOD_SYNC; parameter->sync_carrier_ratio=(uint16_t)ratio; parameter->waveform=(ModulationWaveform_t)wave; pos+=2U;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
    } else if(strcmp(mode,"CHM")==0) {
        long bank; if(pos>=count || !UART_ParseLong(fields[pos],0L,65535L,&bank)) return false;
        parameter->mode=MOD_Switchangle; parameter->switchangle_bank=(uint16_t)bank; pos++;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
        /* 可选 EDGE=<deg>：仅 EP 类计算型策略生效（CP 忽略）。整型角度 0..30°，
           不使用 strtof/atof，避免链接 double/printf 库（省约 10KB Flash）。 */
        if (pos < count && strncmp(fields[pos], "EDGE=", 5U) == 0) {
            long edge_deg = 0L;
            if (UART_ParseLong(&fields[pos][5], 0L, 30L, &edge_deg)) {
                g_computed_ep_edge_deg = (float)edge_deg;
            }
            pos++;
        }
    } else if(strcmp(mode,"DTC")==0) {
        parameter->mode=MOD_DTC;
        if(!UART_ParseRatio(fields,count,&pos,parameter) ||
           !UART_ParseDtcConfig(fields,count,&pos,&parameter->dtc)) return false;
        parameter->high_frequency_injection_enabled = false;
    } else if(strcmp(mode,"SQUARE")==0) {
        /*
         * 方波行：SQUARE[,<pwm_mode>][,<载波块>][,<调制比块>][,<随机块>][,HFI,...]
         *
         * <pwm_mode>（可选，纯数字）同时决定拓扑与续流方式：
         *   0 = 120° 浮空 + 非同步续流（回流桥臂低边常通，二极管续流）
         *       对齐 VESC pwm_mode = PWM_MODE_NONSYNCHRONOUSLY_SWITCHED
         *   1 = 120° 浮空 + 同步整流（回流桥臂低边同步斩波）
         *       对齐 VESC pwm_mode = PWM_MODE_SYNCHRONOUSLY_SWITCHED
         *   2 = 180° 三桥臂同时斩波，没有浮空相（本项目扩展，VESC 的
         *       pwm_mode 只定义到 1，2 在 VESC 侧不可见）
         * 省略时按 0 处理。
         *
         * <载波块>（可选）决定载波来源：
         *   ASYNC,<hz_x10>               恒定斩波频率
         *   ASYNC,<start>,<end>,<exp>    斩波频率随基波按斜率变化（叠随机块）
         *   SYNC,<pulses_per_step>       每一步（60°）固定脉冲数
         * 纯六步 = 每步 1 个脉冲 = SYNC,1，旧行省略载波块时也落到这里。
         * ASYNC 的两种形式靠"第一个数字后面是不是纯数字"区分：恒定形式后面
         * 紧跟调制比块（FIXED/AUTO）、HFI 或行尾，都不会是纯数字；而且载波
         * 块后面强制要求合法调制比块，所以两种形式的判定是确定的。
         */
        parameter->mode=MOD_SQUARE;
        parameter->square_chop_mode=(uint8_t)MOD_SQUARE_CHOP_SYNC;
        parameter->square_pwm_mode=(uint8_t)MOD_SQUARE_PWM_ASYNC;
        parameter->sync_carrier_ratio=(uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
        parameter->ratio_mode=MOD_RATIO_FIXED;
        parameter->modulation_ratio=MODIFIY_SQUARE_FULL_DUTY_RATIO;
        parameter->modulation_ratio_start=MODIFIY_SQUARE_FULL_DUTY_RATIO;
        parameter->modulation_ratio_end=MODIFIY_SQUARE_FULL_DUTY_RATIO;
        parameter->modulation_ratio_limit=MODIFIY_RATIO_WIRE_MAX;
        /*
         * 续流方式是方波的第二个独立开关，用 VESC pwm_mode 的取值表达：
         *   0 = 非同步续流（回流桥臂低边常通、关断期二极管续流）
         *   1 = 同步整流（回流桥臂低边同步斩波）
         * 位置紧跟模式名，是一个纯数字字段；旧行省略时按 0 处理，与以字母
         * 开头的载波块（ASYNC/SYNC）和调制比块（FIXED/AUTO）不会冲突。
         */
        if (pos<count && UART_IsNumberToken(fields[pos])) {
            long pwm_mode;
            if (!UART_ParseLong(fields[pos],0L,(long)MOD_SQUARE_PWM_THREE_PHASE,&pwm_mode)) return false;
            parameter->square_pwm_mode=(uint8_t)pwm_mode;
            pos++;
        }
        if (pos<count && strcmp(fields[pos],"ASYNC")==0) {
            long cs,ce,exp;
            pos++;
            if (pos>=count || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs)) return false;
            pos++;
            parameter->square_chop_mode=(uint8_t)MOD_SQUARE_CHOP_ASYNC;
            parameter->carrier_seg_carrier_start_hz=(float)cs/10.0f;
            if (pos<count && UART_IsNumberToken(fields[pos])) {
                if (count-pos<2U ||
                    !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&ce) ||
                    !UART_ParseLong(fields[pos+1U],1L,100000L,&exp)) return false;
                parameter->carrier_auto_enabled=true;
                parameter->carrier_seg_carrier_end_hz=(float)ce/10.0f;
                parameter->carrier_slope_exponent=(float)exp/(float)UART_PROTOCOL_EXP_SCALE;
                pos+=2U;
            } else {
                parameter->carrier_auto_enabled=false;
                parameter->carrier_seg_carrier_end_hz=parameter->carrier_seg_carrier_start_hz;
            }
            if (!UART_ParseRatio(fields,count,&pos,parameter) ||
                !UART_ParseRandomCarrier(fields,count,&pos,parameter)) return false;
        } else if (pos<count && strcmp(fields[pos],"SYNC")==0) {
            long pulses_per_step;
            pos++;
            if (pos>=count ||
                !UART_ParseLong(fields[pos],1L,(long)MODIFIY_SQUARE_MAX_PULSES_PER_STEP,&pulses_per_step)) return false;
            parameter->square_chop_mode=(uint8_t)MOD_SQUARE_CHOP_SYNC;
            parameter->carrier_auto_enabled=false;
            parameter->sync_carrier_ratio=(uint16_t)pulses_per_step;
            pos++;
            if (!UART_ParseRatio(fields,count,&pos,parameter)) return false;
        } else if (pos<count && UART_IsRatioModeToken(fields[pos])) {
            /* 旧布局：没有斩波块，只有调制比块；斩波保持纯六步（SYNC,1）。 */
            if (!UART_ParseRatio(fields,count,&pos,parameter) ||
                !UART_ParseRandomCarrier(fields,count,&pos,parameter)) return false;
        }
    } else if(strcmp(mode,"CASCADE")==0) {
        parameter->mode=MOD_CASCADE;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
    } else return false;
    if (pos < count && !UART_ParseHfiSettings(fields, count, &pos,
            &parameter->high_frequency_injection_enabled, &parameter->hfi_frequency_hz,
            &parameter->hfi_amplitude, &parameter->hfi_harmonic_proportional,
            &parameter->hfi_amplitude_proportional)) return false;
    return pos==count;
}

static const char *UART_ModeName(ModMode_t mode)
{
    switch(mode){case MOD_ASYN:return "ASYNC";case MOD_SYNC:return "SYNC";case MOD_Switchangle:return "CHM";case MOD_SQUARE:return "SQUARE";case MOD_CASCADE:return "CASCADE";case MOD_DTC:return "DTC";default:return "UNKNOWN";}
}
static float UART_CarrierParameter(const ModulationConfig_t *cfg)
{
    if(!cfg) return 0.0f;
    switch(cfg->mode){case MOD_SYNC:return (float)cfg->sync_n;case MOD_Switchangle:return (float)cfg->switchangle_bank;case MOD_DTC:return 0.0f;default:return cfg->carrier_frequency;}
}
static bool UART_AppendFormat(char *buffer,size_t capacity,size_t *position,const char *format,...)
{
    bool ok; va_list args; va_start(args,format); ok=UART_VFormat(buffer,capacity,position,format,args); va_end(args); return ok;
}

/* Share the 10-byte "ERR,PARAM," prefix across the parameter-error rows
   instead of storing it once per literal in .rodata. Wire text is unchanged. */
static void UART_ErrParam(const char *reason)
{
    size_t pos = 0U;
    if (UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                          "ERR,PARAM,%s", reason))
        (void)UART_QueueLine(s_uart_tx_frame);
}
/* Runtime strategy catalog. IDs come from the enum in poly_model.h; the count,
   regions and model dimensions come from the generated tables in poly_model.c.
   The C structs contain no display-name field, so the host resolves labels by
   reading its matching local poly_model.c/.h rather than duplicating names
   here. CP/EP computed strategies occupy SWITCHANGLE_COMPUTED_BASE..TOTAL-1:
   they have no lookup model, so they report a_num/seg_num = 0 and the host
   names them from the same enum. Keeping one continuous ID range avoids a
   second wire command and costs almost no extra flash. */
static void UART_QueueSwitchAngleCatalog(void)
{
    char *line = s_uart_tx_frame;
    size_t position = 0U;
    if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position, "STRATEGY,CATALOG,%u",
                           (unsigned)SWITCHANGLE_TOTAL)) {
        return;
    }
    for (uint16_t bank = 0U; bank < (uint16_t)SWITCHANGLE_TOTAL; ++bank) {
        /* Lookup banks report their generated model dimensions; computed
           CP/EP banks have none and report zero. */
        const PolyModel_t *m = (bank < (uint16_t)SWITCHANGLE_STRAT_NUM) ?
            switchangle_banks[bank].regions[0].model : NULL;
        if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position, ",%u,%u,%u",
                              (unsigned)bank,
                              (unsigned)((m != NULL) ? m->a_num : 0U),
                              (unsigned)((m != NULL) ? m->seg_num : 0U))) {
            return;
        }
    }
    (void)UART_QueueLine(line);
}
static bool UART_AppendRatio(char *line,size_t cap,size_t *pos,const ModifiyParameter_t *p)
{
    if(p->ratio_mode==MOD_RATIO_FIXED) return UART_AppendFormat(line,cap,pos,"FIXED,%ld,%ld,%ld",
        (long)UART_ScaleFloat(p->modulation_ratio,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_limit,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_compensation,(int32_t)UART_PROTOCOL_RATIO_SCALE));
    return UART_AppendFormat(line,cap,pos,"AUTO,%ld,%ld,%ld,%ld,%ld",
        (long)UART_ScaleFloat(p->modulation_ratio_start,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_end,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_exponent,(int32_t)UART_PROTOCOL_EXP_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_limit,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(p->modulation_ratio_compensation,(int32_t)UART_PROTOCOL_RATIO_SCALE));
}
static bool UART_AppendDtcConfig(char *line, size_t cap, size_t *position,
                                   const DTCConfig_t *config)
{
    /* Echo back exactly what the host configured: all 19 DTCFG columns plus
       the DTCGEONORM scheduler extensions round-trip through PC / Android. */
    if (line == NULL || position == NULL || config == NULL) return false;
    unsigned long cols[19];
    /* Reuse the parse-side column maps: columns 0/1/6 are the three scalar
       settings, dtc_col_param fills the 9 ref[] values and dtc_flag_col fills
       the 7 option bits. */
    cols[0] = config->source;
    cols[1] = config->loop_width_us_x1000;
    cols[6] = config->delay_mode;
    for (uint8_t i = 0U; i < 19U; ++i) {
        if (dtc_flag_bit[i] != 0U)
            cols[i] = (config->flags & dtc_flag_bit[i]) ? 1U : 0U;
        else if (dtc_col_param[i] != 0xFFU)
            cols[i] = config->ref[dtc_col_param[i]];
    }
    if (!UART_AppendFormat(line, cap, position, ",DTCFG")) return false;
    for (uint8_t i = 0U; i < 19U; ++i) {
        if (!UART_AppendFormat(line, cap, position, ",%lu", cols[i])) return false;
    }
    return UART_AppendFormat(line, cap, position, ",DTCGEONORM,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
        (unsigned long)config->fold_angle_mdeg,
        (unsigned long)config->flux_radius_norm_x1000,
        (unsigned long)(((uint16_t)(DTC_GEOM_IS_AUTO(config->geometry_version) ?
                       (uint16_t)DTC_EDGES_AUTO :
                       DTC_EDGES_FOR_FOLDS(DTC_GEOM_FOLDS(config->geometry_version))) << 1U) |
                       ((config->flags & DTC_CFG_RATIO_LIMIT_1F) ? 1U : 0U)),
        (unsigned long)config->flux_track_limit_milli_x10,
        (unsigned long)config->lowpass_ms,
        (unsigned long)config->updates_per_second,
        (unsigned long)config->geometry_mode);
}

static bool UART_FormatNamedSegment(const char *tag,uint16_t index,const ModifiyParameter_t *p,char *line,size_t cap)
{
    size_t pos=0U; float fs=p->freq_start_hz,fe=p->freq_end_hz;
    if(!UART_AppendFormat(line,cap,&pos,"%s,%u,%s,%ld,%ld",tag,(unsigned)index,UART_ModeName(p->mode),
       (long)UART_ScaleFloat(fs,(int32_t)UART_PROTOCOL_FREQ_SCALE),(long)UART_ScaleFloat(fe,(int32_t)UART_PROTOCOL_FREQ_SCALE))) return false;
    if(p->mode==MOD_ASYN){
        if(p->carrier_auto_enabled){if(!UART_AppendFormat(line,cap,&pos,",AUTO,%ld,%ld,%ld",
           (long)UART_ScaleFloat(p->carrier_seg_carrier_start_hz,10),(long)UART_ScaleFloat(p->carrier_seg_carrier_end_hz,10),
           (long)UART_ScaleFloat(p->carrier_slope_exponent,1000)))return false;}
        else if(!UART_AppendFormat(line,cap,&pos,",FIXED,%ld",(long)UART_ScaleFloat(p->carrier_seg_carrier_start_hz,10)))return false;
        if(!UART_AppendFormat(line,cap,&pos,",%u,",(unsigned)p->waveform)||!UART_AppendRatio(line,cap,&pos,p)||
           !UART_AppendFormat(line,cap,&pos,",%u",p->random_carrier_enabled?1U:0U))return false;
        if(p->random_carrier_enabled && !UART_AppendFormat(line,cap,&pos,",%ld,%u",(long)UART_ScaleFloat(p->random_carrier_amplitude_hz,10),(unsigned)p->random_carrier_interval_us)) return false;
    } else if(p->mode==MOD_SYNC) {
        if(!UART_AppendFormat(line,cap,&pos,",%u,%u,",(unsigned)p->sync_carrier_ratio,(unsigned)p->waveform) || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_Switchangle) {
        if(!UART_AppendFormat(line,cap,&pos,",%u,",(unsigned)p->switchangle_bank) || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_DTC) {
        if(!UART_AppendFormat(line,cap,&pos,",") || !UART_AppendRatio(line,cap,&pos,p) ||
           !UART_AppendDtcConfig(line,cap,&pos,&p->dtc)) return false;
    } else if(p->mode==MOD_CASCADE) {
        if(!UART_AppendFormat(line,cap,&pos,",") || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_SQUARE) {
        /* 方波行：先给拓扑/续流方式（0/1 对齐 VESC pwm_mode，2 是三桥臂
           同时斩波的项目扩展），再给载波块。
           载波块只有 ASYNC / SYNC 两种：SYNC 的数字是每步脉冲数，旧六步
           行为就是 SYNC,1；ASYNC 只在 ASYNC 时才带随机块。
           注意 UART_AppendRatio 自己不带前导逗号，载波块末尾必须留一个。 */
        const uint8_t chop=p->square_chop_mode;
        {
            uint32_t pwm_mode=(uint32_t)p->square_pwm_mode;
            if(pwm_mode>(uint32_t)MOD_SQUARE_PWM_THREE_PHASE) pwm_mode=0U;
            if(!UART_AppendFormat(line,cap,&pos,",%u",(unsigned)pwm_mode)) return false;
        }
        if(chop==(uint8_t)MOD_SQUARE_CHOP_ASYNC){
            if(p->carrier_auto_enabled){
                if(!UART_AppendFormat(line,cap,&pos,",ASYNC,%ld,%ld,%ld,",
                   (long)UART_ScaleFloat(p->carrier_seg_carrier_start_hz,10),
                   (long)UART_ScaleFloat(p->carrier_seg_carrier_end_hz,10),
                   (long)UART_ScaleFloat(p->carrier_slope_exponent,1000))) return false;
            } else if(!UART_AppendFormat(line,cap,&pos,",ASYNC,%ld,",
                      (long)UART_ScaleFloat(p->carrier_seg_carrier_start_hz,10))) return false;
        } else {
            uint32_t per=(uint32_t)p->sync_carrier_ratio;
            if(per<1U) per=MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
            if(per>MODIFIY_SQUARE_MAX_PULSES_PER_STEP) per=MODIFIY_SQUARE_MAX_PULSES_PER_STEP;
            if(!UART_AppendFormat(line,cap,&pos,",SYNC,%u,",(unsigned)per)) return false;
        }
        if(!UART_AppendRatio(line,cap,&pos,p)) return false;
        if(chop==(uint8_t)MOD_SQUARE_CHOP_ASYNC){
            if(!UART_AppendFormat(line,cap,&pos,",%u",p->random_carrier_enabled?1U:0U)) return false;
            if(p->random_carrier_enabled && !UART_AppendFormat(line,cap,&pos,",%ld,%u",
               (long)UART_ScaleFloat(p->random_carrier_amplitude_hz,10),
               (unsigned)p->random_carrier_interval_us)) return false;
        }
    }
    return UART_AppendHfiSettings(line,cap,&pos,p->high_frequency_injection_enabled,
        p->hfi_frequency_hz,p->hfi_amplitude,p->hfi_harmonic_proportional,
        p->hfi_amplitude_proportional);
}
static bool UART_FormatCascadeTier(const char *group,uint16_t global_index,uint16_t local_index,const ModifiyCascadeTier_t *tier,char *line,size_t cap)
{
    size_t pos=0U;
    if (!UART_AppendFormat(line,cap,&pos,"PARAM,CASCADE,%s,%u,%u,%u,%ld,%ld,%s,%u,%s,%ld,%ld,%ld,%u,%u,%u,%ld,%u",
        group,(unsigned)global_index,(unsigned)tier->parent_index,(unsigned)local_index,
        (long)UART_ScaleFloat(tier->ratio_min,(int32_t)UART_PROTOCOL_RATIO_SCALE),
        (long)UART_ScaleFloat(tier->ratio_max,(int32_t)UART_PROTOCOL_RATIO_SCALE),UART_ModeName(tier->mode),
        (unsigned)tier->waveform,tier->carrier_auto_enabled?"AUTO":"FIXED",
        (long)UART_ScaleFloat(tier->carrier_start_hz,10),(long)UART_ScaleFloat(tier->carrier_end_hz,10),
        (long)UART_ScaleFloat(tier->carrier_slope_exponent,1000),(unsigned)tier->sync_carrier_ratio,
        (unsigned)tier->switchangle_bank,tier->random_carrier_enabled?1U:0U,
        (long)UART_ScaleFloat(tier->random_carrier_amplitude_hz,10),(unsigned)tier->random_carrier_interval_us)) return false;
    return UART_AppendHfiSettings(line,cap,&pos,tier->high_frequency_injection_enabled,
        tier->hfi_frequency_hz,tier->hfi_amplitude,tier->hfi_harmonic_proportional,
        tier->hfi_amplitude_proportional);
}
/*
 * Parameter table export runs as a resumable foreground session instead of one
 * blocking loop. The blocking loop held the shared frame buffer and the TX ring
 * for up to several seconds during which no command could be parsed (and the
 * 256-byte RX ring could overflow), and any command that arrived mid-table was
 * only answered after the whole dump finished.
 *
 * Priority order in the main loop is now:
 *   1. commands          - parsed first, every loop pass
 *   2. parameter dump    - one row per pass, yields to pending RX
 *   3. waveform stream   - last, and only when 1 and 2 are idle
 * A command therefore interrupts the dump and the waveform stream; both simply
 * continue where they stopped, because the dump keeps its cursor and the
 * waveform capture keeps filling its ring while the pump is paused.
 */
typedef struct {
    bool     active;
    bool     decel;
    uint16_t pc;
    uint16_t tc;
    uint16_t seg_next;
    uint16_t tier_next;
    uint16_t local[UART_PROTOCOL_SEGMENT_COUNT];
} UartParamDump_t;

static UartParamDump_t s_param_dump;

static void UART_ParameterDumpAbort(void)
{
    s_param_dump.active = false;
}

static void UART_ParameterDumpService(void)
{
    const ModifiyParameter_t *a;
    const ModifiyParameter_t *d;
    const ModifiyCascadeTier_t *tiers;
    const ModifiyParameter_t *table;
    const char *group;
    const char *tag;
    uint16_t ac=0,dc=0,atc=0,dtc=0;

    if (!s_param_dump.active) return;
    /* Commands have priority: do not emit a row while bytes are waiting to be
       parsed, while a command is mid-line, or while a reply is still draining. */
    if (s_uart_command_in_progress || (USART2_GetRxQueuedBytes() != 0U)) return;
    if (USART2_GetTxQueuedBytes() > 160U) return;

    a = Modifiy_GetAccelerationParameters(&ac);
    d = Modifiy_GetDecelerationParameters(&dc);
    tiers = s_param_dump.decel ? Modifiy_GetDecelerationCascadeTiers(&dtc)
                               : Modifiy_GetAccelerationCascadeTiers(&atc);
    table = s_param_dump.decel ? d : a;
    group = s_param_dump.decel ? "D" : "A";
    tag   = s_param_dump.decel ? "PARAM,SEG,D" : "PARAM,SEG,A";

    if (s_param_dump.seg_next < s_param_dump.pc) {
        uint16_t i = s_param_dump.seg_next;
        if (!UART_FormatNamedSegment(tag, i, &table[i], s_uart_tx_frame,
                                     sizeof(s_uart_tx_frame))) {
            s_param_dump.active = false;
            UART_ErrParam("FORMAT");
            return;
        }
        /* A row that does not fit the link on this pass is retried on the next
           one. Aborting here turned a momentarily busy TX ring into a host-side
           "PARAM,GET timeout with 0 rows" and no error line at all. */
        if (strlen(s_uart_tx_frame) > UART_VESC_TEXT_MAX) {
            s_param_dump.active = false;
            UART_ErrParam("ROW_TOO_LONG");
            return;
        }
        if (!UART_QueueLineWait(s_uart_tx_frame, 50U)) return;
        s_param_dump.seg_next = (uint16_t)(i + 1U);
        return;
    }
    if (s_param_dump.tier_next < s_param_dump.tc) {
        uint16_t i = s_param_dump.tier_next;
        uint16_t parent = tiers[i].parent_index;
        if (parent >= s_param_dump.pc) {
            s_param_dump.active = false;
            UART_ErrParam("TIER_INDEX");
            return;
        }
        if (!UART_FormatCascadeTier(group, i, s_param_dump.local[parent],
                                    &tiers[i], s_uart_tx_frame,
                                    sizeof(s_uart_tx_frame))) {
            s_param_dump.active = false;
            UART_ErrParam("FORMAT");
            return;
        }
        if (strlen(s_uart_tx_frame) > UART_VESC_TEXT_MAX) {
            s_param_dump.active = false;
            UART_ErrParam("ROW_TOO_LONG");
            return;
        }
        if (!UART_QueueLineWait(s_uart_tx_frame, 50U)) return;
        s_param_dump.local[parent]++;
        s_param_dump.tier_next = (uint16_t)(i + 1U);
        return;
    }
    /* The end marker is the only row the host needs to accept the whole group;
       losing it (ring full) left a complete dump looking like a timeout. */
    if (!UART_QueueFormat("PARAM,END,%s,%u,%u", group,
                          (unsigned)s_param_dump.pc, (unsigned)s_param_dump.tc)) {
        return;
    }
    s_param_dump.active = false;
}

static void UART_HandleGetParameterGroup(const char *group)
{
    uint16_t ac=0,dc=0,atc=0,dtc=0;
    (void)Modifiy_GetAccelerationParameters(&ac); (void)Modifiy_GetDecelerationParameters(&dc);
    (void)Modifiy_GetAccelerationCascadeTiers(&atc); (void)Modifiy_GetDecelerationCascadeTiers(&dtc);
    if(ac==0U||dc==0U||ac>UART_PROTOCOL_SEGMENT_COUNT||dc>UART_PROTOCOL_SEGMENT_COUNT||atc>UART_PROTOCOL_CASCADE_TIER_COUNT||dtc>UART_PROTOCOL_CASCADE_TIER_COUNT){UART_ErrParam("COUNT");return;}
    if(strcmp(group,"META")==0){(void)UART_QueueFormat("PARAM,META,%u,%u,%u,%u,%u",Modifiy_AreAccelerationDecelerationSame()?1U:0U,(unsigned)ac,(unsigned)dc,(unsigned)atc,(unsigned)dtc);return;}
    if(strcmp(group,"A")!=0&&strcmp(group,"D")!=0){UART_ErrParam("GROUP");return;}
    {
        const bool decel = (strcmp(group,"D")==0);
        uint16_t i;
        s_param_dump.decel = decel;
        s_param_dump.pc = decel?dc:ac;
        s_param_dump.tc = decel?dtc:atc;
        s_param_dump.seg_next = 0U;
        s_param_dump.tier_next = 0U;
        for (i = 0U; i < UART_PROTOCOL_SEGMENT_COUNT; i++) s_param_dump.local[i] = 0U;
        /* Restarting is safe: a new PARAM,GET replaces the previous session. */
        s_param_dump.active = true;
    }
}

static uint16_t UART_CurrentExpectedParentCount(void)
{
    return (s_uart_stage_group == 'D') ? s_uart_expected_deceleration_count : s_uart_expected_acceleration_count;
}
static uint16_t UART_CurrentExpectedTierCount(void)
{
    return (s_uart_stage_group == 'D') ? s_uart_expected_deceleration_tier_count : s_uart_expected_acceleration_tier_count;
}
static const char *UART_CurrentGroupName(void)
{
    return (s_uart_stage_group == 'D') ? "D" : "A";
}
static void UART_ClearStageBuffers(void)
{
    memset(s_uart_staged_parameters, 0, sizeof(s_uart_staged_parameters));
    memset(s_uart_staged_tiers, 0, sizeof(s_uart_staged_tiers));
    s_uart_staged_segment_mask = 0U;
    s_uart_staged_tier_mask = 0U;
}
static bool UART_HandleParameterSegment(char *fields[],size_t count,bool deceleration)
{
    long index;
    uint16_t expected = UART_CurrentExpectedParentCount();
    ModifiyParameter_t parsed;
    if (!s_uart_dual_transaction_active ||
        (s_uart_stage_group != 'A' && s_uart_stage_group != 'D') ||
        deceleration != (s_uart_stage_group == 'D')) {
        UART_ErrParam("GROUP_ORDER"); return false;
    }
    if(count<7U||strcmp(fields[0],"PARAM")||strcmp(fields[1],"SEG")||
       strcmp(fields[2],UART_CurrentGroupName())||
       !UART_ParseLong(fields[3],0L,(long)expected-1L,&index)||
       !UART_ParseSegment(fields,count,&parsed,(uint16_t)index)||
       !Modifiy_EncodePackedParameter(&parsed,&s_uart_staged_parameters[index])) {
        UART_ErrParam("SEGMENT_FORMAT_OR_RANGE"); return false;
    }
    s_uart_staged_segment_mask |= ((uint32_t)1U << (uint16_t)index);
    (void)UART_QueueFormat("OK,PARAM,SEG,%s,%ld",UART_CurrentGroupName(),index);
    return true;
}
static bool UART_HandleParameterCascade(char *fields[],size_t count,bool deceleration)
{
    long group_index,parent_index,local_index,rmin,rmax,wave,cs,ce,exp,sync,bank,random_enabled,amp,interval;
    uint16_t expected_tiers = UART_CurrentExpectedTierCount();
    uint16_t expected_parents = UART_CurrentExpectedParentCount();
    ModifiyPackedCascadeTier_t *table = s_uart_staged_tiers;
    if (!s_uart_dual_transaction_active ||
        (s_uart_stage_group != 'A' && s_uart_stage_group != 'D') ||
        deceleration != (s_uart_stage_group == 'D')) {
        UART_ErrParam("GROUP_ORDER"); return false;
    }
    if((count!=19U && count!=25U)||strcmp(fields[0],"PARAM")||strcmp(fields[1],"CASCADE")||
       strcmp(fields[2],UART_CurrentGroupName())||
       !UART_ParseLong(fields[3],0L,(long)expected_tiers-1L,&group_index)||
       !UART_ParseLong(fields[4],0L,(long)expected_parents-1L,&parent_index)||
       !UART_ParseLong(fields[5],0L,(long)UART_PROTOCOL_CASCADE_TIER_COUNT-1L,&local_index)||
       !UART_ParseLong(fields[6],0L,UART_PROTOCOL_RATIO_MAX,&rmin)||
       !UART_ParseLong(fields[7],1L,UART_PROTOCOL_RATIO_MAX,&rmax)||rmax<=rmin||
       !UART_ParseLong(fields[9],0L,7L,&wave)||
       !UART_ParseLong(fields[11],1L,UART_PROTOCOL_CARRIER_MAX,&cs)||!UART_ParseLong(fields[12],1L,UART_PROTOCOL_CARRIER_MAX,&ce)||
       !UART_ParseLong(fields[13],1L,100000L,&exp)||!UART_ParseLong(fields[14],2L,65535L,&sync)||
       !UART_ParseLong(fields[15],0L,65535L,&bank)||!UART_ParseLong(fields[16],0L,1L,&random_enabled)||
       !UART_ParseLong(fields[17],0L,UART_PROTOCOL_RANDOM_AMP_MAX,&amp)||
       !UART_ParseLong(fields[18],UART_PROTOCOL_RANDOM_INTERVAL_MIN_US,
                       UART_PROTOCOL_RANDOM_INTERVAL_MAX_US,&interval)||
       group_index>=expected_tiers) { UART_ErrParam("CASCADE_FORMAT"); return false; }
    if(strcmp(fields[8],"ASYNC")&&strcmp(fields[8],"SYNC")&&strcmp(fields[8],"CHM")&&strcmp(fields[8],"SQUARE")){
        UART_ErrParam("CASCADE_MODE");return false;}
    if(strcmp(fields[10],"FIXED")&&strcmp(fields[10],"AUTO")){
        UART_ErrParam("CASCADE_CARRIER_MODE");return false;}
    if((uint16_t)group_index!=UART_PopCount32(s_uart_staged_tier_mask)){
        UART_ErrParam("CASCADE_ORDER");return false;}
    uint16_t expected_local=0U;
    for(uint16_t i=0U;i<(uint16_t)group_index;i++) if(table[i].parent_index==(uint16_t)parent_index) expected_local++;
    if((uint16_t)local_index!=expected_local){UART_ErrParam("CASCADE_LOCAL_ORDER");return false;}
    ModifiyCascadeTier_t tier; memset(&tier,0,sizeof(tier)); tier.parent_index=(uint16_t)parent_index;
    tier.ratio_min=(float)rmin/1000000.0f; tier.ratio_max=(float)rmax/1000000.0f;
    if(!UART_ParseModeToken(fields[8],&tier.mode)){UART_ErrParam("CASCADE_MODE");return false;}
    tier.waveform=(ModulationWaveform_t)wave; tier.carrier_auto_enabled=strcmp(fields[10],"AUTO")==0;
    tier.carrier_start_hz=(float)cs/10.0f; tier.carrier_end_hz=(float)ce/10.0f; tier.carrier_slope_exponent=(float)exp/1000.0f;
    tier.sync_carrier_ratio=(uint16_t)sync; tier.switchangle_bank=(uint16_t)bank;
    tier.random_carrier_enabled=random_enabled==1L; tier.random_carrier_amplitude_hz=(float)amp/10.0f; tier.random_carrier_interval_us=(uint32_t)interval;
    tier.high_frequency_injection_enabled=false; tier.hfi_frequency_hz=350.0f; tier.hfi_amplitude=0.2f;
    tier.hfi_harmonic_proportional=false; tier.hfi_amplitude_proportional=false;
    if (count == 25U) {
        long hfi_enabled, hfi_freq_x10, hfi_amp_x1e6, hfi_harmonic, hfi_amp_prop;
        if (strcmp(fields[19],"HFI") != 0 ||
            !UART_ParseLong(fields[20],0L,1L,&hfi_enabled) ||
            !UART_ParseLong(fields[21],-10000000L,10000000L,&hfi_freq_x10) ||
            !UART_ParseLong(fields[22],-10000000L,10000000L,&hfi_amp_x1e6) ||
            !UART_ParseLong(fields[23],0L,1L,&hfi_harmonic) ||
            !UART_ParseLong(fields[24],0L,1L,&hfi_amp_prop)) {
            UART_ErrParam("CASCADE_HFI"); return false;
        }
        tier.high_frequency_injection_enabled = hfi_enabled == 1L;
        tier.hfi_frequency_hz = (float)hfi_freq_x10 / 10.0f;
        tier.hfi_amplitude = (float)hfi_amp_x1e6 / 1000000.0f;
        tier.hfi_harmonic_proportional = hfi_harmonic == 1L;
        tier.hfi_amplitude_proportional = hfi_amp_prop == 1L;
    }
    if(!Modifiy_EncodePackedCascadeTier(&tier,&table[group_index])){UART_ErrParam("CASCADE_RANGE");return false;}
    s_uart_staged_tier_mask|=((uint32_t)1U<<(uint16_t)group_index);
    (void)UART_QueueFormat("OK,PARAM,CASCADE,%s,%ld",UART_CurrentGroupName(),group_index);
    return true;
}

static void UART_PauseOutputForParameterTransaction(void)
{
    if (s_uart_parameter_output_paused) return;

    s_uart_saved_freq_x10 = g_freq_x10;
    s_uart_saved_freq_rate_x10_s = VVVF_FrequencyRamp_GetRate(&g_frequency_ramp);
    s_uart_saved_output_cutoff = g_output_cutoff;
    s_uart_parameter_output_paused = true;

    if (!s_uart_saved_output_cutoff) {
        /* Freeze the current fundamental frequency while the model table is
           staged. SetFrequency also freezes the ramp integrator; its rate is
           saved separately and restored after the new table is selected. */
        (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp,
            (int32_t)s_uart_saved_freq_x10, HAL_GetTick());
        App_DisableOutputKeepFrequency();
    } else {
        App_StopOutput();
    }
}
/*
 * Smallest frequency the newly committed strategy table actually covers, and
 * the largest. Used to keep the fundamental frequency across a parameter
 * upload: if the running frequency falls outside the new table it is pulled to
 * the nearest covered value instead of cutting the output.
 */
static uint32_t App_ClampFrequencyToTable(uint32_t freq_x10)
{
    uint16_t count = 0U;
    const ModifiyParameter_t *table = Modifiy_GetAccelerationParameters(&count);
    float min_hz = -1.0f;
    float max_hz = 0.0f;
    float hz;
    uint16_t i;

    if (table == NULL || count == 0U) return 0U;
    for (i = 0U; i < count; i++) {
        if (table[i].freq_end_hz <= table[i].freq_start_hz) continue;
        if ((min_hz < 0.0f) || (table[i].freq_start_hz < min_hz)) {
            min_hz = table[i].freq_start_hz;
        }
        if (table[i].freq_end_hz > max_hz) max_hz = table[i].freq_end_hz;
    }
    if ((min_hz < 0.0f) || (max_hz <= 0.0f)) return 0U;

    hz = (float)freq_x10 / 10.0f;
    if (hz < min_hz) hz = min_hz;
    if (hz > max_hz) hz = max_hz;
    if (hz <= 0.0f) return 0U;
    return (uint32_t)(hz * 10.0f + 0.5f);
}

static void UART_ResumeOutputAfterParameterTransaction(void)
{
    const uint32_t resume_freq = s_uart_saved_freq_x10;
    const int32_t resume_rate = s_uart_saved_freq_rate_x10_s;
    const bool resume_cutoff = s_uart_saved_output_cutoff;
    s_uart_saved_freq_x10 = 0U;
    s_uart_saved_freq_rate_x10_s = 0;
    s_uart_saved_output_cutoff = true;
    s_uart_parameter_output_paused = false;

    if (resume_cutoff) {
        App_StopOutput();
        return;
    }
    if (resume_freq == 0U) {
        App_EnterZeroFrequencyState(false, false);
        (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, 0, HAL_GetTick());
        if (resume_rate != 0) (void)VVVF_FrequencyRamp_SetRate(&g_frequency_ramp, resume_rate, HAL_GetTick());
        return;
    }

    /*
     * Switching strategy must not change the fundamental frequency: re-select
     * the newly committed modulation table at exactly the frequency that was
     * running when the upload started. Only if that frequency is outside the
     * new table's coverage is it clamped to the nearest covered value - a new
     * table must never silently cut the output.
     */
    g_output_suppressed = false;
    if (!App_SetFrequencyX10(resume_freq)) {
        const uint32_t clamped_freq = App_ClampFrequencyToTable(resume_freq);
        if ((clamped_freq == 0U) || !App_SetFrequencyX10(clamped_freq)) {
            App_StopOutput();
            return;
        }
    }
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp,
        (int32_t)g_freq_x10, HAL_GetTick());
    if (resume_rate != 0) {
        (void)VVVF_FrequencyRamp_SetRate(&g_frequency_ramp, resume_rate, HAL_GetTick());
    }
}
static bool UART_CommitCurrentParameterGroup(void)
{
    const bool is_decel = s_uart_stage_group == 'D';
    const uint16_t expected_parents = UART_CurrentExpectedParentCount();
    const uint16_t expected_tiers = UART_CurrentExpectedTierCount();
    if (!s_uart_dual_transaction_active || (s_uart_stage_group != 'A' && s_uart_stage_group != 'D')) return false;
    if (s_uart_staged_segment_mask != UART_CountMask(expected_parents) ||
        s_uart_staged_tier_mask != UART_CountMask(expected_tiers)) return false;
    if (!Modifiy_StagePackedDirectionWithCascade(is_decel,
          s_uart_staged_parameters, expected_parents,
          s_uart_staged_tiers, expected_tiers,
          s_uart_same_direction_strategy && !is_decel)) return false;
    s_uart_transaction_has_applied_group = true;
    if (is_decel) s_uart_deceleration_group_committed = true;
    else {
        s_uart_acceleration_group_committed = true;
        if (s_uart_same_direction_strategy) s_uart_deceleration_group_committed = true;
    }
    UART_ClearStageBuffers();
    if (!is_decel && !s_uart_same_direction_strategy) s_uart_stage_group = 'D';
    else s_uart_stage_group = 'X';
    return true;
}

/* ---- dead-time configuration --------------------------------------------
   The PC accepts microseconds and converts them to STM32F1's nonlinear
   BDTR.DTG code. Firmware applies that 8-bit HAL value and reports the actual
   quantised time using the runtime TIM1 clock:

       DTG[7:5] = 0xx -> DT =            DTG[6:0]  * tDTS
       DTG[7:5] = 10x -> DT = (64 + DTG[5:0]) * 2  * tDTS
       DTG[7:5] = 110 -> DT = (32 + DTG[4:0]) * 8  * tDTS
       DTG[7:5] = 111 -> DT = (32 + DTG[4:0]) * 16 * tDTS

   The power-on default remains DTG=48, i.e. 48 TIM1 ticks; the absolute width
   in nanoseconds is derived from the runtime timer clock by
   DeadTime_ApplyDtg(), never from a compiled constant.
   Changes are accepted only while both output engines are stopped,
   so updating BDTR cannot create a transient pulse. */
#define DEADTIME_DEFAULT_DTG        48U

static uint8_t s_deadtime_dtg = DEADTIME_DEFAULT_DTG;
static uint32_t s_deadtime_ns;

static uint16_t DeadTime_DtgToTicks(uint8_t dtg)
{
    if ((dtg & 0x80U) == 0U) {
        return (uint16_t)(dtg & 0x7FU);
    }
    if ((dtg & 0xC0U) == 0x80U) {
        return (uint16_t)((64U + (dtg & 0x3FU)) * 2U);
    }
    if ((dtg & 0xE0U) == 0xC0U) {
        return (uint16_t)((32U + (dtg & 0x1FU)) * 8U);
    }
    return (uint16_t)((32U + (dtg & 0x1FU)) * 16U);
}

static uint32_t DeadTime_TicksToNs(uint32_t ticks)
{
    const uint32_t clock_hz = TimingClock_TIM1Hz();
    if (clock_hz == 0U) return 0U;
    return (uint32_t)(((uint64_t)ticks * 1000000000ULL +
                       (uint64_t)(clock_hz / 2U)) / (uint64_t)clock_hz);
}

static uint32_t DeadTime_ApplyDtg(uint8_t dtg)
{
    const uint16_t ticks = DeadTime_DtgToTicks(dtg);
    TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | (uint32_t)dtg;
    ADC_MeasurementSetDeadTimeCounts(ticks);
    s_deadtime_dtg = dtg;
    s_deadtime_ns = DeadTime_TicksToNs(ticks);
    return s_deadtime_ns;
}

static void UART_TrimAsciiField(char *field)
{
    char *start;
    size_t length;
    if (field == NULL) return;
    start = field;
    while (*start == ' ' || *start == '\t') start++;
    length = strlen(start);
    while (length > 0U && (start[length - 1U] == ' ' || start[length - 1U] == '\t')) {
        start[--length] = '\0';
    }
    if (start != field) memmove(field, start, length + 1U);
}

static void UART_NormalizeCommandToken(char *token)
{
    if (token == NULL) return;
    for (; *token != '\0'; ++token) {
        if (*token >= 'a' && *token <= 'z') *token = (char)(*token - 'a' + 'A');
    }
}

/* DTCADV: read/write every global DTC advanced parameter. Numeric indices
   keep the validator in dtc.c and avoid a separate command branch per item. */
static void UART_HandleDtcAdvanced(char *fields[], size_t count)
{
    if (count == 2U && strcmp(fields[1], "RESET") == 0) {
        DTC_AdvancedReset();
        (void)UART_QueueLine("OK,DTCADV,RESET");
        return;
    }
    if (count == 2U && strcmp(fields[1], "GET") == 0) {
        size_t pos = 0U;
        if (!UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                               "DTCADV")) {
            (void)UART_QueueLine("ERR,DTCADV,FORMAT");
            return;
        }
        for (uint8_t i = 0U; i < DTC_ADV_COUNT; ++i) {
            if (!UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                                   ",%u", (unsigned)DTC_AdvancedGet(i))) {
                (void)UART_QueueLine("ERR,DTCADV,FORMAT");
                return;
            }
        }
        (void)UART_QueueLine(s_uart_tx_frame);
        return;
    }
    if (count == 4U && strcmp(fields[1], "SET") == 0) {
        long index, value;
        if (!UART_ParseLong(fields[2], 0L, (long)DTC_ADV_COUNT - 1L, &index) ||
            !UART_ParseLong(fields[3], 0L, 65535L, &value) ||
            !DTC_AdvancedSet((uint8_t)index, (uint16_t)value)) {
            (void)UART_QueueLine("ERR,DTCADV,RANGE");
            return;
        }
        (void)UART_QueueFormat("OK,DTCADV,%ld", index);
        return;
    }
    (void)UART_QueueLine("ERR,DTCADV,FORMAT");
}

static void UART_HandleCommand(char *line)
{
    char *fields[UART_PROTOCOL_FIELD_COUNT];
    size_t count = UART_SplitFields(line, fields, UART_PROTOCOL_FIELD_COUNT);
    if (count == 0U) return;
    if (count > UART_PROTOCOL_FIELD_COUNT) {
        (void)UART_QueueLine("ERR,TOO_MANY_FIELDS");
        return;
    }
    /* Be tolerant of spaces and command-name case from serial terminals or
       alternate host implementations. Normalize each field before dispatch. */
    for (size_t i = 0U; i < count; ++i) UART_TrimAsciiField(fields[i]);
    UART_NormalizeCommandToken(fields[0]);

    /* Any line from the host proves the link is alive; keep the parameter
       transaction watchdog from firing on a slow but healthy upload. */
    if (s_uart_dual_transaction_active) {
        s_uart_transaction_last_tick = HAL_GetTick();
    }

    /* Only CAPTURE's format error is matched by the host; the other
       pre-dispatch field-count checks duplicated the dispatch chain below
       and their messages were never consumed. Dropping them also avoids
       reading fields[1] when count == 1. */
    if (strcmp(fields[0], "CAPTURE") == 0 && count < 2U) {
        (void)UART_QueueLine("ERR,CAPTURE_FORMAT");
        return;
    }
    if (count >= 2U && strcmp(fields[0], "DTCADV") == 0) {
        UART_HandleDtcAdvanced(fields, count);
        return;
    }

    /* Control commands remain enabled during telemetry. The PC demultiplexes
       numeric FireWater rows from text acknowledgements before UDP forwarding. */

    if (count == 1U && strcmp(fields[0], "PING") == 0) {
        USART2_ConfirmBaudrate();
        (void)UART_QueueLine("HELLO,VESC_VVVF,READY");
    } else if (count == 1U && strcmp(fields[0], "INIT") == 0) {
        /* One row replaces the four separate state queries after a connect. */
        uint16_t down_rate, up_rate;
        RatioRamp_GetRates(&down_rate, &up_rate);
        (void)UART_QueueFormat("I,%u,%u,%u,%u,%u,%u",
            (unsigned)g_freq_x10, (unsigned)(g_phase_reverse ? 1U : 0U),
            (unsigned)down_rate, (unsigned)up_rate,
            (unsigned)(RatioRamp_IsCoasting() ? 1U : 0U),
            (unsigned)g_ratio_gain_x100);
    } else if (count == 1U && strcmp(fields[0], "HELLO") == 0) {
        USART2_ConfirmBaudrate();
        (void)UART_QueueLine("HELLO,VESC_VVVF,READY");
    } else if (count == 2U && strcmp(fields[0], "BAUD") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("BAUD,%lu", (unsigned long)USART2_GetBaudrate());
    } else if (count == 2U && strcmp(fields[0], "BAUD") == 0) {
        long baud;
        if (!UART_ParseLong(fields[1], 9600L, 921600L, &baud) ||
            !USART2_IsBaudrateSupported((uint32_t)baud)) {
            (void)UART_QueueLine("ERR,BAUD_RANGE");
        } else {
            /* Acknowledge at the current rate; the switch waits for an idle TX. */
            (void)UART_QueueFormat("OK,BAUD,%lu", (unsigned long)baud);
            USART2_RequestBaudrate((uint32_t)baud);
        }
    } else if (count == 2U && strcmp(fields[0], "STRATEGY") == 0 &&
               strcmp(fields[1], "CATALOG") == 0) {
        UART_QueueSwitchAngleCatalog();
    } else if (count == 3U && strcmp(fields[0], "PARAM") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        UART_HandleGetParameterGroup(fields[2]);
    } else if (count == 7U && strcmp(fields[0], "PARAM") == 0 && strcmp(fields[1], "BEGIN") == 0) {
        long ac,dc,same,atc,dtc;
        if(!UART_ParseLong(fields[2],1L,(long)UART_PROTOCOL_SEGMENT_COUNT,&ac)||!UART_ParseLong(fields[3],1L,(long)UART_PROTOCOL_SEGMENT_COUNT,&dc)||
           !UART_ParseLong(fields[4],0L,1L,&same)||!UART_ParseLong(fields[5],0L,(long)UART_PROTOCOL_CASCADE_TIER_COUNT,&atc)||
           !UART_ParseLong(fields[6],0L,(long)UART_PROTOCOL_CASCADE_TIER_COUNT,&dtc)) {UART_ErrParam("COUNT");return;}
        if(s_uart_dual_transaction_active){UART_ErrParam("TRANSACTION_ACTIVE");return;}
        if(same!=0L&&(ac!=dc||atc!=dtc)){UART_ErrParam("SAME_COUNT_MISMATCH");return;}
        UART_PauseOutputForParameterTransaction();
        /* A staged write replaces whatever PARAM,GET dump was still running. */
        UART_ParameterDumpAbort();
        UART_ClearStageBuffers();
        s_uart_dual_transaction_active=true; s_uart_expected_acceleration_count=(uint16_t)ac; s_uart_expected_deceleration_count=(uint16_t)dc;
        s_uart_expected_acceleration_tier_count=(uint16_t)atc; s_uart_expected_deceleration_tier_count=(uint16_t)dtc; s_uart_same_direction_strategy=(same!=0L);
        s_uart_stage_group='A'; s_uart_acceleration_group_committed=false; s_uart_deceleration_group_committed=false; s_uart_transaction_has_applied_group=false;
        s_uart_transaction_last_tick = HAL_GetTick();
        (void)UART_QueueFormat("OK,PARAM,BEGIN,%u,%u,%u,%u,%u",(unsigned)ac,(unsigned)dc,(unsigned)same,(unsigned)atc,(unsigned)dtc);
    } else if(count>=7U&&strcmp(fields[0],"PARAM")==0&&strcmp(fields[1],"SEG")==0&&
       (strcmp(fields[2],"A")==0||strcmp(fields[2],"D")==0)) {
        (void)UART_HandleParameterSegment(fields,count,strcmp(fields[2],"D")==0);
    } else if((count==19U || count==25U)&&strcmp(fields[0],"PARAM")==0&&strcmp(fields[1],"CASCADE")==0&&
       (strcmp(fields[2],"A")==0||strcmp(fields[2],"D")==0)) {
        (void)UART_HandleParameterCascade(fields,count,strcmp(fields[2],"D")==0);
    } else if (count == 4U && strcmp(fields[0], "PARAM") == 0 &&
               strcmp(fields[1], "GROUP") == 0 && strcmp(fields[2], "COMMIT") == 0 &&
               (strcmp(fields[3], "A") == 0 || strcmp(fields[3], "D") == 0)) {
        const char group = fields[3][0];
        if (s_uart_stage_group != group || !UART_CommitCurrentParameterGroup()) {
            UART_ErrParam("GROUP_INCOMPLETE");
        } else {
            (void)UART_QueueFormat("OK,PARAM,GROUP,COMMIT,%s", fields[3]);
        }
    } else if (count == 2U && strcmp(fields[0], "PARAM") == 0 && strcmp(fields[1], "COMMIT") == 0) {
        if(!s_uart_dual_transaction_active){UART_ErrParam("BEGIN_REQUIRED");return;}
        if(s_uart_stage_group!='X' || !s_uart_acceleration_group_committed || !s_uart_deceleration_group_committed){
            UART_ErrParam("INCOMPLETE_TABLE");return;}
        if(!Modifiy_FinalizeStagedConfiguration(s_uart_same_direction_strategy)){
            UART_ErrParam("INVALID_TABLE");return;}
        s_uart_dual_transaction_active=false;
        s_uart_stage_group=0; s_uart_acceleration_group_committed=false; s_uart_deceleration_group_committed=false;
        UART_ClearStageBuffers();
        UART_ResumeOutputAfterParameterTransaction();
        (void)UART_QueueLine("OK,PARAM,COMMIT");
    } else if (count == 2U && strcmp(fields[0], "PARAM") == 0 && strcmp(fields[1], "ABORT") == 0) {
        const bool was_active = s_uart_dual_transaction_active;
        const bool partial_applied = s_uart_transaction_has_applied_group;
        s_uart_dual_transaction_active=false; s_uart_stage_group=0;
        if(partial_applied) Modifiy_Init(); /* no rollback copy fits in SRAM; fail-safe to known defaults */
        UART_ClearStageBuffers();
        s_uart_acceleration_group_committed=false; s_uart_deceleration_group_committed=false;
        s_uart_transaction_has_applied_group=false;
        /* Only a real transaction owns the output. A host that retries an ABORT
           after the transaction already ended must not cut a running inverter. */
        if (was_active) UART_ResumeOutputAfterParameterTransaction();
        (void)UART_QueueLine("OK,PARAM,ABORT");
    } else if (count == 2U && strcmp(fields[0], "FREQ") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("FREQ,%u", (unsigned)g_freq_x10);
    } else if (count == 3U && strcmp(fields[0], "FREQ") == 0 &&
               strcmp(fields[1], "SET") == 0) {
        long freq_x10;
        if (s_uart_parameter_output_paused) {
            (void)UART_QueueLine("ERR,FREQ,PARAM_TRANSACTION_ACTIVE");
        } else if (!UART_ParseLong(fields[2], 0L, UART_PROTOCOL_FREQ_MAX, &freq_x10)) {
            (void)UART_QueueLine("ERR,FREQ,RANGE");
        } else if (!App_SetFrequencyX10((uint32_t)freq_x10)) {
            (void)UART_QueueLine("ERR,FREQ,NOT_IN_TABLE");
        } else {
            (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, HAL_GetTick());
            (void)UART_QueueFormat("OK,FREQ,SET,%u", (unsigned)g_freq_x10);
        }
    } else if (count == 3U && strcmp(fields[0], "FREQ") == 0 &&
               strcmp(fields[1], "RATE") == 0) {
        long rate_x10_s;
        if (s_uart_parameter_output_paused) {
            (void)UART_QueueLine("ERR,FREQ,PARAM_TRANSACTION_ACTIVE");
            return;
        }
        /* Signed rate unit is 0.1 Hz/s. GUI maps its lever locally and only
           sends this number; the firmware intentionally has no notch enum. */
        if (!UART_ParseLong(fields[2], -20000L, 20000L, &rate_x10_s)) {
            (void)UART_QueueLine("ERR,FREQ,RATE_RANGE");
        } else if (!VVVF_FrequencyRamp_SetRate(&g_frequency_ramp, (int32_t)rate_x10_s, HAL_GetTick())) {
            (void)UART_QueueLine("ERR,FREQ,RATE_RANGE");
        } else {
            (void)UART_QueueFormat("OK,FREQ,RATE,%d", (int)rate_x10_s);
        }
    } else if (count == 4U && strcmp(fields[0], "RATIO") == 0 &&
               strcmp(fields[1], "RATE") == 0) {
        long down_rate, up_rate;
        if (!UART_ParseLong(fields[2], 1L, 5000L, &down_rate) ||
            !UART_ParseLong(fields[3], 1L, 5000L, &up_rate)) {
            (void)UART_QueueLine("ERR,RATIO,RATE_RANGE");
        } else if (!RatioRamp_SetRates((uint16_t)down_rate, (uint16_t)up_rate, HAL_GetTick())) {
            (void)UART_QueueLine("ERR,RATIO,RATE_RANGE");
        } else {
            (void)UART_QueueFormat("OK,RATIO,RATE,%ld,%ld", down_rate, up_rate);
        }
    } else if (count == 3U && strcmp(fields[0], "RATIO") == 0 &&
               strcmp(fields[1], "COAST") == 0) {
        long coast;
        if (!UART_ParseLong(fields[2], 0L, 1L, &coast)) {
            (void)UART_QueueLine("ERR,RATIO,COAST_RANGE");
        } else {
            (void)RatioRamp_SetCoast(coast != 0L, HAL_GetTick());
            (void)UART_QueueFormat("OK,RATIO,COAST,%u", coast != 0L ? 1U : 0U);
        }
    } else if (count == 2U && strcmp(fields[0], "RATIO") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        uint16_t down_rate, up_rate;
        RatioRamp_GetRates(&down_rate, &up_rate);
        (void)UART_QueueFormat("RATIO,%u,%u,%u,%u", (unsigned)down_rate,
            (unsigned)up_rate, (unsigned)(RatioRamp_IsCoasting() ? 1U : 0U),
            (unsigned)RatioRamp_GetScaleMilli());
    } else if (count == 2U && strcmp(fields[0], "MOD") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        const ModulationConfig_t *cfg = Modifiy_GetConfig();
        (void)UART_QueueFormat("MOD,%s,%u,%ld,%ld,%u,%u",
            UART_ModeName(cfg->mode), (unsigned)cfg->waveform,
            (long)UART_ScaleFloat(cfg->modulation_ratio, (int32_t)UART_PROTOCOL_RATIO_SCALE),
            (long)UART_ScaleFloat(UART_CarrierParameter(cfg), (int32_t)UART_PROTOCOL_FREQ_SCALE),
            (unsigned)cfg->sync_n, (unsigned)cfg->switchangle_bank);
    } else if (count == 2U && strcmp(fields[0], "CURRENT") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        int32_t ma[3] = {0, 0, 0};
        uint16_t slow[2] = {0U, 0U};
        ADC_ReadTelemetry(ma, slow);
        (void)UART_QueueFormat("CURRENT,%ld,%ld,%ld,%lu,%lu",
            (long)ma[0], (long)ma[1], (long)ma[2],
            (unsigned long)ADC_BusMillivolt(slow[0]),
            (unsigned long)slow[1]);
    } else if (count == 3U && strcmp(fields[0], "CURRENT") == 0 &&
               strcmp(fields[1], "STREAM") == 0) {
        long on;
        if (!UART_ParseLong(fields[2], 0L, 1L, &on)) {
            (void)UART_QueueLine("ERR,CURRENT,STREAM_RANGE");
        } else if (on != 0L) {
            /* Binary current stream and the PWM/phase streams share the single
               capture mode, so a different active stream must be stopped first. */
            if (WaveCapture_StreamActive() && !UART_WaveStream_IsCurrentActive()) {
                (void)UART_QueueLine("ERR,CURRENT,STREAM_BUSY");
            } else if (UART_WaveStream_StartCurrent()) {
                (void)UART_QueueLine("OK,CURRENT,STREAM,START");
            } else {
                (void)UART_QueueLine("ERR,CURRENT,STREAM_BUSY");
            }
        } else {
            UART_WaveStream_StopCurrent();
            (void)UART_QueueLine("OK,CURRENT,STREAM,STOP");
        }
    } else if (count == 2U && strcmp(fields[0], "CURRENT") == 0 &&
               strcmp(fields[1], "STREAM") == 0) {
        (void)UART_QueueFormat("CURRENT,STREAM,%u",
            (unsigned)(UART_WaveStream_IsCurrentActive() ? 1U : 0U));
    } else if (count >= 2U && strcmp(fields[0], "CSENSE") == 0) {
        if (strcmp(fields[1], "GET") == 0 && count == 2U) {
            int32_t ma[3] = {0, 0, 0};
            uint8_t valid = 0U, rec = 0U;
            ADCSampleDiagnostics_t diag;
            /* DTC is current-sensor independent at the control level, but the
               low-side sampler is now kept running for telemetry, so CSENSE
               returns the real currents (and diagnostics) here too. */
            (void)ADC_ReadCurrents(ma, &valid, &rec);
            ADC_GetSampleDiagnostics(&diag);
            /* software_samples / rejected_samples / degenerate_windows are the
               three counters that separate "the stage really is at 0 A" from
               "the sampler never got a valid window". See adc_measurement.c. */
            (void)UART_QueueFormat(
                "CSENSE,%ld,%ld,%ld,%u,%u,%u,%lu,%lu,%u,%u,%lu,%lu,%lu",
                (long)ma[0], (long)ma[1], (long)ma[2],
                (unsigned)valid, (unsigned)rec, (unsigned)diag.divider,
                (unsigned long)diag.sequence, (unsigned long)diag.window_low_count,
                (unsigned)diag.window_counts, (unsigned)diag.trigger_dead,
                (unsigned long)diag.software_samples,
                (unsigned long)diag.rejected_samples,
                (unsigned long)diag.degenerate_windows);
        } else if (strcmp(fields[1], "CAL") == 0) {
            /* Capture a fresh zero offset; only legal with the stage idle. */
            if (!ADC_IsOutputIdle()) {
                (void)UART_QueueLine("ERR,CSENSE,NOT_IDLE");
            } else {
                ADC_CurrentSenseRecalibrate();
                (void)UART_QueueLine("OK,CSENSE,CALIBRATED");
            }
        } else if (strcmp(fields[1], "DEADBAND") == 0) {
            if (count >= 3U) {
                long v;
                if (UART_ParseLong(fields[2], 0L, 100000L, &v)) {
                    ADC_SetLowEndDeadbandMa((int32_t)v);
                    (void)UART_QueueLine("OK,CSENSE,DEADBAND");
                } else {
                    (void)UART_QueueLine("ERR,CSENSE,DEADBAND");
                }
            } else {
                (void)UART_QueueFormat("CSENSE,DEADBAND,%ld",
                                       (long)ADC_GetLowEndDeadbandMa());
            }
        } else if (strcmp(fields[1], "EMA") == 0) {
            if (count >= 3U) {
                long v;
                if (UART_ParseLong(fields[2], 0L, 255L, &v)) {
                    ADC_SetEmaDivisor((uint8_t)v);
                    (void)UART_QueueLine("OK,CSENSE,EMA");
                } else {
                    (void)UART_QueueLine("ERR,CSENSE,EMA");
                }
            } else {
                (void)UART_QueueFormat("CSENSE,EMA,%u",
                                       (unsigned)ADC_GetEmaDivisor());
            }
        } else if (strcmp(fields[1], "AUTOCAL") == 0) {
            if (count >= 3U) {
                long v;
                if (UART_ParseLong(fields[2], 0L, 1L, &v)) {
                    ADC_SetAutoCalEnabled(v != 0L);
                    (void)UART_QueueLine("OK,CSENSE,AUTOCAL");
                } else {
                    (void)UART_QueueLine("ERR,CSENSE,AUTOCAL");
                }
            } else {
                (void)UART_QueueFormat("CSENSE,AUTOCAL,%u",
                                       (unsigned)(ADC_GetAutoCalEnabled() ? 1U : 0U));
            }
        } else if (strcmp(fields[1], "DIAG") == 0) {
            ADCLowEndDiagnostics_t le;
            ADC_GetLowEndDiagnostics(&le);
            (void)UART_QueueFormat("CSENSE,DIAG,%ld,%u,%u,%lu,%u,%u,%u",
                (long)le.deadband_ma, (unsigned)le.ema_divisor,
                (unsigned)le.autocal_enabled, (unsigned long)le.autocal_count,
                (unsigned)le.offset_raw[0], (unsigned)le.offset_raw[1],
                (unsigned)le.offset_raw[2]);
        } else {
            (void)UART_QueueLine("ERR,CSENSE,UNKNOWN");
        }
    } else if (count == 2U && strcmp(fields[0], "FAULT") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("FAULT,%u,%lu,%u",
            (unsigned)(Protection_IsLatched() ? 1U : 0U),
            (unsigned long)Protection_GetFaultCount(),
            (unsigned)(Protection_IsDischarging() ? 1U : 0U));
    } else if (count == 2U && strcmp(fields[0], "FAULT") == 0 &&
               strcmp(fields[1], "INFO") == 0) {
        /* Extended protection snapshot: latch, live BKIN level, fault count,
           discharge state, last fault tick, release debounce, current tick.
           The first three fields keep the FAULT,GET layout for easy parsing. */
        (void)UART_QueueFormat("FAULT,INFO,%u,%u,%lu,%u,%lu,%lu,%lu",
            (unsigned)(Protection_IsLatched() ? 1U : 0U),
            (unsigned)(Protection_IsBkinActive() ? 1U : 0U),
            (unsigned long)Protection_GetFaultCount(),
            (unsigned)(Protection_IsDischarging() ? 1U : 0U),
            (unsigned long)Protection_GetLastFaultTickMs(),
            (unsigned long)Protection_GetReleaseDebounce(),
            (unsigned long)HAL_GetTick());
    } else if (count == 3U && strcmp(fields[0], "FAULT") == 0 &&
               strcmp(fields[1], "DEBOUNCE") == 0) {
        long ms;
        if (!UART_ParseLong(fields[2], 0L, 60000L, &ms)) {
            (void)UART_QueueLine("ERR,FAULT,DEBOUNCE_RANGE");
        } else {
            Protection_SetReleaseDebounce((uint32_t)ms);
            (void)UART_QueueFormat("OK,FAULT,DEBOUNCE,%lu", (unsigned long)ms);
        }
    } else if (count == 2U && strcmp(fields[0], "FAULT") == 0 &&
               strcmp(fields[1], "CLEAR") == 0) {
        if (Protection_Clear()) {
            (void)UART_QueueLine("OK,FAULT,CLEAR");
        } else {
            (void)UART_QueueLine("ERR,FAULT,ACTIVE");
        }
    } else if (count == 2U && strcmp(fields[0], "ENC") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        /* Legacy 4-field layout kept for existing clients. */
        (void)UART_QueueFormat("ENC,%ld,%ld,%lu,%u",
            (long)Encoder_GetPosition(), (long)Encoder_GetSpeedRpm(),
            (unsigned long)Encoder_GetIndexCount(),
            (unsigned)Encoder_GetPulsesPerRevolution());
    } else if (count == 2U && strcmp(fields[0], "ENC") == 0 &&
               strcmp(fields[1], "INFO") == 0) {
        /* Extended layout adds a speed-valid flag as field 5. */
        (void)UART_QueueFormat("ENC,INFO,%ld,%ld,%lu,%u,%u",
            (long)Encoder_GetPosition(), (long)Encoder_GetSpeedRpm(),
            (unsigned long)Encoder_GetIndexCount(),
            (unsigned)Encoder_GetPulsesPerRevolution(),
            (unsigned)(Encoder_IsSpeedValid() ? 1U : 0U));
    } else if (count == 3U && strcmp(fields[0], "ENC") == 0 &&
               strcmp(fields[1], "PPR") == 0) {
        long ppr;
        if (!UART_ParseLong(fields[2], 1L, 20000L, &ppr) ||
            !Encoder_SetPulsesPerRevolution((uint16_t)ppr)) {
            (void)UART_QueueLine("ERR,ENC,PPR_RANGE");
        } else {
            (void)UART_QueueFormat("OK,ENC,PPR,%u",
                (unsigned)Encoder_GetPulsesPerRevolution());
        }
    } else if (count == 2U && strcmp(fields[0], "ENC") == 0 &&
               strcmp(fields[1], "RESET") == 0) {
        /* Re-zero the software position accumulator; the hardware counter keeps
           running so no encoder edges are lost across the reset. */
        Encoder_ResetPosition();
        (void)UART_QueueLine("OK,ENC,RESET");
    } else if (count == 3U && strcmp(fields[0], "BUS") == 0 &&
               strcmp(fields[1], "DISCHARGE") == 0) {
        long ms;
        if (!UART_ParseLong(fields[2], 0L, 60000L, &ms)) {
            (void)UART_QueueLine("ERR,BUS,RANGE");
        } else if (SPWM_IsRunning() || SwitchAngle_IsRunning() || DTC_IsRunning()) {
            (void)UART_QueueLine("ERR,BUS,OUTPUT_ACTIVE");
        } else {
            Protection_DischargeRequest((uint32_t)ms);
            (void)UART_QueueFormat("OK,BUS,DISCHARGE,%lu", (unsigned long)ms);
        }
    } else if (count == 2U && strcmp(fields[0], "STATE") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        const ModulationConfig_t *cfg = Modifiy_GetConfig();
        int32_t ma[3] = {0, 0, 0};
        uint16_t raw[2] = {0U, 0U};
        uint8_t mode_id = 255U;
        ADC_ReadTelemetry(ma, raw);
        switch (cfg->mode) {
            case MOD_ASYN: mode_id = 0U; break;
            case MOD_SYNC: mode_id = 1U; break;
            case MOD_Switchangle: mode_id = 2U; break;
            case MOD_SQUARE: mode_id = 3U; break;
            case MOD_DTC: mode_id = 5U; break;
            default: break;
        }
        /* STATE sends the raw modulation ratio m only. Voltage-percent
           conversion is intentionally performed independently by PC/Android.
           Field 5 is m scaled by UART_PROTOCOL_RATIO_SCALE, never a percent. */
        (void)UART_QueueFormat("STATE,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%lu,%lu",
            (unsigned)g_freq_x10, (unsigned)(g_phase_reverse ? 1U : 0U),
            (unsigned)mode_id, (unsigned)cfg->waveform,
            (long)UART_ScaleFloat(cfg->modulation_ratio, (int32_t)UART_PROTOCOL_RATIO_SCALE),
            (long)UART_ScaleFloat(UART_CarrierParameter(cfg), (int32_t)UART_PROTOCOL_FREQ_SCALE),
            (long)ma[0],
            (long)ma[1],
            (long)ma[2],
            (unsigned long)ADC_BusMillivolt(raw[0]),
            (unsigned long)raw[1]);
    } else if (count == 2U && strcmp(fields[0], "DIR") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("DIR,%u", (unsigned)(g_phase_reverse ? 1U : 0U));
    } else if (count == 3U && strcmp(fields[0], "DIR") == 0 &&
               strcmp(fields[1], "SET") == 0) {
        long reverse;
        if (!UART_ParseLong(fields[2], 0L, 1L, &reverse)) {
            (void)UART_QueueLine("ERR,DIR,RANGE");
        } else if (g_freq_x10 != 0U || SPWM_IsRunning() || SwitchAngle_IsRunning() || DTC_IsRunning()) {
            (void)UART_QueueFormat("ERR,DIR,REQUIRES_ZERO_FREQ,%u", (unsigned)g_freq_x10);
        } else if (!SPWM_SetPhaseReverse(reverse != 0L) ||
                   !SwitchAngle_SetPhaseReverse(reverse != 0L)) {
            (void)UART_QueueLine("ERR,DIR,OUTPUT_BUSY");
        } else {
            g_phase_reverse = (reverse != 0L);
            WaveCapture_StreamSetPhaseReverse(g_phase_reverse);
            (void)UART_QueueFormat("OK,DIR,SET,%u", (unsigned)(g_phase_reverse ? 1U : 0U));
        }
    } else if (count == 1U && strcmp(fields[0], "STOP") == 0) {
        if (s_uart_parameter_output_paused) {
            s_uart_saved_freq_x10 = 0U;
            s_uart_saved_freq_rate_x10_s = 0;
            s_uart_saved_output_cutoff = true;
        }
        App_StopOutput();
        (void)UART_QueueLine("OK,STOP");
    } else if (count == 2U && strcmp(fields[0], "GAIN") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("GAIN,%u", (unsigned)g_ratio_gain_x100);
    } else if (count == 2U && strcmp(fields[0], "GAIN") == 0) {
        long gain;
        if (!UART_ParseLong(fields[1], 0L, 200L, &gain)) {
            (void)UART_QueueLine("ERR,GAIN_RANGE");
        } else {
            g_ratio_gain_x100 = (uint16_t)gain;
            App_RefreshEffectiveRatio();
            (void)UART_QueueFormat("OK,GAIN,%u", (unsigned)g_ratio_gain_x100);
        }
    } else if (count == 2U && strcmp(fields[0], "DEADTIME") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        (void)UART_QueueFormat("DEADTIME,%u,%lu", (unsigned)s_deadtime_dtg,
                               (unsigned long)s_deadtime_ns);
    } else if (count == 3U && strcmp(fields[0], "DEADTIME") == 0 &&
               strcmp(fields[1], "SET") == 0) {
        long dtg;
        if (!UART_ParseLong(fields[2], 0L, 255L, &dtg)) {
            (void)UART_QueueLine("ERR,DEADTIME,RANGE");
        } else {
            /* Dead-time may be re-tuned while the bridge is running. On the
               STM32F1 the BDTR.DTG field is freely writable and the new value
               takes effect at the next PWM update event, so changing it on the
               fly cannot create a transient pulse. The previous OUTPUT_ACTIVE
               guard rejected every live tuning attempt, which is why the
               configured dead-time appeared ineffective. */
            uint32_t actual_ns = DeadTime_ApplyDtg((uint8_t)dtg);
            (void)UART_QueueFormat("OK,DEADTIME,%u,%lu", (unsigned)s_deadtime_dtg,
                                   (unsigned long)actual_ns);
        }
    } else if (count >= 1U && strcmp(fields[0], "DEADTIME") == 0) {
        (void)UART_QueueLine("ERR,DEADTIME,FORMAT");
    /*
     * The asynchronous carrier is deliberately free-running; it is never snapped
     * to an integer multiple of the fundamental (that lock is gone). So CARRIER
     * only accepts a format error here.
     */
    } else if (count >= 1U && strcmp(fields[0], "CARRIER") == 0) {
        (void)UART_QueueLine("ERR,CARRIER,FORMAT");
    /*
     * VOFA,<0|1>[,<interval_ms>] -- the optional third field retunes the
     * telemetry period (1..1000 ms). Higher rates need a high baud rate:
     * one telemetry frame is roughly 60 bytes, so 1 ms needs > 500 kbaud.
     */
    } else if (count == 2U && strcmp(fields[0], "VOFA") == 0 &&
               strcmp(fields[1], "GET") == 0) {
        /* Lets the host recover the stream state after a reconnect without
           having to toggle it blindly. */
        (void)UART_QueueFormat("VOFA,%u,%u",
                               s_uart_vofa_stream_enabled ? 1U : 0U,
                               (unsigned)s_uart_vofa_interval_ms);
    } else if (strcmp(fields[0], "VOFA") == 0 &&
               (count == 2U || count == 3U)) {
        long enabled;
        long interval = (long)s_uart_vofa_interval_ms;
        if (!UART_ParseLong(fields[1], 0L, 1L, &enabled) ||
            (count == 3U && !UART_ParseLong(fields[2],
                                            (long)UART_VOFA_INTERVAL_MIN_MS,
                                            (long)UART_VOFA_INTERVAL_MAX_MS,
                                            &interval))) {
            (void)UART_QueueLine("ERR,VOFA_RANGE");
        } else {
            s_uart_vofa_interval_ms = (uint32_t)interval;
            s_uart_vofa_stream_enabled = (enabled != 0L);
            s_uart_vofa_last_tick = HAL_GetTick();
            (void)UART_QueueFormat("OK,VOFA,%u,%u", (unsigned)enabled,
                                   (unsigned)s_uart_vofa_interval_ms);
        }
    } else if (strcmp(fields[0], "CAPTURE") == 0 &&
               count >= 3U && strcmp(fields[1], "STREAM") == 0) {
        if (count == 3U && strcmp(fields[2], "STOP") == 0) {
            WaveCapture_StreamStop();
            (void)UART_QueueLine("OK,CAPTURE,STREAM,STOP");
        } else if (count == 4U && strcmp(fields[2], "START") == 0) {
            long window_ms_value;
            WaveCaptureMode_t stream_mode = WAVE_CAPTURE_NONE;
            uint32_t phase_q32 = 0U;
            uint8_t state_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
            bool align_uv = true;
            const bool tim1_running = ((TIM1->CR1 & TIM_CR1_CEN) != 0U);
            const ModulationConfig_t *stream_cfg = Modifiy_GetConfig();
            if (!UART_ParseLong(fields[3], 0L, 100L, &window_ms_value)) {
                (void)UART_QueueLine("ERR,CAPTURE,STREAM_WINDOW_RANGE");
            } else if (WaveCapture_StreamActive()) {
                (void)UART_QueueLine("ERR,CAPTURE,STREAM_ALREADY_ACTIVE");
            } else {
                /* Mode is inferred from the active waveform engine. The window field
                   is retained for protocol compatibility; streaming itself is continuous. */
                if (DTC_IsRunning()) {
                    /* DTC uses the original 16-bit EVENT format. Its phase
                       marker is generated from the MCU electrical angle once
                       per electrical cycle, independently of gate-edge timing. */
                    stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                    phase_q32 = DTC_GetPhaseQ32();
                    align_uv = false;
                } else if (SwitchAngle_IsRunning()) {
                    /* Same rule as UART_WaveStream_UpdateMode(): the pins are
                       driven with forced output levels scheduled by TIM2, so the
                       waveform exists even when the TIM1 counter is stopped
                       after a coast/suppress stop. */
                    stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                    phase_q32 = SwitchAngle_GetPhaseQ32();
                    align_uv = false;
                } else if (SPWM_IsRunning() && tim1_running) {
                    phase_q32 = SPWM_GetActiveDutyPhaseQ32();
                    if (stream_cfg != NULL && stream_cfg->mode == MOD_SQUARE) {
                        /* Square output is event-streamed at actual timer-update
                           state changes, not reconstructed as PWM duty pulses. */
                        stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                        align_uv = false;
                    } else {
                        stream_mode = WAVE_CAPTURE_PWM;
                        align_uv = (stream_cfg != NULL);
                    }
                }
                WaveCapture_StreamSetPhaseReverse(g_phase_reverse);
                if (WaveCapture_StreamStart(stream_mode, phase_q32, state_mask,
                                            align_uv)) {
                    (void)UART_QueueFormat("OK,CAPTURE,STREAM,START,%s,%lu,%lu,%u",
                        (stream_mode == WAVE_CAPTURE_PWM) ? "PWM" :
                        (stream_mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) ? "EVENT" : "NONE",
                        (unsigned long)TimingClock_CoreHz(),
                        (unsigned long)WaveCapture_TickCycles(), (unsigned)g_freq_x10);
                } else {
                    (void)UART_QueueLine("ERR,CAPTURE,STREAM_BUSY");
                }
            }
        } else {
            (void)UART_QueueLine("ERR,CAPTURE,STREAM_FORMAT");
        }
    } else {
        (void)UART_QueueLine("ERR,UNKNOWN_COMMAND");
    }
}

/*
 * VESC binary frame receive state.
 *
 * Declared ahead of the line parser because its idle watchdog also has to drop
 * an interrupted binary frame; the packet layer itself sits further down, next
 * to the ASCII command parser it coexists with.
 */
#define VESC_RX_IDLE_MS 100U

static struct
{
    uint16_t length;   /* bytes accumulated, header included */
    uint16_t expect;   /* total frame length, 0 until the length field is in */
} s_vesc_rx;

static void Vesc_ResetRx(void);

/*
 * Discard a half-received command line after an idle gap.
 *
 * Called every main-loop pass. Without it a lost terminator left the parser
 * permanently "in command", which gated off telemetry, the parameter dump and
 * the waveform pump and glued the next commands onto the stale fragment.
 */
static void UART_Protocol_PollIdleLine(uint32_t now_ms)
{
    /* An interrupted VESC frame must never wedge the receiver: the host either
       retries or the next start byte resynchronises the parser. */
    if (s_vesc_rx.length != 0U) {
        if ((uint32_t)(now_ms - s_uart_line_last_rx_tick) >= VESC_RX_IDLE_MS) {
            Vesc_ResetRx();
        }
        return;
    }
    if ((s_uart_line_length == 0U) && !s_uart_line_overflow &&
        !s_uart_command_in_progress) {
        return;
    }
    if ((uint32_t)(now_ms - s_uart_line_last_rx_tick) < UART_LINE_IDLE_TIMEOUT_MS) {
        return;
    }
    s_uart_line_length = 0U;
    s_uart_line_overflow = false;
    s_uart_command_in_progress = false;
}

/*
 * Drop a parameter transaction the host stopped feeding.
 *
 * A host that dies between PARAM,BEGIN and PARAM,COMMIT (PC crash, unplugged
 * Bluetooth link, timed-out row) left the transaction flag set, and every
 * later upload was rejected with ERR,PARAM,TRANSACTION_ACTIVE until the board
 * was reset. The board now recovers on its own and restores the output.
 */
static void UART_PollParameterTransaction(uint32_t now_ms)
{
    if (!s_uart_dual_transaction_active) return;
    if ((uint32_t)(now_ms - s_uart_transaction_last_tick) <
        UART_PARAM_TRANSACTION_TIMEOUT_MS) {
        return;
    }
    if (s_uart_transaction_has_applied_group) {
        /* One direction already replaced the live table; no rollback copy fits
           in SRAM, so fall back to the known-good defaults as ABORT does. */
        Modifiy_Init();
    }
    s_uart_dual_transaction_active = false;
    s_uart_stage_group = 0;
    s_uart_acceleration_group_committed = false;
    s_uart_deceleration_group_committed = false;
    s_uart_transaction_has_applied_group = false;
    UART_ClearStageBuffers();
    UART_ResumeOutputAfterParameterTransaction();
    UART_ErrParam("TRANSACTION_TIMEOUT");
}

/* ---------------------- VESC compatible packet layer --------------------- */
/*
 * The board also speaks the VESC serial packet protocol, so a stock VESC host
 * (VESC Tool, VESC Monitor, pyvesc, ...) can drive the bench without any
 * host-side plugin or modified build.
 *
 * Framing follows vedderb/bldc comm/packet.c:
 *   0x02 len payload... crc_hi crc_lo 0x03          (payload 1..255)
 *   0x03 len_hi len_lo payload... crc crc 0x03      (payload >= 255)
 * The CRC is CRC-16/XMODEM (poly 0x1021, init 0) over the payload only.
 *
 * Only the first payload byte selects this path: no ASCII command starts with
 * 0x02/0x03, so both protocols share USART2 without a session mode, and the
 * existing PC application keeps working exactly as before. A partial ASCII
 * line is dropped when a packet start byte arrives, which also makes a mixed
 * link recover by itself.
 *
 * Control mapping. This stage is an open-loop V/f drive, not a FOC ESC, so
 * only the speed axis is a real control variable:
 *   COMM_SET_RPM   -> fundamental frequency. VESC rpm is electrical rpm, so
 *                     f = rpm / 60 exactly, no pole-pair constant needed.
 *   COMM_SET_DUTY  -> the same target, |duty| interpreted as a fraction of the
 *                     widest frequency the committed table covers.
 *   COMM_SET_CURRENT / SET_POS / SET_HANDBRAKE -> no torque or position loop,
 *                     ignored rather than faked.
 *   COMM_SET_CURRENT_BRAKE -> any non-zero brake coasts the stage.
 * Reported "duty" is the normalised frequency reference with the direction
 * sign, so a host that closes its own loop on duty reads back what it
 * commanded instead of an unrelated voltage ratio.
 */

#define VESC_START_SHORT      0x02U
#define VESC_START_LONG       0x03U
#define VESC_END_BYTE         0x03U
#define VESC_MAX_PAYLOAD      255U
#define VESC_SESSION_IDLE_MS 1000U

/* COMM_PACKET_ID values, from vedderb/bldc datatypes.h. */
#define VESC_COMM_FW_VERSION            0U
#define VESC_COMM_GET_VALUES            4U
#define VESC_COMM_SET_DUTY              5U
#define VESC_COMM_SET_CURRENT           6U
#define VESC_COMM_SET_CURRENT_BRAKE     7U
#define VESC_COMM_SET_RPM               8U
#define VESC_COMM_SET_MCCONF           13U
#define VESC_COMM_GET_MCCONF           14U
#define VESC_COMM_GET_MCCONF_DEFAULT   15U
#define VESC_COMM_SET_APPCONF          16U
#define VESC_COMM_GET_APPCONF          17U
#define VESC_COMM_GET_APPCONF_DEFAULT  18U
#define VESC_COMM_TERMINAL_CMD         20U
#define VESC_COMM_PRINT                21U
#define VESC_COMM_ALIVE                30U
#define VESC_COMM_CUSTOM_APP_DATA      36U
#define VESC_COMM_GET_VALUES_SELECTIVE 50U
#define VESC_COMM_PING_CAN             62U

/* Identity reported to the host. The major version tracks the VESC line so a
 * stock tool does not reject the board as "unknown firmware"; the name string
 * is what the operator actually sees in the connection bar. */
#define VESC_FW_MAJOR 6U
#define VESC_FW_MINOR 6U
#define VESC_HW_NAME  "STM32F103C8T6"
#define VESC_FW_NAME  "STM32F103C8T6 VVVF 6.06"

/* mc_fault_code: the only event this board latches is the TIM1 break input,
 * which is wired to the IPM over-current flag. */
#define VESC_FAULT_NONE             0U
#define VESC_FAULT_ABS_OVER_CURRENT 4U

static uint32_t s_vesc_last_packet_tick;
static bool s_vesc_session;

static uint16_t Vesc_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0U;
    while (length-- != 0U) {
        crc ^= (uint16_t)((uint16_t)(*data++) << 8U);
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1U) ^ 0x1021U)
                                          : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

/* Payload builders. The frame is assembled in s_uart_tx_frame with a two-byte
 * hole reserved for the short header, so no second buffer is needed; the bound
 * check leaves room for header, CRC and stop byte. */
static void Vesc_PutU8(uint16_t *index, uint8_t value)
{
    if (((uint32_t)*index + 1U) > (sizeof(s_uart_tx_frame) - 5U)) return;
    ((uint8_t *)s_uart_tx_frame)[(*index)++] = value;
}

static void Vesc_PutU16(uint16_t *index, uint16_t value)
{
    if (((uint32_t)*index + 2U) > (sizeof(s_uart_tx_frame) - 5U)) return;
    uint8_t *p = (uint8_t *)s_uart_tx_frame + *index;
    p[0] = (uint8_t)(value >> 8U);
    p[1] = (uint8_t)value;
    *index = (uint16_t)(*index + 2U);
}

static void Vesc_PutU32(uint16_t *index, uint32_t value)
{
    if (((uint32_t)*index + 4U) > (sizeof(s_uart_tx_frame) - 5U)) return;
    uint8_t *p = (uint8_t *)s_uart_tx_frame + *index;
    p[0] = (uint8_t)(value >> 24U);
    p[1] = (uint8_t)(value >> 16U);
    p[2] = (uint8_t)(value >> 8U);
    p[3] = (uint8_t)value;
    *index = (uint16_t)(*index + 4U);
}

/* VESC "float16"/"float32" are fixed-point fields scaled by the sender, not
 * IEEE half floats: the wire value is round(value * scale) as int16/int32. */
static void Vesc_PutI16Scaled(uint16_t *index, int32_t scaled)
{
    if (scaled > 32767) scaled = 32767;
    if (scaled < -32768) scaled = -32768;
    Vesc_PutU16(index, (uint16_t)scaled);
}

static bool Vesc_SendFrame(uint16_t end_index)
{
    uint8_t *buffer = (uint8_t *)s_uart_tx_frame;
    const uint16_t payload = (uint16_t)(end_index - 2U);
    if ((payload == 0U) || (payload > VESC_MAX_PAYLOAD)) return false;
    const uint16_t crc = Vesc_Crc16(buffer + 2U, payload);
    buffer[0] = VESC_START_SHORT;
    buffer[1] = (uint8_t)payload;
    buffer[end_index++] = (uint8_t)(crc >> 8U);
    buffer[end_index++] = (uint8_t)crc;
    buffer[end_index++] = VESC_END_BYTE;
    return UART_ReplyWrite(buffer, end_index);
}

/* Dedicated buffers: s_uart_tx_frame is owned by Vesc_SendFrame() and reusing
 * it here would overwrite a frame still queued in the TX ring. */
static uint8_t s_vesc_payload[VESC_MAX_PAYLOAD];
static uint8_t s_vesc_out_frame[VESC_MAX_PAYLOAD + 8U];

static bool Vesc_SendAssembled(const uint8_t *payload, uint16_t payload_length)
{
    const uint16_t crc = Vesc_Crc16(payload, payload_length);
    uint16_t index = 0U;
    if ((payload == NULL) || (payload_length == 0U) ||
        (payload_length > VESC_MAX_PAYLOAD)) return false;
    s_vesc_out_frame[index++] = VESC_START_SHORT;
    s_vesc_out_frame[index++] = (uint8_t)payload_length;
    memcpy(&s_vesc_out_frame[index], payload, payload_length);
    index = (uint16_t)(index + payload_length);
    s_vesc_out_frame[index++] = (uint8_t)(crc >> 8U);
    s_vesc_out_frame[index++] = (uint8_t)crc;
    s_vesc_out_frame[index++] = VESC_END_BYTE;
    return UART_ReplyWrite(s_vesc_out_frame, index);
}

static bool Vesc_SendPrintRaw(const uint8_t *data, uint16_t length)
{
    if ((data == NULL) || (length == 0U) ||
        ((uint32_t)length + 1U > VESC_MAX_PAYLOAD)) return false;
    s_vesc_payload[0] = VESC_COMM_PRINT;
    memcpy(&s_vesc_payload[1], data, length);
    return Vesc_SendAssembled(s_vesc_payload, (uint16_t)(length + 1U));
}

bool VescComm_SendCustomData(const uint8_t *data, uint16_t length)
{
    if ((data == NULL) || (length == 0U) ||
        ((uint32_t)length + 1U > VESC_MAX_PAYLOAD)) return false;
    s_vesc_payload[0] = VESC_COMM_CUSTOM_APP_DATA;
    memcpy(&s_vesc_payload[1], data, length);
    return Vesc_SendAssembled(s_vesc_payload, (uint16_t)(length + 1U));
}

static void Vesc_PutString(uint16_t *index, const char *text)
{
    do {
        Vesc_PutU8(index, (uint8_t)*text);
    } while (*text++ != '\0');
}

static void Vesc_SendFirmwareVersion(void)
{
    /* 96-bit unique device id, mirrored so a host can tell boards apart. */
    const uint8_t *uid = (const uint8_t *)0x1FFFF7E8UL;
    uint16_t ind = 2U;
    Vesc_PutU8(&ind, VESC_COMM_FW_VERSION);
    Vesc_PutU8(&ind, VESC_FW_MAJOR);
    Vesc_PutU8(&ind, VESC_FW_MINOR);
    Vesc_PutString(&ind, VESC_HW_NAME);
    for (uint8_t i = 0U; i < 12U; i++) Vesc_PutU8(&ind, uid[i]);
    Vesc_PutU8(&ind, 0U);   /* pairing done      */
    Vesc_PutU8(&ind, 0U);   /* test version      */
    Vesc_PutU8(&ind, 0U);   /* HW_TYPE_VESC      */
    Vesc_PutU8(&ind, 0U);   /* custom config num */
    Vesc_PutU8(&ind, 0U);   /* phase filters     */
    Vesc_PutU8(&ind, 0U);   /* QML UI hardware   */
    Vesc_PutU8(&ind, 0U);   /* QML UI app        */
    Vesc_PutU8(&ind, 0U);   /* NRF flags         */
    Vesc_PutString(&ind, VESC_FW_NAME);
    (void)Vesc_SendFrame(ind);
}

static void Vesc_SendValues(uint8_t packet_id, uint32_t mask)
{
    int32_t phase_ma[3] = {0, 0, 0};
    uint16_t slow_raw[2] = {0U, 0U};
    ADC_ReadTelemetry(phase_ma, slow_raw);

    int32_t peak_ma = 0;
    for (uint8_t i = 0U; i < 3U; i++) {
        const int32_t magnitude = (phase_ma[i] < 0) ? -phase_ma[i] : phase_ma[i];
        if (magnitude > peak_ma) peak_ma = magnitude;
    }

    /* Duty is reported as the normalised speed reference: g_freq_x10 * 1000
     * stays below 2^31 for the 20 kHz ceiling, so no 64-bit divide is needed. */
    const uint32_t table_max_x10 = App_ClampFrequencyToTable(APP_FREQ_MAX_X10);
    int32_t duty_q1000 = 0;
    if (table_max_x10 != 0U) {
        duty_q1000 = (int32_t)(((uint32_t)g_freq_x10 * 1000U) / table_max_x10);
    }
    const int32_t rpm = (int32_t)g_freq_x10 * 6;   /* ERPM = 60 * f */
    const int32_t signed_duty = g_phase_reverse ? -duty_q1000 : duty_q1000;
    const int32_t signed_rpm = g_phase_reverse ? -rpm : rpm;
    const int32_t v_in_q10 = (int32_t)(ADC_BusMillivolt(slow_raw[0]) / 100U);
    const int32_t current_q100 = peak_ma / 10;      /* A * 100 */
    const int32_t tachometer = Encoder_GetPosition();
    const uint8_t fault = Protection_IsLatched() ? VESC_FAULT_ABS_OVER_CURRENT
                                                 : VESC_FAULT_NONE;

    uint16_t ind = 2U;
    Vesc_PutU8(&ind, packet_id);
    if (packet_id == VESC_COMM_GET_VALUES_SELECTIVE) Vesc_PutU32(&ind, mask);
    if ((mask & (1UL << 0)) != 0UL)  Vesc_PutI16Scaled(&ind, 0);        /* temp FET   */
    if ((mask & (1UL << 1)) != 0UL)  Vesc_PutI16Scaled(&ind, 0);        /* temp motor */
    if ((mask & (1UL << 2)) != 0UL)  Vesc_PutU32(&ind, (uint32_t)current_q100);
    if ((mask & (1UL << 3)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* input current: no DC-link sensor */
    if ((mask & (1UL << 4)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* id */
    if ((mask & (1UL << 5)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* iq */
    if ((mask & (1UL << 6)) != 0UL)  Vesc_PutI16Scaled(&ind, signed_duty);
    if ((mask & (1UL << 7)) != 0UL)  Vesc_PutU32(&ind, (uint32_t)signed_rpm);
    if ((mask & (1UL << 8)) != 0UL)  Vesc_PutI16Scaled(&ind, v_in_q10);
    if ((mask & (1UL << 9)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* amp hours */
    if ((mask & (1UL << 10)) != 0UL) Vesc_PutU32(&ind, 0U);
    if ((mask & (1UL << 11)) != 0UL) Vesc_PutU32(&ind, 0U);             /* watt hours */
    if ((mask & (1UL << 12)) != 0UL) Vesc_PutU32(&ind, 0U);
    if ((mask & (1UL << 13)) != 0UL) Vesc_PutU32(&ind, (uint32_t)tachometer);
    if ((mask & (1UL << 14)) != 0UL) {
        Vesc_PutU32(&ind, (uint32_t)((tachometer < 0) ? -tachometer : tachometer));
    }
    if ((mask & (1UL << 15)) != 0UL) Vesc_PutU8(&ind, fault);
    if ((mask & (1UL << 16)) != 0UL) Vesc_PutU32(&ind, 0U);             /* position PID */
    if ((mask & (1UL << 17)) != 0UL) Vesc_PutU8(&ind, 0U);              /* controller id */
    if ((mask & (1UL << 18)) != 0UL) {
        Vesc_PutI16Scaled(&ind, 0);
        Vesc_PutI16Scaled(&ind, 0);
        Vesc_PutI16Scaled(&ind, 0);
    }
    if ((mask & (1UL << 19)) != 0UL) Vesc_PutU32(&ind, 0U);             /* vd */
    if ((mask & (1UL << 20)) != 0UL) Vesc_PutU32(&ind, 0U);             /* vq */
    if ((mask & (1UL << 21)) != 0UL) Vesc_PutU8(&ind, 0U);              /* timeout/kill-sw */
    (void)Vesc_SendFrame(ind);
}

/* Configuration blobs are not mapped onto this board's modulation tables.
 * A zero signature makes VESC Tool report a mismatch instead of silently
 * overwriting the table engine; control, telemetry and Terminal still work. */
static void Vesc_SendConfigPlaceholder(uint8_t packet_id)
{
    uint16_t ind = 2U;
    Vesc_PutU8(&ind, packet_id);
    for (uint8_t i = 0U; i < 4U; ++i) Vesc_PutU8(&ind, 0U);
    (void)Vesc_SendFrame(ind);
}

/* A phase-order swap is only legal with the bridge idle, so a direction change
 * requested while running coasts first and then re-arms at the new target.
 * This mirrors what DIR,SET enforces from the line protocol. */
static void Vesc_ApplyTarget(uint32_t target_x10, bool reverse)
{
    if (Protection_IsLatched()) return;

    if (reverse != g_phase_reverse) {
        App_StopOutput();
        if (!SPWM_SetPhaseReverse(reverse) || !SwitchAngle_SetPhaseReverse(reverse)) {
            return;
        }
        g_phase_reverse = reverse;
        WaveCapture_StreamSetPhaseReverse(reverse);
    }

    if (target_x10 == 0U) {
        /* A zero speed command means "no torque", not the 0 Hz DC hold the
           line protocol uses, so the bridge is actually stopped. */
        if ((g_freq_x10 != 0U) || SPWM_IsRunning() ||
            SwitchAngle_IsRunning() || DTC_IsRunning()) {
            App_StopOutput();
        }
        return;
    }

    if (!App_SetFrequencyX10(target_x10)) return;
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10,
                                          HAL_GetTick());
}

static void Vesc_SetRpm(int32_t erpm)
{
    const bool reverse = (erpm < 0);
    const uint32_t magnitude = (erpm < 0) ? (uint32_t)(-(int64_t)erpm)
                                          : (uint32_t)erpm;
    uint32_t freq_x10 = magnitude / 6U;
    if (freq_x10 > APP_FREQ_MAX_X10) freq_x10 = APP_FREQ_MAX_X10;
    Vesc_ApplyTarget(freq_x10, reverse);
}

static void Vesc_SetDuty(int32_t duty_q100000)
{
    const bool reverse = (duty_q100000 < 0);
    const uint32_t magnitude = (duty_q100000 < 0)
                                   ? (uint32_t)(-(int64_t)duty_q100000)
                                   : (uint32_t)duty_q100000;
    const uint32_t table_max_x10 = App_ClampFrequencyToTable(APP_FREQ_MAX_X10);
    uint32_t target_x10 = 0U;

    if ((table_max_x10 != 0U) && (magnitude != 0U)) {
        /* target = |duty| * table_max, split so both products stay 32-bit. */
        const uint32_t whole = magnitude / 1000U;
        const uint32_t fraction = magnitude % 1000U;
        target_x10 = (whole * table_max_x10) / 100U +
                     (fraction * table_max_x10) / 100000U;
        if (target_x10 > APP_FREQ_MAX_X10) target_x10 = APP_FREQ_MAX_X10;
    }
    Vesc_ApplyTarget(target_x10, reverse);
}

/* Small decimal reader for the terminal aliases: parses [+-]digits[.digits]
 * into value*scale without pulling strtof/sscanf into the image. */
static bool Vesc_ParseScaled(const char *text, int32_t scale, int32_t *out)
{
    bool negative = false;
    bool seen = false;
    int64_t value = 0;
    int32_t fraction = 0;
    int32_t divisor = 1;

    if (text == NULL || out == NULL || scale <= 0) return false;
    while (*text == ' ') text++;
    if ((*text == '+') || (*text == '-')) {
        negative = (*text == '-');
        text++;
    }
    while ((*text >= '0') && (*text <= '9')) {
        value = value * 10 + (int64_t)(*text - '0');
        if (value > 2000000000LL) return false;
        seen = true;
        text++;
    }
    if (*text == '.') {
        text++;
        while ((*text >= '0') && (*text <= '9') && (divisor < scale)) {
            fraction = fraction * 10 + (*text - '0');
            divisor *= 10;
            seen = true;
            text++;
        }
    }
    if (!seen) return false;
    while (*text == ' ') text++;
    if (*text != '\0') return false;

    const int64_t scaled = value * scale + ((int64_t)fraction * scale) / divisor;
    *out = (int32_t)(negative ? -scaled : scaled);
    return true;
}

/* VESC terminal muscle memory (rpm / duty / brake) is translated onto the same
 * targets the packet commands set; anything else falls through to the line
 * protocol, so FREQ,SET / STATE,GET / GAIN stay reachable from the terminal. */
static bool Vesc_TerminalAlias(const char *line)
{
    int32_t value;
    if (strncmp(line, "rpm ", 4U) == 0) {
        if (Vesc_ParseScaled(line + 4, 1, &value)) Vesc_SetRpm(value);
        return true;
    }
    if (strncmp(line, "duty ", 5U) == 0) {
        if (Vesc_ParseScaled(line + 5, 100000, &value)) Vesc_SetDuty(value);
        return true;
    }
    if (strncmp(line, "brake", 5U) == 0) {
        App_StopOutput();
        return true;
    }
    return false;
}

/* COMM_TERMINAL_CMD bridges the VESC terminal to the existing line protocol,
 * so every documented command (FREQ,SET / STATE,GET / GAIN / ...) stays
 * reachable from a stock tool. The ASCII reply the handler emits is ignored by
 * a packet-only host and cannot corrupt a frame: whole frames are queued
 * atomically. */
static void Vesc_TerminalCommand(const uint8_t *text, uint16_t length)
{
    if ((length == 0U) || (length >= (UART_PROTOCOL_LINE_SIZE - 1U))) return;
    char *line = (char *)text;
    line[length] = '\0';
    if (!Vesc_TerminalAlias(line)) UART_HandleCommand(line);
    /* UART_HandleCommand() emits zero or more COMM_PRINT frames. The old code
     * also echoed the command itself; a binary host could not tell it apart
     * from a real reply and blocked on a phantom answer. */
}

static void Vesc_HandlePayload(const uint8_t *data, uint16_t length)
{
    if (length == 0U) return;
    s_vesc_last_packet_tick = HAL_GetTick();
    s_vesc_session = true;

    switch (data[0]) {
        case VESC_COMM_FW_VERSION:
            Vesc_SendFirmwareVersion();
            break;

        case VESC_COMM_GET_VALUES:
            Vesc_SendValues(VESC_COMM_GET_VALUES, 0xFFFFFFFFUL);
            break;

        case VESC_COMM_GET_VALUES_SELECTIVE:
            if (length >= 5U) {
                const uint32_t mask = ((uint32_t)data[1] << 24U) |
                                      ((uint32_t)data[2] << 16U) |
                                      ((uint32_t)data[3] << 8U) |
                                      (uint32_t)data[4];
                Vesc_SendValues(VESC_COMM_GET_VALUES_SELECTIVE, mask);
            }
            break;

        case VESC_COMM_GET_MCCONF:
        case VESC_COMM_GET_MCCONF_DEFAULT:
        case VESC_COMM_GET_APPCONF:
        case VESC_COMM_GET_APPCONF_DEFAULT:
            Vesc_SendConfigPlaceholder(data[0]);
            break;

        case VESC_COMM_SET_MCCONF:
        case VESC_COMM_SET_APPCONF:
            /* Accepted without touching the modulation tables. */
            break;

        case VESC_COMM_SET_DUTY:
            if (length >= 5U) {
                const int32_t duty = (int32_t)(((uint32_t)data[1] << 24U) |
                                               ((uint32_t)data[2] << 16U) |
                                               ((uint32_t)data[3] << 8U) |
                                               (uint32_t)data[4]);
                Vesc_SetDuty(duty);
            }
            break;

        case VESC_COMM_SET_RPM:
            if (length >= 5U) {
                const int32_t rpm = (int32_t)(((uint32_t)data[1] << 24U) |
                                              ((uint32_t)data[2] << 16U) |
                                              ((uint32_t)data[3] << 8U) |
                                              (uint32_t)data[4]);
                Vesc_SetRpm(rpm);
            }
            break;

        case VESC_COMM_SET_CURRENT_BRAKE:
            if (length >= 5U && data[1] != 0U) App_StopOutput();
            break;

        case VESC_COMM_SET_CURRENT:
            /* No torque loop on this stage; ignoring is safer than pretending
               a current command was accepted. */
            break;

        case VESC_COMM_TERMINAL_CMD:
            Vesc_TerminalCommand(data + 1, (uint16_t)(length - 1U));
            break;

        case VESC_COMM_PING_CAN: {
            /* Single ESC on the bus, so no CAN nodes answer. */
            uint16_t ind = 2U;
            Vesc_PutU8(&ind, VESC_COMM_PING_CAN);
            Vesc_PutU8(&ind, 0U);
            (void)Vesc_SendFrame(ind);
            break;
        }

        case VESC_COMM_ALIVE:
        default:
            /* Unsupported IDs are dropped, not answered with a fake payload. */
            break;
    }
}

static void Vesc_ResetRx(void)
{
    s_vesc_rx.length = 0U;
    s_vesc_rx.expect = 0U;
}

/* True while a VESC host is exchanging packets. Numeric ASCII telemetry is
 * held off for the duration so the link only carries frames the host can
 * parse; it resumes by itself one second after the last packet, which also
 * restores the PC application without a reconnect. */
static bool Vesc_SessionActive(void)
{
    return s_vesc_session &&
           ((uint32_t)(HAL_GetTick() - s_vesc_last_packet_tick) < VESC_SESSION_IDLE_MS);
}

/* Returns true when the byte belonged to a packet. Returning false means "not
 * a VESC frame", and the caller feeds the byte to the line parser instead. */
static bool Vesc_RxByte(uint8_t byte)
{
    uint8_t *buffer = (uint8_t *)s_uart_line;

    if (s_vesc_rx.length == 0U) {
        if ((byte != VESC_START_SHORT) && (byte != VESC_START_LONG)) return false;
        /* A stray packet start invalidates any half-received ASCII line. The
           in-progress flag gates telemetry and the parameter dump, so it must
           be cleared here as well: while packets keep arriving the idle
           watchdog never sees a gap and would never clear it. */
        s_uart_line_length = 0U;
        s_uart_line_overflow = false;
        s_uart_command_in_progress = false;
    }

    if (s_vesc_rx.length >= sizeof(s_uart_line)) {
        Vesc_ResetRx();
        return true;
    }
    buffer[s_vesc_rx.length++] = byte;

    if (s_vesc_rx.expect == 0U) {
        if (buffer[0] == VESC_START_SHORT) {
            if (s_vesc_rx.length < 2U) return true;
            const uint16_t payload = buffer[1];
            if ((payload == 0U) || (payload > VESC_MAX_PAYLOAD)) {
                Vesc_ResetRx();
                return true;
            }
            s_vesc_rx.expect = (uint16_t)(payload + 5U);
        } else {
            if (s_vesc_rx.length < 3U) return true;
            const uint16_t payload = ((uint16_t)buffer[1] << 8U) | buffer[2];
            /* The 16-bit form is only valid for lengths that do not fit the
               short header, exactly as packet.c enforces. */
            if ((payload < 255U) ||
                (((uint32_t)payload + 6U) > sizeof(s_uart_line))) {
                Vesc_ResetRx();
                return true;
            }
            s_vesc_rx.expect = (uint16_t)(payload + 6U);
        }
    }

    if (s_vesc_rx.length != s_vesc_rx.expect) return true;

    {
        const uint16_t header = (buffer[0] == VESC_START_SHORT) ? 2U : 3U;
        const uint16_t payload = (uint16_t)(s_vesc_rx.expect - header - 3U);
        const uint16_t crc_rx = ((uint16_t)buffer[header + payload] << 8U) |
                                buffer[header + payload + 1U];
        if ((buffer[s_vesc_rx.expect - 1U] == VESC_END_BYTE) &&
            (Vesc_Crc16(buffer + header, payload) == crc_rx)) {
            Vesc_HandlePayload(buffer + header, payload);
        }
    }
    Vesc_ResetRx();
    return true;
}

static void UART_Protocol_ProcessByte(uint8_t byte)
{
    /* VESC frames are the only wire format. Command text enters through
     * COMM_TERMINAL_CMD and is parsed by Vesc_TerminalCommand(). */
    s_uart_line_last_rx_tick = HAL_GetTick();
    (void)Vesc_RxByte(byte);
}

static float App_UserRatioMultiplier(void)
{
    return (float)g_ratio_gain_x100 / 100.0f;
}
static bool App_RatioControlDisabled(void)
{
    return g_ratio_gain_x100 == 0U;
}

static void App_ApplyRatioControls(void)
{
    /* Apply user gain first, then the independent coast/restore modulation ramp. */
    Modifiy_ApplyRatioMultiplier(App_UserRatioMultiplier());
    Modifiy_ApplyOutputScale(RatioRamp_GetScale());
}

static void App_ApplySelectedOutputConfig(void)
{
    if (g_freq_x10 == 0U) {
        if (!g_output_cutoff) App_EnterZeroFrequencyState(false, false);
        return;
    }
    /* While a new parameter table is being staged, never let periodic ramp
       updates re-arm the old modulation engine. Frequency is frozen separately
       and the new table is selected only by the transaction resume path. */
    if (s_uart_parameter_output_paused) {
        App_DisableOutputKeepFrequency();
        return;
    }

    App_ApplyRatioControls();

    /* MOD_SQUARE now maps its modulation index to a chopping duty
       (D = m*pi/4), so the ramp scales the six-step amplitude smoothly. The
       hard gate below is still required: at scale zero the duty is zero and
       the timer must be parked rather than left chopping at 0 % with the
       outputs armed. The same gate also prevents a stale CHM/SPWM engine from
       continuing at zero ratio. This does not clear or stop the UART waveform
       capture ring; captured data remains available for inspection/export. */
    if (App_RatioControlDisabled() || RatioRamp_GetScaleMilli() == 0U) {
        /* Stop only on the transition into suppression (or if an engine was
           unexpectedly re-armed). Avoid repeatedly resetting timer/IRQ flags. */
        if (!g_output_suppressed || SPWM_IsRunning() || SwitchAngle_IsRunning() || DTC_IsRunning()) {
            App_DisableOutputKeepFrequency();
        }
        return;
    }

    g_output_suppressed = false;
    const ModulationConfig_t cfg = *Modifiy_GetConfig();
    if (cfg.mode == MOD_Switchangle) Engine_EnterSwitchAngle(&cfg);
    else if (cfg.mode == MOD_DTC) Engine_EnterDTC(&cfg);
    else Engine_ApplySPWM(&cfg);
}

static void App_DisableOutputKeepFrequency(void)
{
    /* Stopping PWM invalidates an active full-cycle capture. */
    g_switchangle_enter_pending = false;
    g_switchangle_leave_pending = false;
    if (g_engine_state == ENGINE_SWITCHANGLE || SwitchAngle_IsRunning()) {
        SwitchAngle_Stop();
    }
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        DTC_Stop();
    }
    g_engine_state = ENGINE_SPWM;
    SPWM_Stop();
    g_output_suppressed = true;
}


/* No sampling reconciliation exists. The injected sampler listens to TIM1_CC4,
   the compare event the carrier already produces at its peak; no modulation
   engine calls into it and no foreground hook keeps it in sync. Strategy changes
   therefore cannot alter, interrupt or reconfigure current sampling, and
   sampling never writes any TIM1 register that generates the three-phase
   waveform. */

static void App_RefreshEffectiveRatio(void)
{
    if (g_freq_x10 == 0U) {
        if (!g_output_cutoff) App_EnterZeroFrequencyState(false, false);
        return;
    }
    if (Modifiy_Select(g_freq_x10) == 0U) return;
    App_ApplySelectedOutputConfig();
}

static void App_UpdateRatioRamp(void)
{
    if (!RatioRamp_Update(HAL_GetTick())) return;
    if (g_freq_x10 == 0U) return;

    /* Do not return just because output is currently suppressed: on leaving
       coast the first positive ramp step must re-arm the engine. */
    App_ApplySelectedOutputConfig();
}

static void FrequencyRate_UpdateElapsed(void)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = (uint32_t)(now_ms - g_frequency_rate_last_tick_ms);
    /* Random carrier runs on its own microsecond timebase: the protocol now
       accepts intervals down to 0.05 ms, which a 1 ms tick cannot resolve. */
    const uint32_t elapsed_us = App_ElapsedUs();
    const int32_t ramp_frequency = VVVF_FrequencyRamp_Update(&g_frequency_ramp, now_ms);
    if (ramp_frequency < 0) {
        /* The trajectory has passed below 0.0 Hz: now, and only now, cut PWM. */
        App_StopOutput();
        return;
    }
    const uint32_t requested = ((uint32_t)ramp_frequency > APP_FREQ_MAX_X10) ?
                                   APP_FREQ_MAX_X10 : (uint32_t)ramp_frequency;

    if ((g_freq_x10 != 0U) && !g_output_suppressed &&
        !App_RatioControlDisabled() && (RatioRamp_GetScaleMilli() != 0U) &&
        (g_engine_state == ENGINE_SPWM) && !SwitchAngle_IsRunning() &&
        Modifiy_UpdateRandomCarrier(elapsed_us)) {
        Engine_ApplySPWM(Modifiy_GetConfig());
    }

    if (elapsed_ms == 0U) return;
    g_frequency_rate_last_tick_ms = now_ms;

    if (requested != g_freq_x10) {
        if (requested == 0U) {
            App_EnterZeroFrequencyState(false, false); /* keep the negative decel rate for next-tick cutoff */
        } else if (!App_SetFrequencyX10(requested)) {
            /* A table mismatch must not leave a phantom running ramp. */
            (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, now_ms);
        } else if (g_freq_x10 != requested) {
            /* Modifiy_Select may clamp to the configured table endpoint. Stop
               ramping at that actual endpoint rather than retrying forever. */
            (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, now_ms);
        }
    }
}

/*
 * Microsecond timebase derived from the DWT cycle counter. The wrap of the
 * 32-bit counter is handled by unsigned subtraction, so this stays correct as
 * long as consecutive calls are less than 2^32 core cycles apart
 * (2^32 / f_core seconds), which the 10 ms main service interval guarantees.
 */
static uint32_t App_ElapsedUs(void)
{
    const uint32_t now_cycles = DWT->CYCCNT;
    const uint32_t delta_cycles = (uint32_t)(now_cycles - g_random_carrier_last_cycles);
    g_random_carrier_last_cycles = now_cycles;
    return TimingClock_CoreCyclesToUs(delta_cycles);
}

/* Reuse the bounded UART_PutChar/UART_PutUnsigned helpers defined above. */
static void UART_AppendScaled(char *buffer, size_t capacity, size_t *position,
                              uint32_t value, uint32_t scale, uint8_t decimals)
{
    if(scale==0U) return;
    (void)UART_PutUnsigned(buffer,capacity,position,value/scale);
    if(decimals==0U) return;
    (void)UART_PutChar(buffer,capacity,position,'.');
    uint32_t fraction=value%scale, divisor=scale/10U;
    for(uint8_t i=0U;i<decimals;i++) {
        uint32_t digit=(divisor==0U)?0U:fraction/divisor;
        if(digit>9U) digit=9U;
        (void)UART_PutChar(buffer,capacity,position,(char)('0'+digit));
        if(divisor>1U) fraction%=divisor;
        divisor=(divisor>1U)?divisor/10U:0U;
    }
}
static void UART_AppendSignedScaled(char *buffer, size_t capacity, size_t *position,
                                    int32_t value, uint32_t scale, uint8_t decimals)
{
    uint32_t mag;
    if(value<0) { (void)UART_PutChar(buffer,capacity,position,'-'); mag=(uint32_t)(-(int64_t)value); }
    else mag=(uint32_t)value;
    UART_AppendScaled(buffer,capacity,position,mag,scale,decimals);
}

static bool UART_QueueTelemetry(void)
{
    /* Numeric telemetry is expendable: skip it only during a parameter
       transaction/dump or when a whole row cannot fit. Command traffic no
       longer suppresses it - the compact replies are a few bytes and the PC
       demultiplexes numeric rows by field count. */
    /* Telemetry is the lowest-priority producer on the link. Keep a 32-byte
       margin on top of its own frame size so it can never eat into the room a
       command reply needs; the caller re-tries on a later pass. Returns false
       when nothing was queued so the caller does NOT advance its period: the
       waveform pump routinely fills the ring, and consuming the period on a
       skipped attempt starved the PC's numeric panels for seconds. */
    if (s_uart_dual_transaction_active || s_param_dump.active ||
        USART2_GetTxFreeBytes() < (UART_TELEMETRY_FRAME_MAX + 32U)) return false;

    const ModulationConfig_t *cfg = Modifiy_GetConfig();
    char *line = s_uart_tx_frame;
    const size_t cap = sizeof(s_uart_tx_frame);
    size_t pos = 0U;
    uint16_t slow[2] = {0U, 0U};
    int32_t ma[3] = {0, 0, 0};
    uint8_t mode_id = 255U;
    /* Raw modulation ratio m is the only voltage-related quantity sent.
       Do not normalize it or convert it to a percentage in the MCU. */
    float raw_modulation_ratio = cfg->modulation_ratio;
    if (g_output_cutoff || g_output_suppressed) raw_modulation_ratio = 0.0f;
    switch (cfg->mode) {
        case MOD_ASYN: mode_id = 0U; break;
        case MOD_SYNC: mode_id = 1U; break;
        case MOD_Switchangle: mode_id = 2U; break;
        case MOD_SQUARE: mode_id = 3U; break;
        case MOD_DTC: mode_id = 5U; break;
        default: break;
    }
    ADC_ReadTelemetry(ma, slow);
    /* Ten CSV fields: f_Hz,m,mode,waveform,carrier-parameter,Iu,Iv,Iw,Vbus,N.
       The final field is the NTC ADC count N; the PC converts it to Celsius. */
    UART_AppendScaled(line, cap, &pos, g_freq_x10, 10U, 1U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendScaled(line, cap, &pos,
        (uint32_t)(raw_modulation_ratio * 10000.0f + 0.5f), 10000U, 4U);
    (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, mode_id); (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, (unsigned)cfg->waveform); (void)UART_PutChar(line, cap, &pos, ',');
    {
        float carrier_param = UART_CarrierParameter(cfg);
        UART_AppendScaled(line, cap, &pos,
            (uint32_t)((carrier_param < 0.0f) ? 0U : (carrier_param * 10.0f + 0.5f)), 10U, 1U);
    }
    (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[0], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[1], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[2], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendScaled(line, cap, &pos, ADC_BusMillivolt(slow[0]), 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, (unsigned)slow[1]);
    if (!UART_PutChar(line, cap, &pos, '\n')) return false;
    return Vesc_SendPrintRaw((const uint8_t *)line, (uint16_t)pos);
}

static void App_StopOutput(void)
{
    Modifiy_ResetFrequencyDirection();
    g_output_suppressed = false;
    g_output_cutoff = true;
    g_zero_hold_chm = false;
    g_freq_x10 = 0U;
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, 0, HAL_GetTick());
    /* Do not call Modifiy_Select(0): it resets the user parameter table to
       defaults. Preserve the committed table and only zero the live ratio. */
    Modifiy_ApplyOutputScale(0.0f);
    g_switchangle_enter_pending = false;
    g_switchangle_leave_pending = false;
    if (g_engine_state == ENGINE_SWITCHANGLE || SwitchAngle_IsRunning()) {
        SwitchAngle_Stop();
    }
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        DTC_Stop();
    }
    g_engine_state = ENGINE_SPWM;
    SPWM_Stop();
}

static void App_EnterZeroFrequencyState(bool reset_phase, bool reset_ramp)
{
    if (s_uart_parameter_output_paused) return;
    /* A zero-Hz hold is still an energized PWM state; never use it to bypass
       an already-latched hardware protection event. */
    if (Protection_IsLatched()) {
        App_StopOutput();
        return;
    }
    g_freq_x10 = 0U;
    g_output_cutoff = false;
    g_switchangle_enter_pending = false;
    g_switchangle_leave_pending = false;
    if (reset_ramp) {
        (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, 0, HAL_GetTick());
    }
    App_ApplyRatioControls();

    /* CHM already has explicit phase events. Freeze its final three-phase
       switch state in place; SwitchAngle_Stop() would incorrectly cut MOE. */
    if (g_engine_state == ENGINE_SWITCHANGLE && SwitchAngle_IsRunning()) {
        g_zero_held_phase_q32 = SwitchAngle_CapturePhaseAndHold(
            &g_zero_held_state_mask, NULL);
        g_zero_hold_chm = true;
        g_output_suppressed = false;
        return;
    }
    if (g_engine_state == ENGINE_SWITCHANGLE && g_zero_hold_chm && !SwitchAngle_IsRunning()) {
        g_output_suppressed = false;
        return; /* already holding the last CHM state */
    }
    if (g_engine_state == ENGINE_SWITCHANGLE && !SwitchAngle_IsRunning()) {
        SwitchAngle_Stop();
        g_engine_state = ENGINE_SPWM;
    }
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        DTC_Stop();
        g_engine_state = ENGINE_SPWM;
        g_zero_hold_chm = false;
        g_output_suppressed = true;
        return;
    }

    if (App_RatioControlDisabled() || RatioRamp_GetScaleMilli() == 0U) {
        App_DisableOutputKeepFrequency();
        return;
    }

    ModulationConfig_t zero_cfg = *Modifiy_GetConfig();
    if (zero_cfg.mode == MOD_Switchangle) {
        /* No event schedule is needed at 0 Hz. Keep a carrier alive and freeze
           the selected reference as a static three-phase duty vector. */
        zero_cfg.mode = MOD_ASYN;
        zero_cfg.carrier_frequency = 450.0f;
        zero_cfg.sync_n = 1U;
        zero_cfg.high_frequency_injection_enabled = false;
    }
    if (!(zero_cfg.carrier_frequency >= 0.1f)) zero_cfg.carrier_frequency = 450.0f;
    zero_cfg.high_frequency_injection_enabled = false;
    SPWM_SetFrequency(0U, &zero_cfg);
    SPWM_ApplyPending();
    if (!SPWM_IsRunning()) {
        SPWM_SetPhaseQ32(reset_phase ? 0U : g_zero_held_phase_q32);
        SPWM_Start();
    }
    g_engine_state = ENGINE_SPWM;
    g_zero_hold_chm = false;
    g_output_suppressed = false;
}

static bool App_SetFrequencyX10(uint32_t requested_freq_x10)
{
    if (s_uart_parameter_output_paused) return false;

    /* Even FREQ,SET,0 requests a live PWM hold state, so protection remains
       authoritative and must be checked before the zero-frequency branch. */
    if (Protection_IsLatched()) {
        (void)UART_QueueLine("ERR,FREQ,FAULT_LATCHED");
        return false;
    }
    if (requested_freq_x10 == 0U) {
        App_EnterZeroFrequencyState(g_output_cutoff, true);
        return !g_output_cutoff;
    }

    uint32_t actual_freq_x10 = Modifiy_Select(requested_freq_x10);
    if (actual_freq_x10 == 0U) return false;

    g_freq_x10 = actual_freq_x10;
    g_output_cutoff = false;
    App_ApplySelectedOutputConfig();
    return true;
}
/* USER CODE END 0 */

int main(void)
{
    HAL_Init();

    SystemClock_Config();
    CycleCounter_Init();
    MX_GPIO_Init();

    /* SystemClock_Config changes PCLK1 from reset-default 8 MHz to 36 MHz.
     * Switch to the configured runtime baud after PCLK1 becomes 36 MHz. */
    USART2_PortInit();
    MX_TIM1_Init();
    MX_TIM2_Init();
    ADC_MeasurementInit();
    (void)DeadTime_ApplyDtg(DEADTIME_DEFAULT_DTG);
    Protection_Init();
    Encoder_Init(1000U);

    /* USER CODE BEGIN 2 */
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    Modifiy_Init();
    SPWM_Init();
    SwitchAngle_Init();
    DTC_Init();

    SPWM_ConfigureBase();
    g_command = CMD_KEEP;
    g_engine_state = ENGINE_SPWM;
    g_freq_x10 = 0U;
    /* Power-on default is the cut-off state: no waveform at all. */
    g_output_cutoff = true;
    VVVF_FrequencyRamp_Init(&g_frequency_ramp, 0, (int32_t)UART_PROTOCOL_FREQ_MAX, HAL_GetTick());
    g_frequency_rate_last_tick_ms = HAL_GetTick();
    RatioRamp_Init(HAL_GetTick());
    /*
     * Power-on state is "no waveform", not a 0-Hz PWM hold.
     *
     * App_EnterZeroFrequencyState() is a live, energized output: it keeps a
     * carrier running and freezes the three-phase reference as a static duty
     * vector, so the bridge stays switched on. That state belongs to an
     * explicit request only - a deceleration ramp reaching 0 Hz, or
     * FREQ,SET,0 - and must never be entered automatically at reset.
     * Modifiy_Select(1U) still runs first so STATE/MOD/telemetry report the
     * committed strategy table instead of a zeroed placeholder; the following
     * App_StopOutput() then zeroes the live ratio and gates the power stage
     * off, leaving g_output_cutoff = true and g_freq_x10 = 0.
     */
    (void)Modifiy_Select(1U);
    App_StopOutput();

    g_main_service_last_tick = HAL_GetTick();
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* The sampler runs on its own TIM1_CC4 timebase and only needs this
           service call for its own housekeeping: the slow regular-group
           snapshot, the idle offset maintenance and the software backstop if
           the hardware trigger ever stops. It is called unconditionally and
           first, so it does not depend on a host being connected, on VOFA
           telemetry being enabled, or on the TX ring having room. */
        ADC_MeasurementService();

        {
            uint32_t now = HAL_GetTick();
            uint32_t elapsed_ticks = (now - g_main_service_last_tick) /
                                     MAIN_SERVICE_INTERVAL_MS;
            if (elapsed_ticks != 0U) {
                g_main_service_last_tick +=
                    elapsed_ticks * MAIN_SERVICE_INTERVAL_MS;
            }
            for (uint32_t i = 0U; i < elapsed_ticks; i++) {
                Key_ScanHandler();
                StateMachine_Process();
            }
        }

        {
            const uint32_t service_now = HAL_GetTick();
            Protection_Update(service_now);
            Encoder_Update(service_now);
            if (Protection_ConsumeStopRequest()) {
                App_StopOutput();
                Protection_DischargeRequest(3000U);
                /* Keep the historical bare event for existing clients, then
                   publish a detailed row for the extended host panel. */
                (void)UART_QueueLine("FAULT,BKIN");
                (void)UART_QueueFormat("FAULT,DETAIL,%lu,%u,%lu",
                    (unsigned long)Protection_GetFaultCount(),
                    (unsigned)(Protection_IsBkinActive() ? 1U : 0U),
                    (unsigned long)Protection_GetLastFaultTickMs());
            } else if (Protection_ConsumeReleaseEvent()) {
                (void)UART_QueueFormat("FAULT,RELEASED,%lu,%u",
                    (unsigned long)Protection_GetFaultCount(),
                    (unsigned)(Protection_IsBkinActive() ? 1U : 0U));
            }
        }

        FrequencyRate_UpdateElapsed();

        /* 开关角计划构建/提交完全由专用模块负责。 */
        SwitchAngle_Process();
        Engine_TryEnterSwitchAngle();
        Engine_TryLeaveSwitchAngle();

        /* CHM state edges are event-driven and can have long plateaus. Do not rely
           exclusively on apply_phase_states() to notice the 330-degree trigger:
           sample phase/state in foreground as well. WaveCapture_PhaseService()
           serializes this poll with the precise state-edge ISR caller. */
        {
            /* 200 us watch interval is independent of CHM output edges but light
               enough not to turn every foreground pass into a 64-bit phase divide.
               At 548 Hz it advances by < 40 electrical degrees per poll. */
            static uint32_t last_phase_watch_cycles = 0U;
            const uint32_t watch_now = DWT->CYCCNT;
            const uint32_t watch_period_cycles = TimingClock_CoreHz() / 5000U;
            if ((uint32_t)(watch_now - last_phase_watch_cycles) >= watch_period_cycles) {
                last_phase_watch_cycles = watch_now;
                if (SwitchAngle_IsRunning() && WaveCapture_StreamActive() &&
                    WaveCapture_StreamMode() == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
                    const uint32_t phase_q32 = SwitchAngle_GetPhaseQ32();
                    const uint8_t actual_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
                    const uint32_t sample_cycles = DWT->CYCCNT;
                    WaveCapture_PhaseService(phase_q32, actual_mask, sample_cycles);
                }
            }
        }

        /* Process operator commands before any best-effort telemetry/waveform TX. */
        {
            uint8_t rx_byte;
            while (USART2_TryRead(&rx_byte)) {
                UART_Protocol_ProcessByte(rx_byte);
            }
        }

        {
            /* Deferred command replies take the TX ring first, without ever
               blocking the loop. Everything below is best-effort. */
            UART_PollPendingReplies();
        }

        {
            /* Link self-healing: a lost line terminator or an abandoned
               parameter upload must never wedge the parser or the transaction
               state until the host is reconnected. */
            const uint32_t uart_now = HAL_GetTick();
            UART_Protocol_PollIdleLine(uart_now);
            UART_PollParameterTransaction(uart_now);
        }

        /* Priority 2: one parameter-table row per pass, resumable. It yields
           whenever a command byte is waiting, so a command always wins. */
        UART_ParameterDumpService();

        UART_WaveStream_UpdateMode();
        App_UpdateRatioRamp();

        if (s_uart_vofa_stream_enabled && !Vesc_SessionActive()) {
            /* VOFA numeric telemetry is throttled only while a heavy binary
               PWM/EVENT stream owns the link. The binary CURRENT stream is an
               independent, compact channel and MUST NOT slow VOFA down - the
               host still needs the full 10-field VOFA row for its numeric
               panels and external VOFA monitor. */
            const bool heavy_stream =
                WaveCapture_StreamActive() &&
                (WaveCapture_StreamMode() != WAVE_CAPTURE_CURRENT);
            const uint32_t telemetry_period_ms =
                heavy_stream
                    ? (uint32_t)UART_STREAM_TELEMETRY_INTERVAL_MS
                    : (DTC_IsRunning() ? (uint32_t)UART_DTC_TELEMETRY_INTERVAL_MS
                                         : s_uart_vofa_interval_ms);
            const uint32_t telemetry_now = HAL_GetTick();
            if ((uint32_t)(telemetry_now - s_uart_vofa_last_tick) >= telemetry_period_ms) {
                if (UART_QueueTelemetry()) {
                    s_uart_vofa_last_tick = telemetry_now;
                } else {
                    /* The waveform pump owns the ring right now. Keep the
                       original cadence but retry 2 ms later instead of losing
                       this whole period; otherwise a saturated binary stream
                       can starve the host's numeric panels for seconds. */
                    s_uart_vofa_last_tick = telemetry_now - telemetry_period_ms + 2U;
                }
            }
        }
        /* Priority 3: waveform frames run on every pass. Replies and telemetry
           are already queued (or deferred) above, and the 80-byte TX reserve
           keeps their headroom. Only a parameter-table dump holds the stream. */
        /* Only a parameter WRITE transaction may hold the stream. A PARAM,GET
           dump is read-only and must NOT stop the pump: dumping 8+ rows used to
           leave the scope with no frames, so it froze on the last level ("卡电
          平") and then jumped when the dump finished. The dump already yields
           when the TX ring has >160 bytes queued, and the pump sizes each frame
           to the free space, so both share the link safely. */
        UART_WaveStream_Pump(s_uart_dual_transaction_active);

        /* Apply a pending "BAUD,<rate>" only after everything above has drained,
         * including deferred replies, then watch the trial window that reverts
         * an unconfirmed switch. Changing rate with an ACK still in the FIFO
         * would deliver that ACK at the wrong baud. */
        if (s_uart_pending_count == 0U) {
            USART2_ProcessPendingBaudrate();
        }
        USART2_PollBaudrateTrial(HAL_GetTick());
    }
    /* USER CODE END WHILE */
}

static void CycleCounter_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_random_carrier_last_cycles = 0U;
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 65535;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_OC_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_1);

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_2);

    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_3);

    sConfigOC.OCMode = TIM_OCMODE_TIMING;
    if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) {
        Error_Handler();
    }

    sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime = 48;
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_LOW;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_ENABLE;

    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim2.Instance = TIM2;
    const uint16_t tim2_prescaler = TimingClock_TIM2PrescalerForUsTicks();
    htim2.Init.Prescaler = tim2_prescaler;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 65535U;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        /* At callback entry, the CCR values just latched by this UPDATE still
           represent the current duty phase. Capture them before the SPWM ISR
           advances the accumulator and writes the next CCR preload; using the
           interpolated live getter here adds a carrier-step phase lead. */
        if (WaveCapture_StreamActive() &&
            WaveCapture_StreamMode() == WAVE_CAPTURE_PWM) {
            WaveCapture_PwmService(SPWM_GetActiveDutyPhaseQ32(), DWT->CYCCNT);
        }
        /* 方波策略不在 MCU 上采样。开关序列由上位机按 BLHeli 换向表重建
           （PC/square_wave_model.py），MCU 只负责生成 PWM。原来的分支用
           电角度阈值合成 state，既看不到载波斩波，又白占中断时间；改为按
           6N*f 载波直接采样则需要每电周期 12N 个事件，115200 只能承载其中
           约 1/13，截断后一样失真。 */
        /* TIM1 UPDATE in SPWM then advances the reference for the next carrier. */
        SPWM_TIM1_UpdateISR();
    }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
