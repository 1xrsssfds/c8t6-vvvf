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
#include "modifiy_flash.h"
#include "spwm.h"
#include "dtc.h"
#include "app_switchangle.h"
#include "boot_meta.h"
#include "swa_provision.h"
#include "usart2_io.h"
#include "wave_capture.h"
#include "timing_clock.h"
#include "adc_measurement.h"
#include "protection.h"
#include "encoder.h"
#include "poly_model.h"
#include "uart_wave_stream.h"
#include "device_config.h"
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
/* 频率上限：单位 0.1 Hz；20 kHz = 200000 > uint16，故 freq_x10 均为 uint32。 */
#define APP_FREQ_MAX_X10          MODIFIY_FUNDAMENTAL_MAX_HZ_X10
#define APP_CARRIER_MAX_X10       MODIFIY_CARRIER_MAX_HZ_X10
#define APP_RANDOM_AMP_MAX_X10    MODIFIY_RANDOM_AMPLITUDE_MAX_HZ_X10
#define APP_RANDOM_INTERVAL_MIN_US MODIFIY_RANDOM_INTERVAL_MIN_US
#define APP_RANDOM_INTERVAL_MAX_US MODIFIY_RANDOM_INTERVAL_MAX_US

/* 频率给定斜坡，内联于应用状态机中；
 * 频率单位 0.1 Hz，变化率单位 0.1 Hz/s。 */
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

/* 调制比滑行/恢复斜坡。 */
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
/* 仅有符号频率斜坡，固件中不存在牵引档位状态。 */
static VVVF_FrequencyRamp g_frequency_ramp;
static uint32_t g_frequency_rate_last_tick_ms;
static uint32_t g_random_carrier_last_cycles;
static volatile uint16_t g_ratio_gain_x100 = 100U; /* 用户增益 0.00..2.00 */
static volatile bool g_output_suppressed = false;
/* 0 Hz PWM 保持与功率级关断是不同的输出状态。 */
static volatile bool g_output_cutoff = true;
static volatile bool g_zero_hold_switchangle = false;
static uint32_t g_zero_held_phase_q32 = 0U;
static uint8_t g_zero_held_state_mask = 0xFFU;
static volatile bool g_phase_reverse = false; /* false=U-V-W，true=U-W-V */
static KeyState_t g_key_up = {KEY_UP_Pin, true, 0U};
static KeyState_t g_key_down = {KEY_DOWN_Pin, true, 0U};
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* 初始化与大分支处理函数禁止内联，避免其局部变量叠加到 main / 命令分发栈帧。 */
#define C8T6_NOINLINE __attribute__((noinline))
void C8T6_NOINLINE SystemClock_Config(void);
static void C8T6_NOINLINE MX_GPIO_Init(void);
static void C8T6_NOINLINE MX_TIM1_Init(void);
static void C8T6_NOINLINE MX_TIM2_Init(void);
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
/* 在主循环状态机之前声明，状态机同样响应该暂停标志。 */
static bool s_uart_parameter_output_paused;

static void CycleCounter_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_random_carrier_last_cycles = 0U;
}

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

    /* 退出 DTC 时保持 DTC 矢量有效，将其相位与时间带入载波解算，不查询磁链。 */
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

    if ((g_engine_state == ENGINE_SWITCHANGLE) && !SwitchAngle_IsRunning() && g_zero_hold_switchangle) {
        SwitchAngle_Stop();
        g_engine_state = ENGINE_SPWM;
        g_zero_hold_switchangle = false;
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

    /* DTC 同时占用 TIM2/TIM1，SWAngle 接管前先捕获其相位与矢量，COM 交接期间桥臂保持使能。 */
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
        SwitchAngle_SetTarget(SwitchAngle_M_Scaled_To_Q16(cfg->modulation_ratio_scaled),
                              g_freq_x10);
        return;
    }

    SwitchAngle_SetBankById(cfg->switchangle_bank);
    SwitchAngle_SetTarget(SwitchAngle_M_Scaled_To_Q16(cfg->modulation_ratio_scaled),
                          g_freq_x10);

    if (SPWM_IsRunning()) {
        /* 一次捕获不能跨越 SPWM 与开关角两个引擎视为同一有效周期。 */
        SPWM_SetFundamentalFrequency(g_freq_x10);
        g_switchangle_enter_pending = true;
        return;
    }

    uint32_t phase_q32 = from_dtc ? dtc_phase :
                         (g_zero_hold_switchangle ? g_zero_held_phase_q32 : 0U);
    uint8_t held = from_dtc ? dtc_state :
                   (g_zero_hold_switchangle ? g_zero_held_state_mask : 0xFFU);
    uint32_t cycle_anchor = from_dtc ? dtc_anchor : DWT->CYCCNT;
    bool started = SwitchAngle_StartAtPhase(phase_q32, held, cycle_anchor, g_freq_x10);
    if (SwitchAngle_IsRunning()) {
        g_engine_state = ENGINE_SWITCHANGLE;
        g_zero_hold_switchangle = false;
    } else if (started) {
        g_engine_state = ENGINE_SWITCHANGLE;
        g_zero_hold_switchangle = false;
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

    /* 已在运行的 DTC 实例只更新指令，保持相位与时基；状态机重访同一策略行时不重启。 */
    if (g_engine_state == ENGINE_DTC && DTC_IsRunning()) {
        DTC_SetCommand(g_freq_x10,
            (uint16_t)((cfg->modulation_ratio_scaled + 500L) / 1000L),
            g_phase_reverse, &cfg->dtc);
        return;
    }

    /* 从当前活动引擎做相位匹配交接：原子捕获相位与瞬时上管逻辑状态，
     * 停止旧时基而不关断桥臂输出；DTC_StartAtPhase 将捕获角度从 cycle_anchor
     * 投影到接管时刻，并在一次 COM 事件中以强制状态替换 PWM/SWAngle 比较行为。 */
    if (SwitchAngle_IsRunning()) {
        (void)SwitchAngle_GetNextEdgeCoreCycles(&hold_cycles);
        phase_q32 = SwitchAngle_CapturePhaseAndHold(&held_state, &cycle_anchor);
        phase_valid = true;
    } else if (SPWM_IsRunning()) {
        (void)SPWM_GetNextEdgeCoreCycles(&hold_cycles);
        phase_q32 = SPWM_CapturePhaseAndHold(&held_state, &cycle_anchor);
        phase_valid = true;
    } else if (g_zero_hold_switchangle) {
        phase_q32 = g_zero_held_phase_q32;
        held_state = g_zero_held_state_mask;
        cycle_anchor = DWT->CYCCNT;
        phase_valid = true;
    }

    /* 源引擎保持正向基波相位，通过交换 V/W 实现逆序；DTC 以递减的 alpha-beta
      参考角表示逆序，交接前将捕获相位关于零镜像，以保持同一物理电角度。 */
    if (phase_valid && g_phase_reverse) phase_q32 = 0U - phase_q32;

    DTC_SetCommand(g_freq_x10,
        (uint16_t)((cfg->modulation_ratio_scaled + 500L) / 1000L),
        g_phase_reverse, &cfg->dtc);

    /* 有运行中的源引擎时做相位连续的交接启动；从停止状态直接进入 DTC 时
     * 没有可交接的相位，按软件零相位启动，避免只改模式却不运行。 */
    {
        bool started = phase_valid ?
            DTC_StartFromHandover(phase_q32, held_state, cycle_anchor, hold_cycles) :
            DTC_StartAtPhase(0U, 0U, DWT->CYCCNT, false);
        if (started) {
            g_engine_state = ENGINE_DTC;
            g_zero_hold_switchangle = false;
            g_output_suppressed = false;
            /* 此处不调用采样器：DTC 电流仅用于遥测，磁链环不读取它们；
               注入采样由公共低边导通窗口内的 TIM1_CC4 触发，与其他模式一致，
               无需引擎侧配置；DTC 上报换相边沿以便振铃消隐生效。 */
        } else {
            /* 显式处理失败：频率或指令超出受控范围时不得声称 DTC 占用桥臂；
               采样器不受引擎切换影响，无需清理。 */
            DTC_Stop();
            g_engine_state = ENGINE_SPWM;
            g_output_suppressed = true;
        }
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

    /* 交接条件：目标相位处旧 PWM 三相电平 == 预建开关角计划电平。 */
    uint32_t phase_q32;
    uint8_t live_state;
    uint32_t cycle_anchor;
    SPWM_GetPhaseAndOutputState(&phase_q32, &live_state, &cycle_anchor);
    if (Engine_StateMismatch(live_state,
            SwitchAngle_GetStateAtPhase(phase_q32)) != 0U) {
        return;
    }

    /* 确定性驻留对齐：SWAngle 计划的下一边沿须与载波矢量的下一边沿同时到达。
     * 不设候选列表、评分或磁链阈值；尚未对齐则继续维持载波。 */
    uint32_t carrier_edge_cycles = 0U;
    uint32_t switchangle_edge_cycles = 0U;
    uint32_t projected_phase = phase_q32 + TimingClock_PhaseAdvanceQ32(
        (uint32_t)(DWT->CYCCNT - cycle_anchor), g_freq_x10);
    if (!SPWM_GetNextEdgeCoreCycles(&carrier_edge_cycles) ||
        !SwitchAngle_TargetNextEdgeCoreCyclesAtPhase(projected_phase,
                                                     &switchangle_edge_cycles)) {
        return;
    }
    uint32_t dwell_tolerance = (carrier_edge_cycles < switchangle_edge_cycles) ?
                               (carrier_edge_cycles / 16U) : (switchangle_edge_cycles / 16U);
    uint32_t floor_tolerance = App_CoreCyclesFromUs(2U);
    if (dwell_tolerance < floor_tolerance) dwell_tolerance = floor_tolerance;
    if (App_CoreCyclesDiff(carrier_edge_cycles, switchangle_edge_cycles) > dwell_tolerance) {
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

    /* 不将开关角捕获与随后的 SPWM 交接拼接为同一周期。 */
    SwitchAngle_SetTarget(SwitchAngle_M_Scaled_To_Q16(cfg->modulation_ratio_scaled),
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
    /* 参数表暂存期间忽略本地频率步进事件，事务在提交或中止前独占输出与频率。 */
    if (s_uart_parameter_output_paused) {
        g_command = CMD_KEEP;
        return;
    }

    /* 本地 PCB +/- 按键产生一次频率步进事件，不对应牵引档位。 */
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

    /* 顺序：先提交下一频率，再定模式；30.9 -> 31.0 Hz 得到 MOD_Switchangle。
     * 频率上限取自 modifiy.c 配置。 */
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
    /* 本地 PCB +/- 按键设定一个离散频率步进，并取消上位机斜坡。 */
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, HAL_GetTick());
    if ((command == CMD_FREQ_UP_STEP) && (g_freq_x10 == previous_freq)) {
        return;
    }
    App_ApplySelectedOutputConfig();

}

/* USART2 文本协议 */
/* 最长协议行为 DTC 段参数行（完整比例块、可选 HFI 块与 DTCFG），
 * 实测约 250 字符；级联层与状态帧更短。384 留出约 35% 余量，
 * 同时从两个行缓冲各回收 128 字节。 */
#define UART_PROTOCOL_LINE_SIZE      384U
/* 每行对应一个 COMM_PRINT 帧。20 KB 内存紧张，帧缓冲保持 255 字节载荷：
  超过该长度的行无法送达，直接上报而不反复重试至上位机超时。 */
#define UART_VESC_TEXT_MAX           254U
#define UART_PROTOCOL_FIELD_COUNT    64U
#define UART_PROTOCOL_SEGMENT_COUNT  MODIFIY_PARAMETER_CAPACITY
#define UART_PROTOCOL_CASCADE_TIER_COUNT MODIFIY_CASCADE_TIER_CAPACITY
#define UART_VOFA_SAMPLE_INTERVAL_MS 10U /* 默认 100 Hz，上位机可重新设定。 */
#define UART_VOFA_INTERVAL_MIN_MS     1U
#define UART_VOFA_INTERVAL_MAX_MS  1000U
/* 波形显示调度：二进制波形/磁链流占用链路时仍保留 10 Hz 数值 VOFA 遥测
 * （每行 100 ms）。主窗口数值、三相电流示波器与转速模型均读取这些行；
 * 流期间完全关闭 VOFA 会使上述面板空白，而更高速率会与 115200 波特率
 * 二进制流争抢带宽。波形泵预留发送空间并按空闲空间定帧长，两路互不饿死；
 * 无流运行时按上位机设定周期发送。 */
#define UART_STREAM_TELEMETRY_INTERVAL_MS 100U
/* DTC 波形流期间无需按默认 100 Hz 发送数值遥测，降为 10 Hz（100 ms）
 * 心跳行，避免与 EVENT 波形流争用 115200 串口带宽。 */
#define UART_DTC_TELEMETRY_INTERVAL_MS    100U
/* 参数读取导出含长行，数值遥测降为慢速心跳，
   使上位机数值面板在导出期间保持更新。 */
#define UART_DUMP_TELEMETRY_INTERVAL_MS   100U
/* 单行遥测含波形/bank 名字符串，按最长行预留 96 字节，
   仅在发送环无法再容纳一帧时跳过，避免波形流饿死遥测。 */
#define UART_TELEMETRY_FRAME_MAX      96U
#define UART_PROTOCOL_FREQ_SCALE     10L
#define UART_PROTOCOL_RATIO_SCALE    1000000L
#define UART_PROTOCOL_EXP_SCALE      1000L
#define UART_PROTOCOL_RATIO_MAX      MODIFIY_RATIO_WIRE_MAX_SCALED
/* 基波上限 20000 Hz，单位 0.1 Hz。 */
#define UART_PROTOCOL_FREQ_MAX       ((long)APP_FREQ_MAX_X10)
/* 载波与随机载波幅度上限 100000 Hz，单位 0.1 Hz。 */
#define UART_PROTOCOL_CARRIER_MAX    ((long)APP_CARRIER_MAX_X10)
#define UART_PROTOCOL_RANDOM_AMP_MAX ((long)APP_RANDOM_AMP_MAX_X10)
/* 随机载波间隔以微秒传输（0.05 ms .. 65.535 s）。 */
#define UART_PROTOCOL_RANDOM_INTERVAL_MIN_US ((long)APP_RANDOM_INTERVAL_MIN_US)
#define UART_PROTOCOL_RANDOM_INTERVAL_MAX_US ((long)APP_RANDOM_INTERVAL_MAX_US)
/* 链路自恢复超时（ms）：
 *   LINE_IDLE     = 250  空闲超过此值丢弃未终止行并复位解析器；单行最坏到达 ~22 ms
 *   PARAM_TXN     = 8000 超时丢弃未完成的 PARAM,BEGIN，释放事务锁
 */
#define UART_LINE_IDLE_TIMEOUT_MS           250U
#define UART_PARAM_TRANSACTION_TIMEOUT_MS   8000U

static char s_uart_line[UART_PROTOCOL_LINE_SIZE];
static uint16_t s_uart_line_length;
/* 共享 384 B 发送行缓冲：
 *   仅前台循环构建行，且逐行完成，单缓冲即可。
 *   不可复用 s_uart_line：UART_HandleCommand() 的字段指针仍指向接收缓冲。
 */
static char s_uart_tx_frame[UART_PROTOCOL_LINE_SIZE];
static bool s_uart_line_overflow;
static bool s_uart_vofa_stream_enabled;
static uint32_t s_uart_vofa_last_tick;
static uint32_t s_uart_vofa_interval_ms = UART_VOFA_SAMPLE_INTERVAL_MS;
/* 同一时刻仅暂存一个方向，节省 2.3 KiB 重复打包 SRAM 表，
 * 每个方向仍支持最多 24 条父行与 24 条级联行；多步上传期间停止逆变器输出。 */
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
/* 仅使用 VESC 协议。行缓冲保留用于 VESC 接收组帧及
 * 经 COMM_TERMINAL_CMD 进入的命令解析。 */
/* 超过 512 字节发送环的长行暂存于此。USART2 在中断中排空发送，
   用 HAL_Delay 阻塞前台等待空间只会饿死波形泵与接收处理。 */
#define UART_PENDING_REPLY_SIZE 512U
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

/* 本地位计数：唯一调用点检查级联层序号，掩码位数不超过
   MODIFIY_CASCADE_TIER_CAPACITY，故循环比链接 libgcc 的 __popcountsi2 更快。 */
static uint16_t UART_PopCount32(uint32_t mask)
{
    uint16_t count = 0U;
    while (mask != 0U) {
        mask &= mask - 1U;
        count++;
    }
    return count;
}

/* 精简十进制格式化，避免把 newlib printf/vsnprintf 引入 Flash。 */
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

/* 精简十六进制格式化：zero_pad 为真时按 width 左补 '0'，width 仅为最小
   宽度，实际位数超出时不截断；upper 控制输出 A-F 或 a-f。 */
static bool UART_PutHex(char *buffer, size_t capacity, size_t *position,
                        unsigned long value, unsigned int width, bool zero_pad,
                        bool upper)
{
    char digits[8U * sizeof(unsigned long) + 1U];
    size_t n = 0U;
    size_t pad;
    const char *hex_chars = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    do {
        digits[n++] = hex_chars[value & 0xFUL];
        value >>= 4U;
    } while (value != 0UL && n < sizeof(digits));
    if (zero_pad) {
        pad = (n < width) ? (width - n) : 0U;
        while (pad-- > 0U) {
            if (!UART_PutChar(buffer, capacity, position, '0')) return false;
        }
    }
    while (n > 0U) {
        if (!UART_PutChar(buffer, capacity, position, digits[--n])) return false;
    }
    return true;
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
            bool zero_pad = false;
            unsigned int width = 0U;
            char conversion;
            if (*format == '0') { zero_pad = true; format++; }
            while (*format >= '0' && *format <= '9') {
                width = width * 10U + (unsigned int)(*format - '0');
                format++;
            }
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
            } else if (conversion == 'x' || conversion == 'X') {
                unsigned long value = is_long ? va_arg(args, unsigned long) : (unsigned long)va_arg(args, unsigned int);
                if (!UART_PutHex(buffer, capacity, position, value, width,
                                 zero_pad, conversion == 'X')) return false;
            } else {
                return false;
            }
        }
    }
    return true;
}

/* 发送行延迟入队，不阻塞前台：
 *   满环时由 UART_PollPendingReplies() 逐拍排空，避免波形泵停顿；
 *   仅短控制应答允许有界等待（UART_ReplyWrite）。TX 环 512 B，
 *   延迟 FIFO 512 B 至少能完整容纳一整条 PARAM 长行（帧长 ≤ 258 B）。 */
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

/* 命令应答仍在等待发送空间时为真。
 * uart_wave_stream.c 据此停止发送波形帧，把串口带宽让给控制应答。 */
bool UART_ControlReplyPending(void)
{
    return (s_uart_pending_count != 0U);
}

/* 在遥测与波形帧之前调用，使应答优先获得空闲发送空间。 */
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

/* 命令应答入队：直接写 TX 环，满则进延迟 FIFO，由主循环每拍的
 * UART_PollPendingReplies() 排空。波形数据与数值遥测走独立通道，
 * 不占用本 FIFO。 */
static bool UART_ReplyWrite(const uint8_t *data, uint16_t length)
{
    if (s_uart_pending_count != 0U) {
        return UART_PendingAppend(data, length);
    }
    if (USART2_QueueWrite(data, length)) return true;
    return UART_PendingAppend(data, length);
}

static bool UART_QueueLineWithTimeout(const char *line, uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (line == NULL) return false;
    /* 一行对应一帧 COMM_PRINT，封装为完整 VESC 帧发送。 */
    return Vesc_SendPrintRaw((const uint8_t *)line, (uint16_t)strlen(line));
}

static bool UART_QueueLine(const char *line)
{
    return UART_QueueLineWithTimeout(line, 120U);
}

/* 参数表行与事务读取保留更长超时。 */
static bool UART_QueueLineWait(const char *line, uint32_t timeout_ms)
{
    return UART_QueueLineWithTimeout(line, timeout_ms);
}

static bool UART_QueueFormat(const char *format, ...)
{
    /* 共享帧缓冲，见 s_uart_tx_frame，避免格式化栈帧过大。 */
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
        parameter->modulation_ratio_scaled = (int32_t)fixed_m;
        parameter->modulation_ratio_start_scaled = parameter->modulation_ratio_scaled;
        parameter->modulation_ratio_end_scaled = parameter->modulation_ratio_scaled;
        parameter->modulation_ratio_exp_x1000 = 1000U;
        parameter->modulation_ratio_limit_scaled = (int32_t)limit_m;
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
        parameter->modulation_ratio_scaled = (int32_t)start_m;
        parameter->modulation_ratio_start_scaled = (int32_t)start_m;
        parameter->modulation_ratio_end_scaled = (int32_t)end_m;
        parameter->modulation_ratio_exp_x1000 = (uint32_t)exponent;
        parameter->modulation_ratio_limit_scaled = (int32_t)limit_m;
        *position += 4U;
    } else {
        return false;
    }

    if (*position >= count ||
        !UART_ParseLong(fields[*position], -UART_PROTOCOL_RATIO_MAX,
                        UART_PROTOCOL_RATIO_MAX, &value)) {
        return false;
    }
    parameter->modulation_ratio_compensation_scaled = (int32_t)value;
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
    else if (strcmp(token, "SWAngle") == 0) *mode = MOD_Switchangle;
    else if (strcmp(token, "CHM") == 0) *mode = MOD_Switchangle; /* CHM 为 SWAngle 的兼容别名。 */
    else if (strcmp(token, "DTC") == 0) *mode = MOD_DTC;
    else return false;
    return true;
}

static bool UART_AppendFormat(char *buffer, size_t capacity, size_t *position,
                                 const char *format, ...);

static bool UART_ParseHfiSettings(char *fields[], size_t count, size_t *position,
                                  bool *enabled, uint32_t *frequency_x10, uint32_t *amplitude_x1e6,
                                  bool *harmonic_proportional, bool *amplitude_proportional)
{
    long en, freq, amp, harmonic, amplitude_ratio;
    if (position == NULL || enabled == NULL || frequency_x10 == NULL || amplitude_x1e6 == NULL ||
        harmonic_proportional == NULL || amplitude_proportional == NULL) return false;
    if (*position >= count) {
        *enabled = false; *frequency_x10 = 3500U; *amplitude_x1e6 = 200000U;
        *harmonic_proportional = false; *amplitude_proportional = false;
        return true;
    }
    if (strcmp(fields[*position], "HFI") != 0 || count - *position < 6U) return false;
    (*position)++;
    if (!UART_ParseLong(fields[*position], 0L, 1L, &en) ||
        !UART_ParseLong(fields[*position + 1U], -10000000L, 10000000L, &freq) ||
        !UART_ParseLong(fields[*position + 2U], -10000000L, 10000000L, &amp) ||
        !UART_ParseLong(fields[*position + 3U], 0L, 1L, &harmonic) ||
        !UART_ParseLong(fields[*position + 4U], 0L, 1L, &amplitude_ratio)) return false;
    *enabled = en == 1L;
    /* 使用 fabsf() 归一化 HFI，负输入等效处理。 */
    *frequency_x10 = (freq < 0L) ? (uint32_t)(-freq) : (uint32_t)freq;
    *amplitude_x1e6 = (amp < 0L) ? (uint32_t)(-amp) : (uint32_t)amp;
    *harmonic_proportional = harmonic == 1L;
    *amplitude_proportional = amplitude_ratio == 1L;
    *position += 5U;
    return true;
}

static bool UART_AppendHfiSettings(char *line, size_t cap, size_t *position,
                                  bool enabled, uint32_t frequency_x10, uint32_t amplitude_x1e6,
                                  bool harmonic_proportional, bool amplitude_proportional)
{
    return UART_AppendFormat(line, cap, position, ",HFI,%u,%lu,%lu,%u,%u",
        enabled ? 1U : 0U,
        (unsigned long)frequency_x10, (unsigned long)amplitude_x1e6,
        harmonic_proportional ? 1U : 0U, amplitude_proportional ? 1U : 0U);
}

/* DTCFG 列到 DTCConfig_t.ref[] 索引的映射；0xFF 表示非参数列
   （来源、环宽、选项位、延迟模式、预热），解析与回显共用同一张 19 列表。 */
static const uint8_t dtc_col_param[19] = {
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, DTC_P_DELAY_MS,
    0xFFU, DTC_P_CURVE_Y1, DTC_P_CURVE_Y2, DTC_P_CURVE_EXP,
    0xFFU, DTC_P_MPOW_A, DTC_P_MPOW_X1, DTC_P_MPOW_X2,
    DTC_P_MPOW_Y1, DTC_P_MPOW_Y2, 0xFFU};
/* 按 DTCFG 列索引的选项位映射，0 表示非标志列；
   解析与回显共用一张 19 项表，省去两张 7 项表与一个循环。 */
static const uint8_t dtc_flag_bit[19] = {
    0U, 0U, DTC_CFG_SMOOTHING, DTC_CFG_LOW_PASS, DTC_CFG_SAMPLE_HOLD,
    DTC_CFG_VARIABLE_DELAY, 0U, 0U, DTC_CFG_CURVE_ENABLE, 0U, 0U, 0U,
    DTC_CFG_MPOW_ENABLE, 0U, 0U, 0U, 0U, 0U, DTC_CFG_PREWARM};
/* 下限均可存入单字节；仅第 1 列（环宽）需要 1e8 上限，故上限用 16 位。 */
static const uint8_t dtc_min8[19] = {0U, 1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
                                     0U, 50U, 0U, 50U, 0U, 1U, 0U, 0U, 0U};
static const uint16_t dtc_max16[19] = {1U, 0U, 1U, 1U, 1U, 1U, 3U, 600U,
                                       1U, 65535U, 65535U, 8000U, 1U, 8000U,
                                       2000U, 2000U, 65535U, 65535U, 1U};
/* 可选 DTCGEONORM 尾部：[4] K、[5] 低通 ms、[6] 更新率/s、[7] 模式。 */
static const uint8_t dtc_ext_min[4] = {1U, 0U, 1U, 0U};
static const uint16_t dtc_ext_max[4] = {0U, 600U, 100U, 2U};

static bool UART_ParseDtcConfig(char *fields[], size_t count, size_t *position,
                                  DTCConfig_t *config)
{
    /* 19 列 DTCFG 均为实际 REF 设置，在此校验并存入 DTCConfig_t，
      由 dtc.c 的环宽调度器逐项使用。 */
    long v[19];
    uint8_t options = 0U;
    if (fields == NULL || position == NULL || config == NULL) return false;
    DTC_GetDefaultConfig(config);
    if (*position >= count || strcmp(fields[*position], "DTCFG") != 0) {
        return true;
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
    if (v[15] <= v[14]) return false; /* M-power 的 X2 必须大于 X1。 */
    config->flags = (uint8_t)(options |
                    (config->flags & DTC_CFG_RATIO_LIMIT_1F));
    config->source = (DTCLoopWidthSource_t)v[0];
    config->loop_width_us_x1000 = (uint32_t)v[1];
    config->delay_mode = (uint8_t)v[6];
    *position += 19U;

    if (*position < count && strcmp(fields[*position], "DTCGEONORM") == 0) {
        long fold_mdeg, radius_encoded;
        if (count - *position < 3U ||
            !UART_ParseLong(fields[*position + 1U], 1000L, 20000L, &fold_mdeg) ||
            !UART_ParseLong(fields[*position + 2U], 1L, 4000L, &radius_encoded)) {
            return false;
        }
        config->fold_angle_mdeg = (uint16_t)fold_mdeg;
        config->flux_radius_norm_x1000 = (uint16_t)radius_encoded;
        config->geometry_version = DTC_GEOM_CODE(1U);
        *position += 3U;
        if (count - *position >= 1U) {
            long shape;
            long edges;
            if (!UART_ParseLong(fields[*position], 0L, 65535L, &shape)) {
                return true;
            }
            edges = shape >> 1;
            if (edges == (long)DTC_EDGES_AUTO) {
                config->geometry_version = DTC_GEOM_CODE_AUTO();
            } else if (edges == (long)DTC_EDGES_CIRCLE) {
                config->geometry_version = DTC_GEOM_CODE_CIRCLE();
            } else if (edges >= 6L && ((edges - 6L) % 12L) == 0L) {
                long folds = (edges - 6L) / 12L;
                if (folds > (long)DTC_MAX_FOLDS) folds = (long)DTC_MAX_FOLDS;
                config->geometry_version = DTC_GEOM_CODE((uint8_t)folds);
            }
            if ((shape & 1L) != 0L) config->flags |= DTC_CFG_RATIO_LIMIT_1F;
            else config->flags &= (uint8_t)~DTC_CFG_RATIO_LIMIT_1F;
            *position += 1U;
            /* 可选尾部依次为：[4] 上位机可设的 1/f 钳位分子 K、[5] 低通 ms、
               [6] 更新率/s、[7] 几何模式。只含前面字段的行在形状字段后结束，
               非数字标签（HFI 组）结束扩展并保持 DTC_CONFIG_DEFAULT。 */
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
    parameter->random_amplitude_x10 = (uint32_t)amp;
    parameter->random_interval_us = (uint32_t)interval;
    *position += 2U;
    return true;
}

/* 参考波形名表，索引与 ModulationWaveform_t 枚举一致；线协议用字符串表达。 */
static const char *const s_waveform_names[MOD_WAVEFORM_DPWM3 + 1U] = {
    "SPWM", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
    "THI_SIN", "THI_TRI", "DPWM3"
};

static const char *UART_WaveformName(ModulationWaveform_t waveform)
{
    uint16_t idx = (uint16_t)waveform;
    if (idx > (uint16_t)MOD_WAVEFORM_DPWM3) return "UNKNOWN";
    return s_waveform_names[idx];
}

static bool UART_ParseWaveformName(const char *token, ModulationWaveform_t *waveform)
{
    uint16_t i;
    if (token == NULL || waveform == NULL) return false;
    for (i = 0; i <= (uint16_t)MOD_WAVEFORM_DPWM3; ++i) {
        if (strcmp(token, s_waveform_names[i]) == 0) {
            *waveform = (ModulationWaveform_t)i;
            return true;
        }
    }
    return false;
}

/* 方波续流方式名表，索引与 ModSquarePwmMode_t 枚举一致。 */
static const char *const s_square_pwm_names[MOD_SQUARE_PWM_THREE_PHASE + 1U] = {
    "DIODE", "SYNC_RECT", "THREE_PHASE"
};

static const char *UART_SquarePwmName(uint8_t pwm_mode)
{
    if (pwm_mode > (uint8_t)MOD_SQUARE_PWM_THREE_PHASE) return "DIODE";
    return s_square_pwm_names[pwm_mode];
}

static bool UART_ParseSquarePwmName(const char *token, uint8_t *pwm_mode)
{
    uint16_t i;
    if (token == NULL || pwm_mode == NULL) return false;
    for (i = 0; i <= (uint16_t)MOD_SQUARE_PWM_THREE_PHASE; ++i) {
        if (strcmp(token, s_square_pwm_names[i]) == 0) {
            *pwm_mode = (uint8_t)i;
            return true;
        }
    }
    return false;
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
    DTC_GetDefaultConfig(&parameter->dtc);
    parameter->freq_start_x10=(uint32_t)fs_x10;
    parameter->freq_end_x10=(uint32_t)fe_x10;
    parameter->carrier_seg_freq_start_x10=parameter->freq_start_x10;
    parameter->carrier_seg_freq_end_x10=parameter->freq_end_x10;
    parameter->carrier_slope_exp_x1000=1000U; parameter->modulation_ratio_exp_x1000=1000U;
    parameter->modulation_ratio_limit_scaled=MODIFIY_RATIO_WIRE_MAX_SCALED;
    parameter->random_interval_us=MODIFIY_RANDOM_INTERVAL_DEFAULT_US;
    parameter->waveform=MOD_WAVEFORM_SPWM; parameter->ratio_mode=MOD_RATIO_AUTO;
    parameter->switchangle_bank=MODIFIY_SWITCHANGLE_AUTO_BANK; parameter->sync_carrier_ratio=15U;
    parameter->high_frequency_injection_enabled=false; parameter->hfi_frequency_x10=3500U;
    parameter->hfi_amplitude_x1e6=200000U; parameter->hfi_harmonic_proportional=false;
    parameter->hfi_amplitude_proportional=false;
    mode=fields[4];
    if (strcmp(mode,"ASYNC")==0) {
        long cs,ce,exp,random_enabled;
        if (pos>=count) return false;
        if (strcmp(fields[pos],"FIXED")==0) {
            pos++; if(pos>=count || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs)) return false;
            ce=cs; parameter->carrier_auto_enabled=false; pos++;
        } else if (strcmp(fields[pos],"AUTO")==0) {
            pos++; if(count-pos<3U || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs) ||
                !UART_ParseLong(fields[pos+1U],1L,UART_PROTOCOL_CARRIER_MAX,&ce) || !UART_ParseLong(fields[pos+2U],1L,100000L,&exp)) return false;
            parameter->carrier_auto_enabled=true; parameter->carrier_slope_exp_x1000=(uint32_t)exp; pos+=3U;
        } else return false;
        parameter->carrier_seg_carrier_start_x10=(uint32_t)cs; parameter->carrier_seg_carrier_end_x10=(uint32_t)ce;
        if(pos>=count || !UART_ParseWaveformName(fields[pos],&parameter->waveform)) return false;
        pos++;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
        if(pos>=count || !UART_ParseLong(fields[pos],0L,1L,&random_enabled)) return false;
        parameter->random_carrier_enabled=(random_enabled==1L); pos++;
        if(parameter->random_carrier_enabled) {
            long amp,interval;
            if(count-pos<2U || !UART_ParseLong(fields[pos],0L,UART_PROTOCOL_RANDOM_AMP_MAX,&amp) ||
               !UART_ParseLong(fields[pos+1U],UART_PROTOCOL_RANDOM_INTERVAL_MIN_US,
                               UART_PROTOCOL_RANDOM_INTERVAL_MAX_US,&interval)) return false;
            parameter->random_amplitude_x10=(uint32_t)amp;
            parameter->random_interval_us=(uint32_t)interval; pos+=2U;
        }
        parameter->mode=MOD_ASYN;
    } else if(strcmp(mode,"SYNC")==0) {
        long ratio; if(count-pos<2U || !UART_ParseLong(fields[pos],2L,65535L,&ratio)) return false;
        parameter->mode=MOD_SYNC; parameter->sync_carrier_ratio=(uint16_t)ratio; pos++;
        if(pos>=count || !UART_ParseWaveformName(fields[pos],&parameter->waveform)) return false;
        pos++;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
    } else if(strcmp(mode,"SWAngle")==0 || strcmp(mode,"CHM")==0) {
        /* bank 字段接受策略名字符串（CP/EP 计算型或动态表名）、数字 ID 或 AUTO。 */
        long bank;
        if (pos>=count) return false;
        if (strcmp(fields[pos],"AUTO")==0) {
            parameter->switchangle_bank=MODIFIY_SWITCHANGLE_AUTO_BANK; pos++;
        } else if (UART_ParseLong(fields[pos],0L,65535L,&bank)) {
            parameter->switchangle_bank=(uint16_t)bank; pos++;
        } else {
            uint16_t bank_id;
            if (!SwitchAngle_BankByName(fields[pos], &bank_id)) return false;
            parameter->switchangle_bank=bank_id; pos++;
        }
        parameter->mode=MOD_Switchangle;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
        /* 可选 EDGE=<deg>：仅 EP 类计算型策略生效（CP 忽略）。整型角度 0..30°，
           不使用 strtof/atof，避免链接 double/printf 库（省约 10KB Flash）。 */
        if (pos < count && strncmp(fields[pos], "EDGE=", 5U) == 0) {
            long edge_deg = 0L;
            if (UART_ParseLong(&fields[pos][5], 0L, 30L, &edge_deg)) {
                g_computed_ep_edge_deg = (uint32_t)edge_deg;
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
         * 纯六步 = 每步 1 个脉冲 = SYNC,1，省略载波块时也落到这里。
         * ASYNC 的两种形式靠"第一个数字后面是不是纯数字"区分：恒定形式后面
         * 紧跟调制比块（FIXED/AUTO）、HFI 或行尾，都不会是纯数字；而且载波
         * 块后面强制要求合法调制比块，所以两种形式的判定是确定的。
         */
        parameter->mode=MOD_SQUARE;
        parameter->square_chop_mode=(uint8_t)MOD_SQUARE_CHOP_SYNC;
        parameter->square_pwm_mode=(uint8_t)MOD_SQUARE_PWM_ASYNC;
        parameter->sync_carrier_ratio=(uint16_t)MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
        parameter->ratio_mode=MOD_RATIO_FIXED;
        parameter->modulation_ratio_scaled=MODIFIY_SQUARE_FULL_RATIO_SCALED;
        parameter->modulation_ratio_start_scaled=MODIFIY_SQUARE_FULL_RATIO_SCALED;
        parameter->modulation_ratio_end_scaled=MODIFIY_SQUARE_FULL_RATIO_SCALED;
        parameter->modulation_ratio_limit_scaled=MODIFIY_RATIO_WIRE_MAX_SCALED;
        /*
         * 续流方式是方波的第二个独立开关，用字符串表达：
         *   DIODE      = 非同步续流（回流桥臂低边常通、关断期二极管续流）
         *   SYNC_RECT  = 同步整流（回流桥臂低边同步斩波）
         *   THREE_PHASE= 180° 三桥臂同时斩波，没有浮空相（本项目扩展）
         * 位置紧跟模式名；名字以字母开头，与载波块（ASYNC/SYNC）和调制比块
         * （FIXED/AUTO）不会冲突。省略该字段时按 DIODE 处理。
         */
        if (pos<count && UART_ParseSquarePwmName(fields[pos],&parameter->square_pwm_mode)) {
            pos++;
        }
        if (pos<count && strcmp(fields[pos],"ASYNC")==0) {
            long cs,ce,exp;
            pos++;
            if (pos>=count || !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&cs)) return false;
            pos++;
            parameter->square_chop_mode=(uint8_t)MOD_SQUARE_CHOP_ASYNC;
            parameter->carrier_seg_carrier_start_x10=(uint32_t)cs;
            if (pos<count && UART_IsNumberToken(fields[pos])) {
                if (count-pos<2U ||
                    !UART_ParseLong(fields[pos],1L,UART_PROTOCOL_CARRIER_MAX,&ce) ||
                    !UART_ParseLong(fields[pos+1U],1L,100000L,&exp)) return false;
                parameter->carrier_auto_enabled=true;
                parameter->carrier_seg_carrier_end_x10=(uint32_t)ce;
                parameter->carrier_slope_exp_x1000=(uint32_t)exp;
                pos+=2U;
            } else {
                parameter->carrier_auto_enabled=false;
                parameter->carrier_seg_carrier_end_x10=parameter->carrier_seg_carrier_start_x10;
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
            /* 省略斩波块的布局：只有调制比块；斩波保持纯六步（SYNC,1）。 */
            if (!UART_ParseRatio(fields,count,&pos,parameter) ||
                !UART_ParseRandomCarrier(fields,count,&pos,parameter)) return false;
        }
    } else if(strcmp(mode,"CASCADE")==0) {
        parameter->mode=MOD_CASCADE;
        if(!UART_ParseRatio(fields,count,&pos,parameter)) return false;
    } else return false;
    if (pos < count && !UART_ParseHfiSettings(fields, count, &pos,
            &parameter->high_frequency_injection_enabled, &parameter->hfi_frequency_x10,
            &parameter->hfi_amplitude_x1e6, &parameter->hfi_harmonic_proportional,
            &parameter->hfi_amplitude_proportional)) return false;
    return pos==count;
}

static const char *UART_ModeName(ModMode_t mode)
{
    switch(mode){case MOD_ASYN:return "ASYNC";case MOD_SYNC:return "SYNC";case MOD_Switchangle:return "SWAngle";case MOD_SQUARE:return "SQUARE";case MOD_CASCADE:return "CASCADE";case MOD_DTC:return "DTC";default:return "UNKNOWN";}
}

/* bank 字段输出：计算型/动态表输出策略名，AUTO 输出 AUTO。 */
static const char *UART_SwitchAngleBankName(uint16_t bank)
{
    const char *name;
    if (bank == MODIFIY_SWITCHANGLE_AUTO_BANK) return "AUTO";
    if (bank < SWITCHANGLE_COMPUTED_COUNT) return SwitchAngle_ComputedBankName(bank);
    if (bank >= SWITCHANGLE_DYNAMIC_BASE) {
        name = SwitchAngle_DynamicBankName((uint16_t)(bank - SWITCHANGLE_DYNAMIC_BASE));
        if (name != NULL) return name;
    }
    return "UNKNOWN";
}

static uint32_t UART_CarrierParameterX10(const ModulationConfig_t *cfg)
{
    if(!cfg) return 0U;
    switch(cfg->mode){
        case MOD_SYNC: return (uint32_t)cfg->sync_n * 10U;
        case MOD_Switchangle: return 0U;
        case MOD_DTC: return 0U;
        default: return cfg->carrier_frequency_x10;
    }
}
static bool UART_AppendFormat(char *buffer,size_t capacity,size_t *position,const char *format,...)
{
    bool ok; va_list args; va_start(args,format); ok=UART_VFormat(buffer,capacity,position,format,args); va_end(args); return ok;
}

/* 在所有参数错误行之间共享 10 字节“ERR,PARAM,”前缀，
   避免 .rodata 中重复存储，线上文本不变。 */
static void UART_ErrParam(const char *reason)
{
    size_t pos = 0U;
    if (UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                          "ERR,PARAM,%s", reason))
        (void)UART_QueueLine(s_uart_tx_frame);
}
/* 运行时策略目录：ID 取自 poly_model.h 枚举，数量、区域与模型维度
   取自 poly_model.c 生成表。C 结构体不含显示名字段，上位机读取本地
   poly_model.c/.h 解析名称。CP/EP 计算型策略占用
   SWITCHANGLE_COMPUTED_BASE..TOTAL-1，无查找模型，上报 a_num/seg_num = 0。 */
static size_t UART_DecimalLen(uint32_t value)
{
    size_t n = 1U;
    while (value >= 10U) { value /= 10U; n++; }
    return n;
}

/* 目录条目的维度与数据块地址：计算型策略无查找模型，动态表取 Flash 目录。 */
static void UART_SwitchAngleBankInfo(uint16_t bank, uint16_t *a_num,
                                     uint16_t *seg_num, uint32_t *data_addr,
                                     const char **name)
{
    *a_num = 0U;
    *seg_num = 0U;
    *data_addr = 0U;
    *name = NULL;
    if (bank < SWITCHANGLE_DYNAMIC_BASE) {
        *name = SwitchAngle_ComputedBankName(bank);
        if (*name != NULL) {
            *a_num = SwitchAngle_ComputedAngleCount(bank);
        }
    } else {
        uint16_t idx = (uint16_t)(bank - SWITCHANGLE_DYNAMIC_BASE);
        SwitchAngle_DynamicBankDims(idx, a_num, seg_num);
        (void)SwitchAngle_DynamicBankEntry(idx, data_addr, NULL);
        *name = SwitchAngle_DynamicBankName(idx);
    }
}

/* 目录查询前重新扫描 Flash；paged 为真时按 254 字节文本帧上限分批返回。 */
static void UART_QueueSwitchAngleCatalog(uint16_t start, uint16_t requested, bool paged)
{
    char *line = s_uart_tx_frame;
    char entry[48];
    size_t position = 0U, budget, entry_len;
    uint16_t total, sent = 0U, bank;

    SwitchAngle_RefreshCatalog();
    total = (uint16_t)SWITCHANGLE_TOTAL + SwitchAngle_DynamicBankCount();
    if (!paged) {
        start = 0U;
        requested = total;
    } else if (start > total) {
        start = total;
    }
    if (requested > (uint16_t)(total - start)) requested = (uint16_t)(total - start);

    /* 头部条目数与实际写入条目数一致；按 254 字节文本帧上限截断。 */
    budget = strlen("STRATEGY,CATALOG,") + UART_DecimalLen(total) + 1U;
    if (paged) budget += UART_DecimalLen(start) + 1U + 3U;
    for (bank = start; bank < (uint16_t)(start + requested); ++bank) {
        uint16_t a_num = 0U, seg_num = 0U;
        uint32_t data_addr = 0U;
        const char *name = NULL;
        entry_len = 0U;
        UART_SwitchAngleBankInfo(bank, &a_num, &seg_num, &data_addr, &name);
        (void)UART_AppendFormat(entry, sizeof(entry), &entry_len, ",%s,%u,%u,%lu",
                                (name != NULL) ? name : "?",
                                (unsigned)a_num, (unsigned)seg_num,
                                (unsigned long)data_addr);
        if (budget + entry_len > UART_VESC_TEXT_MAX) break;
        budget += entry_len;
        sent++;
    }

    if (paged) {
        if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position,
                               "STRATEGY,CATALOG,%u,%u,%u",
                               (unsigned)total, (unsigned)start, (unsigned)sent)) return;
    } else if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position,
                                  "STRATEGY,CATALOG,%u", (unsigned)total)) {
        return;
    }
    for (bank = start; bank < (uint16_t)(start + sent); ++bank) {
        uint16_t a_num = 0U, seg_num = 0U;
        uint32_t data_addr = 0U;
        const char *name = NULL;
        UART_SwitchAngleBankInfo(bank, &a_num, &seg_num, &data_addr, &name);
        if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position,
                               ",%s,%u,%u,%lu",
                               (name != NULL) ? name : "?",
                               (unsigned)a_num, (unsigned)seg_num,
                               (unsigned long)data_addr)) return;
    }
    if (!paged && position > UART_VESC_TEXT_MAX) {
        (void)UART_QueueLine("ERR,STRATEGY,CATALOG_TOO_LONG");
        return;
    }
    (void)UART_QueueLine(line);
}

static void UART_QueueDynamicCatalog(uint16_t start, uint16_t requested, bool paged)
{
    char *line = s_uart_tx_frame;
    char entry[24];
    size_t position = 0U, budget, entry_len;
    uint16_t dyn_num, sent = 0U, idx;

    SwitchAngle_RefreshCatalog();
    dyn_num = SwitchAngle_DynamicBankCount();
    if (!paged) {
        start = 0U;
        requested = dyn_num;
    } else if (start > dyn_num) {
        start = dyn_num;
    }
    if (requested > (uint16_t)(dyn_num - start)) requested = (uint16_t)(dyn_num - start);

    budget = strlen("STRATEGY,DYNAMIC,") + UART_DecimalLen(dyn_num) + 1U;
    if (paged) budget += UART_DecimalLen(start) + 1U + 3U;
    for (idx = start; idx < (uint16_t)(start + requested); ++idx) {
        const char *name = SwitchAngle_DynamicBankName(idx);
        entry_len = 0U;
        (void)UART_AppendFormat(entry, sizeof(entry), &entry_len, ",%s",
                                (name != NULL) ? name : "?");
        if (budget + entry_len > UART_VESC_TEXT_MAX) break;
        budget += entry_len;
        sent++;
    }

    if (paged) {
        if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position,
                               "STRATEGY,DYNAMIC,%u,%u,%u",
                               (unsigned)dyn_num, (unsigned)start, (unsigned)sent)) return;
    } else if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position,
                                  "STRATEGY,DYNAMIC,%u", (unsigned)dyn_num)) {
        return;
    }
    for (idx = start; idx < (uint16_t)(start + sent); ++idx) {
        const char *name = SwitchAngle_DynamicBankName(idx);
        if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &position, ",%s",
                               (name != NULL) ? name : "?")) return;
    }
    if (!paged && position > UART_VESC_TEXT_MAX) {
        (void)UART_QueueLine("ERR,STRATEGY,DYNAMIC_TOO_LONG");
        return;
    }
    (void)UART_QueueLine(line);
}

static bool UART_AppendRatio(char *line,size_t cap,size_t *pos,const ModifiyParameter_t *p)
{
    if(p->ratio_mode==MOD_RATIO_FIXED) return UART_AppendFormat(line,cap,pos,"FIXED,%ld,%ld,%ld",
        (long)p->modulation_ratio_scaled, (long)p->modulation_ratio_limit_scaled,
        (long)p->modulation_ratio_compensation_scaled);
    return UART_AppendFormat(line,cap,pos,"AUTO,%ld,%ld,%lu,%ld,%ld",
        (long)p->modulation_ratio_start_scaled, (long)p->modulation_ratio_end_scaled,
        (unsigned long)p->modulation_ratio_exp_x1000, (long)p->modulation_ratio_limit_scaled,
        (long)p->modulation_ratio_compensation_scaled);
}
static bool UART_AppendDtcConfig(char *line, size_t cap, size_t *position,
                                   const DTCConfig_t *config)
{
    /* 按上位机配置原样回显：19 列 DTCFG 与 DTCGEONORM 调度扩展
      在 PC/Android 之间完整往返。 */
    if (line == NULL || position == NULL || config == NULL) return false;
    unsigned long cols[19];
    /* 复用解析侧列映射：0/1/6 为三个标量设置，dtc_col_param 填充
      9 个 ref[] 值，dtc_flag_col 填充 7 个选项位。 */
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
                       DTC_GEOM_EDGES(config->geometry_version)) << 1U) |
                       ((config->flags & DTC_CFG_RATIO_LIMIT_1F) ? 1U : 0U)),
        (unsigned long)config->flux_track_limit_milli_x10,
        (unsigned long)config->lowpass_ms,
        (unsigned long)config->updates_per_second,
        (unsigned long)config->geometry_mode);
}

static bool UART_FormatNamedSegment(const char *tag,uint16_t index,const ModifiyParameter_t *p,char *line,size_t cap)
{
    size_t pos=0U;
    if(!UART_AppendFormat(line,cap,&pos,"%s,%u,%s,%lu,%lu",tag,(unsigned)index,UART_ModeName(p->mode),
       (unsigned long)p->freq_start_x10,(unsigned long)p->freq_end_x10)) return false;
    if(p->mode==MOD_ASYN){
        if(p->carrier_auto_enabled){if(!UART_AppendFormat(line,cap,&pos,",AUTO,%lu,%lu,%lu",
           (unsigned long)p->carrier_seg_carrier_start_x10,(unsigned long)p->carrier_seg_carrier_end_x10,
           (unsigned long)p->carrier_slope_exp_x1000))return false;}
        else if(!UART_AppendFormat(line,cap,&pos,",FIXED,%lu",(unsigned long)p->carrier_seg_carrier_start_x10))return false;
        if(!UART_AppendFormat(line,cap,&pos,",%s,",UART_WaveformName(p->waveform))||!UART_AppendRatio(line,cap,&pos,p)||
           !UART_AppendFormat(line,cap,&pos,",%u",p->random_carrier_enabled?1U:0U))return false;
        if(p->random_carrier_enabled && !UART_AppendFormat(line,cap,&pos,",%lu,%lu",(unsigned long)p->random_amplitude_x10,(unsigned long)p->random_interval_us)) return false;
    } else if(p->mode==MOD_SYNC) {
        if(!UART_AppendFormat(line,cap,&pos,",%u,%s,",(unsigned)p->sync_carrier_ratio,UART_WaveformName(p->waveform)) || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_Switchangle) {
        if(!UART_AppendFormat(line,cap,&pos,",%s,",UART_SwitchAngleBankName(p->switchangle_bank)) || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_DTC) {
        if(!UART_AppendFormat(line,cap,&pos,",") || !UART_AppendRatio(line,cap,&pos,p) ||
           !UART_AppendDtcConfig(line,cap,&pos,&p->dtc)) return false;
    } else if(p->mode==MOD_CASCADE) {
        if(!UART_AppendFormat(line,cap,&pos,",") || !UART_AppendRatio(line,cap,&pos,p)) return false;
    } else if(p->mode==MOD_SQUARE) {
        /* 方波行：先给拓扑/续流方式，再给载波块。
           载波块只有 ASYNC / SYNC 两种：SYNC 的数字是每步脉冲数，旧六步
           行为就是 SYNC,1；ASYNC 只在 ASYNC 时才带随机块。
           注意 UART_AppendRatio 自己不带前导逗号，载波块末尾必须留一个。 */
        const uint8_t chop=p->square_chop_mode;
        if(!UART_AppendFormat(line,cap,&pos,",%s",UART_SquarePwmName(p->square_pwm_mode))) return false;
        if(chop==(uint8_t)MOD_SQUARE_CHOP_ASYNC){
            if(p->carrier_auto_enabled){
                if(!UART_AppendFormat(line,cap,&pos,",ASYNC,%lu,%lu,%lu,",
                   (unsigned long)p->carrier_seg_carrier_start_x10,
                   (unsigned long)p->carrier_seg_carrier_end_x10,
                   (unsigned long)p->carrier_slope_exp_x1000)) return false;
            } else if(!UART_AppendFormat(line,cap,&pos,",ASYNC,%lu,",
                      (unsigned long)p->carrier_seg_carrier_start_x10)) return false;
        } else {
            uint32_t per=(uint32_t)p->sync_carrier_ratio;
            if(per<1U) per=MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP;
            if(per>MODIFIY_SQUARE_MAX_PULSES_PER_STEP) per=MODIFIY_SQUARE_MAX_PULSES_PER_STEP;
            if(!UART_AppendFormat(line,cap,&pos,",SYNC,%u,",(unsigned)per)) return false;
        }
        if(!UART_AppendRatio(line,cap,&pos,p)) return false;
        if(chop==(uint8_t)MOD_SQUARE_CHOP_ASYNC){
            if(!UART_AppendFormat(line,cap,&pos,",%u",p->random_carrier_enabled?1U:0U)) return false;
            if(p->random_carrier_enabled && !UART_AppendFormat(line,cap,&pos,",%lu,%lu",
               (unsigned long)p->random_amplitude_x10,
               (unsigned long)p->random_interval_us)) return false;
        }
    }
    return UART_AppendHfiSettings(line,cap,&pos,p->high_frequency_injection_enabled,
        p->hfi_frequency_x10,p->hfi_amplitude_x1e6,p->hfi_harmonic_proportional,
        p->hfi_amplitude_proportional);
}
static bool UART_FormatCascadeTier(const char *group,uint16_t global_index,uint16_t local_index,const ModifiyCascadeTier_t *tier,char *line,size_t cap)
{
    size_t pos=0U;
    if (!UART_AppendFormat(line,cap,&pos,"PARAM,CASCADE,%s,%u,%u,%u,%ld,%ld,%s,%s,%s,%lu,%lu,%lu,%u,%s,%lu,%lu",
        group,(unsigned)global_index,(unsigned)tier->parent_index,(unsigned)local_index,
        (long)tier->ratio_min_scaled, (long)tier->ratio_max_scaled,UART_ModeName(tier->mode),
        UART_WaveformName(tier->waveform),tier->carrier_auto_enabled?"AUTO":"FIXED",
        (unsigned long)tier->carrier_start_x10,(unsigned long)tier->carrier_end_x10,
        (unsigned long)tier->carrier_slope_exp_x1000,(unsigned)tier->sync_carrier_ratio,
        UART_SwitchAngleBankName(tier->switchangle_bank),tier->random_carrier_enabled?1U:0U,
        (unsigned long)tier->random_amplitude_x10,(unsigned long)tier->random_interval_us)) return false;
    return UART_AppendHfiSettings(line,cap,&pos,tier->high_frequency_injection_enabled,
        tier->hfi_frequency_x10,tier->hfi_amplitude_x1e6,tier->hfi_harmonic_proportional,
        tier->hfi_amplitude_proportional);
}
/* 参数表导出以可恢复前台会话运行，替代一次性阻塞循环。
 * 阻塞循环会长时间占用共享帧缓冲与发送环，期间无法解析命令且 512 字节
 * 接收环可能溢出；中途到达的命令要等整表导出结束才被应答。
 * 主循环优先级：
 *   1. 命令：每拍优先解析
 *   2. 参数导出：每拍一行，让位于待收命令
 *   3. 波形流：仅在前两项空闲时发送
 * 命令可打断导出与波形流，两者从断点继续。 */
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
    /* 命令具有优先权：仍有待解析字节、命令未收完或应答未排空时，
       不发送导出行。 */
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
        /* 当拍无法容纳的行在下一拍重试；此处中止会让短暂繁忙的发送环
          表现为上位机“PARAM,GET 超时且 0 行”而没有任何错误行。 */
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
    /* 结束标记是上位机接受整组数据的唯一依据，丢失该行（环满）
       会使完整导出被误判为超时。 */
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
    /* META 只回报计数，任何计数组合都有效，先于范围检查应答。 */
    if(strcmp(group,"META")==0){(void)UART_QueueFormat("PARAM,META,%u,%u,%u,%u,%u",Modifiy_AreAccelerationDecelerationSame()?1U:0U,(unsigned)ac,(unsigned)dc,(unsigned)atc,(unsigned)dtc);return;}
    if(ac==0U||dc==0U||ac>UART_PROTOCOL_SEGMENT_COUNT||dc>UART_PROTOCOL_SEGMENT_COUNT||atc>UART_PROTOCOL_CASCADE_TIER_COUNT||dtc>UART_PROTOCOL_CASCADE_TIER_COUNT){UART_ErrParam("COUNT");return;}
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
        /* 重新开始是安全的：新的 PARAM,GET 会替换上一会话。 */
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
static bool C8T6_NOINLINE UART_HandleParameterSegment(char *fields[],size_t count,bool deceleration)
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
static bool C8T6_NOINLINE UART_HandleParameterCascade(char *fields[],size_t count,bool deceleration)
{
    long group_index,parent_index,local_index,rmin,rmax,cs,ce,exp,sync,random_enabled,amp,interval;
    ModulationWaveform_t tier_waveform = MOD_WAVEFORM_SPWM;
    uint16_t tier_bank = MODIFIY_SWITCHANGLE_AUTO_BANK;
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
       !UART_ParseLong(fields[11],1L,UART_PROTOCOL_CARRIER_MAX,&cs)||!UART_ParseLong(fields[12],1L,UART_PROTOCOL_CARRIER_MAX,&ce)||
       !UART_ParseLong(fields[13],1L,100000L,&exp)||!UART_ParseLong(fields[14],2L,65535L,&sync)||
       !UART_ParseLong(fields[16],0L,1L,&random_enabled)||
       !UART_ParseLong(fields[17],0L,UART_PROTOCOL_RANDOM_AMP_MAX,&amp)||
       !UART_ParseLong(fields[18],UART_PROTOCOL_RANDOM_INTERVAL_MIN_US,
                       UART_PROTOCOL_RANDOM_INTERVAL_MAX_US,&interval)||
       group_index>=expected_tiers) { UART_ErrParam("CASCADE_FORMAT"); return false; }
    /* 波形与 bank 字段以字符串表达，单独解析。 */
    {
        ModulationWaveform_t wave_val;
        if (!UART_ParseWaveformName(fields[9], &wave_val)) { UART_ErrParam("CASCADE_FORMAT"); return false; }
        tier_waveform = wave_val;
    }
    {
        long bank_val;
        if (strcmp(fields[15],"AUTO")==0) {
            tier_bank = MODIFIY_SWITCHANGLE_AUTO_BANK;
        } else if (UART_ParseLong(fields[15],0L,65535L,&bank_val)) {
            tier_bank = (uint16_t)bank_val;
        } else if (!SwitchAngle_BankByName(fields[15], &tier_bank)) {
            UART_ErrParam("CASCADE_FORMAT"); return false;
        }
    }
    if(strcmp(fields[8],"ASYNC")&&strcmp(fields[8],"SYNC")&&strcmp(fields[8],"SWAngle")&&strcmp(fields[8],"CHM")&&strcmp(fields[8],"SQUARE")&&strcmp(fields[8],"DTC")){
        UART_ErrParam("CASCADE_MODE");return false;}
    if(strcmp(fields[10],"FIXED")&&strcmp(fields[10],"AUTO")){
        UART_ErrParam("CASCADE_CARRIER_MODE");return false;}
    if((uint16_t)group_index!=UART_PopCount32(s_uart_staged_tier_mask)){
        UART_ErrParam("CASCADE_ORDER");return false;}
    uint16_t expected_local=0U;
    for(uint16_t i=0U;i<(uint16_t)group_index;i++) if(table[i].parent_index==(uint16_t)parent_index) expected_local++;
    if((uint16_t)local_index!=expected_local){UART_ErrParam("CASCADE_LOCAL_ORDER");return false;}
    ModifiyCascadeTier_t tier; memset(&tier,0,sizeof(tier)); tier.parent_index=(uint16_t)parent_index;
    tier.ratio_min_scaled=(int32_t)rmin; tier.ratio_max_scaled=(int32_t)rmax;
    if(!UART_ParseModeToken(fields[8],&tier.mode)){UART_ErrParam("CASCADE_MODE");return false;}
    tier.waveform=tier_waveform; tier.carrier_auto_enabled=strcmp(fields[10],"AUTO")==0;
    tier.carrier_start_x10=(uint32_t)cs; tier.carrier_end_x10=(uint32_t)ce; tier.carrier_slope_exp_x1000=(uint32_t)exp;
    tier.sync_carrier_ratio=(uint16_t)sync; tier.switchangle_bank=tier_bank;
    tier.random_carrier_enabled=random_enabled==1L; tier.random_amplitude_x10=(uint32_t)amp; tier.random_interval_us=(uint32_t)interval;
    tier.high_frequency_injection_enabled=false; tier.hfi_frequency_x10=3500U; tier.hfi_amplitude_x1e6=200000U;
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
        tier.hfi_frequency_x10 = (uint32_t)hfi_freq_x10;
        tier.hfi_amplitude_x1e6 = (uint32_t)hfi_amp_x1e6;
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
        /* 暂存模型表期间冻结当前基波频率；SetFrequency 同时冻结斜坡积分器，
           其变化率单独保存并在新表选定后恢复。 */
        (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp,
            (int32_t)s_uart_saved_freq_x10, HAL_GetTick());
        App_DisableOutputKeepFrequency();
    } else {
        App_StopOutput();
    }
}
/* 新提交策略表覆盖的最小/最大频率；参数上传后若运行频率越界，
 * 夹到最近覆盖值，避免断输出。 */
static uint32_t App_ClampFrequencyToTable(uint32_t freq_x10)
{
    uint16_t count = 0U;
    const ModifiyParameter_t *table = Modifiy_GetAccelerationParameters(&count);
    uint32_t min_x10 = UINT32_MAX;
    uint32_t max_x10 = 0U;
    uint16_t i;

    if (table == NULL || count == 0U) return 0U;
    for (i = 0U; i < count; i++) {
        if (table[i].freq_end_x10 <= table[i].freq_start_x10) continue;
        if (table[i].freq_start_x10 < min_x10) min_x10 = table[i].freq_start_x10;
        if (table[i].freq_end_x10 > max_x10) max_x10 = table[i].freq_end_x10;
    }
    if (min_x10 == UINT32_MAX || max_x10 == 0U) return 0U;

    if (freq_x10 < min_x10) return min_x10;
    if (freq_x10 > max_x10) return max_x10;
    return freq_x10;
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

    /* 切换策略不得改变基波频率：以开始上传时的频率重新选定新提交的调制表；
     * 仅当该频率超出新表覆盖范围时才钳位到最近覆盖值，避免静默切断输出。 */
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

/* 死区配置：上位机以微秒输入并换算为 STM32F1 非线性 BDTR.DTG 编码，
   固件应用该 8 位 HAL 值，并按运行时 TIM1 时钟上报实际量化时间：
       DTG[7:5] = 0xx -> DT =            DTG[6:0]  * tDTS
       DTG[7:5] = 10x -> DT = (64 + DTG[5:0]) * 2  * tDTS
       DTG[7:5] = 110 -> DT = (32 + DTG[4:0]) * 8  * tDTS
       DTG[7:5] = 111 -> DT = (32 + DTG[4:0]) * 16 * tDTS
   上电默认 DTG=48（48 个 TIM1 拍），绝对纳秒宽由 DeadTime_ApplyDtg()
   按运行时定时器时钟推导；仅在两个输出引擎都停机时接受修改，
   避免更新 BDTR 产生瞬态脉冲。 */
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

/* DTCADV：读写全部全局 DTC 高级参数。数字索引使校验集中在 dtc.c，
   避免为每个条目单独增加命令分支。 */
static void C8T6_NOINLINE UART_HandleDtcAdvanced(char *fields[], size_t count)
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

/* 命令与子命令关键字表。一次按长度查找替代长 strcmp 链，
   所有 ASCII 与 VESC Terminal 命令及应答保持逐字节一致。 */
typedef enum
{
    UCMD_PING = 0, UCMD_INIT, UCMD_HELLO, UCMD_BAUD, UCMD_STRATEGY,
    UCMD_PARAM, UCMD_FREQ, UCMD_RATIO, UCMD_MOD, UCMD_CURRENT,
    UCMD_CSENSE, UCMD_FAULT, UCMD_ENC, UCMD_BUS, UCMD_STATE,
    UCMD_DIR, UCMD_GAIN, UCMD_DEADTIME, UCMD_CARRIER,
    UCMD_VOFA, UCMD_CAPTURE, UCMD_DTCADV, UCMD_COUNT
} UartCmdId_t;

static const char * const s_uart_cmd_names[UCMD_COUNT] = {
    "PING", "INIT", "HELLO", "BAUD", "STRATEGY", "PARAM", "FREQ", "RATIO",
    "MOD", "CURRENT", "CSENSE", "FAULT", "ENC", "BUS", "STATE", "DIR",
    "GAIN", "DEADTIME", "CARRIER", "VOFA", "CAPTURE", "DTCADV"
};

typedef enum
{
    USUB_GET = 0, USUB_SET, USUB_RATE, USUB_COAST, USUB_STREAM,
    USUB_START, USUB_STOP, USUB_BEGIN, USUB_SEG, USUB_CASCADE,
    USUB_GROUP, USUB_COMMIT, USUB_ABORT, USUB_CATALOG, USUB_CAL,
    USUB_DEADBAND, USUB_EMA, USUB_AUTOCAL, USUB_DIAG, USUB_INFO,
    USUB_DEBOUNCE, USUB_CLEAR, USUB_PPR, USUB_RESET, USUB_DISCHARGE,
    USUB_DYNAMIC, USUB_FLASH, USUB_COUNT
} UartSubId_t;

static const char * const s_uart_sub_names[USUB_COUNT] = {
    "GET", "SET", "RATE", "COAST", "STREAM", "START", "STOP", "BEGIN",
    "SEG", "CASCADE", "GROUP", "COMMIT", "ABORT", "CATALOG", "CAL",
    "DEADBAND", "EMA", "AUTOCAL", "DIAG", "INFO", "DEBOUNCE", "CLEAR",
    "PPR", "RESET", "DISCHARGE", "DYNAMIC", "FLASH"
};

static uint8_t UART_LookupToken(const char *token,
                                const char * const *table, uint8_t count)
{
    if (token == NULL) return 0xFFU;
    for (uint8_t i = 0U; i < count; ++i) {
        if (strcmp(token, table[i]) == 0) return i;
    }
    return 0xFFU;
}

#define UART_CMD_ID(t)  UART_LookupToken((t), s_uart_cmd_names, (uint8_t)UCMD_COUNT)
#define UART_SUB_ID(t)  UART_LookupToken((t), s_uart_sub_names, (uint8_t)USUB_COUNT)


static bool UART_ParseHexU32(const char *token, uint32_t *value)
{
    uint32_t v = 0U;
    if (token == NULL || *token == '\0' || value == NULL) return false;
    for (const char *p = token; *p != '\0'; ++p) {
        uint32_t d;
        if (*p >= '0' && *p <= '9') d = (uint32_t)(*p - '0');
        else if (*p >= 'a' && *p <= 'f') d = (uint32_t)(*p - 'a' + 10);
        else if (*p >= 'A' && *p <= 'F') d = (uint32_t)(*p - 'A' + 10);
        else return false;
        if (v > 0x0FFFFFFFUL) return false;
        v = (v << 4U) | d;
    }
    *value = v;
    return true;
}

static int UART_HexNibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* 调制策略固化：INFO/GET 读回 Flash 镜像，SAVE 固化当前策略，ERASE 清空双槽。 */
static void UART_HandleModFlashCommand(char *fields[], size_t count)
{
    if (count < 3U) {
        (void)UART_QueueLine("ERR,MOD,FLASH");
        return;
    }
    if (strcmp(fields[2], "INFO") == 0) {
        uint8_t valid = 0U;
        uint16_t seq = 0U;
        uint32_t size = 0U, crc32 = 0U;
        if (count != 3U) {
            (void)UART_QueueLine("ERR,MOD,FLASH");
            return;
        }
        ModifiyFlash_Info(&valid, &seq, &size, &crc32);
        (void)UART_QueueFormat("MOD,FLASH,%u,%u,%lu,%08lX",
                               (unsigned)valid, (unsigned)seq,
                               (unsigned long)size, (unsigned long)crc32);
        return;
    }
    if (strcmp(fields[2], "GET") == 0) {
        static uint8_t modflash_read_buf[96];
        long offset, len;
        size_t pos = 0U;
        if (count != 5U || !UART_ParseLong(fields[3], 0L, 65535L, &offset) ||
            !UART_ParseLong(fields[4], 1L, (long)sizeof(modflash_read_buf), &len) ||
            !ModifiyFlash_ReadBytes((uint32_t)offset, modflash_read_buf,
                                    (uint32_t)len)) {
            (void)UART_QueueLine("ERR,MOD,FLASH,GET");
            return;
        }
        if (!UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                               "MOD,FLASH,DATA,%ld,", offset)) {
            (void)UART_QueueLine("ERR,MOD,FLASH,GET");
            return;
        }
        for (long i = 0L; i < len; ++i) {
            if (!UART_AppendFormat(s_uart_tx_frame, sizeof(s_uart_tx_frame), &pos,
                                   "%02X", (unsigned)modflash_read_buf[i])) {
                (void)UART_QueueLine("ERR,MOD,FLASH,GET");
                return;
            }
        }
        (void)UART_QueueLine(s_uart_tx_frame);
        return;
    }
    if (!g_output_cutoff || !ADC_IsOutputIdle()) {
        (void)UART_QueueLine("ERR,MOD,FLASH,OUTPUT_ACTIVE");
        return;
    }
    if (strcmp(fields[2], "SAVE") == 0) {
        uint32_t crc32 = 0U;
        uint32_t needed, slot;
        if (count != 3U) {
            (void)UART_QueueLine("ERR,MOD,FLASH");
            return;
        }
        /* 容量预检查：所需镜像超过单槽容量时返回
           ERR,MOD,FLASH,FULL 并附所需与容量字节数。 */
        needed = ModifiyFlash_NeededSize();
        slot = ModifiyFlash_SlotSize();
        if (needed > slot) {
            (void)UART_QueueFormat("ERR,MOD,FLASH,FULL,%lu,%lu",
                                   (unsigned long)needed, (unsigned long)slot);
            return;
        }
        if (!ModifiyFlash_Save()) {
            (void)UART_QueueLine("ERR,MOD,FLASH,SAVE");
            return;
        }
        ModifiyFlash_Info(NULL, NULL, NULL, &crc32);
        (void)UART_QueueFormat("OK,MOD,FLASH,SAVE,%08lX", (unsigned long)crc32);
        return;
    }
    if (strcmp(fields[2], "ERASE") == 0) {
        if (count != 3U || !ModifiyFlash_Erase()) {
            (void)UART_QueueLine("ERR,MOD,FLASH,ERASE");
            return;
        }
        (void)UART_QueueLine("OK,MOD,FLASH,ERASE");
        return;
    }
    (void)UART_QueueLine("ERR,MOD,FLASH");
}

/* 元件参数读写：GET 直接读取 Flash 中当前配置（无效时回退默认值）；
   写入采用 BEGIN/DATA/FINISH 分段直写预留页，magic 最后落盘，断电或校验
   失败时配置页保持无效，不影响开关角表与 bootloader。 */
static void C8T6_NOINLINE UART_HandleConfigCommand(char *fields[], size_t count)
{
    const DeviceConfig_t *cfg = DeviceConfig_Active();
    if (count < 2U) {
        (void)UART_QueueLine("ERR,CFG,FORMAT");
        return;
    }
    if (strcmp(fields[1], "GET") == 0) {
        if (count == 3U && strcmp(fields[2], "INFO") == 0) {
            (void)UART_QueueFormat("CFG,INFO,%u,%u,%lu,%u",
                (unsigned)cfg->version,
                (unsigned)(DeviceConfig_Validate(cfg) ? 1U : 0U),
                (unsigned long)cfg->crc32,
                (unsigned)cfg->size);
        } else if (count == 3U && strcmp(fields[2], "ADC") == 0) {
            (void)UART_QueueFormat("CFG,ADC,%u,%u,%lu,%lu",
                (unsigned)cfg->adc_vref_mv, (unsigned)cfg->adc_full_scale,
                (unsigned long)cfg->bus_div_top_ohms,
                (unsigned long)cfg->bus_div_bottom_ohms);
        } else if (count == 3U && strcmp(fields[2], "CUR") == 0) {
            (void)UART_QueueFormat("CFG,CUR,%lu,%u,%u",
                (unsigned long)cfg->shunt_microohm, (unsigned)cfg->shunt_gain,
                (unsigned)cfg->current_sample_mode);
        } else if (count == 3U && strcmp(fields[2], "NTC") == 0) {
            (void)UART_QueueFormat("CFG,NTC,%lu,%lu,%u,%d,%u,%u",
                (unsigned long)cfg->ntc_pull_ohms,
                (unsigned long)cfg->ntc_nominal_ohms,
                (unsigned)cfg->ntc_beta, (int)cfg->ntc_ref_c_x100,
                (unsigned)cfg->ntc_topology, (unsigned)cfg->ntc_enabled);
        } else if (count == 3U && strcmp(fields[2], "PINS") == 0) {
            (void)UART_QueueFormat("CFG,PINS,%u", (unsigned)cfg->pin_count);
        } else if (count == 4U && strcmp(fields[2], "PIN") == 0) {
            long index;
            if (!UART_ParseLong(fields[3], 0L, (long)DEVICE_CFG_PIN_COUNT - 1L, &index)) {
                (void)UART_QueueLine("ERR,CFG,INDEX");
                return;
            }
            const DevicePinCfg_t *p = &cfg->pins[index];
            (void)UART_QueueFormat("CFG,PIN,%u,%u,%u,%u,%u,%u,%u,%u,%s",
                (unsigned)p->port, (unsigned)p->pin, (unsigned)p->mode,
                (unsigned)p->pull, (unsigned)p->level, (unsigned)p->func,
                (unsigned)p->remap, (unsigned)p->role, p->label);
        } else {
            (void)UART_QueueLine("ERR,CFG,GET");
        }
        return;
    }
    if (strcmp(fields[1], "BEGIN") == 0) {
        long size;
        uint32_t crc;
        if (count != 4U || !UART_ParseLong(fields[2], 1L, (long)sizeof(DeviceConfig_t), &size) ||
            (long)size != (long)sizeof(DeviceConfig_t) || !UART_ParseHexU32(fields[3], &crc)) {
            (void)UART_QueueLine("ERR,CFG,BEGIN");
            return;
        }
        if (!g_output_cutoff || !ADC_IsOutputIdle()) {
            (void)UART_QueueLine("ERR,CFG,OUTPUT_ACTIVE");
            return;
        }
        (void)crc;
        if (!DeviceConfig_FlashErase()) {
            (void)UART_QueueLine("ERR,CFG,ERASE");
            return;
        }
        (void)UART_QueueLine("OK,CFG,BEGIN");
        return;
    }
    if (strcmp(fields[1], "DATA") == 0) {
        long offset;
        char hexbuf[129];
        uint8_t chunk[64];
        if (!g_output_cutoff || !ADC_IsOutputIdle()) {
            (void)UART_QueueLine("ERR,CFG,OUTPUT_ACTIVE");
            return;
        }
        if (count != 4U || !UART_ParseLong(fields[2], 4L, (long)sizeof(DeviceConfig_t), &offset)) {
            (void)UART_QueueLine("ERR,CFG,DATA");
            return;
        }
        size_t hex_len = strlen(fields[3]);
        if (hex_len == 0U || hex_len > 128U || (hex_len & 1U) != 0U) {
            (void)UART_QueueLine("ERR,CFG,DATA");
            return;
        }
        memcpy(hexbuf, fields[3], hex_len + 1U);
        uint32_t bytes = (uint32_t)(hex_len / 2U);
        for (uint32_t i = 0U; i < bytes; ++i) {
            int hi = UART_HexNibble(hexbuf[i * 2U]);
            int lo = UART_HexNibble(hexbuf[i * 2U + 1U]);
            if (hi < 0 || lo < 0) {
                (void)UART_QueueLine("ERR,CFG,DATA");
                return;
            }
            chunk[i] = (uint8_t)((hi << 4) | lo);
        }
        if (!DeviceConfig_FlashWrite((uint32_t)offset, chunk, bytes)) {
            (void)UART_QueueLine("ERR,CFG,DATA");
            return;
        }
        (void)UART_QueueFormat("OK,CFG,DATA,%u", (unsigned)DeviceConfig_WriteCursor());
        return;
    }
    if (strcmp(fields[1], "FINISH") == 0) {
        uint32_t crc;
        if (!g_output_cutoff || !ADC_IsOutputIdle()) {
            DeviceConfig_AbortWrite();
            (void)UART_QueueLine("ERR,CFG,OUTPUT_ACTIVE");
            return;
        }
        if (count != 3U || !UART_ParseHexU32(fields[2], &crc)) {
            (void)UART_QueueLine("ERR,CFG,FINISH");
            return;
        }
        if (!DeviceConfig_FlashFinish(crc)) {
            (void)UART_QueueLine("ERR,CFG,VERIFY");
            return;
        }
        ADC_ApplyDeviceConfig();
        ADC_ApplyChannelMap();
        DeviceConfig_ApplyPins();
        (void)UART_QueueFormat("OK,CFG,FINISH,%08lX", (unsigned long)crc);
        return;
    }
    if (strcmp(fields[1], "ABORT") == 0) {
        DeviceConfig_AbortWrite();
        (void)UART_QueueLine("OK,CFG,ABORT");
        return;
    }
    (void)UART_QueueLine("ERR,CFG,FORMAT");
}

/* Flash 占用实测：LAYOUT 汇总固件、调制策略与开关角表区的字节占用，
   TABLE 按索引返回单张动态表的地址与字节数，供上位机按字节段显示。 */
static void C8T6_NOINLINE UART_HandleFlashCommand(char *fields[], size_t count)
{
    if (count < 2U) {
        (void)UART_QueueLine("ERR,FLASH,FORMAT");
        return;
    }
    SwitchAngle_RefreshCatalog();
    if (strcmp(fields[1], "LAYOUT") == 0) {
        /* 单应答携带全部表项：固件、策略、表区与每张表的名称/地址/字节数，
           上位机一次读取即可完成占用展示，无需逐表往返。表项超出帧容量时
           按表截断，已写入部分仍是合法应答。复用共享应答帧缓冲。 */
        char *line = s_uart_tx_frame;
        size_t pos = 0U;
        uint32_t table_low = 0U, table_high = 0U;
        /* 固件占用以 meta 页记录为准，与 bootloader 分区一致。 */
        uint32_t fw = BootMeta_FirmwareSize();
        uint32_t strategy = ModifiyFlash_ImageSize();
        /* 分区末端地址即完整 Flash 空间上界，由 HAL 容量寄存器推得。 */
        uint32_t flash_end = Flash_EndAddress();
        uint32_t total_table_bytes = 0U;
        uint16_t dyn;
        uint16_t i;
        dyn = SwitchAngle_DynamicBankCount();
        SwitchAngle_TableRegion(&table_low, &table_high);
        /* 预循环累加所有动态表的字节数，供 header 字段使用。 */
        for (i = 0U; i < dyn; ++i) {
            uint32_t taddr = 0U, tsize = 0U;
            if (SwitchAngle_DynamicBankEntry(i, &taddr, &tsize)) {
                total_table_bytes += tsize;
            }
        }
        (void)UART_AppendFormat(line, sizeof(s_uart_tx_frame), &pos,
            "FLASH,LAYOUT,%lu,%lu,%u,%lu,%lu,%lu,%lu",
            (unsigned long)fw, (unsigned long)strategy, (unsigned)dyn,
            (unsigned long)total_table_bytes, (unsigned long)table_low,
            (unsigned long)table_high, (unsigned long)flash_end);
        for (i = 0U; i < dyn; ++i) {
            uint32_t addr = 0U, size = 0U;
            const char *name = SwitchAngle_DynamicBankName(i);
            char safe_name[SWA_NAME_LEN];
            size_t k;
            if (name == NULL || !SwitchAngle_DynamicBankEntry(i, &addr, &size)) {
                continue;
            }
            /* 表名中的逗号会破坏应答的字段对齐，统一替换为空格。 */
            for (k = 0U; name[k] != '\0' && k < sizeof(safe_name) - 1U; ++k) {
                safe_name[k] = (name[k] == ',') ? ' ' : name[k];
            }
            safe_name[k] = '\0';
            if (!UART_AppendFormat(line, sizeof(s_uart_tx_frame), &pos,
                                   ",%s,%lu,%lu", safe_name, (unsigned long)addr,
                                   (unsigned long)size)) {
                break;
            }
        }
        (void)UART_QueueLine(line);
        return;
    }
    if (strcmp(fields[1], "TABLE") == 0 && count == 3U) {
        long idx;
        uint32_t addr = 0U, size = 0U;
        const char *name;
        if (!UART_ParseLong(fields[2], 0L, 65535L, &idx)) {
            (void)UART_QueueLine("ERR,FLASH,INDEX");
            return;
        }
        name = SwitchAngle_DynamicBankName((uint16_t)idx);
        if (name == NULL ||
            !SwitchAngle_DynamicBankEntry((uint16_t)idx, &addr, &size)) {
            (void)UART_QueueLine("ERR,FLASH,INDEX");
            return;
        }
        (void)UART_QueueFormat("FLASH,TABLE,%ld,%s,%lu,%lu",
            idx, name, (unsigned long)addr, (unsigned long)size);
        return;
    }
    (void)UART_QueueLine("ERR,FLASH,FORMAT");
}

/* 命令字段指针表：命令处理仅在主流水线单线程执行，置于静态存储以缩减栈帧。 */
static char *s_uart_cmd_fields[UART_PROTOCOL_FIELD_COUNT];

static void UART_HandleCommand(char *line)
{
    char **fields = s_uart_cmd_fields;
    size_t count = UART_SplitFields(line, fields, UART_PROTOCOL_FIELD_COUNT);
    uint8_t cmd, sub;
    if (count == 0U) return;
    if (count > UART_PROTOCOL_FIELD_COUNT) {
        (void)UART_QueueLine("ERR,TOO_MANY_FIELDS");
        return;
    }
    /* 兼容串口终端或替代上位机的空格与命令大小写差异，
       分发前先规范化各字段。 */
    for (size_t i = 0U; i < count; ++i) UART_TrimAsciiField(fields[i]);
    UART_NormalizeCommandToken(fields[0]);

    /* 串口热更新入口：置位 RTC 备份寄存器标志后立即复位，由 8 KiB bootloader
     * 接管串口完成 App 区掉电安全重写；正常运行时不占用任何串口带宽。 */
    if (count == 2U && strcmp(fields[0], "BOOT") == 0) {
        UART_NormalizeCommandToken(fields[1]);
        if (strcmp(fields[1], "UPDATE") == 0) {
            RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
            PWR->CR |= PWR_CR_DBP;
            /* DR1 升级请求（0x55AA），DR5 串口 BOOT 请求标志；
             * bootloader 读取后清除 DR5，保证正常冷上电仍直接进 App。 */
            BKP->DR1 = 0x55AAUL;
            BKP->DR5 = 0x0001UL;
            /* 波特率按 1/100 写入 16 位备份寄存器。 */
            BKP->DR2 = USART2_GetBaudrate() / 100UL;
            __DSB();
            NVIC_SystemReset();
        }
    }

    if (strcmp(fields[0], "CFG") == 0) {
        UART_HandleConfigCommand(fields, count);
        return;
    }

    if (strcmp(fields[0], "FLASH") == 0) {
        UART_HandleFlashCommand(fields, count);
        return;
    }

    /* 上位机发来的任意行都证明链路存活，避免慢速但正常的上传
       触发参数事务看门狗。 */
    if (s_uart_dual_transaction_active) {
        s_uart_transaction_last_tick = HAL_GetTick();
    }

    cmd = UART_CMD_ID(fields[0]);
    sub = (count >= 2U) ? UART_SUB_ID(fields[1]) : 0xFFU;

    /* 仅 CAPTURE 的格式错误由上位机匹配；其余分发前的字段数检查
       与下方分发链重复且消息从未被消费，统一在分发链内检查也避免
       count == 1 时读取 fields[1]。 */
    if (cmd == UCMD_CAPTURE && count < 2U) {
        (void)UART_QueueLine("ERR,CAPTURE_FORMAT");
        return;
    }
    if (cmd == UCMD_DTCADV && count >= 2U) {
        UART_HandleDtcAdvanced(fields, count);
        return;
    }

    /* 遥测期间控制命令仍然有效。PC 在 UDP 转发前将数值 FireWater 行
       与文本应答分流。 */

    if (cmd == UCMD_PING && count == 1U) {
        USART2_ConfirmBaudrate();
        (void)UART_QueueLine("HELLO,VESC_VVVF,READY");
    } else if (cmd == UCMD_INIT && count == 1U) {
        /* 单行替代连接后的四次独立状态查询。 */
        uint16_t down_rate, up_rate;
        RatioRamp_GetRates(&down_rate, &up_rate);
        (void)UART_QueueFormat("I,%u,%u,%u,%u,%u,%u",
            (unsigned)g_freq_x10, (unsigned)(g_phase_reverse ? 1U : 0U),
            (unsigned)down_rate, (unsigned)up_rate,
            (unsigned)(RatioRamp_IsCoasting() ? 1U : 0U),
            (unsigned)g_ratio_gain_x100);
    } else if (cmd == UCMD_HELLO && count == 1U) {
        USART2_ConfirmBaudrate();
        (void)UART_QueueLine("HELLO,VESC_VVVF,READY");
    } else if (cmd == UCMD_BAUD && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("BAUD,%lu", (unsigned long)USART2_GetBaudrate());
    } else if (cmd == UCMD_BAUD && count == 2U) {
        long baud;
        if (!UART_ParseLong(fields[1], 9600L, 921600L, &baud) ||
            !USART2_IsBaudrateSupported((uint32_t)baud)) {
            (void)UART_QueueLine("ERR,BAUD_RANGE");
        } else {
            /* 按当前波特率应答，切换等待发送空闲。 */
            (void)UART_QueueFormat("OK,BAUD,%lu", (unsigned long)baud);
            USART2_RequestBaudrate((uint32_t)baud);
        }
    } else if (cmd == UCMD_STRATEGY && count == 2U && sub == USUB_CATALOG) {
        UART_QueueSwitchAngleCatalog(0U, 0U, false);
    } else if (cmd == UCMD_STRATEGY && count == 2U && sub == USUB_DYNAMIC) {
        UART_QueueDynamicCatalog(0U, 0U, false);
    } else if (cmd == UCMD_STRATEGY && count == 5U && sub == USUB_START) {
        long start_idx, want;
        bool catalog = (strcmp(fields[2], "CATALOG") == 0);
        if (!catalog && strcmp(fields[2], "DYNAMIC") != 0) {
            (void)UART_QueueLine("ERR,STRATEGY,PAGE");
        } else if (!UART_ParseLong(fields[3], 0L, 65535L, &start_idx) ||
                   !UART_ParseLong(fields[4], 0L, 255L, &want)) {
            (void)UART_QueueLine("ERR,STRATEGY,PAGE");
        } else if (catalog) {
            UART_QueueSwitchAngleCatalog((uint16_t)start_idx, (uint16_t)want, true);
        } else {
            UART_QueueDynamicCatalog((uint16_t)start_idx, (uint16_t)want, true);
        }
    } else if (cmd == UCMD_PARAM && count == 3U && sub == USUB_GET) {
        UART_HandleGetParameterGroup(fields[2]);
    } else if (cmd == UCMD_PARAM && count == 7U && sub == USUB_BEGIN) {
        long ac,dc,same,atc,dtc;
        if(!UART_ParseLong(fields[2],1L,(long)UART_PROTOCOL_SEGMENT_COUNT,&ac)||!UART_ParseLong(fields[3],1L,(long)UART_PROTOCOL_SEGMENT_COUNT,&dc)||
           !UART_ParseLong(fields[4],0L,1L,&same)||!UART_ParseLong(fields[5],0L,(long)UART_PROTOCOL_CASCADE_TIER_COUNT,&atc)||
           !UART_ParseLong(fields[6],0L,(long)UART_PROTOCOL_CASCADE_TIER_COUNT,&dtc)) {UART_ErrParam("COUNT");return;}
        if(s_uart_dual_transaction_active){UART_ErrParam("TRANSACTION_ACTIVE");return;}
        if(same!=0L&&(ac!=dc||atc!=dtc)){UART_ErrParam("SAME_COUNT_MISMATCH");return;}
        UART_PauseOutputForParameterTransaction();
        /* 暂存的写入替换仍在进行的 PARAM,GET 导出。 */
        UART_ParameterDumpAbort();
        UART_ClearStageBuffers();
        s_uart_dual_transaction_active=true; s_uart_expected_acceleration_count=(uint16_t)ac; s_uart_expected_deceleration_count=(uint16_t)dc;
        s_uart_expected_acceleration_tier_count=(uint16_t)atc; s_uart_expected_deceleration_tier_count=(uint16_t)dtc; s_uart_same_direction_strategy=(same!=0L);
        s_uart_stage_group='A'; s_uart_acceleration_group_committed=false; s_uart_deceleration_group_committed=false; s_uart_transaction_has_applied_group=false;
        s_uart_transaction_last_tick = HAL_GetTick();
        (void)UART_QueueFormat("OK,PARAM,BEGIN,%u,%u,%u,%u,%u",(unsigned)ac,(unsigned)dc,(unsigned)same,(unsigned)atc,(unsigned)dtc);
    } else if (cmd == UCMD_PARAM && count>=7U && sub == USUB_SEG &&
       (strcmp(fields[2],"A")==0||strcmp(fields[2],"D")==0)) {
        (void)UART_HandleParameterSegment(fields,count,strcmp(fields[2],"D")==0);
    } else if (cmd == UCMD_PARAM && (count==19U || count==25U) && sub == USUB_CASCADE &&
       (strcmp(fields[2],"A")==0||strcmp(fields[2],"D")==0)) {
        (void)UART_HandleParameterCascade(fields,count,strcmp(fields[2],"D")==0);
    } else if (cmd == UCMD_PARAM && count == 4U && sub == USUB_GROUP &&
               UART_SUB_ID(fields[2]) == USUB_COMMIT &&
               (strcmp(fields[3], "A") == 0 || strcmp(fields[3], "D") == 0)) {
        const char group = fields[3][0];
        if (s_uart_stage_group != group || !UART_CommitCurrentParameterGroup()) {
            UART_ErrParam("GROUP_INCOMPLETE");
        } else {
            (void)UART_QueueFormat("OK,PARAM,GROUP,COMMIT,%s", fields[3]);
        }
    } else if (cmd == UCMD_PARAM && count == 2U && sub == USUB_COMMIT) {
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
    } else if (cmd == UCMD_PARAM && count == 2U && sub == USUB_ABORT) {
        const bool was_active = s_uart_dual_transaction_active;
        const bool partial_applied = s_uart_transaction_has_applied_group;
        s_uart_dual_transaction_active=false; s_uart_stage_group=0;
        if(partial_applied) (void)ModifiyFlash_Init(); /* SRAM 放不下回滚副本，回退到已固化策略或编译期默认值。 */
        UART_ClearStageBuffers();
        s_uart_acceleration_group_committed=false; s_uart_deceleration_group_committed=false;
        s_uart_transaction_has_applied_group=false;
        /* 只有真实事务才拥有输出；事务已结束后重试 ABORT 的上位机
           不得切断运行中的逆变器。 */
        if (was_active) UART_ResumeOutputAfterParameterTransaction();
        (void)UART_QueueLine("OK,PARAM,ABORT");
    } else if (cmd == UCMD_FREQ && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("FREQ,%u", (unsigned)g_freq_x10);
    } else if (cmd == UCMD_FREQ && count == 3U && sub == USUB_RATE) {
        long rate_x10_s;
        if (s_uart_parameter_output_paused) {
            (void)UART_QueueLine("ERR,FREQ,PARAM_TRANSACTION_ACTIVE");
            return;
        }
        /* 有符号变化率单位为 0.1 Hz/s，GUI 在本地映射后只发送该数值，
           固件不设档位枚举。 */
        if (!UART_ParseLong(fields[2], -20000L, 20000L, &rate_x10_s)) {
            (void)UART_QueueLine("ERR,FREQ,RATE_RANGE");
        } else if (!VVVF_FrequencyRamp_SetRate(&g_frequency_ramp, (int32_t)rate_x10_s, HAL_GetTick())) {
            (void)UART_QueueLine("ERR,FREQ,RATE_RANGE");
        } else {
            (void)UART_QueueFormat("OK,FREQ,RATE,%d", (int)rate_x10_s);
        }
    } else if (cmd == UCMD_RATIO && count == 4U && sub == USUB_RATE) {
        long down_rate, up_rate;
        if (!UART_ParseLong(fields[2], 1L, 5000L, &down_rate) ||
            !UART_ParseLong(fields[3], 1L, 5000L, &up_rate)) {
            (void)UART_QueueLine("ERR,RATIO,RATE_RANGE");
        } else if (!RatioRamp_SetRates((uint16_t)down_rate, (uint16_t)up_rate, HAL_GetTick())) {
            (void)UART_QueueLine("ERR,RATIO,RATE_RANGE");
        } else {
            (void)UART_QueueFormat("OK,RATIO,RATE,%ld,%ld", down_rate, up_rate);
        }
    } else if (cmd == UCMD_RATIO && count == 3U && sub == USUB_COAST) {
        long coast;
        if (!UART_ParseLong(fields[2], 0L, 1L, &coast)) {
            (void)UART_QueueLine("ERR,RATIO,COAST_RANGE");
        } else {
            (void)RatioRamp_SetCoast(coast != 0L, HAL_GetTick());
            (void)UART_QueueFormat("OK,RATIO,COAST,%u", coast != 0L ? 1U : 0U);
        }
    } else if (cmd == UCMD_RATIO && count == 2U && sub == USUB_GET) {
        uint16_t down_rate, up_rate;
        RatioRamp_GetRates(&down_rate, &up_rate);
        (void)UART_QueueFormat("RATIO,%u,%u,%u,%u", (unsigned)down_rate,
            (unsigned)up_rate, (unsigned)(RatioRamp_IsCoasting() ? 1U : 0U),
            (unsigned)RatioRamp_GetScaleMilli());
    } else if (cmd == UCMD_MOD && count == 2U && sub == USUB_GET) {
        const ModulationConfig_t *cfg = Modifiy_GetConfig();
        (void)UART_QueueFormat("MOD,%s,%s,%ld,%ld,%u,%s",
            UART_ModeName(cfg->mode), UART_WaveformName(cfg->waveform),
            (long)cfg->modulation_ratio_scaled,
            (long)UART_CarrierParameterX10(cfg),
            (unsigned)cfg->sync_n, UART_SwitchAngleBankName(cfg->switchangle_bank));
    } else if (cmd == UCMD_MOD && sub == USUB_FLASH) {
        UART_HandleModFlashCommand(fields, count);
    } else if (cmd == UCMD_CURRENT && count == 2U && sub == USUB_GET) {
        int32_t ma[3] = {0, 0, 0};
        uint16_t slow[2] = {0U, 0U};
        ADC_ReadTelemetry(ma, slow);
        (void)UART_QueueFormat("CURRENT,%ld,%ld,%ld,%lu,%lu",
            (long)ma[0], (long)ma[1], (long)ma[2],
            (unsigned long)ADC_BusMillivolt(slow[0]),
            (unsigned long)slow[1]);
    } else if (cmd == UCMD_CURRENT && count == 3U && sub == USUB_STREAM) {
        long on;
        if (!UART_ParseLong(fields[2], 0L, 1L, &on)) {
            (void)UART_QueueLine("ERR,CURRENT,STREAM_RANGE");
        } else if (on != 0L) {
            /* 二进制电流流与 PWM/相位流共用同一捕获模式，
               须先停止其他活动流。 */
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
    } else if (cmd == UCMD_CURRENT && count == 2U && sub == USUB_STREAM) {
        (void)UART_QueueFormat("CURRENT,STREAM,%u",
            (unsigned)(UART_WaveStream_IsCurrentActive() ? 1U : 0U));
    } else if (cmd == UCMD_CSENSE && count >= 2U) {
        if (sub == USUB_GET && count == 2U) {
            int32_t ma[3] = {0, 0, 0};
            uint8_t valid = 0U, rec = 0U;
            ADCSampleDiagnostics_t diag;
            /* DTC 控制层不依赖电流传感器，但低边采样器保持运行用于遥测，
               因此此处 CSENSE 同样返回真实电流与诊断数据。 */
            (void)ADC_ReadCurrents(ma, &valid, &rec);
            ADC_GetSampleDiagnostics(&diag);
            /* software_samples / rejected_samples / degenerate_windows 三个计数器
               用于区分“功率级确实为 0 A”与“采样器始终未获得有效窗口”，
               详见 adc_measurement.c。 */
            (void)UART_QueueFormat(
                "CSENSE,%ld,%ld,%ld,%u,%u,%u,%lu,%lu,%u,%u,%lu,%lu,%lu",
                (long)ma[0], (long)ma[1], (long)ma[2],
                (unsigned)valid, (unsigned)rec, (unsigned)diag.divider,
                (unsigned long)diag.sequence, (unsigned long)diag.window_low_count,
                (unsigned)diag.window_counts, (unsigned)diag.trigger_dead,
                (unsigned long)diag.software_samples,
                (unsigned long)diag.rejected_samples,
                (unsigned long)diag.degenerate_windows);
        } else if (sub == USUB_CAL) {
            /* 采集新的零点偏置，仅在功率级空闲时允许。 */
            if (!ADC_IsOutputIdle()) {
                (void)UART_QueueLine("ERR,CSENSE,NOT_IDLE");
            } else {
                ADC_CurrentSenseRecalibrate();
                (void)UART_QueueLine("OK,CSENSE,CALIBRATED");
            }
        } else if (sub == USUB_DEADBAND) {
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
        } else if (sub == USUB_EMA) {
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
        } else if (sub == USUB_AUTOCAL) {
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
        } else if (sub == USUB_DIAG) {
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
    } else if (cmd == UCMD_FAULT && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("FAULT,%u,%lu,%u",
            (unsigned)(Protection_IsLatched() ? 1U : 0U),
            (unsigned long)Protection_GetFaultCount(),
            (unsigned)(Protection_IsDischarging() ? 1U : 0U));
    } else if (cmd == UCMD_FAULT && count == 2U && sub == USUB_INFO) {
        /* 扩展保护快照：锁存、实时 BKIN 电平、故障计数、放电状态、
           最近故障 tick、释放消抖与当前 tick；前三项保持 FAULT,GET 布局便于解析。 */
        (void)UART_QueueFormat("FAULT,INFO,%u,%u,%lu,%u,%lu,%lu,%lu",
            (unsigned)(Protection_IsLatched() ? 1U : 0U),
            (unsigned)(Protection_IsBkinActive() ? 1U : 0U),
            (unsigned long)Protection_GetFaultCount(),
            (unsigned)(Protection_IsDischarging() ? 1U : 0U),
            (unsigned long)Protection_GetLastFaultTickMs(),
            (unsigned long)Protection_GetReleaseDebounce(),
            (unsigned long)HAL_GetTick());
    } else if (cmd == UCMD_FAULT && count == 3U && sub == USUB_DEBOUNCE) {
        long ms;
        if (!UART_ParseLong(fields[2], 0L, 60000L, &ms)) {
            (void)UART_QueueLine("ERR,FAULT,DEBOUNCE_RANGE");
        } else {
            Protection_SetReleaseDebounce((uint32_t)ms);
            (void)UART_QueueFormat("OK,FAULT,DEBOUNCE,%lu", (unsigned long)ms);
        }
    } else if (cmd == UCMD_FAULT && count == 2U && sub == USUB_CLEAR) {
        if (Protection_Clear()) {
            (void)UART_QueueLine("OK,FAULT,CLEAR");
        } else {
            (void)UART_QueueLine("ERR,FAULT,ACTIVE");
        }
    } else if (cmd == UCMD_ENC && count == 2U && sub == USUB_INFO) {
        /* 扩展布局在第 5 字段增加转速有效标志。 */
        (void)UART_QueueFormat("ENC,INFO,%ld,%ld,%lu,%u,%u",
            (long)Encoder_GetPosition(), (long)Encoder_GetSpeedRpm(),
            (unsigned long)Encoder_GetIndexCount(),
            (unsigned)Encoder_GetPulsesPerRevolution(),
            (unsigned)(Encoder_IsSpeedValid() ? 1U : 0U));
    } else if (cmd == UCMD_ENC && count == 3U && sub == USUB_PPR) {
        long ppr;
        if (!UART_ParseLong(fields[2], 1L, 20000L, &ppr) ||
            !Encoder_SetPulsesPerRevolution((uint16_t)ppr)) {
            (void)UART_QueueLine("ERR,ENC,PPR_RANGE");
        } else {
            (void)UART_QueueFormat("OK,ENC,PPR,%u",
                (unsigned)Encoder_GetPulsesPerRevolution());
        }
    } else if (cmd == UCMD_ENC && count == 2U && sub == USUB_RESET) {
        /* 软件位置累加器清零，硬件计数器继续运行，
           复位期间不丢失编码器边沿。 */
        Encoder_ResetPosition();
        (void)UART_QueueLine("OK,ENC,RESET");
    } else if (cmd == UCMD_BUS && count == 3U && sub == USUB_DISCHARGE) {
        long ms;
        if (!UART_ParseLong(fields[2], 0L, 60000L, &ms)) {
            (void)UART_QueueLine("ERR,BUS,RANGE");
        } else if (SPWM_IsRunning() || SwitchAngle_IsRunning() || DTC_IsRunning()) {
            (void)UART_QueueLine("ERR,BUS,OUTPUT_ACTIVE");
        } else {
            Protection_DischargeRequest((uint32_t)ms);
            (void)UART_QueueFormat("OK,BUS,DISCHARGE,%lu", (unsigned long)ms);
        }
    } else if (cmd == UCMD_STATE && count == 2U && sub == USUB_GET) {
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
        /* STATE 只发送原始调制比 m，电压百分比换算由 PC/Android 独立完成。
           第 5 字段为按 UART_PROTOCOL_RATIO_SCALE 缩放的 m，不是百分比。
           第 6 字段：SWAngle 模式为 bank 策略名，其余为载波参数（0.1 Hz）。 */
        if (cfg->mode == MOD_Switchangle) {
            (void)UART_QueueFormat("STATE,%u,%u,%u,%s,%ld,%s,%ld,%ld,%ld,%lu,%lu,%u,%u",
                (unsigned)g_freq_x10, (unsigned)(g_phase_reverse ? 1U : 0U),
                (unsigned)mode_id, UART_WaveformName(cfg->waveform),
                (long)cfg->modulation_ratio_scaled,
                UART_SwitchAngleBankName(cfg->switchangle_bank),
                (long)ma[0],
                (long)ma[1],
                (long)ma[2],
                (unsigned long)ADC_BusMillivolt(raw[0]),
                (unsigned long)raw[1],
                (unsigned)(Modifiy_IsSquareAsyncChop() ? 1U : 0U),
                (unsigned)Modifiy_GetSquareTopology());
        } else {
            (void)UART_QueueFormat("STATE,%u,%u,%u,%s,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%u,%u",
                (unsigned)g_freq_x10, (unsigned)(g_phase_reverse ? 1U : 0U),
                (unsigned)mode_id, UART_WaveformName(cfg->waveform),
                (long)cfg->modulation_ratio_scaled,
                (long)UART_CarrierParameterX10(cfg),
                (long)ma[0],
                (long)ma[1],
                (long)ma[2],
                (unsigned long)ADC_BusMillivolt(raw[0]),
                (unsigned long)raw[1],
                (unsigned)(Modifiy_IsSquareAsyncChop() ? 1U : 0U),
                (unsigned)Modifiy_GetSquareTopology());
        }
    } else if (cmd == UCMD_DIR && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("DIR,%u", (unsigned)(g_phase_reverse ? 1U : 0U));
    } else if (cmd == UCMD_DIR && count == 3U && sub == USUB_SET) {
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
    } else if (cmd == UCMD_GAIN && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("GAIN,%u", (unsigned)g_ratio_gain_x100);
    } else if (cmd == UCMD_GAIN && count == 2U) {
        long gain;
        if (!UART_ParseLong(fields[1], 0L, 200L, &gain)) {
            (void)UART_QueueLine("ERR,GAIN_RANGE");
        } else {
            g_ratio_gain_x100 = (uint16_t)gain;
            App_RefreshEffectiveRatio();
            (void)UART_QueueFormat("OK,GAIN,%u", (unsigned)g_ratio_gain_x100);
        }
    } else if (cmd == UCMD_DEADTIME && count == 2U && sub == USUB_GET) {
        (void)UART_QueueFormat("DEADTIME,%u,%lu", (unsigned)s_deadtime_dtg,
                               (unsigned long)s_deadtime_ns);
    } else if (cmd == UCMD_DEADTIME && count == 3U && sub == USUB_SET) {
        long dtg;
        if (!UART_ParseLong(fields[2], 0L, 255L, &dtg)) {
            (void)UART_QueueLine("ERR,DEADTIME,RANGE");
        } else {
            /* 桥臂运行时可重新整定死区，新值在下一个 PWM 更新事件生效。 */
            uint32_t actual_ns = DeadTime_ApplyDtg((uint8_t)dtg);
            (void)UART_QueueFormat("OK,DEADTIME,%u,%lu", (unsigned)s_deadtime_dtg,
                                   (unsigned long)actual_ns);
        }
    } else if (cmd == UCMD_DEADTIME && count >= 1U) {
        (void)UART_QueueLine("ERR,DEADTIME,FORMAT");
    /* 异步载波自由运行；CARRIER 在此仅检查格式错误。 */
    } else if (cmd == UCMD_CARRIER && count >= 1U) {
        (void)UART_QueueLine("ERR,CARRIER,FORMAT");
    /* VOFA,<0|1>[,<interval_ms>]：可选第三字段整定遥测周期（1..1000 ms）。
     * 更高速率需要高波特率：单帧约 60 字节，1 ms 需高于 500 kbaud。 */
    } else if (cmd == UCMD_VOFA && count == 2U && sub == USUB_GET) {
        /* 让上位机在重连后恢复流状态，无需盲目切换。 */
        (void)UART_QueueFormat("VOFA,%u,%u",
                               s_uart_vofa_stream_enabled ? 1U : 0U,
                               (unsigned)s_uart_vofa_interval_ms);
    } else if (cmd == UCMD_VOFA && (count == 2U || count == 3U)) {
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
    } else if (cmd == UCMD_CAPTURE && count >= 3U && sub == USUB_STREAM) {
        if (count == 3U && UART_SUB_ID(fields[2]) == USUB_STOP) {
            WaveCapture_StreamStop();
            (void)UART_QueueLine("OK,CAPTURE,STREAM,STOP");
        } else if ((count == 3U || count == 4U) &&
                   UART_SUB_ID(fields[2]) == USUB_START) {
            /* 显示窗口字段可选：上位机发送 CAPTURE,STREAM,START,<0..100>，
               也兼容三字段形式；越界值明确拒绝。 */
            long stream_window = 0L;
            if (count == 4U &&
                !UART_ParseLong(fields[3], 0L, 100L, &stream_window)) {
                (void)UART_QueueLine("ERR,CAPTURE,STREAM_WINDOW_RANGE");
            } else {
            WaveCaptureMode_t stream_mode = WAVE_CAPTURE_NONE;
            uint32_t phase_q32 = 0U;
            uint8_t state_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
            const bool tim1_running = ((TIM1->CR1 & TIM_CR1_CEN) != 0U);
            const ModulationConfig_t *stream_cfg = Modifiy_GetConfig();
            if (WaveCapture_StreamActive()) {
                (void)UART_QueueLine("ERR,CAPTURE,STREAM_ALREADY_ACTIVE");
            } else {
                if (DTC_IsRunning()) {
                    stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                    phase_q32 = DTC_GetPhaseQ32();
                } else if (SwitchAngle_IsRunning()) {
                    stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                    phase_q32 = SwitchAngle_GetPhaseQ32();
                } else if (SPWM_IsRunning() && tim1_running) {
                    phase_q32 = SPWM_GetActiveDutyPhaseQ32();
                    if (stream_cfg != NULL && stream_cfg->mode == MOD_SQUARE) {
                        stream_mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
                        state_mask = SPWM_CaptureEventState();
                    } else {
                        stream_mode = WAVE_CAPTURE_PWM;
                    }
                }
                WaveCapture_StreamSetPhaseReverse(g_phase_reverse);
                if (WaveCapture_StreamStart(stream_mode, phase_q32, state_mask)) {
                    (void)UART_QueueFormat("OK,CAPTURE,STREAM,START,%s,%lu,%lu,%u",
                        (stream_mode == WAVE_CAPTURE_PWM) ? "PWM" :
                        (stream_mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) ? "EVENT" : "NONE",
                        (unsigned long)TimingClock_CoreHz(),
                        (unsigned long)WaveCapture_TickCycles(), (unsigned)g_freq_x10);
                } else {
                    (void)UART_QueueLine("ERR,CAPTURE,STREAM_BUSY");
                }
            }
            }
        } else {
            (void)UART_QueueLine("ERR,CAPTURE,STREAM_FORMAT");
        }
    } else {
        (void)UART_QueueLine("ERR,UNKNOWN_COMMAND");
    }
}

/* VESC 二进制帧接收状态。
 * 声明于空闲看门狗之前，因为看门狗也须丢弃被中断的二进制帧；
 * 包层与滑动重同步实现位于下方。 */
#define VESC_RX_IDLE_MS 100U

static struct
{
    uint16_t length;   /* 累计字节数，含帧头 */
    uint16_t expect;   /* 帧总长度，长度字段到达前为 0 */
} s_vesc_rx;

static void Vesc_ResetRx(void);

/* 空闲间隔后丢弃半条命令行。
 *
 * 每拍调用。缺少结束符会使解析器永久停留在“命令中”，
 * 阻断遥测、参数导出与波形泵，并把后续命令拼接到残留片段上。 */
static void UART_Protocol_PollIdleLine(uint32_t now_ms)
{
    /* 被中断的 VESC 帧不得卡死接收器：上位机重发或下一个起始字节
       使解析器重新同步。 */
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

/* 丢弃上位机停止喂送的参数事务：上位机在 PARAM,BEGIN 与 PARAM,COMMIT
 * 之间崩溃、断连或行超时后事务标志会一直置位，超时即清除事务状态、
 * 恢复输出并上报 TRANSACTION_TIMEOUT。 */
static void UART_PollParameterTransaction(uint32_t now_ms)
{
    if (!s_uart_dual_transaction_active) return;
    if ((uint32_t)(now_ms - s_uart_transaction_last_tick) <
        UART_PARAM_TRANSACTION_TIMEOUT_MS) {
        return;
    }
    if (s_uart_transaction_has_applied_group) {
        /* 一个方向已替换运行表，SRAM 放不下回滚副本，
           回退到已固化策略或编译期默认值。 */
        (void)ModifiyFlash_Init();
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

/* 兼容 VESC 包层 */
/* 板卡同时支持 VESC 串口包协议，使原生 VESC 上位机
 * （VESC Tool、VESC Monitor、pyvesc 等）无需插件或改版即可驱动。
 *
 * 帧格式遵循 vedderb/bldc comm/packet.c：
 *   0x02 len payload... crc_hi crc_lo 0x03          （载荷 1..255）
 *   0x03 len_hi len_lo payload... crc crc 0x03      （载荷 >= 255）
 * CRC 为 CRC-16/XMODEM（多项式 0x1021，初值 0），仅覆盖载荷。
 *
 * 仅凭载荷首字节选择该路径：ASCII 命令不以 0x02/0x03 开头，
 * 两种协议共享 USART2 而无需会话模式，原 PC 应用保持不变。
 * 收到包起始字节时丢弃半条 ASCII 行，使混合链路自行恢复。
 *
 * 开环 V/f 驱动，只有速度轴是真实控制量：
 *   COMM_SET_RPM    -> 基波频率，VESC rpm 为电转速，f = rpm / 60；
 *   COMM_SET_DUTY   -> 同一目标，|duty| 按已提交表覆盖的最大频率比例解释；
 *   COMM_SET_CURRENT / SET_POS / SET_HANDBRAKE -> 无转矩/位置环，忽略；
 *   COMM_SET_CURRENT_BRAKE -> 任意非零制动使功率级滑行。
 * 上报的 duty 为带方向符号的归一化频率给定。 */

#define VESC_START_SHORT      0x02U
#define VESC_START_LONG       0x03U
#define VESC_END_BYTE         0x03U
#define VESC_MAX_PAYLOAD      255U
#define VESC_SESSION_IDLE_MS 1000U

/* COMM_PACKET_ID 取值，来自 vedderb/bldc datatypes.h。 */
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

/* 上报给上位机的身份信息。主版本跟随 VESC 线协议以免原生工具
 * 拒绝识别，名称字符串为操作者在连接栏实际看到的内容。 */
#define VESC_FW_MAJOR 6U
#define VESC_FW_MINOR 6U
#define VESC_HW_NAME  "STM32F103C8T6"
#define VESC_FW_NAME  "STM32F103C8T6 VVVF 6.06"

/* mc_fault_code：本板锁存的唯一事件为接至 IPM 过流标志的 TIM1 刹车输入。 */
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

/* 载荷构造：帧在 s_uart_tx_frame 中组装，为短帧头预留两字节空位，
   无需第二个缓冲；边界检查为帧头、CRC 与结束字节留足空间。 */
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

/* VESC 的 “float16”/“float32” 是发送方缩放的定点字段，不是 IEEE 半精度浮点：
 * 线上值为 round(value * scale) 的 int16/int32。 */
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

/* s_uart_tx_frame 由 Vesc_SendFrame() 占用，此处复用会覆盖仍在发送队列中的帧；
 * 临时载荷缓冲覆盖 s_vesc_out_frame 起始位置：Vesc_SendPrintRaw() /
 * VescComm_SendCustomData() 顺序填充后交给 Vesc_SendAssembled() /
 * Vesc_SendDataBestEffort()，后者用 memmove() 前移两字节腾出起始与长度字段。 */
static uint8_t s_vesc_out_frame[VESC_MAX_PAYLOAD + 8U];
#define s_vesc_payload s_vesc_out_frame

/* best_effort=true 用于波形流：直接写发送环并在满时丢帧，
 * 不饿死命令 FIFO 中的控制应答；best_effort=false 排队控制应答。 */
static bool Vesc_SendOutFrame(const uint8_t *payload, uint16_t payload_length,
                              bool best_effort)
{
    const uint16_t crc = Vesc_Crc16(payload, payload_length);
    uint16_t index = 0U;
    if ((payload == NULL) || (payload_length == 0U) ||
        (payload_length > VESC_MAX_PAYLOAD)) return false;
    /* 载荷可能就在同一缓冲（s_vesc_payload）中，
       须在帧头覆盖前两字节之前先移到位。 */
    memmove(&s_vesc_out_frame[2], payload, payload_length);
    s_vesc_out_frame[0] = VESC_START_SHORT;
    s_vesc_out_frame[1] = (uint8_t)payload_length;
    index = (uint16_t)(payload_length + 2U);
    s_vesc_out_frame[index++] = (uint8_t)(crc >> 8U);
    s_vesc_out_frame[index++] = (uint8_t)crc;
    s_vesc_out_frame[index++] = VESC_END_BYTE;
    return best_effort ? USART2_QueueWrite(s_vesc_out_frame, index)
                       : UART_ReplyWrite(s_vesc_out_frame, index);
}

static bool Vesc_SendPrintRaw(const uint8_t *data, uint16_t length)
{
    if ((data == NULL) || (length == 0U) ||
        ((uint32_t)length + 1U > VESC_MAX_PAYLOAD)) return false;
    s_vesc_payload[0] = VESC_COMM_PRINT;
    memcpy(&s_vesc_payload[1], data, length);
    return Vesc_SendOutFrame(s_vesc_payload, (uint16_t)(length + 1U), false);
}

/* 尽力而为的文本输出：直接写 TX 环，满则丢该行，不进入控制应答延迟 FIFO。
 * 数值遥测每拍产生，若与控制应答共用 FIFO，遥测会挤掉 ACK 导致上位机超时。 */
static bool Vesc_SendPrintBestEffort(const uint8_t *data, uint16_t length)
{
    if ((data == NULL) || (length == 0U) ||
        ((uint32_t)length + 1U > VESC_MAX_PAYLOAD)) return false;
    s_vesc_payload[0] = VESC_COMM_PRINT;
    memcpy(&s_vesc_payload[1], data, length);
    return Vesc_SendOutFrame(s_vesc_payload, (uint16_t)(length + 1U), true);
}

bool VescComm_SendCustomData(const uint8_t *data, uint16_t length)
{
    if ((data == NULL) || (length == 0U) ||
        ((uint32_t)length + 1U > VESC_MAX_PAYLOAD)) return false;
    s_vesc_payload[0] = VESC_COMM_CUSTOM_APP_DATA;
    memcpy(&s_vesc_payload[1], data, length);
    return Vesc_SendOutFrame(s_vesc_payload, (uint16_t)(length + 1U), true);
}

static void Vesc_PutString(uint16_t *index, const char *text)
{
    do {
        Vesc_PutU8(index, (uint8_t)*text);
    } while (*text++ != '\0');
}

static void Vesc_SendFirmwareVersion(void)
{
    /* 96 位唯一设备 ID，镜像上报以便区分板卡。 */
    const uint8_t *uid = (const uint8_t *)0x1FFFF7E8UL;
    uint16_t ind = 2U;
    Vesc_PutU8(&ind, VESC_COMM_FW_VERSION);
    Vesc_PutU8(&ind, VESC_FW_MAJOR);
    Vesc_PutU8(&ind, VESC_FW_MINOR);
    Vesc_PutString(&ind, VESC_HW_NAME);
    for (uint8_t i = 0U; i < 12U; i++) Vesc_PutU8(&ind, uid[i]);
    Vesc_PutU8(&ind, 0U);   /* 配对完成 */
    Vesc_PutU8(&ind, 0U);   /* 测试版本 */
    Vesc_PutU8(&ind, 0U);   /* HW_TYPE_VESC */
    Vesc_PutU8(&ind, 0U);   /* 自定义配置号 */
    Vesc_PutU8(&ind, 0U);   /* 相电流滤波 */
    Vesc_PutU8(&ind, 0U);   /* QML UI 硬件 */
    Vesc_PutU8(&ind, 0U);   /* QML UI 应用 */
    Vesc_PutU8(&ind, 0U);   /* NRF 标志 */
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

    /* duty 上报为归一化速度给定：g_freq_x10 * 1000 在 20 kHz 上限下
     * 小于 2^31，无需 64 位除法。 */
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
    if ((mask & (1UL << 0)) != 0UL)  Vesc_PutI16Scaled(&ind, 0);        /* 功率管温度 */
    if ((mask & (1UL << 1)) != 0UL)  Vesc_PutI16Scaled(&ind, 0);        /* 电机温度 */
    if ((mask & (1UL << 2)) != 0UL)  Vesc_PutU32(&ind, (uint32_t)current_q100);
    if ((mask & (1UL << 3)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* 输入电流：无直流母线电流传感器 */
    if ((mask & (1UL << 4)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* id */
    if ((mask & (1UL << 5)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* iq */
    if ((mask & (1UL << 6)) != 0UL)  Vesc_PutI16Scaled(&ind, signed_duty);
    if ((mask & (1UL << 7)) != 0UL)  Vesc_PutU32(&ind, (uint32_t)signed_rpm);
    if ((mask & (1UL << 8)) != 0UL)  Vesc_PutI16Scaled(&ind, v_in_q10);
    if ((mask & (1UL << 9)) != 0UL)  Vesc_PutU32(&ind, 0U);             /* 安时 */
    if ((mask & (1UL << 10)) != 0UL) Vesc_PutU32(&ind, 0U);
    if ((mask & (1UL << 11)) != 0UL) Vesc_PutU32(&ind, 0U);             /* 瓦时 */
    if ((mask & (1UL << 12)) != 0UL) Vesc_PutU32(&ind, 0U);
    if ((mask & (1UL << 13)) != 0UL) Vesc_PutU32(&ind, (uint32_t)tachometer);
    if ((mask & (1UL << 14)) != 0UL) {
        Vesc_PutU32(&ind, (uint32_t)((tachometer < 0) ? -tachometer : tachometer));
    }
    if ((mask & (1UL << 15)) != 0UL) Vesc_PutU8(&ind, fault);
    if ((mask & (1UL << 16)) != 0UL) Vesc_PutU32(&ind, 0U);             /* 位置 PID */
    if ((mask & (1UL << 17)) != 0UL) Vesc_PutU8(&ind, 0U);              /* 控制器 ID */
    if ((mask & (1UL << 18)) != 0UL) {
        Vesc_PutI16Scaled(&ind, 0);
        Vesc_PutI16Scaled(&ind, 0);
        Vesc_PutI16Scaled(&ind, 0);
    }
    if ((mask & (1UL << 19)) != 0UL) Vesc_PutU32(&ind, 0U);             /* vd */
    if ((mask & (1UL << 20)) != 0UL) Vesc_PutU32(&ind, 0U);             /* vq */
    if ((mask & (1UL << 21)) != 0UL) Vesc_PutU8(&ind, 0U);              /* 超时/急停开关 */
    (void)Vesc_SendFrame(ind);
}

/* 配置块未映射到本板调制表；签名置零使 VESC Tool 报告不匹配，
 * 而不静默覆盖表引擎；控制、遥测与 Terminal 仍正常工作。 */
static void Vesc_SendConfigPlaceholder(uint8_t packet_id)
{
    uint16_t ind = 2U;
    Vesc_PutU8(&ind, packet_id);
    for (uint8_t i = 0U; i < 4U; ++i) Vesc_PutU8(&ind, 0U);
    (void)Vesc_SendFrame(ind);
}

/* 相序交换仅在桥臂空闲时合法，运行中请求换向后先滑行再按新目标重新使能，
 * 与线协议 DIR,SET 行为一致。 */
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
        /* 零速命令表示“无转矩”，不是线协议的 0 Hz 直流保持，
           因此实际关断桥臂。 */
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
        /* 目标 = |duty| * table_max，拆分乘法使两个乘积均保持在 32 位内。 */
        const uint32_t whole = magnitude / 1000U;
        const uint32_t fraction = magnitude % 1000U;
        target_x10 = (whole * table_max_x10) / 100U +
                     (fraction * table_max_x10) / 100000U;
        if (target_x10 > APP_FREQ_MAX_X10) target_x10 = APP_FREQ_MAX_X10;
    }
    Vesc_ApplyTarget(target_x10, reverse);
}

/* COMM_TERMINAL_CMD 承载扩充行协议：载荷补 NUL 后直接交行协议处理器。
 * 处理器输出的 ASCII 应答整帧原子入队，不会破坏 VESC 帧结构。 */
static void Vesc_TerminalCommand(const uint8_t *text, uint16_t length)
{
    /* 载荷位于 s_uart_line 内，data 起点偏移为帧头+1（短帧 3、长帧 4）。
       末尾写 NUL 会覆盖已校验过的 CRC 高字节；v 帧最大载荷 255，
       短帧落点 <= 257，长帧落点 <= 381，均在 384 字节缓冲内。 */
    if ((length == 0U) || (length > UART_PROTOCOL_LINE_SIZE - 8U)) return;
    char *line = (char *)text;
    line[length] = '\0';
    UART_HandleCommand(line);
}

static void Vesc_HandlePayload(const uint8_t *data, uint16_t length)
{
    if (length == 0U) return;
    /* COMM_TERMINAL_CMD 承载的行协议命令是 PC 上位机的正常请求/应答，
       不是 VESC 会话：若据此锁存会使上位机轮询期间 Vesc_SessionActive()
       长期为真并饿死数值遥测；原生 VESC 包仍在空闲窗口内维持会话。 */
    if (data[0] != VESC_COMM_TERMINAL_CMD) {
        s_vesc_last_packet_tick = HAL_GetTick();
        s_vesc_session = true;
    }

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
            /* 接受但不改动调制表。 */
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
            if (length >= 5U) {
                const int32_t brake = (int32_t)(((uint32_t)data[1] << 24U) |
                                                ((uint32_t)data[2] << 16U) |
                                                ((uint32_t)data[3] << 8U) |
                                                (uint32_t)data[4]);
                if (brake != 0) {
                    /* 参数事务期间记录停止状态，使事务结束后输出保持停止。 */
                    if (s_uart_parameter_output_paused) {
                        s_uart_saved_freq_x10 = 0U;
                        s_uart_saved_freq_rate_x10_s = 0;
                        s_uart_saved_output_cutoff = true;
                    }
                    App_StopOutput();
                }
            }
            break;

        case VESC_COMM_SET_CURRENT:
            /* 本功率级无转矩环，忽略比假装接受电流命令更安全。 */
            break;

        case VESC_COMM_TERMINAL_CMD:
            Vesc_TerminalCommand(data + 1, (uint16_t)(length - 1U));
            break;

        case VESC_COMM_PING_CAN: {
            /* 总线上只有一个 ESC，无 CAN 节点应答。 */
            uint16_t ind = 2U;
            Vesc_PutU8(&ind, VESC_COMM_PING_CAN);
            Vesc_PutU8(&ind, 0U);
            (void)Vesc_SendFrame(ind);
            break;
        }

        case VESC_COMM_ALIVE:
        default:
            /* 不支持的 ID 直接丢弃，不回复伪造载荷。 */
            break;
    }
}

static void Vesc_ResetRx(void)
{
    s_vesc_rx.length = 0U;
    s_vesc_rx.expect = 0U;
}

/* VESC 上位机交换包期间为真，期间暂停数值 ASCII 遥测，
 * 链路只承载上位机可解析的帧；最后一个包后 1 秒自行恢复，
 * 无需 PC 应用重连。 */
static bool Vesc_SessionActive(void)
{
    return s_vesc_session &&
           ((uint32_t)(HAL_GetTick() - s_vesc_last_packet_tick) < VESC_SESSION_IDLE_MS);
}

/* 丢弃缓冲首字节并滑动到下一个候选帧头，避免被损坏的长度字段长期劫持。
 * 返回 true 表示缓冲内仍有待重试字节；false 表示已清空。 */
static bool Vesc_ResyncRx(void)
{
    uint16_t shift = 1U;

    while ((shift < s_vesc_rx.length) &&
           (s_uart_line[shift] != VESC_START_SHORT) &&
           (s_uart_line[shift] != VESC_START_LONG)) {
        shift++;
    }
    if (shift >= s_vesc_rx.length) {
        Vesc_ResetRx();
        return false;
    }
    memmove(s_uart_line, s_uart_line + shift, (size_t)(s_vesc_rx.length - shift));
    s_vesc_rx.length = (uint16_t)(s_vesc_rx.length - shift);
    s_vesc_rx.expect = 0U;
    return true;
}

/* 字节属于 VESC 帧流并返回 true。
 * 采用滑动重同步：只有帧尾与 CRC 同时成立才认可一帧；
 * 损坏或 CRC 失败时丢弃到下一个帧头。 */
static bool Vesc_RxByte(uint8_t byte)
{
    uint8_t *buffer = (uint8_t *)s_uart_line;

    if (s_vesc_rx.length == 0U) {
        /* 散落的包起始字节会使半条 ASCII 行失效；进行中标志同时门控遥测与参数导出，
           须在此清除，否则包持续到达时空闲看门狗看不到间隔而永不清除。 */
        s_uart_line_length = 0U;
        s_uart_line_overflow = false;
        s_uart_command_in_progress = false;
    }
    if (s_vesc_rx.length >= sizeof(s_uart_line)) {
        Vesc_ResetRx();
        return true;
    }
    buffer[s_vesc_rx.length++] = byte;

    for (;;) {
        uint16_t header;
        uint16_t payload;
        uint16_t total;
        uint16_t crc_rx;

        if (s_vesc_rx.length < 2U) return true;
        /* 上位机下发的命令均为 COMM_TERMINAL_CMD 文本帧，载荷内不会出现 0x02。
           若候选帧第二个字节就是 0x02，说明首字节是噪声或长度字节损坏，
           立即从该字节重新起帧，避免按伪长度吞掉后续约 260 字节命令。 */
        if ((buffer[0] == VESC_START_SHORT) &&
            (buffer[1] == VESC_START_SHORT)) {
            if (!Vesc_ResyncRx()) return true;
            continue;
        }
        if (buffer[0] == VESC_START_SHORT) {
            header = 2U;
            payload = buffer[1];
            if ((payload == 0U) || (payload > VESC_MAX_PAYLOAD)) {
                if (!Vesc_ResyncRx()) return true;
                continue;
            }
        } else if (buffer[0] == VESC_START_LONG) {
            if (s_vesc_rx.length < 3U) return true;
            header = 3U;
            payload = (uint16_t)(((uint16_t)buffer[1] << 8U) | buffer[2]);
            /* 16 位长度形式仅用于短帧头容纳不下的长度，与 packet.c 约束一致。 */
            if ((payload < 255U) ||
                (((uint32_t)payload + 6U) > sizeof(s_uart_line))) {
                if (!Vesc_ResyncRx()) return true;
                continue;
            }
        } else {
            if (!Vesc_ResyncRx()) return true;
            continue;
        }

        total = (uint16_t)(header + payload + 3U);
        s_vesc_rx.expect = total;
        if (s_vesc_rx.length < total) return true;

        crc_rx = ((uint16_t)buffer[header + payload] << 8U) |
                 buffer[header + payload + 1U];
        if ((buffer[total - 1U] == VESC_END_BYTE) &&
            (Vesc_Crc16(buffer + header, payload) == crc_rx)) {
            /* 先处理当前帧：COMM_TERMINAL_CMD 的命令文本指向 s_uart_line，
               处理器会在文本末尾写 NUL，故须在滑动尾随字节之前调用。 */
            Vesc_HandlePayload(buffer + header, payload);
            if (total < s_vesc_rx.length) {
                memmove(buffer, buffer + total, (size_t)(s_vesc_rx.length - total));
                s_vesc_rx.length = (uint16_t)(s_vesc_rx.length - total);
                s_vesc_rx.expect = 0U;
                continue;
            }
            Vesc_ResetRx();
            return true;
        }
        /* CRC 或帧尾不符：只丢弃首字节，从后续字节中继续找真帧。 */
        if (!Vesc_ResyncRx()) return true;
    }
}

static void UART_Protocol_ProcessByte(uint8_t byte)
{
    /* VESC 帧是唯一线上格式。命令文本经 COMM_TERMINAL_CMD 进入，
     * 由 Vesc_TerminalCommand() 解析。 */
    s_uart_line_last_rx_tick = HAL_GetTick();
    (void)Vesc_RxByte(byte);
}

static uint32_t App_UserRatioMultiplierX1000(void)
{
    return (uint32_t)g_ratio_gain_x100 * 10U;
}
static bool App_RatioControlDisabled(void)
{
    return g_ratio_gain_x100 == 0U;
}

static void App_ApplyRatioControls(void)
{
    /* 先应用用户增益，再应用独立的调制比滑行/恢复斜坡。 */
    Modifiy_ApplyRatioMultiplier(App_UserRatioMultiplierX1000());
    Modifiy_ApplyOutputScale(RatioRamp_GetScaleMilli());
}

static void App_ApplySelectedOutputConfig(void)
{
    if (g_freq_x10 == 0U) {
        if (!g_output_cutoff) App_EnterZeroFrequencyState(false, false);
        return;
    }
    /* 暂存新参数表期间，周期斜坡更新不得重新使能旧调制引擎；
       频率单独冻结，新表仅由事务恢复路径选定。 */
    if (s_uart_parameter_output_paused) {
        App_DisableOutputKeepFrequency();
        return;
    }

    App_ApplyRatioControls();

    /* MOD_SQUARE 已将调制比映射为斩波占空比（D = m*pi/4），
       斜坡可平滑调节六步幅值；比例为零时定时器须停靠并禁用输出，
       防止陈旧 SWAngle/SPWM 引擎在零调制比下继续运行；
       不清空也不停止 UART 波形捕获环，已捕获数据仍可查看导出。 */
    if (App_RatioControlDisabled() || RatioRamp_GetScaleMilli() == 0U) {
        /* 仅在进入抑制瞬间（或引擎被意外重新使能时）停机，
           避免反复复位定时器与中断标志。 */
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
    /* 停止 PWM 会使进行中的整周期捕获失效。 */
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


/* 采样器不做事后对齐：注入组监听 TIM1_CC4，即载波在峰值处
   已经产生的比较事件；任何调制引擎都不调用它，前台也无同步钩子。
   因此策略切换不会改变、打断或重配电流采样，
   采样也从不写任何生成三相波形的 TIM1 寄存器。 */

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

    /* 不因当前输出被抑制而直接返回：滑行结束后的第一个正斜坡步
       必须重新使能引擎。 */
    App_ApplySelectedOutputConfig();
}

static void FrequencyRate_UpdateElapsed(void)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = (uint32_t)(now_ms - g_frequency_rate_last_tick_ms);
    /* 随机载波使用独立的微秒时基：
       协议接受低至 0.05 ms 的间隔，1 ms 时基无法分辨。 */
    const uint32_t elapsed_us = App_ElapsedUs();
    const int32_t ramp_frequency = VVVF_FrequencyRamp_Update(&g_frequency_ramp, now_ms);
    if (ramp_frequency < 0) {
        /* 轨迹已跌破 0.0 Hz：仅在此时切断 PWM。 */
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
            App_EnterZeroFrequencyState(false, false); /* 保留负减速率供下一拍停机判据使用。 */
        } else if (!App_SetFrequencyX10(requested)) {
            /* 表不匹配时不得留下幽灵运行斜坡。 */
            (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, now_ms);
        } else if (g_freq_x10 != requested) {
            /* Modifiy_Select 可能钳位到配置表的端点，
               斜坡在该实际端点停止。 */
            (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, (int32_t)g_freq_x10, now_ms);
        }
    }
}

/* 由 DWT 周期计数器推导的微秒时基。32 位计数器回绕由无符号减法处理，
 * 只要相邻调用间隔小于 2^32 核心周期（2^32 / f_core 秒）即保持正确，
 * 10 ms 主服务间隔满足该条件。 */
static uint32_t App_ElapsedUs(void)
{
    const uint32_t now_cycles = DWT->CYCCNT;
    const uint32_t delta_cycles = (uint32_t)(now_cycles - g_random_carrier_last_cycles);
    g_random_carrier_last_cycles = now_cycles;
    return TimingClock_CoreCyclesToUs(delta_cycles);
}

/* 复用上方已定义的受限 UART_PutChar/UART_PutUnsigned 辅助函数。 */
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
    /* 数值遥测可丢弃：仅在参数写入事务期间或整行无法容纳时跳过；
   读取导出期间由主循环维持慢速心跳。 */
    /* 遥测是链路上优先级最低的生产者：除自身帧长外再留 32 字节余量，
   避免侵占命令应答空间；未入队时返回假，调用方不推进周期并稍后重试。 */
    if (s_uart_dual_transaction_active || (s_uart_pending_count != 0U) ||
        USART2_GetTxFreeBytes() < (UART_TELEMETRY_FRAME_MAX + 32U)) return false;

    const ModulationConfig_t *cfg = Modifiy_GetConfig();
    char *line = s_uart_tx_frame;
    const size_t cap = sizeof(s_uart_tx_frame);
    size_t pos = 0U;
    uint16_t slow[2] = {0U, 0U};
    int32_t ma[3] = {0, 0, 0};
    uint8_t mode_id = 255U;
    /* 仅发送原始调制比 m，这是唯一的电压相关量；
       MCU 内不做归一化也不转换为百分比。 */
    int32_t raw_modulation_ratio_scaled = cfg->modulation_ratio_scaled;
    if (g_output_cutoff || g_output_suppressed) raw_modulation_ratio_scaled = 0L;
    switch (cfg->mode) {
        case MOD_ASYN: mode_id = 0U; break;
        case MOD_SYNC: mode_id = 1U; break;
        case MOD_Switchangle: mode_id = 2U; break;
        case MOD_SQUARE: mode_id = 3U; break;
        case MOD_DTC: mode_id = 5U; break;
        default: break;
    }
    ADC_ReadTelemetry(ma, slow);
    /* 十二个 CSV 字段：f_Hz,m,mode,waveform,carrier-parameter,Iu,Iv,Iw,Vbus,N,chop_async,topology。
       waveform 为波形名字符串；carrier-parameter 在 SWAngle 模式为 bank 策略名，
       其余为载波参数（0.1 Hz）。
       chop_async 为方波斩波子类型（0=同步 1=异步），topology 为续流方式（0=无 1=二极管续流 2=同步整流 3=三相同步斩波）。 */
    UART_AppendScaled(line, cap, &pos, g_freq_x10, 10U, 1U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendScaled(line, cap, &pos,
        (uint32_t)((raw_modulation_ratio_scaled + 50L) / 100L), 10000U, 4U);
    (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, mode_id); (void)UART_PutChar(line, cap, &pos, ',');
    if (!UART_AppendFormat(line, cap, &pos, "%s", UART_WaveformName(cfg->waveform))) return false;
    (void)UART_PutChar(line, cap, &pos, ',');
    if (cfg->mode == MOD_Switchangle) {
        if (!UART_AppendFormat(line, cap, &pos, "%s",
            UART_SwitchAngleBankName(cfg->switchangle_bank))) return false;
    } else {
        UART_AppendScaled(line, cap, &pos,
            UART_CarrierParameterX10(cfg), 10U, 1U);
    }
    (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[0], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[1], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendSignedScaled(line, cap, &pos, ma[2], 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    UART_AppendScaled(line, cap, &pos, ADC_BusMillivolt(slow[0]), 1000U, 3U); (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, (unsigned)slow[1]);
    (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, Modifiy_IsSquareAsyncChop() ? 1U : 0U);
    (void)UART_PutChar(line, cap, &pos, ',');
    (void)UART_PutUnsigned(line, cap, &pos, Modifiy_GetSquareTopology());
    if (!UART_PutChar(line, cap, &pos, '\n')) return false;
    return Vesc_SendPrintBestEffort((const uint8_t *)line, (uint16_t)pos);
}

static void App_StopOutput(void)
{
    Modifiy_ResetFrequencyDirection();
    g_output_suppressed = false;
    g_output_cutoff = true;
    g_zero_hold_switchangle = false;
    g_freq_x10 = 0U;
    (void)VVVF_FrequencyRamp_SetFrequency(&g_frequency_ramp, 0, HAL_GetTick());
    /* 不调用 Modifiy_Select(0)：那会将用户参数表重置为默认值。
       保留已提交表，仅将实时调制比清零。 */
    Modifiy_ApplyOutputScale(0U);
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
    /* 0 Hz 保持仍为带电 PWM 状态，不得借此绕过已锁存的硬件保护事件。 */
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

    /* SWAngle 已有显式相位事件，原地冻结最后三相开关状态；
       SwitchAngle_Stop() 会错误地清除 MOE。 */
    if (g_engine_state == ENGINE_SWITCHANGLE && SwitchAngle_IsRunning()) {
        g_zero_held_phase_q32 = SwitchAngle_CapturePhaseAndHold(
            &g_zero_held_state_mask, NULL);
        g_zero_hold_switchangle = true;
        g_output_suppressed = false;
        return;
    }
    if (g_engine_state == ENGINE_SWITCHANGLE && g_zero_hold_switchangle && !SwitchAngle_IsRunning()) {
        g_output_suppressed = false;
        return; /* 已保持最后一个 SWAngle 状态 */
    }
    if (g_engine_state == ENGINE_SWITCHANGLE && !SwitchAngle_IsRunning()) {
        SwitchAngle_Stop();
        g_engine_state = ENGINE_SPWM;
    }
    if (g_engine_state == ENGINE_DTC || DTC_IsRunning()) {
        DTC_Stop();
        g_engine_state = ENGINE_SPWM;
        g_zero_hold_switchangle = false;
        g_output_suppressed = true;
        return;
    }

    if (App_RatioControlDisabled() || RatioRamp_GetScaleMilli() == 0U) {
        App_DisableOutputKeepFrequency();
        return;
    }

    ModulationConfig_t zero_cfg = *Modifiy_GetConfig();
    if (zero_cfg.mode == MOD_Switchangle) {
        /* 0 Hz 无需事件调度，维持载波并把选定参考冻结为静态三相占空比矢量。 */
        zero_cfg.mode = MOD_ASYN;
        zero_cfg.carrier_frequency_x10 = 4500U;
        zero_cfg.sync_n = 1U;
        zero_cfg.high_frequency_injection_enabled = false;
    }
    if (zero_cfg.carrier_frequency_x10 < 1U) zero_cfg.carrier_frequency_x10 = 4500U;
    zero_cfg.high_frequency_injection_enabled = false;
    SPWM_SetFrequency(0U, &zero_cfg);
    SPWM_ApplyPending();
    if (!SPWM_IsRunning()) {
        SPWM_SetPhaseQ32(reset_phase ? 0U : g_zero_held_phase_q32);
        SPWM_Start();
    }
    g_engine_state = ENGINE_SPWM;
    g_zero_hold_switchangle = false;
    g_output_suppressed = false;
}

static bool App_SetFrequencyX10(uint32_t requested_freq_x10)
{
    if (s_uart_parameter_output_paused) return false;

    /* 即使目标频率为 0 也请求带电 PWM 保持状态，
       故须在 0 Hz 分支之前优先检查保护。 */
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
    /* 由 bootloader 跳转进入时 PRIMASK 可能为 1，先开全局中断再配置 NVIC。 */
    __enable_irq();
    /* 按设备配置表覆写 GPIO 模式与上下拉（内部惰性加载 Flash 配置）。 */
    DeviceConfig_ApplyPins();

    /* 抢占优先级（数值小者优先）：0=PWM 载波/时基(TIM1/TIM2)，1=控制环(ADC/TIM3)，
     * 2=串口命令(USART2)与编码器(EXTI9_5)同级，3=波形数据(DMA1_CH7，可丢)。
     * PWM 运行最高，命令与编码器次之，数据最低且拥塞时丢弃。 */
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    /* 内嵌表供给先行：meta 修复、内嵌开关角表放置与目录页重建。 */
    (void)SwaProvision_Run();
    /* 供给后的目录加载，供默认策略参数按名解析 bank。 */
    SwitchAngle_Init();
    Modifiy_Init();
    /* 优先加载已固化的策略镜像；无效时由分配算法在预留区内固化默认策略。 */
    if (!ModifiyFlash_Init()) {
        (void)ModifiyFlash_Save();
    }
    SPWM_Init();
    DTC_Init();

    SPWM_ConfigureBase();
    g_command = CMD_KEEP;
    g_engine_state = ENGINE_SPWM;
    g_freq_x10 = 0U;
    /* 上电默认为关断状态：完全没有波形。 */
    g_output_cutoff = true;
    VVVF_FrequencyRamp_Init(&g_frequency_ramp, 0, (int32_t)UART_PROTOCOL_FREQ_MAX, HAL_GetTick());
    g_frequency_rate_last_tick_ms = HAL_GetTick();
    RatioRamp_Init(HAL_GetTick());
    /* 上电状态为“无波形”。
     *
     * App_EnterZeroFrequencyState() 是带电输出：维持载波并将三相参考冻结为
     * 静态占空比矢量，桥臂保持开通；该状态仅由显式请求进入
     * （减速斜坡到达 0 Hz 或显式零速目标），复位时绝不自动进入。
     * 先运行 Modifiy_Select(1U) 使 STATE/MOD/遥测报告已提交策略表，
     * 再由 App_StopOutput() 清零实时调制比并关断功率级，
     * 留下 g_output_cutoff = true 与 g_freq_x10 = 0。 */
    (void)Modifiy_Select(1U);
    App_StopOutput();

    g_main_service_last_tick = HAL_GetTick();

    /* 双向喂狗握手：初始化完成后向 bootloader 报告健康并清零引导失败计数，
       主循环持续喂独立看门狗；无法运行时由看门狗复位回 bootloader 接管。 */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR->CR |= PWR_CR_DBP;
    BKP->DR3 = 0x5A5AUL;
    BKP->DR4 = 0UL;
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* 喂 bootloader 启动的独立看门狗。 */
        IWDG->KR = 0xAAAAU;

        /* 采样器使用自身的 TIM1_CC4 时基，仅需此服务调用完成内部维护：
           慢速规则组快照、空闲零点偏置维护以及硬件触发停止时的软件回退。
           无条件且最先调用，不依赖上位机连接、VOFA 遥测开关或发送环空间。 */
        ADC_MeasurementService();

        /* 控制命令先于重型工作处理，缩短应答延迟。 */
        {
            uint8_t rx_byte;
            while (USART2_TryRead(&rx_byte)) {
                UART_Protocol_ProcessByte(rx_byte);
            }
        }

        {
            /* 延迟命令应答优先占用发送环，且绝不阻塞主循环。 */
            UART_PollPendingReplies();
        }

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
                /* 发布不含帧头的 FAULT,BKIN 事件行，再发布详细行
                   供扩展上位机面板使用。 */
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

        /* SWAngle 状态边沿为事件驱动且可能存在长平台期，不能只依赖
           apply_phase_states() 发现 330 度触发；前台同样采样相位与状态，
           WaveCapture_PhaseService() 与精确状态边沿中断调用方串行化该轮询。 */
        {
            /* 200 us 监视间隔独立于 SWAngle 输出边沿，且足够轻，
               不会把每次前台循环变成 64 位相位除法；
               在 548 Hz 下每次轮询推进小于 40 电角度。 */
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

        /* 方波模式没有专用边沿中断生产者：斩波沿发生在载波内部的比较时刻，
           TIM1 更新中断只能给出载波边界样本。前台以 50 us 固定周期读取三相
           六路门极引脚（含浮空相信息）与 SPWM 有效占空相位，复用 EVENT 相位服务；
           仅状态变化产生事件字，长平台期由填充字维持时间轴。采样周期须明显小于
           载波周期，否则斩波脉冲会混叠；超出链路带宽时由捕获环丢弃计数兜底。 */
        {
            static uint32_t last_square_watch_cycles = 0U;
            const uint32_t square_now = DWT->CYCCNT;
            const uint32_t square_period_cycles = TimingClock_CoreHz() / 20000U;
            if ((uint32_t)(square_now - last_square_watch_cycles) >= square_period_cycles) {
                last_square_watch_cycles = square_now;
                const ModulationConfig_t *square_cfg = Modifiy_GetConfig();
                if (SPWM_IsRunning() && square_cfg != NULL &&
                    square_cfg->mode == MOD_SQUARE &&
                    WaveCapture_StreamActive() &&
                    WaveCapture_StreamMode() == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
                    const uint8_t square_state = SPWM_CaptureEventState();
                    WaveCapture_PhaseService(SPWM_GetActiveDutyPhaseQ32(),
                                             square_state, square_now);
                }
            }
        }

        {
            /* 链路自愈：丢失行结束符或被放弃的参数上传
               不得卡死解析器或事务状态直到上位机重连。 */
            const uint32_t uart_now = HAL_GetTick();
            UART_Protocol_PollIdleLine(uart_now);
            UART_PollParameterTransaction(uart_now);
        }

        /* 优先级 2：每拍一行、可恢复的参数表导出，
           待收命令到达时立即让位。 */
        UART_ParameterDumpService();

        UART_WaveStream_UpdateMode();
        App_UpdateRatioRamp();

        if (s_uart_vofa_stream_enabled && !Vesc_SessionActive()) {
            /* 仅在重型二进制 PWM/EVENT 流占用链路时限制 VOFA 数值遥测；
               二进制 CURRENT 流为独立紧凑通道，不得降低 VOFA 速率，
               上位机仍需完整的 10 字段 VOFA 行供数值面板与外部 VOFA 监视器使用。 */
            const bool heavy_stream =
                WaveCapture_StreamActive() &&
                (WaveCapture_StreamMode() != WAVE_CAPTURE_CURRENT);
            const uint32_t telemetry_period_ms =
                heavy_stream
                    ? (uint32_t)UART_STREAM_TELEMETRY_INTERVAL_MS
                    : (DTC_IsRunning() ? (uint32_t)UART_DTC_TELEMETRY_INTERVAL_MS
                                       : s_uart_vofa_interval_ms);
            const uint32_t telemetry_now = HAL_GetTick();
            if (s_param_dump.active &&
                (uint32_t)(telemetry_now - s_uart_vofa_last_tick) >=
                    (uint32_t)UART_DUMP_TELEMETRY_INTERVAL_MS) {
                if (UART_QueueTelemetry()) s_uart_vofa_last_tick = telemetry_now;
            } else if ((uint32_t)(telemetry_now - s_uart_vofa_last_tick) >= telemetry_period_ms) {
                if (UART_QueueTelemetry()) {
                    s_uart_vofa_last_tick = telemetry_now;
                } else {
                    /* 波形泵此刻占用环，保持原节奏并延迟 2 ms 重试；
                    否则饱和的二进制流会使上位机数值面板空白数秒。 */
                    s_uart_vofa_last_tick = telemetry_now - telemetry_period_ms + 2U;
                }
            }
        }
        /* 主循环末位：波形帧每拍运行，128 B TX 预留给应答与遥测。
         * 仅参数写事务占用流；PARAM,GET 只读不暂停波形泵。
         * 数据最低可丢，命令待发时本拍不发帧，不占用命令时间。 */
        UART_WaveStream_Pump(s_uart_dual_transaction_active);

        /* 待处理的 BAUD,<rate> 仅在以上全部排空（含延迟应答）后生效，
         * 再进入试运行窗口监测未确认的切换；若 FIFO 中仍有应答就改波特率，
         * 该应答会按错误速率发出。 */
        if (s_uart_pending_count == 0U) {
            USART2_ProcessPendingBaudrate();
        }
        USART2_PollBaudrateTrial(HAL_GetTick());
    }
    /* USER CODE END WHILE */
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
        /* 回调入口处，本 UPDATE 刚锁存的 CCR 值仍代表当前占空比相位；
           须在 SPWM 中断推进累加器并写入下一 CCR 预装载值之前捕获，
           在此使用插值实时读取会引入一个载波拍的相位超前。 */
        if (WaveCapture_StreamActive() &&
            WaveCapture_StreamMode() == WAVE_CAPTURE_PWM) {
            WaveCapture_PwmService(SPWM_GetActiveDutyPhaseQ32(), DWT->CYCCNT);
        }
        /* SPWM 中的 TIM1 UPDATE 随后为下一载波推进参考相位。 */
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
