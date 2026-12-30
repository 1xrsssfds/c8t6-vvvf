/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : modifiy.h
  * @brief          : Central modulation strategy and parameter configuration.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MODIFIY_H
#define __MODIFIY_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "dtc.h"

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* 调制模式。 */
typedef enum
{
    MOD_ASYN = 0,
    MOD_SYNC,
    MOD_SQUARE,
    MOD_Switchangle,
    MOD_CASCADE,
    MOD_DTC
} ModMode_t;

/* ASYNC 模式的 SPWM 查表参考波形，方波与开关角模式使用各自的波形发生器。 */
typedef enum
{
    MOD_WAVEFORM_SPWM = 0,
    MOD_WAVEFORM_DPWM0,
    MOD_WAVEFORM_DPWM1,
    MOD_WAVEFORM_DPWM2,
    MOD_WAVEFORM_DPWM_MIN,
    MOD_WAVEFORM_DPWM_MAX,
    MOD_WAVEFORM_THI_SINE,
    MOD_WAVEFORM_THI_TRIANGLE,
    MOD_WAVEFORM_DPWM3
} ModulationWaveform_t;

/* 调制比策略。 */
typedef enum
{
    MOD_RATIO_AUTO = 0,
    MOD_RATIO_FIXED
} ModulationRatioMode_t;

#define MODIFIY_SWITCHANGLE_AUTO_BANK UINT16_MAX
/* 策略表容量按 STM32F103C8T6 的 20 KiB SRAM 预算设定。
   每项容量占用三份 SRAM（加速表、减速表、串口暂存）：
     16 x (136 B 参数 + 120 B 暂存) = 4096 B
      8 x ( 60 B 级联 +  48 B 暂存) =  864 B
   调整时需同步修改 PC/protocol_utils.py 与 AndroidApp C8Protocol.kt 的 MAX_DEVICE_*。 */
#define MODIFIY_PARAMETER_CAPACITY 16U
#define MODIFIY_CASCADE_TIER_CAPACITY 8U
/* 有符号 32 位定点协议字段，1 个调制单位对应 1e6 计数。 */
#define MODIFIY_RATIO_WIRE_MAX_SCALED 2147483000L
/* 方波调制比 m 为等效电压比，斩波占空比 D 为脉冲宽度和 / 一步方波长度，
   两者满足 D = m*pi/4。以 1.273（约 4/pi）为满量程：
   m = 0 -> D = 0，m = 1.273 -> D = 1。 */
#define MODIFIY_SQUARE_FULL_RATIO_SCALED   1273000L
/* Q16(m) = round(m * 65536)，
   Q16(D) = (Q16(m) * DUTY_SCALE_Q16 + 32768) >> 16。
   调制热路径只使用整数运算。 */
#define MODIFIY_SQUARE_FULL_RATIO_Q16      83427U  /* Q16(1.273) */
#define MODIFIY_SQUARE_DUTY_SCALE_Q16      51482U  /* Q16(1 / 1.273) */
/* 同步斩波每步（60 度电角度）固定 N 个脉冲，每电周期 sync_n = 6N。
   N = 1 且 m = 1.273 时输出即为六步方波。 */
#define MODIFIY_SQUARE_SIXSTEP_PULSES_PER_STEP 1U
/* 6N 须落在 uint16 内，故 N 上限为 65535 / 6。 */
#define MODIFIY_SQUARE_MAX_PULSES_PER_STEP 10922U

/* 频率上限（Hz），由策略校验、协议解析与 SPWM 定时驱动共用：
   基波 20000 Hz，0.1 Hz 字段为 32 位；
   载波 100000 Hz，中心对齐 ARR = f_tim1 / (2 * 载波频率)，
   72 MHz 时为 360 计数，150 MHz 时为 750 计数，建议实际使用 50 kHz；
   随机幅度严格低于 20000 Hz；随机间隔以微秒计，最小 0.05 ms。 */
#define MODIFIY_FUNDAMENTAL_MAX_HZ_X10      200000UL
#define MODIFIY_CARRIER_MAX_HZ_X10          1000000UL
#define MODIFIY_RANDOM_AMPLITUDE_MAX_HZ_X10 199999UL
/* 0.05 ms */
/* 65.535 s */
/* 100 ms */
/* DTC 参数校验频率上限，与 dtc.h 的 DTC_MAX_FREQUENCY_X10 一致：
   44.1 kHz 控制拍下 18 边折线每边 6 tick，上限 44100/(18*6) = 408 Hz，
   超过后退化为 6 边六边形（每半周期 3 个脉冲）。 */
#define MODIFIY_RANDOM_INTERVAL_MIN_US    50U        /* 0.05 ms */
#define MODIFIY_RANDOM_INTERVAL_MAX_US    65535000U  /* 65.535 s */
#define MODIFIY_RANDOM_INTERVAL_DEFAULT_US 100000U   /* 100 ms */
#define MODIFIY_DTC_MAX_FREQUENCY_HZ_X10 4000UL

/* 可运行时读取或更新的策略参数。
 * 频率与载波频率单位为 Hz，调制比与斜率指数使用无量纲小数。
 * 异步载波分段由多条完整 ModifiyParameter_t 记录配置：多条记录共用
 * freq_start_hz / freq_end_hz 总频率范围，载波分段须首尾连续且不重叠，
 * 固定载波段将起止值设为相同数值。 */
/* 方波载波来源：同步倍频与独立频率，均基于 120 度导通拓扑。
 * m 为等效电压比，斩波占空比 D = m * pi/4。
 * 同步方式每步固定 N 个脉冲，每电周期 6N 次载波更新，
 * 载波频率 = 6N * 基波频率，N = 1 且 m = 1.273 对应六步方波。 */
typedef enum
{
/* 0 为同步倍频载波，全零结构体与未携带该字段的主机均落至此，即每步一个脉冲。 */
    MOD_SQUARE_CHOP_SYNC = 0,
    MOD_SQUARE_CHOP_ASYNC = 1
} ModSquareChop_t;

/* 方波 120 度浮空拓扑下回流桥臂的续流方式。
 * 相电压平均值均为 D * Vbus（D = m*pi/4），差别在关断期间的续流路径：
 * 非同步方式经输出桥臂低边体二极管续流，对应 VESC pwm_mode = 0；
 * 同步方式由两个低边 MOSFET 同时导通续流，导通损耗更低。 */
typedef enum
{
    MOD_SQUARE_PWM_ASYNC = 0,
    MOD_SQUARE_PWM_SYNC = 1,
/* 2 为本项目扩展：180 度三桥臂同时斩波，无浮空相。 */
    MOD_SQUARE_PWM_THREE_PHASE = 2
} ModSquarePwmMode_t;

/* 运行时配置的定点单位：
   频率       0.1 Hz   (uint32_t, _x10)
   调制比     1e-6     (int32_t, _scaled)
   指数       1e-3     (uint32_t, _x1000)
   HFI 幅度   1e-6     (uint32_t, _x1e6)
   与线协议封包表示一致，编解码可直接复制。 */
typedef struct
{
    ModMode_t                mode;
    uint32_t                 freq_start_x10;
    uint32_t                 freq_end_x10;
    uint32_t                 carrier_seg_freq_start_x10;
    uint32_t                 carrier_seg_freq_end_x10;
    uint32_t                 carrier_seg_carrier_start_x10;
    uint32_t                 carrier_seg_carrier_end_x10;
    bool                     carrier_auto_enabled;
    uint32_t                 carrier_slope_exp_x1000;
    bool                     random_carrier_enabled;
    uint32_t                 random_amplitude_x10;
    uint32_t                 random_interval_us;
/* HFI 参数按策略段保存，与使能位独立。 */
    bool                     high_frequency_injection_enabled;
    uint32_t                 hfi_frequency_x10;
    uint32_t                 hfi_amplitude_x1e6;
    bool                     hfi_harmonic_proportional;
    bool                     hfi_amplitude_proportional;
/* 方波载波来源，见 ModSquareChop_t。放在布尔量之间利用原有对齐填充，
   SYNC 方式的脉冲数复用 sync_carrier_ratio。 */
    uint8_t                  square_chop_mode;
/* 方波续流方式，见 ModSquarePwmMode_t，与 square_chop_mode 正交。 */
    uint8_t                  square_pwm_mode;
    ModulationWaveform_t     waveform;
    ModulationRatioMode_t    ratio_mode;
    int32_t                  modulation_ratio_scaled;
    int32_t                  modulation_ratio_start_scaled;
    int32_t                  modulation_ratio_end_scaled;
    uint32_t                 modulation_ratio_exp_x1000;
    int32_t                  modulation_ratio_compensation_scaled;
    int32_t                  modulation_ratio_limit_scaled;
    uint16_t                 sync_carrier_ratio;
    uint16_t                 switchangle_bank;
    DTCConfig_t            dtc;
} ModifiyParameter_t;

/* 串口参数事务的紧凑定点暂存结构。
 * 频率单位为 0.1 Hz，调制比为 1e-6，指数为 1e-3；
 * 控制字节编码模式、波形、比例模式、自动载波与随机载波；
 * mode_specific_value 在 SYNC 行为同步倍频比，在 SWAngle 行为策略 bank。 */
typedef struct
{
    int32_t  ratio_start_scaled;
    int32_t  ratio_end_scaled;
    uint32_t ratio_exp_x1000;
    int32_t  compensation_scaled;
    int32_t  ratio_limit_scaled;
    uint32_t carrier_slope_exp_x1000;
    uint32_t freq_start_x10;
    uint32_t freq_end_x10;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    uint32_t random_amplitude_x10;
    uint32_t random_interval_us;
    uint32_t hfi_frequency_x10;  /* HFI 频率（Hz），比例模式下为谐波次数 */
    uint32_t hfi_amplitude_x1e6; /* HFI 幅度，归一化到 [0, 2] */
    uint16_t mode_specific_value;
    uint8_t control; /* 位 0-2 模式，位 3-6 波形，位 7 比例模式 */
    uint8_t flags;   /* 位 0 自动载波，位 1 随机载波，位 2 HFI 使能，
                        位 3 谐波比例，位 4 幅度比例 */
    uint32_t dtc_loop_width_us_x1000;
/* 9 个线协议保留 uint32 列用于自适应参数，每列打包两个 uint16。
   记录保持 108 B，geometry_version 偏移不变。
   dtc_ref_words[0..4] 依次为 (CURVE_Y1/Y2, MPOW_Y1/Y2, CURVE_EXP/MPOW_A,
   MPOW_X1/X2, DELAY/LOWPASS)，[5] 为 (UPDATES, geometry mode)。 */
    uint32_t dtc_flux_track_limit_milli_x10;
    uint32_t dtc_ref_words[6];
    uint32_t dtc_reserved[2];
    uint8_t dtc_source;
    uint8_t dtc_delay_mode;       /* 延迟模式原始值 */
    uint8_t dtc_flags;            /* DTC_CFG_* 选项位 */
    uint8_t dtc_geometry_version; /* 占用原对齐字节 */
    uint16_t dtc_fold_angle_mdeg;
    uint16_t dtc_flux_radius_norm_x1000;
} ModifiyPackedParameter_t;

#define DTC_PACK16(lo, hi)   ((uint32_t)(uint16_t)(lo) | ((uint32_t)(uint16_t)(hi) << 16U))
#define DTC_UNPACK16_LO(v)   ((uint16_t)(v))
#define DTC_UNPACK16_HI(v)   ((uint16_t)((v) >> 16U))

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModifiyPackedParameter_t) == 108U,
               "Packed parameter size must remain stable for SRAM/flash compatibility");
_Static_assert(offsetof(ModifiyPackedParameter_t, dtc_geometry_version) + 1U ==
               offsetof(ModifiyPackedParameter_t, dtc_fold_angle_mdeg),
               "DTC geometry version must occupy the former alignment byte");
#endif

typedef struct
{
    uint16_t parent_index;
    int32_t ratio_min_scaled;
    int32_t ratio_max_scaled;
    ModMode_t mode; /* 子策略须为 ASYNC/SYNC/SWAngle/SQUARE */
    ModulationWaveform_t waveform;
    bool carrier_auto_enabled;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    uint32_t carrier_slope_exp_x1000;
    bool random_carrier_enabled;
    uint32_t random_amplitude_x10;
    uint32_t random_interval_us;
    bool high_frequency_injection_enabled;
    uint32_t hfi_frequency_x10;
    uint32_t hfi_amplitude_x1e6;
    bool hfi_harmonic_proportional;
    bool hfi_amplitude_proportional;
    uint16_t sync_carrier_ratio;
    uint16_t switchangle_bank;
} ModifiyCascadeTier_t;

typedef struct
{
    uint16_t parent_index;
    int32_t ratio_min_scaled;
    int32_t ratio_max_scaled;
    uint32_t carrier_start_x10;
    uint32_t carrier_end_x10;
    uint32_t carrier_slope_exp_x1000;
    uint32_t random_amplitude_x10;
    uint32_t random_interval_us;
    uint32_t hfi_frequency_x10;
    uint32_t hfi_amplitude_x1e6;
    uint16_t sync_ratio;
    uint16_t switchangle_bank;
    uint8_t control; /* 位 0-2 模式，位 3-6 波形 */
    uint8_t flags;   /* 位 0 自动载波，位 1 随机载波，位 2 HFI 使能，
                        位 3 谐波比例，位 4 幅度比例 */
} ModifiyPackedCascadeTier_t;

/* 当前生效的调制配置。 */
typedef struct
{
    ModMode_t              mode;
    int32_t                modulation_ratio_scaled;
    uint32_t               carrier_frequency_x10;
/* 送到调制器的调制比上限，在比例链末端（Modifiy_ApplyOutputScale 与
   Modifiy_ApplyRatioMultiplier）生效。方波模式调制比固定为 1，不受此限。 */
    int32_t                modulation_ratio_limit_scaled;
    uint16_t               sync_n;
/* MOD_SQUARE 的两种拓扑：
   true  - 120 度浮空，一桥臂斩波、一桥臂常通/斩波、第三相浮空，
           square_pwm_mode 取 ASYNC / SYNC；
   false - 180 度三桥臂同时斩波，三个桥臂全部互补驱动，无浮空相，
           square_pwm_mode 为 MOD_SQUARE_PWM_THREE_PHASE。
   浮空拓扑下 square_freewheel_chopped 区分回流桥臂常通或斩波。 */
    bool                   square_floating;
    bool                   square_freewheel_chopped;
    uint16_t               switchangle_bank;
    ModulationWaveform_t waveform;
    bool high_frequency_injection_enabled;
    uint32_t hfi_frequency_x10;
    uint32_t hfi_amplitude_x1e6;
    bool hfi_harmonic_proportional;
    bool hfi_amplitude_proportional;
    DTCConfig_t dtc;
} ModulationConfig_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/* V/f 曲线与 DTC 环宽调度共用的 Q16 幂函数 */
uint32_t Modifiy_FixedPowQ16(uint32_t x_q16, uint32_t exponent_x1000);
void Modifiy_Init(void);
void Modifiy_Reset(void);
void Modifiy_ApplyRatioMultiplier(uint32_t multiplier_x1000);
void Modifiy_ApplyOutputScale(uint32_t scale_x1000);
uint32_t Modifiy_Select(uint32_t freq_x10);

const ModulationConfig_t *Modifiy_GetConfig(void);
bool Modifiy_IsSquareAsyncChop(void);
uint8_t Modifiy_GetSquareTopology(void);
const ModifiyParameter_t *Modifiy_GetParameters(uint16_t *count);
bool Modifiy_SetParameter(uint16_t index, const ModifiyParameter_t *parameter);
bool Modifiy_SetParameters(const ModifiyParameter_t *parameters,
                           uint16_t count);
/* 加速与减速策略表独立配置 */
bool Modifiy_SetDualParameters(const ModifiyParameter_t *acceleration,
                               uint16_t acceleration_count,
                               const ModifiyParameter_t *deceleration,
                               uint16_t deceleration_count,
                               bool same_for_both_directions);
bool Modifiy_EncodePackedParameter(const ModifiyParameter_t *source,
                                    ModifiyPackedParameter_t *packed);
bool Modifiy_SetPackedParameters(const ModifiyPackedParameter_t *parameters,
                                 uint16_t count);
bool Modifiy_SetDualPackedParameters(
    const ModifiyPackedParameter_t *acceleration, uint16_t acceleration_count,
    const ModifiyPackedParameter_t *deceleration, uint16_t deceleration_count,
    bool same_for_both_directions);
bool Modifiy_EncodePackedCascadeTier(const ModifiyCascadeTier_t *source,
                                     ModifiyPackedCascadeTier_t *packed);
bool Modifiy_SetDualPackedParametersWithCascade(
    const ModifiyPackedParameter_t *acceleration, uint16_t acceleration_count,
    const ModifiyPackedCascadeTier_t *acceleration_tiers, uint16_t acceleration_tier_count,
    const ModifiyPackedParameter_t *deceleration, uint16_t deceleration_count,
    const ModifiyPackedCascadeTier_t *deceleration_tiers, uint16_t deceleration_tier_count,
    bool same_for_both_directions);
/* 流式记录接口：逐条导出/导入紧凑记录。
   Begin 清空目标表，Push 按固定顺序写入，End 校验并提交。 */
bool Modifiy_BeginPackedFlashLoad(uint16_t acc_count, uint16_t acc_tier_count,
                                  uint16_t dec_count, uint16_t dec_tier_count,
                                  bool same_for_both_directions);
bool Modifiy_PushPackedFlashRecord(bool deceleration, bool tier,
                                   uint16_t index, const void *packed);
bool Modifiy_EndPackedFlashLoad(void);
bool Modifiy_ExportPackedRecord(bool deceleration, bool tier,
                                uint16_t index, void *out);
/* 增量上传接口，使用单个紧凑暂存区校验并提交一个方向，传输期间应停输出。 */
bool Modifiy_StagePackedDirectionWithCascade(
    bool deceleration,
    const ModifiyPackedParameter_t *parameters, uint16_t parameter_count,
    const ModifiyPackedCascadeTier_t *tiers, uint16_t tier_count,
    bool same_for_both_directions);
bool Modifiy_FinalizeStagedConfiguration(bool same_for_both_directions);
const ModifiyCascadeTier_t *Modifiy_GetAccelerationCascadeTiers(uint16_t *count);
const ModifiyCascadeTier_t *Modifiy_GetDecelerationCascadeTiers(uint16_t *count);
const ModifiyParameter_t *Modifiy_GetAccelerationParameters(uint16_t *count);
const ModifiyParameter_t *Modifiy_GetDecelerationParameters(uint16_t *count);
bool Modifiy_AreAccelerationDecelerationSame(void);
void Modifiy_ResetFrequencyDirection(void);
/* 推进 ASYNC 伪随机载波间隔，elapsed_us 为微秒，最小 0.05 ms；
   载波更新时返回 true。 */
bool Modifiy_UpdateRandomCarrier(uint32_t elapsed_us);
/* 切换下一个 ASYNC/SYNC 参考波形，用 SPWM_SetFrequency() 应用配置。 */
bool Modifiy_SetWaveform(ModulationWaveform_t waveform);
ModulationWaveform_t Modifiy_GetWaveform(void);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif


#endif /* __MODIFIY_H */
