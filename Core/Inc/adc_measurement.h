#ifndef ADC_MEASUREMENT_H
#define ADC_MEASUREMENT_H

#include <stdint.h>
#include <stdbool.h>

/* 模拟前端物理参数，ADC_BusMillivolt 与 ADC_CurrentMilliamp 据此换算：
 * 母线：Vadc = Vbus * Rbottom / (Rtop + Rbottom)
 * 相电流：Vadc = Iphase * Rshunt * gain */

/* ADC 参考电压 3300 mV，12 位右对齐，VDDA = VREF+ */
#define ADC_VREF_MV                    3300UL
#define ADC_FULL_SCALE                 4095UL

/* 母线分压 596 kOhm / 2 kOhm（299:1），3.3 V 参考对应 986.7 V 满量程，
   每码 241.0 mV。 */
#define BUS_DIV_TOP_OHMS               596000UL
#define BUS_DIV_BOTTOM_OHMS            2000UL

/* 低边采样电阻与放大倍数标定：W 相注入 1.000 A 时按 2 mOhm / 50 V/V
   读数 6.176 A，实际跨阻为 617.6 mV/A。保持 50 V/V 增益时等效采样电阻
   12.352 mOhm，以微欧表示以保持整数运算精确，满量程 5.34 A（每码 1.305 mA）。 */
#define SHUNT_RESISTOR_MICROOHM        12352UL
#define SHUNT_AMPLIFIER_GAIN           50UL

/* 跨阻 12352 uOhm * 50 = 617600 uV/A = 617.6 mV/A，换算全程整数。 */
#define SHUNT_TRANSIMPEDANCE_UVM_PER_A (SHUNT_RESISTOR_MICROOHM * SHUNT_AMPLIFIER_GAIN)
#define BUS_DIVIDER_RATIO_NUM          (BUS_DIV_TOP_OHMS + BUS_DIV_BOTTOM_OHMS)
#define BUS_DIVIDER_RATIO_DEN          (BUS_DIV_BOTTOM_OHMS)

/* 满量程码对应的工程单位 */
#define ADC_BUS_FULL_SCALE_MV          ((ADC_VREF_MV * BUS_DIVIDER_RATIO_NUM) / BUS_DIVIDER_RATIO_DEN)
#define ADC_CURRENT_FULL_SCALE_MA      ((int32_t)((ADC_VREF_MV * 1000000LL) / SHUNT_TRANSIMPEDANCE_UVM_PER_A))

/* 每码毫伏数 Q16，中断中只需乘法与移位 */
#define ADC_BUS_MV_PER_CODE_Q16 \
    ((uint32_t)(((uint64_t)ADC_VREF_MV * BUS_DIVIDER_RATIO_NUM * 65536ULL) / \
                ((uint64_t)ADC_FULL_SCALE * BUS_DIVIDER_RATIO_DEN)))

/* 以下参数不可为零 */
_Static_assert(SHUNT_RESISTOR_MICROOHM > 0UL, "shunt resistance must be non-zero");
_Static_assert(SHUNT_AMPLIFIER_GAIN > 0UL, "shunt amplifier gain must be non-zero");
_Static_assert(BUS_DIV_BOTTOM_OHMS > 0UL, "bus divider bottom resistor must be non-zero");
_Static_assert(BUS_DIV_TOP_OHMS > 0UL, "bus divider top resistor must be non-zero");

/* 低边采样链路：
 * PA0 / PA1 / PA4 为 U / V / W 相低边采样放大器
 * PA5 为母线分压（596 k : 2 k），PA6 为 NTC 分压
 *
 * 三相电流由 ADC1 注入组转换，触发源为 TIM1_CC4 比较事件。采样点按本周期
 * 占空比计算，落在 [max(CCR) + 死区, ARR] 内，此时三个低边同时导通。
 * 采样点与波形在 SPWM、方波、开关角、DTC 各模式下均保持锁定。
 *
 * 某相是否导通由该桥臂两个引脚电平决定：浮空桥臂电流恒为零，上管导通时
 * 该相电流不可测；缺一相时由 Iu+Iv+Iw = 0 补齐。一个载波周期发布一帧，
 * 不跨周期拼接。母线电压与 NTC 走规则组；直流母线电流不采集，
 * IPM 故障输出直接接 TIM1_BKIN 触发硬件过流保护。
 *
 * 桥臂关断时规则组提供零点偏置，但不作为相电流发布。 */

/* 规则组通道顺序：IN0, IN1, IN4, IN5, IN6 */
#define ADC_MEASURE_CHANNEL_COUNT 5U

void ADC_MeasurementInit(void);
/* 元件参数写入 Flash 后刷新换算系数与电流采样拓扑（无需重启）。 */
void ADC_ApplyDeviceConfig(void);
/* 元件参数提交后按引脚功能重写 ADC 通道映射/采样时间/序列。 */
void ADC_ApplyChannelMap(void);

/* 同步注入采样：单一触发源、单一时基，采样器不写 TIM1 寄存器。
 *
 * TIM1 由调制引擎独占。DTC 与开关角模式下 CCPC = 1，CCMR1/CCMR2 与 CCER
 * 为 COM 锁存的预装载寄存器，采样器对它们的读改写会破坏待生效的三相电平。
 *
 * 注入组监听 TIM1_CC4 比较事件，采样器在 ADC1->CR2 中选择该事件；
 * 调制引擎调用 ADC_SamplerPickTrigger() 将 CCR4 与 CCR1..3 一同预装载，
 * 使采样时刻与占空比在同一更新事件生效。强制输出引擎只改 OC3M，
 * CH4 在所有调制切换中保持有效。
 *
 * 转换后按实际桥臂引脚判定有效性：浮空相为零，缺一相由 Iu+Iv+Iw = 0 补齐，
 * 均取自同一帧。 */

/* 上报一次强制输出换相边沿（开关角与 DTC），用同一 DWT 周期计数器计时，
   仅用于振铃消隐窗口。 */
void ADC_MeasurementNotifySwitchEdge(void);

/* BDTR.DTG 变化后更新消隐时长，参数为解码后的定时器时钟计数，
   在关中断窗口外调用。 */
void ADC_MeasurementSetDeadTimeCounts(uint16_t counts);

/* ADC1_2_IRQHandler 入口 */
void ADC_MeasurementJEOCIRQ(void);

/* 启动一次注入序列并返回（DTC 使用）。
 * DTC 换相与 TIM1 异步，采样由控制拍调度；转换由 JEOC 路径收集
 * 并按桥臂引脚校验。序列进行中、消隐窗口有效或需下拍重试时
 * 返回 false。 */
bool ADC_MeasurementRequestInjected(void);

/* 选择注入组触发源。
 * 占空比决定采样时刻的引擎使用 TIM1_CC4；DTC 整个会话切换为软件启动，
 * 因为其异步强制输出电平不属于某个载波比较点，111 状态（无低边导通）
 * 会混入 DTC 自身时序。
 * 两种方式均保持 JEXTTRIG 置位：STM32F1 的软件启动本身是 JEXTSEL 项
 * （111 = JSWSTART），清除会使能失效，连 JSWSTART 一并禁用。 */
void ADC_MeasurementUseCarrierTrigger(bool enable);

/* 主循环无条件调用，刷新规则组慢速采样、维护空闲零点偏置，
   并在硬件触发静默时进行软件启动采样。不放在读数路径中，
   使采样不依赖上位机连接、遥测开关或发送环形缓冲空间。 */
void ADC_MeasurementService(void);

/* 遥测用一致快照：相电流（mA）以及 slow_raw[0] 母线码、slow_raw[1] NTC 码。
   两相导通时第三相由 Iu+Iv+Iw = 0 重构；仅一相导通（180 度驱动：方波、
   DTC 强制矢量）时只上报该相，其余两相为零。 */
void ADC_ReadTelemetry(int32_t phase_ma[3], uint16_t slow_raw[2]);

/* 有符号相电流（mA）。valid_mask 每相一位，1 表示该相在本帧有真实低边采样。
   浮空桥臂电流为零，由 Iu+Iv+Iw = 0 补齐的相也在 reconstructed_mask 中,
   均取自同一帧。 */
bool ADC_ReadCurrents(int32_t ma[3], uint8_t *valid_mask,
                      uint8_t *reconstructed_mask);

/* 注入序列起始时刻，使三个排序通道都落在本载波周期的低边公共导通窗口内。
   由调制引擎（TIM1->CCR4 的所有者）以即将提交的占空比调用，结果预装载后
   与 CCR1..3 在同一更新事件生效。只读 TIM1.PSC，不写任何定时器寄存器。 */
uint16_t ADC_SamplerPickTrigger(uint16_t arr, uint16_t ccr1, uint16_t ccr2,
                                uint16_t ccr3);

uint32_t ADC_ReadBusMillivolt(void);

int32_t ADC_CurrentMilliamp(uint16_t raw, uint8_t phase_index);
uint32_t ADC_BusMillivolt(uint16_t raw);

/* 强制重新捕获零点偏置，仅在功率级空闲（MOE 关）时允许。 */
void ADC_CurrentSenseRecalibrate(void);

/* 功率级关断（TIM1 MOE 关）时无相电流，采样值即为真实零点偏置。 */
bool ADC_IsOutputIdle(void);

/* 小电流区间精度控制，供依赖电流的调制模式、遥测与保护使用；
   DTC 与电流无关，NTC 不参与。 */
void ADC_SetLowEndDeadbandMa(int32_t ma);
int32_t ADC_GetLowEndDeadbandMa(void);
void ADC_SetEmaDivisor(uint8_t n);
uint8_t ADC_GetEmaDivisor(void);
void ADC_SetAutoCalEnabled(bool en);
bool ADC_GetAutoCalEnabled(void);

typedef struct {
    uint8_t  valid_mask;         /* 最近触发中各相低边导通位 */
    uint8_t  reconstructed_mask; /* 由 Iu+Iv+Iw = 0 补齐的相 */
    uint16_t divider;            /* 每次采样的载波周期数 */
    uint32_t sequence;           /* 注入转换计数 */
    uint32_t window_low_count;   /* 出现窄窗口的触发次数 */
    uint32_t age_ms;             /* 距最近一次注入转换的时间 */
    uint16_t window_counts;      /* 最慢排序通道所需 TIM1 计数总和 */
    uint8_t  trigger_dead;       /* 1 表示硬件触发无输出，正在使用软件回退 */
    uint32_t software_samples;   /* 软件回退执行的门控转换次数 */
    uint32_t rejected_samples;   /* 因无低边导通而丢弃的转换次数 */
    uint32_t degenerate_windows; /* 仅最宽相落入窗口的载波周期数 */
} ADCSampleDiagnostics_t;

void ADC_GetSampleDiagnostics(ADCSampleDiagnostics_t *diag);

/* 小电流区间调参状态，供诊断读取 */
typedef struct {
    int32_t  deadband_ma;      /* 电流归零带宽（mA，0 为关闭） */
    uint8_t  ema_divisor;      /* 0 为关闭，否则 alpha = 1 / divisor */
    uint8_t  autocal_enabled;  /* 空闲零点自动维护开关 */
    uint32_t autocal_count;    /* 上电以来空闲重新归零次数 */
    uint16_t offset_raw[3];    /* 各相零点偏置（ADC 码） */
} ADCLowEndDiagnostics_t;

void ADC_GetLowEndDiagnostics(ADCLowEndDiagnostics_t *d);

#endif

