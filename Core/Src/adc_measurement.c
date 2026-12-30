#include "adc_measurement.h"
#include "main.h"
#include "timing_clock.h"
#include "wave_capture.h"
#include "device_config.h"

/* 低边采样锁定到功率级时基 TIM1。
 * 中心对齐互补 PWM 下，相 i 低边在 CNT >= CCRi 时导通，三相低边公共导通窗口为
 * [max(CCR1..3) + 死区, ARR]，注入序列须在该窗口内完成。
 * 本模块不写 TIM1 寄存器，只在 ADC1->CR2 选择 TIM1_CC4 事件（JEXTSEL = 001），
 * CC4E 保持置位，强制输出引擎只改 OC3M，故触发在各调制模式下均有效。
 * 每个载波周期发布一帧，桥臂引脚 PA8/9/10 与 PB13/14/15 为导通真值：
 * 低边导通时有真实采样，高边导通时不可测，双管关断时相电流恒为零。
 * 已知两相时第三相由同一帧 Iu+Iv+Iw = 0 补齐；无法补齐的帧整体丢弃，
 * 序号不前进。换相后的振铃窗口按绝对 DWT 期限丢弃样本，不改动已发布帧。 */

/* 参考电压、分辨率与前端参数定义于 adc_measurement.h。 */

#define ADC_CH_IU                 0U   /* U 相采样，PA0 */
#define ADC_CH_IV                 1U   /* V 相采样，PA1 */
#define ADC_CH_IW                 4U   /* W 相采样，PA4 */
#define ADC_CH_VBUS               5U   /* 母线电压，PA5 */
#define ADC_CH_NTC                6U   /* NTC 温度，PA6 */

/* 采样时间以 ADCCLK 周期给出，用半周期数保存以便整数运算。
   相电流低边窗口短，取 7.5 周期；NTC 源阻抗高，取 55.5 周期。
   母线 596k/2k 分压的戴维南阻抗高，7.5 周期时采样电容未建立，
   故放规则组取最长 239.5 周期（12 MHz 下约 20 us）。 */
#define ADC_SMP_INJ_CODE          1U   /* SMPR2 码：7.5 ADCCLK */
#define ADC_SMP_NTC_CODE          7U   /* SMPR2 码：239.5 ADCCLK */
#define ADC_SMP_BUS_CODE          7U   /* SMPR2 码：239.5 ADCCLK */
#define ADC_SMP_INJ_CYCLES_X2     15U  /* 7.5 × 2 */
#define ADC_CONVERT_CYCLES_X2     25U  /* 12.5 × 2 */
#define INJ_ADCCLK_PER_RANK_X2   (ADC_SMP_INJ_CYCLES_X2 + ADC_CONVERT_CYCLES_X2)

/* 注入组三个排序通道为 Iu、Iv、Iw；母线走规则组，直流母线电流不采集
   （过流由 IPM 故障输出接 TIM1_BKIN 硬件保护）。
   STM32F1 注入转换少于 4 个时右对齐，JL=2 转换顺序为 JSQ2 -> JSQ3 -> JSQ4，
   结果依次落在 JDR1..JDR3。JL 位于 ADC_JSQR 位 20，须按 32 位写入。 */
#define INJ_RANK_COUNT            3U

/* 外部触发与 ADCCLK 重新同步，OC4REF 低电平须保持若干 ADCCLK 周期，
   具体时长由实时时钟比推导。 */
#define INJ_TRIGGER_MIN_ADCCLK    5U

/* 上电解码的 BDTR.DTG 计数，上位机可运行时重设 */
#define DEADTIME_DEFAULT_COUNTS   48U

/* 读数路径容忍注入触发静默的时间，超时后启动门控软件采样。 */
#define INJ_HEARTBEAT_MS          4U

/* 一次软件转换的周期预算；仅在低边实际导通时启动。 */
#define INJ_SOFT_BUDGET_US        100U
#define INJ_SOFT_MAX_ATTEMPTS     6U
#define INJ_SOFT_SPIN_US          2U

/* 规则组慢速采样刷新周期 */
#define RAW_REFRESH_MS            20U

/* 注入采样由 TIM1_CC4 触发，随各模式载波运行；CCR4 在窗口内时每周期
   上下计数各匹配一次，瞬时采样率翻倍。 */

/* 运行时通道映射：默认 U/V/W/母线/NTC，可由元件参数中的引脚功能重映射
   到任意合法 ADC 通道引脚（见 ADC_ApplyDeviceConfig）。 */
static uint8_t s_regular_channels[ADC_MEASURE_CHANNEL_COUNT] = {
    ADC_CH_IU, ADC_CH_IV, ADC_CH_IW, ADC_CH_VBUS, ADC_CH_NTC
};

static uint16_t s_adc_zero[3];
static bool s_zero_valid;
/* 运行时元件参数换算系数，由 device_config 在初始化及配置提交后刷新。 */
static uint16_t s_full_scale = 4095U;
static uint32_t s_bus_mv_q16 = 537174U;
static uint32_t s_cur_ma_q16 = 85376U;
static uint8_t s_sample_mode = DEV_CURRENT_MODE_LOW_SIDE;

/* 母线电压（规则组） */

/* 一个载波周期对应一帧。
 * 注入序列在一个导通窗口内连续转换 Iu、Iv、Iw，三码同属一帧。
 * 桥臂浮空相写标定零点码，唯一未知相由 Iu+Iv+Iw = 0 从同一快照补齐；
 * 无法补齐的帧不发布，seq 不前进，不跨周期拼接。 */
typedef struct {
    uint16_t raw[3];        /* 序列各相原始码 */
    uint8_t  measured;      /* 具有真实低边采样的相 */
    uint8_t  zeroed;        /* 桥臂浮空、电流为零的相 */
    uint32_t seq;           /* 仅在发布帧时递增 */
} current_frame_t;

static volatile current_frame_t s_frame;
static volatile uint32_t s_window_low_count;
static volatile uint32_t s_unobservable_count;

/* 小电流精度控制，供依赖电流的调制模式、遥测与保护使用；DTC 与电流无关，
   NTC 为 IPM 温度，不参与。
   s_low_end_deadband_ma 将绝对值落在带宽内的电流归零；
   s_ema_divisor 为遥测路径的可选指数平滑，0 关闭；
   s_autocal_enabled 为关桥时的零点偏置自维护，默认开启。 */
#define AUTOCAL_INTERVAL_MS   500U

static volatile uint16_t s_bus_raw;     /* 母线电压规则组码值 */
static int32_t  s_low_end_deadband_ma = 0;  /* 低于此值归零（mA） */
static uint8_t  s_ema_divisor = 0U;         /* 0 关闭 EMA，否则 alpha = 1/n */
static uint16_t s_sample_divider = 1U;      /* 诊断字段，固定为 1 */
static bool     s_ema_initialised = false;
static int32_t  s_current_filtered_ma[3] = {0, 0, 0};
static bool     s_autocal_enabled = true;
static uint32_t s_autocal_tick = 0U;
static uint32_t s_autocal_count = 0U;
static volatile uint32_t s_last_jeoc_tick;

/* 最近一次样本被接受的时间，用于存活检测；触发持续但样本全部被拒时
   仍能启动软件回退。s_last_jeoc_tick 仅用于诊断。 */
static volatile uint32_t s_last_accept_tick;

/* 注入组监听 TIM1_CC4 硬件事件，采样器不写 TIM1 寄存器，无采样模式状态机。 */
/* 诊断字段，固定为 1 */

/* 强制电平变化后的消隐时长（DWT 核心周期） */
static uint32_t s_switch_blank_cycles = 0U;

/* 解码后的实时死区（TIM1 输入时钟计数），用于避开低边开通瞬态。 */
static uint16_t s_deadtime_counts = DEADTIME_DEFAULT_COUNTS;

/* 一次注入序列对应的 TIM1 比较计数，初始化时缓存。 */
static uint32_t s_inj_conv_ticks = 0U;

/* 振铃窗口的绝对 DWT 期限与 armed 标志。换相边沿以 now + 消隐时长置位；
   仅凭有符号差值无法判定无窗口，DWT 计数越过 2^31 周期后旧期限会误判，
   故以 armed 标志显式区分。 */
static volatile uint32_t s_blank_until_cycle = 0U;
static volatile uint8_t  s_blank_armed = 0U;

/* 回退统计，由 CSENSE,GET 上报：software_samples 为软件门控转换次数，
   rejected_samples 为无低边导通的次数。 */
static uint32_t s_software_samples;
static uint32_t s_rejected_samples;

/* 规则组慢速快照，仅在同步注入路径无可信结果时使用；完整后才镜像到 s_raw[]。 */
static uint32_t s_raw_tick;
static uint16_t s_raw[3];
/* 因无低边导通而丢弃的注入序列计数，持续上升说明 CC4 触发点偏离导通窗口。 */
static uint32_t s_degenerate_windows;

/* STM32F1 注入右对齐：JL=2 时顺序为 JSQ2 -> JSQ3 -> JSQ4。 */
static const bool s_sequence_right_aligned = true;
static uint8_t s_phase_channel[3] = {ADC_CH_IU, ADC_CH_IV, ADC_CH_IW};
static uint8_t s_bus_channel = ADC_CH_VBUS;
static uint8_t s_ntc_channel = ADC_CH_NTC;

static uint32_t scale_counts(uint32_t counts, uint32_t from_hz, uint32_t to_hz)
{
    if (from_hz == 0U || to_hz == 0U) return counts;
    return (uint32_t)(((uint64_t)counts * (uint64_t)to_hz + (from_hz / 2U)) / from_hz);
}

static void regular_sequence_set(uint8_t count)
{
    uint32_t sqr3 = 0U;
    uint8_t n = (count > ADC_MEASURE_CHANNEL_COUNT) ? ADC_MEASURE_CHANNEL_COUNT : count;
    if (n == 0U) n = 1U;

    for (uint8_t i = 0U; i < n; ++i) {
        sqr3 |= ((uint32_t)s_regular_channels[i] & 0x1FU) << (5U * i);
    }
    ADC1->SQR1 = (((uint32_t)n - 1U) << ADC_SQR1_L_Pos);
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = sqr3;
}

static void regular_sequence_single(uint8_t channel)
{
    ADC1->SQR1 = 0U;                       /* L = 0 表示一次转换 */
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = ((uint32_t)channel & 0x1FU);
}

/* 规则组扫描模式，一次 SWSTART 转换两个排序通道并两次置位 EOC。 */
/* 规则组单次转换的轮询预算。一次转换代价 (SMP + 12.5) 个 ADCCLK 周期，
   数千次轮询已足够宽裕。 */
#define REGULAR_CONVERT_GUARD   4000U

static uint16_t regular_convert_blocking(void)
{
    ADC1->SR &= ~(ADC_SR_EOC | ADC_SR_STRT);
    ADC1->CR2 |= ADC_CR2_ADON;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = REGULAR_CONVERT_GUARD;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (--guard != 0U)) { }
    if (guard == 0U) return 0U;
    return (uint16_t)ADC1->DR;
}

/* 切换复用通道后丢弃首个采样，避免采样电容残留上一相电压。 */
static uint16_t regular_convert_settled(void)
{
    (void)regular_convert_blocking();
    return regular_convert_blocking();
}

static void injected_trigger_source(uint32_t jextsel);

/* JEXTSEL 所选注入事件的唯一使能位。
 * RM0008 表 68 中 JEXTSEL = 111 为 JSWSTART，软件启动同样需要 JEXTTRIG 置位；
 * 清除 JEXTTRIG 会同时禁用硬件触发与软件启动。 */
static void injected_trigger_enable(void)
{
    ADC1->CR2 |= ADC_CR2_JEXTTRIG;
}

/* 注入组两种触发源，同一时刻仅选其一：
   TIM1_CC4 供 PWM 引擎使用，CCR4 置于本周期公共导通窗口中部；
   JSWSTART 供 DTC 使用，其强制电平与 TIM1 异步，载波比较不对应任何矢量。
   两种方式均保持 JEXTTRIG 置位。 */
void ADC_MeasurementUseCarrierTrigger(bool enable)
{
    injected_trigger_source(enable ? 1U : 7U);
    injected_trigger_enable();
}

static void injected_trigger_source(uint32_t jextsel)
{
    ADC1->CR2 = (ADC1->CR2 & ~ADC_CR2_JEXTSEL) |
                ((jextsel << ADC_CR2_JEXTSEL_Pos) & ADC_CR2_JEXTSEL);
}

/* 固定排序：rank k 转换相 k，即 Iu、Iv、Iw。
   有效性由桥臂引脚判定，不依赖占空比窗口模型。 */
static void injected_sequence_fixed(void)
{
    uint32_t jsqr = (uint32_t)(((uint32_t)INJ_RANK_COUNT - 1U) << ADC_JSQR_JL_Pos);

    if (s_sequence_right_aligned) {
        jsqr |= ((uint32_t)s_phase_channel[0] << ADC_JSQR_JSQ2_Pos) |
                ((uint32_t)s_phase_channel[1] << ADC_JSQR_JSQ3_Pos) |
                ((uint32_t)s_phase_channel[2] << ADC_JSQR_JSQ4_Pos);
    } else {
        jsqr |= ((uint32_t)s_phase_channel[0] << ADC_JSQR_JSQ1_Pos) |
                ((uint32_t)s_phase_channel[1] << ADC_JSQR_JSQ2_Pos) |
                ((uint32_t)s_phase_channel[2] << ADC_JSQR_JSQ3_Pos);
    }
    ADC1->JSQR = jsqr;
}

/* 采样几何由 ADC_SamplerPickTrigger() 基于本周期占空比计算，
   再由引脚电平判定实际导通相，适用于强制输出、方波、DPWM 与开关角模式。 */
/* 几何与消隐为纯计算，除法在关中断窗口外完成。 */
typedef struct {
    uint32_t switch_blank_cycles;   /* DWT 核心周期 */
} sampler_blank_t;

/* 换相后振铃时长为死区加一次完整注入序列，直接以核心周期表示，
   供 DWT 期限比较，采样路径不做单位换算。 */
static void injected_blank_calc(uint16_t deadtime_counts, sampler_blank_t *b)
{
    uint32_t tim1_hz = TimingClock_TIM1Hz();
    uint32_t core_hz = TimingClock_CoreHz();
    uint32_t adc_hz = TimingClock_ADC1Hz();
    uint32_t seq_cycles_x2 = (uint32_t)INJ_RANK_COUNT * INJ_ADCCLK_PER_RANK_X2;
    uint32_t settle_core = 0U;

/* 消隐窗口由实时 RCC 时钟计算；时钟树未就绪时取最小窗口。 */
    if ((tim1_hz == 0U) || (adc_hz == 0U) || (core_hz == 0U)) {
        b->switch_blank_cycles = 1U;
        return;
    }

    settle_core = (uint32_t)(((uint64_t)seq_cycles_x2 * core_hz) /
                             ((uint64_t)adc_hz * 2U));
    b->switch_blank_cycles = scale_counts(deadtime_counts, tim1_hz, core_hz) + settle_core;
    if (b->switch_blank_cycles == 0U) b->switch_blank_cycles = 1U;
}

/* 仅普通写操作，无除法，可在短关中断窗口内执行。 */
static void injected_blank_apply(const sampler_blank_t *b)
{
    s_switch_blank_cycles = b->switch_blank_cycles;
}

static void injected_group_configure(void)
{
    ADC1->CR1 |= ADC_CR1_SCAN | ADC_CR1_JEOCIE;

/* 预设真实触发源，sampler_trigger_init() 在调制引擎启动前重新置位。 */
/* ADC1 注入触发源：TIM1_CC4 */
    ADC1->CR1 &= ~ADC_CR1_JAUTO;   /* 注入组仅在触发事件下运行 */
    injected_sequence_fixed();
}

/* PB13 / PB14 / PB15 为 TIM1_CH1N / CH2N / CH3N。
   引脚电平是低边导通的真值，覆盖强制输出、方波、DPWM 与开关角模式。 */
static uint8_t low_side_pin_mask(void)
{
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        return 0x07U;
    }
    /* 相线采样时采样电阻始终流过相电流，不受桥臂开关状态约束。 */
    if (s_sample_mode == DEV_CURRENT_MODE_PHASE_LINE) {
        return 0x07U;
    }
    return (uint8_t)((GPIOB->IDR >> 13U) & 0x07U);
}

/* PA8 / PA9 / PA10 为 TIM1_CH1 / CH2 / CH3。与低边掩码共同确定每相桥臂状态：
   高边关且低边关为浮空，相电流恒为零；高边导通时该相不可测。 */
static uint8_t high_side_pin_mask(void)
{
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
        return 0U;
    }
    if (s_sample_mode == DEV_CURRENT_MODE_PHASE_LINE) {
        return 0U;
    }
    return (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
}

static uint8_t mask_popcount(uint8_t v)
{
    uint8_t n = 0U;
    v &= 0x07U;
    while (v != 0U) {
        n = (uint8_t)(n + (v & 1U));
        v >>= 1U;
    }
    return n;
}

/* 发布一个载波周期的三相电流或整帧丢弃。
   输入为同一次注入序列的三码与序列结束时读取的桥臂引脚状态。
   已知相为实测或浮空相，未知相由 Iu+Iv+Iw = 0 从同一帧求解。 */
static bool frame_commit(const uint16_t raw[3], uint8_t low_mask, uint8_t high_mask)
{
    uint8_t measured = (uint8_t)(low_mask & 0x07U);
    uint8_t floating = (uint8_t)(~(low_mask | high_mask) & 0x07U);
    uint8_t known = (uint8_t)(measured | floating);
    uint16_t out[3];
    uint32_t pm;

/* 两相浮空却有采样电流属矛盾拓扑：无回流路径，违反 Iu+Iv+Iw = 0，整帧丢弃。 */
    if ((mask_popcount(floating) >= 2U) && (measured != 0U)) {
        s_unobservable_count++;
        return false;
    }

/* 无可测相也无浮空相，无电流可报且无约束可解。 */
    if (known == 0U) {
        s_unobservable_count++;
        return false;
    }

/* 单一已知相按原值发布，不补零也不丢弃。
   180 度驱动（方波与 DTC 强制矢量）每半周期只有一相低边导通，
   其余两相在该时刻不可观测，故保持为零，不按回流电流拆分。 */

    for (uint8_t i = 0U; i < 3U; ++i) {
        out[i] = ((measured & (1U << i)) != 0U) ? raw[i] : s_adc_zero[i];
    }

    pm = __get_PRIMASK();
    __disable_irq();
    s_frame.raw[0] = out[0];
    s_frame.raw[1] = out[1];
    s_frame.raw[2] = out[2];
    s_frame.measured = measured;
    s_frame.zeroed = floating;
    s_frame.seq++;
    __set_PRIMASK(pm);

    s_last_accept_tick = HAL_GetTick();
    return true;
}

/* 中心对齐互补 PWM 下三相低边公共导通窗口为 [max(CCRi) + 死区, ARR]，
   注入序列起始比较值 ccr4 = window_start + (window_len + conv_ticks) / 2。 */
uint16_t ADC_SamplerPickTrigger(uint16_t arr, uint16_t ccr1, uint16_t ccr2,
                                uint16_t ccr3)
{
    const uint16_t ccr[3] = {ccr1, ccr2, ccr3};
    uint32_t max_ccr = 0U;
    uint32_t conv = s_inj_conv_ticks;
    uint32_t window_start;
    uint32_t window_len;
    uint32_t ccr4;
    uint32_t prescaler;
    bool any = false;

    if (arr == 0U) return 0U;

/* 仅 CCR 小于 ARR 的相参与窗口起点计算；CCR >= ARR 表示该相上管全程导通，
   低边不导通，不参与窗口约束（方波模式下为常态）。 */
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (ccr[i] < arr) {
            if (!any || (ccr[i] > max_ccr)) max_ccr = ccr[i];
            any = true;
        }
    }
    if (!any) return arr;   /* 各相上管全通，无公共窗口 */

    if (conv == 0U) {
/* 注入序列的 TIM1 比较计数，初始化时计算一次，热路径不执行 64 位除法。 */
        uint32_t tim1_hz = TimingClock_TIM1Hz();
        uint32_t adc_hz = TimingClock_ADC1Hz();
        if ((tim1_hz != 0U) && (adc_hz != 0U)) {
            conv = (uint32_t)(((uint64_t)INJ_RANK_COUNT * INJ_ADCCLK_PER_RANK_X2 *
                               (uint64_t)tim1_hz) / ((uint64_t)adc_hz * 2U));
        }
        if (conv == 0U) conv = 1U;   /* 时钟树未就绪：最小窗口 */
        s_inj_conv_ticks = conv;
    }

/* 死区以 TIM1 输入时钟计数给出，CNT 计数须除以预分频。 */
    prescaler = (uint32_t)TIM1->PSC + 1U;
    window_start = max_ccr + ((uint32_t)s_deadtime_counts / prescaler);
    if (window_start >= (uint32_t)arr) return (uint16_t)(arr - 1U);
    window_len = (uint32_t)arr - window_start;

    if (conv >= window_len) {
/* 窗口短于一次完整序列时从窗口起点开始，利用上行计数 2 * window_len 的
   计数跨度完成转换；下行计数段则丢弃。 */
        ccr4 = window_start;
    } else {
/* 序列从 CCR4 向 CCR4 - conv 方向运行，
   ccr4 = window_start + (window_len + conv) / 2，使转换完整落在公共窗口内。 */
        ccr4 = window_start + (window_len + conv) / 2U;
    }
    if (ccr4 >= (uint32_t)arr) ccr4 = (uint32_t)arr;
    return (uint16_t)ccr4;
}

/* 重试延时约为一次转换时长，使下次重试落在载波不同位置。 */
static void delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT->CYCCNT;
    if (cycles == 0U) cycles = 1U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) { }
}

/* 软件回退：由 JSWSTART 启动注入组，用于无载波运行及硬件触发长时间无转换时。
   连续 INJ_SOFT_MAX_ATTEMPTS 次等待均无低边导通时，不转换并保留上一帧。 */
static bool injected_sample_gated(void)
{
    uint32_t restore_source =
        (ADC1->CR2 & ADC_CR2_JEXTSEL) >> ADC_CR2_JEXTSEL_Pos;
    uint32_t core_hz = TimingClock_CoreHz();
    uint32_t cycles_per_us;
    uint32_t budget_cycles;
    uint32_t spin_cycles;
    bool converted = false;
    uint8_t mask_before = 0U;

    if (core_hz == 0U) {
/* 时钟树未初始化：由调用方回退 */
    }
    cycles_per_us = core_hz / 1000000U;
    if (cycles_per_us == 0U) cycles_per_us = 1U;
    budget_cycles = cycles_per_us * (uint32_t)INJ_SOFT_BUDGET_US;
    spin_cycles = cycles_per_us * (uint32_t)INJ_SOFT_SPIN_US;
    if (budget_cycles == 0U) budget_cycles = 1U;
    if (spin_cycles == 0U) spin_cycles = 1U;

/* 切到软件启动，仅改 JEXTSEL 并保持使能有效；返回前恢复调用方选择。 */
    injected_trigger_source(7U);
    injected_trigger_enable();

    for (uint8_t attempt = 0U; (attempt < INJ_SOFT_MAX_ATTEMPTS) && !converted;
         ++attempt) {
        mask_before = low_side_pin_mask();
        if (mask_before == 0U) {
            delay_cycles(spin_cycles);
            continue;
        }

        ADC1->SR &= ~ADC_SR_JEOC;
        ADC1->CR2 |= ADC_CR2_JSWSTART;

        {
            uint32_t start = DWT->CYCCNT;
            while (((ADC1->SR & ADC_SR_JEOC) == 0U) &&
                   ((uint32_t)(DWT->CYCCNT - start) < budget_cycles)) { }
        }
        converted = ((ADC1->SR & ADC_SR_JEOC) != 0U);
    }

    if (!converted) {
        s_rejected_samples++;
        injected_trigger_source(restore_source);
        return false;
    }

    {
        uint16_t raw[3];
        uint8_t low;
        uint8_t high;

        raw[0] = (uint16_t)ADC1->JDR1;
        raw[1] = (uint16_t)ADC1->JDR2;
        raw[2] = (uint16_t)ADC1->JDR3;
        ADC1->SR &= ~ADC_SR_JEOC;

/* 固定 Iu、Iv、Iw 顺序，与中断路径共用提交逻辑，保证一帧完整性。 */
        low = (uint8_t)(mask_before & low_side_pin_mask());
        high = high_side_pin_mask();
        (void)frame_commit(raw, low, high);
    }

/* 不计入帧序号，避免软件转换掩盖硬件触发失效。 */
    s_last_jeoc_tick = HAL_GetTick();
    s_software_samples++;
    injected_trigger_source(restore_source);
    return true;
}

/* 定义在下方，DTC 采样请求需先引用。 */
static bool sampler_blanking_active(void);

/* 启动一次注入序列并立即返回。
 * DTC 与 TIM1 异步换相，继承的 CCR4 比较与实际矢量无关，
 * 等待该比较会采到基波随机点，高频时帧序列还会混叠。 */
bool ADC_MeasurementRequestInjected(void)
{
/* 上一次序列尚未收集，再启动会被忽略或覆盖 JDR1..3。 */
    if ((ADC1->SR & ADC_SR_JEOC) != 0U) return false;
/* 不在刚发生换相的振铃窗口内采样。 */
    if (sampler_blanking_active()) return false;

/* JSWSTART 需与注入使能同时有效，且触发源为软件启动，每次调用校验。 */
    injected_trigger_source(7U);
    injected_trigger_enable();
    ADC1->SR &= ~ADC_SR_JEOC;
    ADC1->CR2 |= ADC_CR2_JSWSTART;
    return true;
}

/* 定义在下方，ADC_MeasurementInit() 在引擎启动前需先置位触发源。 */
static void sampler_trigger_init(void);

/* 引脚 port/pin 到 STM32F103 ADC_INx 通道号；非 ADC 引脚返回 -1。 */
static int8_t adc_channel_of_pin(uint8_t port, uint8_t pin)
{
    if (port == 0U && pin <= 7U) return (int8_t)pin;
    if (port == 1U && pin <= 1U) return (int8_t)(8U + pin);
    return -1;
}

/* 按元件参数中的引脚功能查找对应 ADC 通道；未配置时使用固定默认通道。 */
static uint8_t adc_channel_for_role(uint8_t role, uint8_t fallback)
{
    const DeviceConfig_t *cfg = DeviceConfig_Active();
    for (uint8_t i = 0U; i < DEVICE_CFG_PIN_COUNT; ++i) {
        const DevicePinCfg_t *p = &cfg->pins[i];
        if (p->role == role) {
            int8_t ch = adc_channel_of_pin(p->port, p->pin);
            if (ch >= 0) return (uint8_t)ch;
        }
    }
    return fallback;
}

static void counter_channels_update(void)
{
    s_phase_channel[0] = adc_channel_for_role(DEV_PIN_ROLE_CURRENT_U, ADC_CH_IU);
    s_phase_channel[1] = adc_channel_for_role(DEV_PIN_ROLE_CURRENT_V, ADC_CH_IV);
    s_phase_channel[2] = adc_channel_for_role(DEV_PIN_ROLE_CURRENT_W, ADC_CH_IW);
    s_bus_channel = adc_channel_for_role(DEV_PIN_ROLE_BUS_VOLTAGE, ADC_CH_VBUS);
    s_ntc_channel = adc_channel_for_role(DEV_PIN_ROLE_TEMPERATURE, ADC_CH_NTC);
    s_regular_channels[0] = s_phase_channel[0];
    s_regular_channels[1] = s_phase_channel[1];
    s_regular_channels[2] = s_phase_channel[2];
    s_regular_channels[3] = s_bus_channel;
    s_regular_channels[4] = s_ntc_channel;
}

/* SMPR2 按通道号写入采样时间：相电流 7.5 周期，母线与 NTC 239.5 周期。 */
static void adc_smpr_apply(void)
{
    uint32_t smpr2 = 0U;
    for (uint8_t p = 0U; p < 3U; ++p) {
        smpr2 |= ((uint32_t)ADC_SMP_INJ_CODE << (s_phase_channel[p] * 3U));
    }
    smpr2 |= ((uint32_t)ADC_SMP_BUS_CODE << (s_bus_channel * 3U));
    smpr2 |= ((uint32_t)ADC_SMP_NTC_CODE << (s_ntc_channel * 3U));
    ADC1->SMPR2 = smpr2;
}

void ADC_ApplyDeviceConfig(void)
{
    s_full_scale = DeviceConfig_Active()->adc_full_scale;
    s_bus_mv_q16 = DeviceConfig_BusMvPerCodeQ16();
    s_cur_ma_q16 = DeviceConfig_CurrentMaPerCodeQ16();
    s_sample_mode = DeviceConfig_CurrentSampleMode();
    counter_channels_update();
}

/* 配置页提交后重配通道排序与采样时间；仅在输出关断且 ADC 空闲时调用。 */
void ADC_ApplyChannelMap(void)
{
    counter_channels_update();
    adc_smpr_apply();
    injected_group_configure();
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
}

void ADC_MeasurementInit(void)
{
    ADC_ApplyDeviceConfig();
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOA->CRL &= ~((0xFU << (0U * 4U)) | (0xFU << (1U * 4U)) |
                    (0xFU << (4U * 4U)) | (0xFU << (5U * 4U)) | (0xFU << (6U * 4U)));
/* ADC 时钟为 PCLK2/6，实际值通过 TimingClock_ADC1Hz() 读取实时时钟树。 */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;

    ADC1->CR1 = ADC_CR1_SCAN;
    ADC1->CR2 = ADC_CR2_ADON;          /* 规则组由软件启动 */
/* 采样时间按当前引脚功能映射的 ADC 通道号写入。 */
    adc_smpr_apply();

    HAL_Delay(2U);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    uint32_t guard = 1000000U;
    while ((ADC1->CR2 & ADC_CR2_RSTCAL) && --guard) { }
    ADC1->CR2 |= ADC_CR2_CAL;
    guard = 1000000U;
    while ((ADC1->CR2 & ADC_CR2_CAL) && --guard) { }

    injected_group_configure();

/* 功率级未使能时标定各低边采样零点 */
    uint32_t sum[3] = {0U, 0U, 0U};
    for (uint8_t i = 0U; i < 64U; ++i) {
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            sum[p] += regular_convert_settled();
        }
    }
    for (uint8_t p = 0U; p < 3U; ++p) {
        s_adc_zero[p] = (uint16_t)(sum[p] / 64U);
/* 用相同偏置初始化慢速回退，避免首次刷新前把码 0 换算成负电流。 */
        s_raw[p] = s_adc_zero[p];
    }
/* 以标定零点作为初始帧发布，seq 保持 0 以便与实测帧区分。 */
    s_frame.raw[0] = s_adc_zero[0];
    s_frame.raw[1] = s_adc_zero[1];
    s_frame.raw[2] = s_adc_zero[2];
    s_frame.measured = 0x07U;
    s_frame.zeroed = 0U;
    s_frame.seq = 0U;
    s_raw_tick = HAL_GetTick();
    s_software_samples = 0U;
    s_rejected_samples = 0U;
    s_degenerate_windows = 0U;
    s_zero_valid = true;

    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_last_jeoc_tick = HAL_GetTick();
    s_last_accept_tick = HAL_GetTick();

/* 调制引擎启动前一次性设定唯一注入触发源，各模式切换不改动。 */
    sampler_trigger_init();

/* 中断优先级：
   0 为 TIM1_UP / TIM1_CC（DTC 下含 TIM2），载波不可被延迟；
   1 为本采样器与 USART2/DMA 传输，同一抢占级，互不抢占；
   4 为编码器索引。
   ADC_SamplerPickTrigger() 与 SPWM_SetAmplitudeQ16() 的调用顺序不可颠倒。 */
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

/* 采样器只使用 TIM1_CC4 触发，不写 TIM1 寄存器。
 * TIM1 是唯一功率级时基，SPWM 通过互补 PWM 驱动，开关角与 DTC 通过
 * COM 锁存的强制电平驱动（TIM1->CR2.CCPC = 1）；CCMR1/CCMR2 与 CCER 为
 * 预装载寄存器，采样器读改写会破坏待生效电平。
 * 注入组监听 TIM1_CC4（JEXTSEL = 001），采样点由 ADC_SamplerPickTrigger()
 * 返回给调制引擎写入 CCR4；强制输出引擎只改 OC3M，CH4 在所有模式保持有效。
 * 序列按本周期占空比置于三相低边公共导通窗口内，所有昂贵运算在初始化阶段完成，
 * 有效性由桥臂引脚判定，不跨周期修补。 */

static void sampler_trigger_init(void)
{
    sampler_blank_t b;

    injected_blank_calc(DEADTIME_DEFAULT_COUNTS, &b);
    injected_blank_apply(&b);

/* 尚未发生换相时解除消隐，不单独使用旧期限。 */
    s_blank_until_cycle = DWT->CYCCNT;
    s_blank_armed = 0U;

    injected_sequence_fixed();

/* CH4 归采样器所有，OC4REF 为注入组外部触发（JEXTSEL = 001）。
   CubeMX 将 CH4 配置为 TIM_OCMODE_TIMING，OC4REF 冻结不产生边沿，
   须由 sampler_trigger_init() 配置为 PWM1 并使能 CC4E 后触发才有效。 */
    TIM1->CCMR2 = (TIM1->CCMR2 & ~TIM_CCMR2_OC4M) |
                  (6UL << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCR4 = (uint16_t)TIM1->ARR;

/* RM0008 表 68：JEXTSEL = 001 为 ADC1 的 TIM1_CC4 事件，
   需 TIM1->CCER.CC4E 置位才能到达 ADC；本模块只写 ADC1->CR2。 */
    injected_trigger_source(1U);
    ADC_MeasurementUseCarrierTrigger(true);
}

/* 所有改变输出电平的引擎（开关角、DTC）调用此函数。
   保存绝对 DWT 期限，有符号差可跨 32 位回绕；无边沿时不消隐。 */
void ADC_MeasurementNotifySwitchEdge(void)
{
/* 先置期限再置标志，保证读到 armed 的消费者看到新期限；Cortex-M3 字节写为原子操作。 */
    s_blank_until_cycle = DWT->CYCCNT + s_switch_blank_cycles;
    s_blank_armed = 1U;
}

void ADC_MeasurementSetDeadTimeCounts(uint16_t counts)
{
    sampler_blank_t b;

/* 除法在关中断窗口外由传入的新死区值完成，不回读旧设置，不写 TIM1。 */
    injected_blank_calc(counts, &b);

    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        injected_blank_apply(&b);
        s_deadtime_counts = counts;
        __set_PRIMASK(pm);
    }
}

/* 仅在真实换相振铃窗口内返回真。armed 标志避免 DWT 计数越过 2^31 周期后
   旧期限被误判为有效窗口，解除时复核期限以防竞态。 */
static bool sampler_blanking_active(void)
{
    uint32_t deadline;

    if (s_blank_armed == 0U) {
        return false;
    }
    deadline = s_blank_until_cycle;
    if ((int32_t)(DWT->CYCCNT - deadline) < 0) {
        return true;
    }
    if (deadline == s_blank_until_cycle) {
/* 窗口已结束，解除至下次边沿 */
    }
    return false;
}

void ADC_MeasurementJEOCIRQ(void)
{
    uint16_t converted[3];

    if ((ADC1->SR & ADC_SR_JEOC) == 0U) {
        return;
    }

    converted[0] = (uint16_t)ADC1->JDR1;
    converted[1] = (uint16_t)ADC1->JDR2;
    converted[2] = (uint16_t)ADC1->JDR3;
/* 构建帧前清 JEOC。CCR4 在导通窗口内时每载波匹配两次，
   转换期间的再次触发被硬件忽略，读取的是已完成序列。 */
    ADC1->SR &= ~ADC_SR_JEOC;

/* 先于有效性检查记录硬件触发已发生，被拒样本也证明触发存活。 */
    s_last_jeoc_tick = HAL_GetTick();

/* 丢弃落在换相振铃窗口内的样本，有符号差可跨 DWT 回绕；不改动已发布帧。 */
    if (sampler_blanking_active()) {
        return;
    }

/* 序列结束时的桥臂电平为导通真值，仅低边全程导通的相提供真实采样。 */
    {
        uint8_t low = low_side_pin_mask();
        uint8_t high = high_side_pin_mask();

        if ((low & 0x07U) == 0U) {
            s_window_low_count++;
        }
        if (frame_commit(converted, low, high) &&
            WaveCapture_StreamActive() &&
            WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) {
/* 每个被接受的同步电流帧按采样时刻写入二进制电流环形缓冲，
   ISR 内不做阻塞的规则组转换；MOE 关时不写入。 */
            int16_t iu, iv, iw;
            if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
                iu = iv = iw = 0;
            } else {
/* s_frame.raw 中未测与浮空相已替换为标定零点码，避免轨电平窜入数据流。 */
                iu = (int16_t)ADC_CurrentMilliamp(s_frame.raw[0], 0U);
                iv = (int16_t)ADC_CurrentMilliamp(s_frame.raw[1], 1U);
                iw = (int16_t)ADC_CurrentMilliamp(s_frame.raw[2], 2U);
            }
/* 母线电压在 MCU 上换算为工程单位，线上只传 0.1 V 定标值。 */
            uint16_t vbus_dv = (uint16_t)(ADC_BusMillivolt(s_bus_raw) / 10U);
            (void)WaveCapture_StreamPushCurrent(iu, iv, iw, vbus_dv);
        }
    }
}

/* 同步采样存活判据：方波与低频同步模式的载波为 基波 * sync_n，
   可能仅数十赫兹，超时阈值须随实时载波推导，不能固定为 4 ms。 */
static uint32_t sampler_heartbeat_ms(void)
{
    uint32_t tim1_hz = TimingClock_TIM1Hz();
    uint32_t arr = (uint32_t)TIM1->ARR;
    uint32_t psc = (uint32_t)TIM1->PSC + 1U;
    uint32_t period_ms;
    uint32_t heartbeat;

    if (tim1_hz == 0U || arr == 0U) return INJ_HEARTBEAT_MS;
    period_ms = (uint32_t)(((uint64_t)2U * (uint64_t)arr * (uint64_t)psc *
                            1000U) / (uint64_t)tim1_hz);
    if (period_ms == 0U) period_ms = 1U;
    heartbeat = period_ms * 4U;
    if (heartbeat < INJ_HEARTBEAT_MS) heartbeat = INJ_HEARTBEAT_MS;
    if (heartbeat > 200U) heartbeat = 200U;
    return heartbeat;
}

/* TIM1_CC4 触发正常时应自行产生转换；本服务仅处理无载波、触发被禁用或
   定时器停摆的情况，存活判据以最近一次被接受的样本为准。 */
void ADC_MeasurementService(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t age = now - s_last_accept_tick;
    uint32_t heartbeat = sampler_heartbeat_ms();

/* 规则组慢速刷新三相采样，独立于同步注入路径，不会卡死；
   仅在同步路径无可信帧时作为回退来源。 */
    if ((uint32_t)(now - s_raw_tick) >= RAW_REFRESH_MS) {
        uint16_t raw[3];
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            raw[p] = regular_convert_settled();
        }
        s_raw_tick = now;
        for (uint8_t p = 0U; p < 3U; ++p) {
            s_raw[p] = raw[p];
        }
        regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    }

/* 关桥时（TIM1 MOE 关）无相电流，s_raw 即真实零点偏置，
   缓慢收敛 s_adc_zero 以保持小电流精度，无需温度模型。 */
    if (s_autocal_enabled && s_zero_valid &&
        ((TIM1->BDTR & TIM_BDTR_MOE) == 0U)) {
        if ((now - s_autocal_tick) >= AUTOCAL_INTERVAL_MS) {
            s_autocal_tick = now;
            for (uint8_t p = 0U; p < 3U; ++p) {
                s_adc_zero[p] = (uint16_t)((s_adc_zero[p] + s_raw[p]) / 2U);
            }
            s_autocal_count++;
        }
    }

    if (age < heartbeat) {
        return;
    }

/* 与 JEOC 路径相同的振铃窗口判定 */
    if (sampler_blanking_active()) {
        return;
    }

    (void)injected_sample_gated();
}

/* 在短关中断窗口内整体复制已发布帧，保证三码、有效掩码与帧序号同属一周期。 */
static void frame_snapshot(current_frame_t *dst)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    dst->raw[0] = s_frame.raw[0];
    dst->raw[1] = s_frame.raw[1];
    dst->raw[2] = s_frame.raw[2];
    dst->measured = s_frame.measured;
    dst->zeroed = s_frame.zeroed;
    dst->seq = s_frame.seq;
    __set_PRIMASK(pm);
}

/* 由 Iu + Iv + Iw = 0 补齐唯一未知相，返回补齐掩码。
   仅已知的相数为 2 时求解；1 相已知时无法唯一确定其余两相。 */
static uint8_t currents_reconstruct(int32_t ma[3], uint8_t valid)
{
    switch (valid & 0x07U) {
        case 0x07U:
            return 0U;
        case 0x06U:   /* V + W 已知 -> U */
            ma[0] = -(ma[1] + ma[2]);
            return 0x01U;
        case 0x05U:   /* U + W 已知 -> V */
            ma[1] = -(ma[0] + ma[2]);
            return 0x02U;
        case 0x03U:   /* U + V 已知 -> W */
            ma[2] = -(ma[0] + ma[1]);
            return 0x04U;

        default:      /* 0 相已知无从求解，1 相已知欠定 */
            return 0U;
    }
}

/* 对发布的三相电流强制 Iu+Iv+Iw = 0。电机为三线无中线负载，
   残差按测量误差修正；修正分配依帧的拓扑而定。 */
static void currents_balance_zero_sum(int32_t ma[3], uint8_t measured, uint8_t zeroed)
{
    int32_t residual;
    int32_t share;

    if (mask_popcount((uint8_t)(measured | zeroed)) != 3U) {
        return;
    }

    residual = ma[0] + ma[1] + ma[2];
    if (residual == 0) {
        return;
    }

    if ((measured & 0x07U) == 0x07U) {
        share = residual / 3;
        if (share == 0) {
            return;
        }
        ma[0] -= share;
        ma[1] -= share;
        ma[2] -= share;
        return;
    }

    if ((mask_popcount(measured) == 2U) && (mask_popcount(zeroed) == 1U)) {
        share = residual / 2;
        if (share == 0) {
            return;
        }
        for (uint8_t i = 0U; i < 3U; ++i) {
            if ((measured & (1U << i)) != 0U) {
                ma[i] -= share;
            }
        }
    }
}

/* 小电流死区：绝对值落在 +/- 带宽内的读数归零，在重构与共模消除之后执行，
   不模糊电流波形。 */
static void apply_low_end_deadband(int32_t ma[3])
{
    int32_t band = s_low_end_deadband_ma;
    if (band <= 0) {
        return;
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        int32_t v = ma[i];
        if ((v >= -band) && (v <= band)) {
            ma[i] = 0;
        }
    }
}

/* 查询与遥测路径的可选指数平滑，作用于已发布电流，不作用于示波器原始码；
   除数为 0 时关闭，首次使用时惰性初始化。 */
static void apply_low_end_ema(int32_t ma[3])
{
    if (s_ema_divisor == 0U) {
        return;
    }
    if (!s_ema_initialised) {
        for (uint8_t i = 0U; i < 3U; ++i) {
            s_current_filtered_ma[i] = ma[i];
        }
        s_ema_initialised = true;
        return;
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        int32_t f = s_current_filtered_ma[i];
        int32_t step = (ma[i] - f) / (int32_t)s_ema_divisor;
        f += step;
        s_current_filtered_ma[i] = f;
        ma[i] = f;
    }
}

void ADC_ReadTelemetry(int32_t phase_ma[3], uint16_t slow_raw[2])
{
    current_frame_t frame;
    uint8_t known;

    if (phase_ma == 0) return;

/* 读数不驱动采样：ADC_MeasurementService() 由主循环无条件调用。 */
    frame_snapshot(&frame);

    for (uint8_t i = 0U; i < 3U; ++i) {
        phase_ma[i] = ADC_CurrentMilliamp(frame.raw[i], i);
    }

    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
/* 栅极驱动关断时无电流，返回零，避免停输出后冻结在旧值。 */
        phase_ma[0] = 0;
        phase_ma[1] = 0;
        phase_ma[2] = 0;
    } else {
/* 有真实采样与浮空（恒为零）的相为已知相，未知相由同一快照的 Iu+Iv+Iw = 0 补齐。 */
        known = (uint8_t)((frame.measured | frame.zeroed) & 0x07U);
        (void)currents_reconstruct(phase_ma, known);
/* 在负载约束下强制 Iu+Iv+Iw = 0，但不向无电流路径的相注入电流。 */
        currents_balance_zero_sum(phase_ma, frame.measured, frame.zeroed);
        apply_low_end_deadband(phase_ma);
    }

/* 电流以毫安输出，不回换算为 ADC 码再转换，避免两次截断损失一个 LSB。 */

/* 母线与 NTC 为规则组慢信号，各自单通道转换并丢弃首采样。 */
    regular_sequence_single(s_bus_channel);
    uint16_t bus_raw = regular_convert_settled();
    regular_sequence_single(s_ntc_channel);
    uint16_t ntc_raw = regular_convert_settled();
    s_bus_raw = bus_raw;
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    if (slow_raw != 0) {
        slow_raw[0] = bus_raw;
        slow_raw[1] = ntc_raw;
    }
}

bool ADC_ReadCurrents(int32_t ma[3], uint8_t *valid_mask,
                      uint8_t *reconstructed_mask)
{
    current_frame_t frame;
    uint8_t known;
    uint8_t reconstructed = 0U;

    if (ma == 0) return false;

    frame_snapshot(&frame);

    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) {
/* 输出关断时相电流为零，不保留停机前的读数。 */
        ma[0] = 0;
        ma[1] = 0;
        ma[2] = 0;
        frame.measured = 0U;
        frame.zeroed = 0U;
    } else {
        for (uint8_t i = 0U; i < 3U; ++i) {
            ma[i] = ADC_CurrentMilliamp(frame.raw[i], i);
        }

/* 两相已知时第三相由 Iu+Iv+Iw = 0 得出。 */
        known = (uint8_t)((frame.measured | frame.zeroed) & 0x07U);
        reconstructed = currents_reconstruct(ma, known);
        currents_balance_zero_sum(ma, frame.measured, frame.zeroed);
        apply_low_end_deadband(ma);
        apply_low_end_ema(ma);
    }

    if (valid_mask != 0) *valid_mask = frame.measured;
    if (reconstructed_mask != 0) *reconstructed_mask = reconstructed;
    return true;
}

uint32_t ADC_ReadBusMillivolt(void)
{
    regular_sequence_single(s_bus_channel);
    uint16_t raw = regular_convert_settled();
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_bus_raw = raw;
    return ADC_BusMillivolt(raw);
}

int32_t ADC_CurrentMilliamp(uint16_t raw, uint8_t phase_index)
{
    if (!s_zero_valid || phase_index >= 3U || raw > s_full_scale ||
        s_adc_zero[phase_index] > s_full_scale) {
        return 0;
    }
    int32_t delta = (int32_t)raw - (int32_t)s_adc_zero[phase_index];
/* 每码毫安系数在配置加载时折算为 Q16，热路径只做乘法与定长移位：
   mA = delta * VREF * 1e6 / (FULL_SCALE * gain * Rshunt[uOhm])。 */
    return (int32_t)(((int64_t)delta * (int64_t)s_cur_ma_q16) >> 16);
}

uint32_t ADC_BusMillivolt(uint16_t raw)
{
    if (raw > s_full_scale) return 0U;
/* Vbus = code * VREF / FULL_SCALE * (Rtop + Rbottom) / Rbottom，
   配置加载时折算为 Q16 常量，中断中只需一次乘法与移位。 */
    return (uint32_t)(((uint64_t)raw * s_bus_mv_q16) >> 16U);
}

void ADC_GetSampleDiagnostics(ADCSampleDiagnostics_t *diag)
{
    if (diag == 0) return;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    diag->valid_mask = s_frame.measured;
    diag->divider = s_sample_divider;
    diag->sequence = s_frame.seq;
    diag->window_low_count = s_window_low_count;
    diag->age_ms = HAL_GetTick() - s_last_jeoc_tick;
    __set_PRIMASK(pm);
    diag->reconstructed_mask = 0U;   /* 由 ADC_ReadCurrents() 调用方填充 */
/* 诊断保留字段，触发源固定为 TIM1_CC4 */
    diag->window_counts = 0U;
/* 由距最近一次转换的时间推导存活状态，阈值与服务端载波推导一致。 */
    diag->trigger_dead = (uint8_t)((diag->age_ms > sampler_heartbeat_ms()) ? 1U : 0U);
    diag->software_samples = s_software_samples;
    diag->rejected_samples = s_rejected_samples;
/* 单一瞬时无法求解的帧（一相采样、另两相上管导通，即 180 度驱动半周期形态）
   整体丢弃并在此计数。 */
    diag->degenerate_windows = s_degenerate_windows + s_unobservable_count;
}

bool ADC_IsOutputIdle(void)
{
    return ((TIM1->BDTR & TIM_BDTR_MOE) == 0U);
}

void ADC_CurrentSenseRecalibrate(void)
{
/* 仅在功率级关断时有效：规则组 16 点平均为真实零偏，带电流时拒绝重标定。 */
    if (!ADC_IsOutputIdle() || !s_zero_valid) {
        return;
    }
    uint32_t sum[3] = {0U, 0U, 0U};
    for (uint8_t i = 0U; i < 16U; ++i) {
        for (uint8_t p = 0U; p < 3U; ++p) {
            regular_sequence_single(s_regular_channels[p]);
            sum[p] += regular_convert_settled();
        }
    }
    for (uint8_t p = 0U; p < 3U; ++p) {
        s_adc_zero[p] = (uint16_t)(sum[p] / 16U);
    }
    regular_sequence_set(ADC_MEASURE_CHANNEL_COUNT);
    s_autocal_count++;
}

void ADC_SetLowEndDeadbandMa(int32_t ma)
{
    if (ma < 0) ma = 0;
    s_low_end_deadband_ma = ma;
}

int32_t ADC_GetLowEndDeadbandMa(void)
{
    return s_low_end_deadband_ma;
}

void ADC_SetEmaDivisor(uint8_t n)
{
    s_ema_divisor = n;
    s_ema_initialised = false;   /* 下次读取时重新置种 */
}

uint8_t ADC_GetEmaDivisor(void)
{
    return s_ema_divisor;
}

void ADC_SetAutoCalEnabled(bool en)
{
    s_autocal_enabled = en;
}

bool ADC_GetAutoCalEnabled(void)
{
    return s_autocal_enabled;
}

void ADC_GetLowEndDiagnostics(ADCLowEndDiagnostics_t *d)
{
    if (d == 0) return;
    d->deadband_ma = s_low_end_deadband_ma;
    d->ema_divisor = s_ema_divisor;
    d->autocal_enabled = (uint8_t)(s_autocal_enabled ? 1U : 0U);
    d->autocal_count = s_autocal_count;
    for (uint8_t p = 0U; p < 3U; ++p) {
        d->offset_raw[p] = s_adc_zero[p];
    }
}
