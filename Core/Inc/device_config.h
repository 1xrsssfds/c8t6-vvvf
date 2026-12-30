#ifndef DEVICE_CONFIG_H
#define DEVICE_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* 元件参数配置：保存在 Flash 末端预留页（位于开关角表区之上、目录页之下）。
   结构按小端定长序列化，上位机 device_config.py 使用相同布局。 */

#define DEVICE_CFG_MAGIC          0x454C4D43UL
#define DEVICE_CFG_VERSION        1U
#define DEVICE_CFG_PIN_COUNT      35U
#define DEVICE_CFG_LABEL_LEN      18U

/* 引脚模式，语义与 CubeMX GPIO 初始化一致 */
enum {
    DEV_PIN_MODE_INPUT = 0,
    DEV_PIN_MODE_OUTPUT_PP,
    DEV_PIN_MODE_OUTPUT_OD,
    DEV_PIN_MODE_AF_PP,
    DEV_PIN_MODE_AF_OD,
    DEV_PIN_MODE_ANALOG,
    DEV_PIN_MODE_EXTI_RISING
};

/* 上下拉 */
enum {
    DEV_PIN_PULL_NONE = 0,
    DEV_PIN_PULL_UP,
    DEV_PIN_PULL_DOWN
};

/* 输出电平 */
enum {
    DEV_PIN_LEVEL_LOW = 0,
    DEV_PIN_LEVEL_HIGH
};

/* 引脚功能（信号） */
enum {
    DEV_PIN_FUNC_GPIO = 0,
    DEV_PIN_FUNC_ADC,
    DEV_PIN_FUNC_USART2_TX,
    DEV_PIN_FUNC_USART2_RX,
    DEV_PIN_FUNC_TIM1_CH1,
    DEV_PIN_FUNC_TIM1_CH2,
    DEV_PIN_FUNC_TIM1_CH3,
    DEV_PIN_FUNC_TIM1_CH4,
    DEV_PIN_FUNC_TIM1_CH1N,
    DEV_PIN_FUNC_TIM1_CH2N,
    DEV_PIN_FUNC_TIM1_CH3N,
    DEV_PIN_FUNC_TIM1_BKIN,
    DEV_PIN_FUNC_TIM4_CH1,
    DEV_PIN_FUNC_TIM4_CH2,
    DEV_PIN_FUNC_SWDIO,
    DEV_PIN_FUNC_SWCLK,
    DEV_PIN_FUNC_EXTI
};

/* 引脚功能（应用层用途）：与电气模式/外设信号分离。
   电压/电流/温度采样可分配到任意 ADC 通道引脚；编码器、串口、刹车等
   受片上外设固定引脚约束，仅允许在默认引脚上启用或停用。 */
enum {
    DEV_PIN_ROLE_NONE = 0,
    DEV_PIN_ROLE_CURRENT_U,           /* 相电流采样 U */
    DEV_PIN_ROLE_CURRENT_V,           /* 相电流采样 V */
    DEV_PIN_ROLE_CURRENT_W,           /* 相电流采样 W */
    DEV_PIN_ROLE_BUS_VOLTAGE,         /* 母线电压采样 */
    DEV_PIN_ROLE_TEMPERATURE,         /* NTC / IPM 温度采样 */
    DEV_PIN_ROLE_ENCODER_A,           /* 编码器 A 相（TIM4_CH1） */
    DEV_PIN_ROLE_ENCODER_B,           /* 编码器 B 相（TIM4_CH2） */
    DEV_PIN_ROLE_ENCODER_Z,           /* 编码器 Z 索引（EXTI 上升沿） */
    DEV_PIN_ROLE_BRAKE_INPUT,         /* IPM 故障/刹车输入（TIM1_BKIN） */
    DEV_PIN_ROLE_DISCHARGE_ENABLE,    /* 母线泄放使能 */
    DEV_PIN_ROLE_USART_TX,            /* 调试串口发送 */
    DEV_PIN_ROLE_USART_RX,            /* 调试串口接收 */
    DEV_PIN_ROLE_PWM_OUTPUT,          /* 电机驱动 PWM 输出 */
    DEV_PIN_ROLE_KEY_INPUT,           /* 按键输入 */
    DEV_PIN_ROLE_COUNT
};

/* 电流采样拓扑 */
enum {
    DEV_CURRENT_MODE_LOW_SIDE = 0,
    DEV_CURRENT_MODE_PHASE_LINE = 1
};

/* NTC 分压拓扑 */
enum {
    DEV_NTC_TOPOLOGY_NTC_TO_GND = 0,
    DEV_NTC_TOPOLOGY_NTC_TO_VREF = 1
};

typedef struct {
    uint8_t port;                     /* 0=A, 1=B, 2=C */
    uint8_t pin;                      /* 0..15 */
    uint8_t mode;                     /* DEV_PIN_MODE_* */
    uint8_t pull;                     /* DEV_PIN_PULL_* */
    uint8_t level;                    /* DEV_PIN_LEVEL_* */
    uint8_t func;                     /* DEV_PIN_FUNC_* */
    uint8_t remap;                    /* AFIO 重映射编号，0 为不使用 */
    uint8_t role;                     /* DEV_PIN_ROLE_* 应用层功能 */
    char label[DEVICE_CFG_LABEL_LEN];
} DevicePinCfg_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t crc32;                   /* 规范化 CRC32（magic 与 crc32 字段按零参与） */
    uint16_t adc_vref_mv;
    uint16_t adc_full_scale;
    uint32_t bus_div_top_ohms;
    uint32_t bus_div_bottom_ohms;
    uint32_t shunt_microohm;
    uint16_t shunt_gain;
    uint8_t current_sample_mode;      /* DEV_CURRENT_MODE_* */
    uint8_t reserved0;
    uint32_t ntc_pull_ohms;
    uint32_t ntc_nominal_ohms;
    uint16_t ntc_beta;
    int16_t ntc_ref_c_x100;
    uint8_t ntc_topology;             /* DEV_NTC_TOPOLOGY_* */
    uint8_t ntc_enabled;
    uint16_t reserved1;
    uint32_t pin_count;
    DevicePinCfg_t pins[DEVICE_CFG_PIN_COUNT];
    uint8_t reserved_pad[2];          /* 显式补齐到 4 字节边界 */
} DeviceConfig_t;

_Static_assert(sizeof(DevicePinCfg_t) == 26U, "DevicePinCfg_t layout changed");
_Static_assert(sizeof(DeviceConfig_t) == 964U, "DeviceConfig_t layout changed");

void DeviceConfig_Init(void);
const DeviceConfig_t *DeviceConfig_Active(void);
uint32_t DeviceConfig_Crc32(const DeviceConfig_t *cfg);
bool DeviceConfig_Validate(const DeviceConfig_t *cfg);
uint32_t DeviceConfig_FlashAddr(void);
bool DeviceConfig_FlashErase(void);
bool DeviceConfig_FlashWrite(uint32_t offset, const uint8_t *data, uint32_t len);
bool DeviceConfig_FlashFinish(uint32_t expected_crc);
uint16_t DeviceConfig_WriteCursor(void);
void DeviceConfig_AbortWrite(void);
void DeviceConfig_ApplyRuntime(void);
void DeviceConfig_ApplyPins(void);
uint32_t DeviceConfig_BusMvPerCodeQ16(void);
uint32_t DeviceConfig_CurrentMaPerCodeQ16(void);
uint8_t DeviceConfig_CurrentSampleMode(void);
uint32_t DeviceConfig_Crc32Buffer(const uint8_t *data, uint32_t len, uint32_t crc);

#endif
