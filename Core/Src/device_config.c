#include "device_config.h"
#include "boot_meta.h"
#include "flash_program.h"
#include "main.h"
#include "stm32f1xx_hal.h"
#include <string.h>

/* App 起始地址，bootloader 占用 Flash 前 8 KiB。 */
#define APP_FLASH_BASE (FLASH_BASE + 0x00002000UL)
const uint32_t g_app_flash_base = APP_FLASH_BASE;

/* 链接脚本定义的 APP FLASH 区末端地址符号。 */
extern const uint32_t __flash_app_region_end;

/* Flash 末端地址：与 bootloader 共用 BootMeta_FlashEnd（板级地址区间
   终止地址）；下界为链接 APP 区末端加 4 页系统页。 */
uint32_t Flash_EndAddress(void)
{
    uint32_t end = BootMeta_FlashEnd();
    uint32_t minimum = (uint32_t)&__flash_app_region_end + 4U * (uint32_t)FLASH_PAGE_SIZE;
    return (end >= minimum) ? end : minimum;
}

/* 默认配置参数。 */
static const DeviceConfig_t k_default_cfg = {
    DEVICE_CFG_MAGIC, DEVICE_CFG_VERSION, (uint16_t)sizeof(DeviceConfig_t), 0U,
    3300U, 4095U,
    596000U, 2000U,
    12352U, 50U, DEV_CURRENT_MODE_LOW_SIDE, 0U,
    5000U, 47000U, 4130U, 2500, DEV_NTC_TOPOLOGY_NTC_TO_GND, 1U, 0U,
    DEVICE_CFG_PIN_COUNT,
    {
        {0U, 0U, DEV_PIN_MODE_ANALOG, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_ADC, 0U, 1U, "CURR_U_LOW"},
        {0U, 1U, DEV_PIN_MODE_ANALOG, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_ADC, 0U, 2U, "CURR_V_LOW"},
        {0U, 2U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_USART2_TX, 0U, 11U, "USART2_TX"},
        {0U, 3U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_USART2_RX, 0U, 12U, "USART2_RX"},
        {0U, 4U, DEV_PIN_MODE_ANALOG, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_ADC, 0U, 3U, "CURR_W_LOW"},
        {0U, 5U, DEV_PIN_MODE_ANALOG, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_ADC, 0U, 4U, "VBUS_SENSE"},
        {0U, 6U, DEV_PIN_MODE_ANALOG, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_ADC, 0U, 5U, "IPM_TEMP"},
        {0U, 7U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {0U, 8U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH1, 0U, 13U, "TIM1_CH1"},
        {0U, 9U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH2, 0U, 13U, "TIM1_CH2"},
        {0U, 10U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH3, 0U, 13U, "TIM1_CH3"},
        {0U, 11U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH4, 0U, 13U, "TIM1_CH4"},
        {0U, 12U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {0U, 13U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_SWDIO, 0U, 0U, "SWDIO"},
        {0U, 14U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_SWCLK, 0U, 0U, "SWCLK"},
        {0U, 15U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 0U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 1U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 2U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 3U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 4U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 5U, DEV_PIN_MODE_OUTPUT_PP, DEV_PIN_PULL_NONE, DEV_PIN_LEVEL_LOW, DEV_PIN_FUNC_GPIO, 0U, 10U, "BUS_DISCHARGE_EN"},
        {1U, 6U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_TIM4_CH1, 0U, 6U, "ENC_A"},
        {1U, 7U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_TIM4_CH2, 0U, 7U, "ENC_B"},
        {1U, 8U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_GPIO, 0U, 14U, "KEY_DOWN"},
        {1U, 9U, DEV_PIN_MODE_EXTI_RISING, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_EXTI, 0U, 8U, "ENC_Z"},
        {1U, 10U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_GPIO, 0U, 14U, "KEY_UP"},
        {1U, 11U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {1U, 12U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_UP, 0U, DEV_PIN_FUNC_TIM1_BKIN, 0U, 9U, "IPM_FAULT_BKIN"},
        {1U, 13U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH1N, 0U, 13U, "TIM1_CH1N"},
        {1U, 14U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH2N, 0U, 13U, "TIM1_CH2N"},
        {1U, 15U, DEV_PIN_MODE_AF_PP, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_TIM1_CH3N, 0U, 13U, "TIM1_CH3N"},
        {2U, 13U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {2U, 14U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
        {2U, 15U, DEV_PIN_MODE_INPUT, DEV_PIN_PULL_NONE, 0U, DEV_PIN_FUNC_GPIO, 0U, 0U, ""},
    },
    {0U, 0U}
};

static bool s_cfg_valid;
static bool s_cfg_ready;
static bool s_cfg_writing;
static uint16_t s_write_cursor;
static uint32_t s_bus_q16;
static uint32_t s_cur_q16;
static uint8_t s_sample_mode;

static uint32_t cfg_crc_update(uint32_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t i = 0U; i < 8U; ++i) {
        crc = (crc & 1UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
    }
    return crc;
}

uint32_t DeviceConfig_Crc32Buffer(const uint8_t *data, uint32_t len, uint32_t crc)
{
    for (uint32_t i = 0U; i < len; ++i) {
        crc = cfg_crc_update(crc, data[i]);
    }
    return crc;
}

/* 规范化 CRC：magic(0..3) 与 crc32 字段(8..11) 按零参与。 */
uint32_t DeviceConfig_Crc32(const DeviceConfig_t *cfg)
{
    const uint8_t *p = (const uint8_t *)cfg;
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0U; i < sizeof(DeviceConfig_t); ++i) {
        uint8_t b = p[i];
        if (i < 4U || (i >= 8U && i < 12U)) b = 0U;
        crc = cfg_crc_update(crc, b);
    }
    return crc ^ 0xFFFFFFFFUL;
}

uint32_t DeviceConfig_FlashAddr(void)
{
    /* 配置页位于系统页最底：末端向前第 4 页，与 boot_meta 布局一致。 */
    return BootMeta_CfgPage();
}

static uint8_t pin_port_index(uint8_t index)
{
    if (index < 16U) return 0U;
    if (index < 32U) return 1U;
    return 2U;
}

static uint8_t pin_number_index(uint8_t index)
{
    if (index < 16U) return index;
    if (index < 32U) return (uint8_t)(index - 16U);
    return (uint8_t)(index - 32U + 13U);
}

static bool label_valid(const char *label)
{
    for (uint8_t i = 0U; i < DEVICE_CFG_LABEL_LEN; ++i) {
        uint8_t c = (uint8_t)label[i];
        if (c == 0U) return true;
        if (c < 0x20U || c > 0x7EU || c == ',') return false;
    }
    return false;
}

static uint32_t pin_func_mask(uint8_t port, uint8_t pin)
{
    uint32_t mask = (1UL << DEV_PIN_FUNC_GPIO);
    if (port == 1U && pin == 9U) {
        mask |= (1UL << DEV_PIN_FUNC_EXTI);   /* PB9 索引脉冲输入 */
    }
    if (port == 0U && pin <= 15U) {
        if (pin <= 7U) mask |= (1UL << DEV_PIN_FUNC_ADC);
        switch (pin) {
        case 2U: mask |= (1UL << DEV_PIN_FUNC_USART2_TX); break;
        case 3U: mask |= (1UL << DEV_PIN_FUNC_USART2_RX); break;
        case 8U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH1); break;
        case 9U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH2); break;
        case 10U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH3); break;
        case 11U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH4); break;
        case 13U: mask = (1UL << DEV_PIN_FUNC_SWDIO); break;
        case 14U: mask = (1UL << DEV_PIN_FUNC_SWCLK); break;
        default: break;
        }
    } else if (port == 1U && pin <= 15U) {
        if (pin <= 1U) mask |= (1UL << DEV_PIN_FUNC_ADC);
        switch (pin) {
        case 6U: mask |= (1UL << DEV_PIN_FUNC_TIM4_CH1); break;
        case 7U: mask |= (1UL << DEV_PIN_FUNC_TIM4_CH2); break;
        case 12U: mask |= (1UL << DEV_PIN_FUNC_TIM1_BKIN); break;
        case 13U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH1N); break;
        case 14U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH2N); break;
        case 15U: mask |= (1UL << DEV_PIN_FUNC_TIM1_CH3N); break;
        default: break;
        }
    } else if (port == 2U && (pin >= 13U && pin <= 15U)) {
        /* PC13..PC15 仅保留 GPIO/EXTI */
    }
    return mask;
}

/* 引脚应用功能与引脚编号/外设模式的一致性检查。 */
static bool pin_role_valid(uint8_t index, const DevicePinCfg_t *p)
{
    bool adc_pin = (p->port == 0U && p->pin <= 7U) ||
                   (p->port == 1U && p->pin <= 1U);
    switch (p->role) {
    case DEV_PIN_ROLE_NONE:
        return true;
    case DEV_PIN_ROLE_CURRENT_U:
    case DEV_PIN_ROLE_CURRENT_V:
    case DEV_PIN_ROLE_CURRENT_W:
    case DEV_PIN_ROLE_BUS_VOLTAGE:
    case DEV_PIN_ROLE_TEMPERATURE:
        return adc_pin && p->func == DEV_PIN_FUNC_ADC &&
               p->mode == DEV_PIN_MODE_ANALOG;
    case DEV_PIN_ROLE_ENCODER_A:
        return index == 22U && p->func == DEV_PIN_FUNC_TIM4_CH1 &&
               p->mode == DEV_PIN_MODE_INPUT;
    case DEV_PIN_ROLE_ENCODER_B:
        return index == 23U && p->func == DEV_PIN_FUNC_TIM4_CH2 &&
               p->mode == DEV_PIN_MODE_INPUT;
    case DEV_PIN_ROLE_ENCODER_Z:
        return index == 25U && p->func == DEV_PIN_FUNC_EXTI &&
               p->mode == DEV_PIN_MODE_EXTI_RISING;
    case DEV_PIN_ROLE_BRAKE_INPUT:
        return index == 28U && p->func == DEV_PIN_FUNC_TIM1_BKIN &&
               p->mode == DEV_PIN_MODE_INPUT;
    case DEV_PIN_ROLE_DISCHARGE_ENABLE:
        return index == 21U && p->func == DEV_PIN_FUNC_GPIO &&
               (p->mode == DEV_PIN_MODE_OUTPUT_PP || p->mode == DEV_PIN_MODE_OUTPUT_OD);
    case DEV_PIN_ROLE_USART_TX:
        return index == 2U && p->func == DEV_PIN_FUNC_USART2_TX;
    case DEV_PIN_ROLE_USART_RX:
        return index == 3U && p->func == DEV_PIN_FUNC_USART2_RX;
    case DEV_PIN_ROLE_PWM_OUTPUT:
        return p->func >= DEV_PIN_FUNC_TIM1_CH1 && p->func <= DEV_PIN_FUNC_TIM1_CH3N &&
               p->mode == DEV_PIN_MODE_AF_PP;
    case DEV_PIN_ROLE_KEY_INPUT:
        return (index == 24U || index == 26U) && p->func == DEV_PIN_FUNC_GPIO &&
               p->mode == DEV_PIN_MODE_INPUT;
    default:
        return false;
    }
}

/* 引脚模式/上下拉/电平与信号类型的一致性，对应 CubeMX GPIO 配置语义。 */
static bool pin_mode_valid(uint8_t func, uint8_t mode, uint8_t pull, uint8_t level)
{
    bool input_mode = (mode == DEV_PIN_MODE_INPUT);
    bool output_mode = (mode == DEV_PIN_MODE_OUTPUT_PP || mode == DEV_PIN_MODE_OUTPUT_OD);
    if (func == DEV_PIN_FUNC_ADC) {
        return mode == DEV_PIN_MODE_ANALOG && pull == DEV_PIN_PULL_NONE && level == 0U;
    }
    if (func == DEV_PIN_FUNC_USART2_TX || func == DEV_PIN_FUNC_SWDIO ||
        func == DEV_PIN_FUNC_SWCLK ||
        (func >= DEV_PIN_FUNC_TIM1_CH1 && func <= DEV_PIN_FUNC_TIM1_CH3N)) {
        return mode == DEV_PIN_MODE_AF_PP && pull == DEV_PIN_PULL_NONE && level == 0U;
    }
    if (func == DEV_PIN_FUNC_USART2_RX || func == DEV_PIN_FUNC_TIM1_BKIN ||
        func == DEV_PIN_FUNC_TIM4_CH1 || func == DEV_PIN_FUNC_TIM4_CH2) {
        return mode == DEV_PIN_MODE_INPUT && pull <= DEV_PIN_PULL_DOWN && level == 0U;
    }
    if (func == DEV_PIN_FUNC_EXTI) {
        return mode == DEV_PIN_MODE_EXTI_RISING && pull <= DEV_PIN_PULL_DOWN && level == 0U;
    }
    if (func == DEV_PIN_FUNC_GPIO) {
        if (input_mode) return pull <= DEV_PIN_PULL_DOWN && level == 0U;
        if (output_mode) return pull == DEV_PIN_PULL_NONE && level <= DEV_PIN_LEVEL_HIGH;
    }
    return false;
}

static bool validate_body(const DeviceConfig_t *cfg)
{
    if (cfg->version != DEVICE_CFG_VERSION || cfg->size != (uint16_t)sizeof(DeviceConfig_t)) {
        return false;
    }
    if (cfg->adc_vref_mv < 500U || cfg->adc_vref_mv > 5000U ||
        cfg->adc_full_scale < 1U || cfg->adc_full_scale > 4095U ||
        cfg->bus_div_top_ohms == 0U || cfg->bus_div_top_ohms > 10000000UL ||
        cfg->bus_div_bottom_ohms == 0U || cfg->bus_div_bottom_ohms > 1000000UL ||
        cfg->shunt_microohm < 1U || cfg->shunt_microohm > 100000000UL ||
        cfg->shunt_gain < 1U || cfg->shunt_gain > 10000U ||
        cfg->current_sample_mode > DEV_CURRENT_MODE_PHASE_LINE ||
        cfg->ntc_pull_ohms == 0U || cfg->ntc_pull_ohms > 10000000UL ||
        cfg->ntc_nominal_ohms == 0U || cfg->ntc_nominal_ohms > 10000000UL ||
        cfg->ntc_beta < 100U || cfg->ntc_beta > 20000U ||
        cfg->ntc_ref_c_x100 < -5000 || cfg->ntc_ref_c_x100 > 15000 ||
        cfg->ntc_topology > DEV_NTC_TOPOLOGY_NTC_TO_VREF ||
        cfg->ntc_enabled > 1U || cfg->pin_count != DEVICE_CFG_PIN_COUNT) {
        return false;
    }
    {
        uint8_t role_counts[DEV_PIN_ROLE_COUNT] = {0U};
        for (uint8_t i = 0U; i < DEVICE_CFG_PIN_COUNT; ++i) {
            const DevicePinCfg_t *p = &cfg->pins[i];
            uint32_t caps;
            if (p->port != pin_port_index(i) || p->pin != pin_number_index(i)) return false;
            if (p->remap != 0U || p->role >= DEV_PIN_ROLE_COUNT) return false;
            if (p->func > DEV_PIN_FUNC_EXTI || p->mode > DEV_PIN_MODE_EXTI_RISING ||
                p->pull > DEV_PIN_PULL_DOWN || p->level > DEV_PIN_LEVEL_HIGH) {
                return false;
            }
            if (!label_valid(p->label)) return false;
            caps = pin_func_mask(p->port, p->pin);
            if ((caps & (1UL << p->func)) == 0U) return false;
            if (!pin_mode_valid(p->func, p->mode, p->pull, p->level)) return false;
            if (!pin_role_valid(i, p)) return false;
            role_counts[p->role]++;
        }
        /* 五个测量通道必须各有一个引脚；编码器/串口/刹车等外设功能至多一个。 */
        for (uint8_t r = DEV_PIN_ROLE_CURRENT_U; r <= DEV_PIN_ROLE_USART_RX; ++r) {
            if (role_counts[r] != 1U) return false;
        }
        if (role_counts[DEV_PIN_ROLE_KEY_INPUT] > 2U) return false;
    }
    return true;
}

bool DeviceConfig_Validate(const DeviceConfig_t *cfg)
{
    if (cfg == NULL) return false;
    if (cfg->magic != DEVICE_CFG_MAGIC) return false;
    if (!validate_body(cfg)) return false;
    return cfg->crc32 == DeviceConfig_Crc32(cfg);
}

/* 惰性加载：配置尚未显式初始化时，首次读取前自动从 Flash 校验并载入，
   使调用方无需关心初始化顺序；写入会话期间不触发重载。 */
static void device_config_ensure_ready(void)
{
    if (!s_cfg_ready && !s_cfg_writing) DeviceConfig_Init();
}

const DeviceConfig_t *DeviceConfig_Active(void)
{
    device_config_ensure_ready();
    if (s_cfg_valid && !s_cfg_writing) {
        return (const DeviceConfig_t *)DeviceConfig_FlashAddr();
    }
    return &k_default_cfg;
}

static void recompute_runtime(const DeviceConfig_t *cfg)
{
    uint64_t num;
    uint64_t den;
    uint64_t q;

    num = (uint64_t)cfg->adc_vref_mv * (uint64_t)(cfg->bus_div_top_ohms + cfg->bus_div_bottom_ohms) * 65536ULL;
    den = (uint64_t)cfg->adc_full_scale * (uint64_t)cfg->bus_div_bottom_ohms;
    q = (den != 0ULL) ? (num / den) : 0ULL;
    if (q > 0xFFFFFFFFULL) q = 0xFFFFFFFFULL;
    s_bus_q16 = (uint32_t)q;

    num = (uint64_t)cfg->adc_vref_mv * 1000000ULL * 65536ULL;
    den = (uint64_t)cfg->adc_full_scale * (uint64_t)cfg->shunt_microohm * (uint64_t)cfg->shunt_gain;
    q = (den != 0ULL) ? (num / den) : 0ULL;
    if (q == 0ULL) q = 1ULL;
    if (q > 0xFFFFFFFFULL) q = 0xFFFFFFFFULL;
    s_cur_q16 = (uint32_t)q;
    s_sample_mode = cfg->current_sample_mode;
}

void DeviceConfig_Init(void)
{
    const DeviceConfig_t *flash_cfg = (const DeviceConfig_t *)DeviceConfig_FlashAddr();
    s_cfg_writing = false;
    s_write_cursor = 0U;
    s_cfg_ready = true;
    s_cfg_valid = DeviceConfig_Validate(flash_cfg);
    recompute_runtime(s_cfg_valid ? flash_cfg : &k_default_cfg);
}

uint32_t DeviceConfig_BusMvPerCodeQ16(void) { device_config_ensure_ready(); return s_bus_q16; }
uint32_t DeviceConfig_CurrentMaPerCodeQ16(void) { device_config_ensure_ready(); return s_cur_q16; }
uint8_t DeviceConfig_CurrentSampleMode(void) { device_config_ensure_ready(); return s_sample_mode; }

void DeviceConfig_ApplyRuntime(void)
{
    recompute_runtime(DeviceConfig_Active());
}

/* 配置区擦写。 */
static bool cfg_flash_erase(uint32_t addr)
{
    return FlashProgram_ErasePage(addr);
}

static bool cfg_flash_write_halfword(uint32_t addr, uint16_t hw)
{
    return FlashProgram_WriteHalfword(addr, hw);
}

static bool cfg_flash_write_bytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    return FlashProgram_WriteBytes(addr, data, len);
}

bool DeviceConfig_FlashErase(void)
{
    uint32_t addr = DeviceConfig_FlashAddr();
    if (!cfg_flash_erase(addr)) return false;
    s_write_cursor = 4U;
    s_cfg_writing = true;
    return true;
}

uint16_t DeviceConfig_WriteCursor(void) { return s_write_cursor; }

void DeviceConfig_AbortWrite(void)
{
    s_cfg_writing = false;
    s_write_cursor = 0U;
}

bool DeviceConfig_FlashWrite(uint32_t offset, const uint8_t *data, uint32_t len)
{
    uint32_t addr = DeviceConfig_FlashAddr();
    if (!s_cfg_writing || data == NULL || len == 0U) return false;
    if ((offset & 1U) != 0U || (len & 1U) != 0U) return false;
    if (offset < 4U || offset != (uint32_t)s_write_cursor) return false;
    if (offset + len > sizeof(DeviceConfig_t)) return false;
    if (!cfg_flash_write_bytes(addr + offset, data, len)) return false;
    s_write_cursor = (uint16_t)(offset + len);
    return true;
}

bool DeviceConfig_FlashFinish(uint32_t expected_crc)
{
    uint32_t addr = DeviceConfig_FlashAddr();
    const DeviceConfig_t *cfg = (const DeviceConfig_t *)addr;
    uint16_t magic0 = (uint16_t)(DEVICE_CFG_MAGIC & 0xFFFFU);
    uint16_t magic1 = (uint16_t)((DEVICE_CFG_MAGIC >> 16U) & 0xFFFFU);

    if (!s_cfg_writing || s_write_cursor != (uint16_t)sizeof(DeviceConfig_t)) {
        DeviceConfig_AbortWrite();
        return false;
    }
    /* 校验通过前 magic 仍为擦除态，CRC 与字段校验按规范化规则执行。 */
    if (DeviceConfig_Crc32(cfg) != expected_crc || !validate_body(cfg) ||
        cfg->crc32 != expected_crc) {
        (void)cfg_flash_erase(addr);
        DeviceConfig_AbortWrite();
        s_cfg_valid = false;
        return false;
    }
    if (!cfg_flash_write_halfword(addr, magic0) ||
        !cfg_flash_write_halfword(addr + 2U, magic1)) {
        (void)cfg_flash_erase(addr);
        DeviceConfig_AbortWrite();
        s_cfg_valid = false;
        return false;
    }
    s_cfg_writing = false;
    s_cfg_valid = DeviceConfig_Validate(cfg);
    if (!s_cfg_valid) {
        (void)cfg_flash_erase(addr);
        return false;
    }
    recompute_runtime(cfg);
    return true;
}

/* 按配置表写 GPIO CRL/CRH 与 ODR。外设复用、ADC 模拟通道与 AFIO 重映射
   均保持 CubeMX 生成代码的模式语义；SWD 调试引脚不在此重写。 */
void DeviceConfig_ApplyPins(void)
{
    const DeviceConfig_t *cfg = DeviceConfig_Active();
    GPIO_TypeDef *const ports[3] = {GPIOA, GPIOB, GPIOC};
    uint32_t cr[3][2];
    uint32_t set_bits[3] = {0U, 0U, 0U};
    uint32_t clr_bits[3] = {0U, 0U, 0U};
    uint8_t mask[3][16];

    memset(mask, 0, sizeof(mask));
    for (uint8_t port = 0U; port < 3U; ++port) {
        cr[port][0] = ports[port]->CRL;
        cr[port][1] = ports[port]->CRH;
    }
    for (uint8_t i = 0U; i < DEVICE_CFG_PIN_COUNT; ++i) {
        const DevicePinCfg_t *p = &cfg->pins[i];
        uint8_t pos = (uint8_t)((p->pin & 8U) ? (p->pin - 8U) : p->pin);
        uint8_t reg = (uint8_t)(p->pin >> 3U);
        uint8_t mode_cnf;
        bool input_pull = false;

        if (p->port > 2U || p->pin > 15U) continue;
        if (p->func == DEV_PIN_FUNC_SWDIO || p->func == DEV_PIN_FUNC_SWCLK) continue;
        mask[p->port][p->pin] = 1U;
        switch (p->mode) {
        case DEV_PIN_MODE_ANALOG:
            mode_cnf = 0x0U;
            break;
        case DEV_PIN_MODE_INPUT:
        case DEV_PIN_MODE_EXTI_RISING:
            if (p->pull != DEV_PIN_PULL_NONE) {
                mode_cnf = 0x8U;
                input_pull = true;
            } else {
                mode_cnf = 0x4U;
            }
            break;
        case DEV_PIN_MODE_OUTPUT_PP:
            mode_cnf = 0x3U;
            break;
        case DEV_PIN_MODE_OUTPUT_OD:
            mode_cnf = 0x7U;
            break;
        case DEV_PIN_MODE_AF_PP:
            mode_cnf = 0xBU;
            break;
        case DEV_PIN_MODE_AF_OD:
            mode_cnf = 0xFU;
            break;
        default:
            mode_cnf = 0x4U;
            break;
        }
        cr[p->port][reg] = (cr[p->port][reg] & ~(0xFUL << (pos * 4U))) |
                           ((uint32_t)mode_cnf << (pos * 4U));
        if (p->mode == DEV_PIN_MODE_OUTPUT_PP || p->mode == DEV_PIN_MODE_OUTPUT_OD) {
            if (p->level == DEV_PIN_LEVEL_HIGH) set_bits[p->port] |= (1UL << p->pin);
            else clr_bits[p->port] |= (1UL << p->pin);
        } else if (input_pull) {
            if (p->pull == DEV_PIN_PULL_UP) set_bits[p->port] |= (1UL << p->pin);
            else clr_bits[p->port] |= (1UL << p->pin);
        }
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    for (uint8_t port = 0U; port < 3U; ++port) {
        ports[port]->CRL = cr[port][0];
        ports[port]->CRH = cr[port][1];
        if (set_bits[port] != 0U) ports[port]->BSRR = set_bits[port];
        if (clr_bits[port] != 0U) ports[port]->BSRR = clr_bits[port] << 16U;
    }
    /* PB9 索引脉冲：仅当功能保持 EXTI 时启用 EXTI9 上升沿，否则屏蔽。 */
    {
        const DevicePinCfg_t *z = &cfg->pins[25];
        if (z->port == 1U && z->pin == 9U && z->role == DEV_PIN_ROLE_ENCODER_Z &&
            z->func == DEV_PIN_FUNC_EXTI && z->mode == DEV_PIN_MODE_EXTI_RISING) {
            AFIO->EXTICR[2] = (AFIO->EXTICR[2] & ~(0xFUL << 4U)) | (1UL << 4U);
            EXTI->FTSR &= ~(1UL << 9U);
            EXTI->RTSR |= (1UL << 9U);
            EXTI->PR = (1UL << 9U);
            EXTI->IMR |= (1UL << 9U);
        } else {
            EXTI->IMR &= ~(1UL << 9U);
            EXTI->PR = (1UL << 9U);
        }
    }
}
