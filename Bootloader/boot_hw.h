/* Bootloader 硬件抽象层（F1 实现）：集中 Flash/BKP/IWDG 外设访问。
 * Flash 擦写由 HAL Flash 驱动完成：解锁、按页擦除、半字编程、上锁。
 */
#ifndef BOOT_HW_H
#define BOOT_HW_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_flash.h"

/* Flash 地址区间取 boot_meta 板级定义，页尺寸取 HAL 定义。 */
#include "boot_meta.h"
#define BOOT_HW_FLASH_BASE          BOOT_FLASH_START_ADDR
#define BOOT_HW_PAGE_SIZE           ((uint32_t)FLASH_PAGE_SIZE)
#define BOOT_HW_FLASH_SIZE()        ((uint32_t)(BOOT_FLASH_END_ADDR - BOOT_FLASH_START_ADDR))
#define BOOT_HW_FLASH_END()         BOOT_FLASH_END_ADDR

/* 72 MHz 系统时钟的 Flash 等待周期。 */
static inline void BootHw_FlashLatencyInit(void)
{
    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_2);
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
}

/* 备份寄存器为 16 位：DR1 升级请求，DR2 波特率/100，DR3 健康标记，
 * DR4 失败计数，DR5 串口 BOOT 更新请求标志。 */
#define BOOT_HW_BKP_ENABLE()                                    \
    do {                                                        \
        RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;  \
        PWR->CR |= PWR_CR_DBP;                                  \
    } while (0)
#define BOOT_HW_UPDATE_REQ_READ()   (BKP->DR1 & 0xFFFFU)
#define BOOT_HW_UPDATE_REQ_CLEAR()  (BKP->DR1 = 0U)
#define BOOT_HW_BAUD_BACKUP_READ()  (BKP->DR2 & 0xFFFFU)
#define BOOT_HW_HEALTH_READ()       (BKP->DR3 & 0xFFFFU)
#define BOOT_HW_HEALTH_WRITE(v)     (BKP->DR3 = (v))
#define BOOT_HW_FAIL_READ()         (BKP->DR4 & 0xFFFFU)
#define BOOT_HW_FAIL_WRITE(v)       (BKP->DR4 = (v))
#define BOOT_HW_BOOT_UPDATE_REQ_READ()   (BKP->DR5 & 0x0001U)
#define BOOT_HW_BOOT_UPDATE_REQ_CLEAR()  (BKP->DR5 = 0U)

/* 复位源判定：独立看门狗复位、软件复位（SYSRESETREQ）等均反映固件运行异常，
   必须参与启动失败计数，避免软件复位循环的坏固件被误判为正常启动；
   只有上电复位与外部 NRST 引脚复位才视为外部硬件复位。 */
#define BOOT_HW_RESET_WAS_IWDG(flags)  (((flags) & RCC_CSR_IWDGRSTF) != 0U)
#define BOOT_HW_RESET_WAS_HARDWARE(flags) \
    (((flags) & (RCC_CSR_PINRSTF | RCC_CSR_PORRSTF)) != 0U)

/* 调试器已接管内核（DHCSR.C_DEBUGEN 由调试器置位）：烧录/在线调试场景。 */
#define BOOT_HW_DEBUGGER_ATTACHED() \
    ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)

static inline uint32_t BootHw_ResetFlagsReadAndClear(void)
{
    uint32_t flags = RCC->CSR;
    RCC->CSR = RCC_CSR_RMVF;
    return flags;
}

/* 等待 IWDG 寄存器更新完成（PVU/RVU）；LSI 未就绪时以有限次数退出，避免死等。 */
static inline void BootHw_IwdgWaitReady(void)
{
    uint32_t timeout = 0xFFFFU;
    while (((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) && (timeout != 0U)) {
        timeout--;
    }
}

/* 配置并启动独立看门狗（LSI 约 40 kHz，256 分频，1250 计数 ≈ 8 s）。
   看门狗启动后不可关闭；先启动再解锁写 PR/RLR（未启动时 LSI 未就绪，
   分频与重载值无法同步），等待寄存器更新完成后再重装，保证获得完整窗口。 */
static inline void BootHw_IwdgInit(void)
{
    IWDG->KR = 0xCCCCU;  /* 启动看门狗（已启动时保持运行） */
    IWDG->KR = 0x5555U;   /* 解锁 PR/RLR 写访问 */
    IWDG->PR = 6U;        /* 256 分频 */
    IWDG->RLR = 1250U;    /* ≈ 8 s 超时，覆盖整批擦页 */
    BootHw_IwdgWaitReady();
    IWDG->KR = 0xAAAAU;   /* 重装计数器，应用新超时窗口 */
    IWDG->KR = 0xAAAAU;   /* 再次重装，保证完整超时窗口 */
}

static inline void BootHw_IwdgRefresh(void)
{
    IWDG->KR = 0xAAAAU;
}

#endif
