#include "flash_program.h"
#include "boot_meta.h"
#include "stm32f1xx_hal.h"
#ifndef SWA_CATALOG_BOOTLOADER
#include "stm32f1xx_hal_flash_ex.h"
#endif

extern const uint32_t g_app_flash_base;

/* 擦写范围上界取 boot_meta 板级地址区间，页尺寸取 HAL 定义。 */
#define FLASH_PROGRAM_END       BOOT_FLASH_END_ADDR
#define FLASH_PROGRAM_PAGE_SIZE ((uint32_t)FLASH_PAGE_SIZE)

static bool flash_program_range_valid(uint32_t addr, uint32_t size)
{
    return addr >= g_app_flash_base && addr <= FLASH_PROGRAM_END &&
           size <= FLASH_PROGRAM_END - addr;
}

bool FlashProgram_PageErased(uint32_t addr)
{
    const uint32_t *p;

    if (!flash_program_range_valid(addr, FLASH_PROGRAM_PAGE_SIZE) ||
        (addr & (FLASH_PROGRAM_PAGE_SIZE - 1U)) != 0U) {
        return false;
    }
    for (p = (const uint32_t *)addr;
         p < (const uint32_t *)(addr + FLASH_PROGRAM_PAGE_SIZE); ++p) {
        if (*p != 0xFFFFFFFFUL) return false;
    }
    return true;
}

#ifdef SWA_CATALOG_BOOTLOADER
/* bootloader 分区仅 8 KiB：直接操作 FPEC 寄存器，避免链接 HAL Flash 驱动。 */
static bool flash_boot_wait_ready(void)
{
    uint32_t timeout = 0xFFFFFUL;

    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
        if (--timeout == 0U) return false;
    }
    return true;
}

static bool flash_boot_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) == 0U) return true;
    FLASH->KEYR = 0x45670123UL;
    FLASH->KEYR = 0xCDEF89ABUL;
    return (FLASH->CR & FLASH_CR_LOCK) == 0U;
}

static void flash_boot_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static bool flash_boot_clear_status(void)
{
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    return (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0U;
}

static bool flash_boot_program_halfword(uint32_t addr, uint16_t hw)
{
    bool ok;

    if (!flash_boot_wait_ready()) return false;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint16_t *)addr = hw;
    ok = flash_boot_wait_ready();
    FLASH->CR &= ~FLASH_CR_PG;
    return ok && flash_boot_clear_status() &&
           (*(volatile uint16_t *)addr == hw);
}

bool FlashProgram_ErasePage(uint32_t addr)
{
    bool ok;

    if (!flash_program_range_valid(addr, FLASH_PROGRAM_PAGE_SIZE) ||
        (addr & (FLASH_PROGRAM_PAGE_SIZE - 1U)) != 0U) {
        return false;
    }
    if (FlashProgram_PageErased(addr)) return true;
    if (!flash_boot_unlock()) return false;
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = addr;
    FLASH->CR |= FLASH_CR_STRT;
    ok = flash_boot_wait_ready();
    FLASH->CR &= ~FLASH_CR_PER;
    ok = ok && flash_boot_clear_status() && FlashProgram_PageErased(addr);
    flash_boot_lock();
    return ok;
}

bool FlashProgram_WriteHalfword(uint32_t addr, uint16_t hw)
{
    bool ok;

    if (!flash_program_range_valid(addr, 2U) || (addr & 1U) != 0U) return false;
    if (*(volatile uint16_t *)addr == hw) return true;
    if (!flash_boot_unlock()) return false;
    ok = flash_boot_program_halfword(addr, hw);
    flash_boot_lock();
    return ok;
}

bool FlashProgram_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    bool ok = true;

    if (data == NULL || (addr & 1U) != 0U || (len & 1U) != 0U ||
        !flash_program_range_valid(addr, len)) {
        return false;
    }
    if (!flash_boot_unlock()) return false;
    for (i = 0U; i < len; i += 2U) {
        uint16_t hw = (uint16_t)data[i] | ((uint16_t)data[i + 1U] << 8U);
        uint32_t pos = addr + i;
        if (*(volatile uint16_t *)pos == hw) continue;
        if (!flash_boot_program_halfword(pos, hw)) {
            ok = false;
            break;
        }
    }
    flash_boot_lock();
    return ok;
}
#else
bool FlashProgram_ErasePage(uint32_t addr)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0xFFFFFFFFUL;
    bool ok;

    if (!flash_program_range_valid(addr, FLASH_PROGRAM_PAGE_SIZE) ||
        (addr & (FLASH_PROGRAM_PAGE_SIZE - 1U)) != 0U) {
        return false;
    }
    if (FlashProgram_PageErased(addr)) return true;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.PageAddress = addr;
    erase.NbPages = 1U;
    ok = (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK) &&
         (page_error == 0xFFFFFFFFUL);
    (void)HAL_FLASH_Lock();
    return ok && FlashProgram_PageErased(addr);
}

bool FlashProgram_WriteHalfword(uint32_t addr, uint16_t hw)
{
    bool ok;

    if (!flash_program_range_valid(addr, 2U) || (addr & 1U) != 0U) return false;
    if (*(volatile uint16_t *)addr == hw) return true;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, (uint64_t)hw) == HAL_OK) &&
         (*(volatile uint16_t *)addr == hw);
    (void)HAL_FLASH_Lock();
    return ok;
}

bool FlashProgram_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    bool ok = true;

    if (data == NULL || (addr & 1U) != 0U || (len & 1U) != 0U ||
        !flash_program_range_valid(addr, len)) {
        return false;
    }
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    for (i = 0U; i < len; i += 2U) {
        uint16_t hw = (uint16_t)data[i] | ((uint16_t)data[i + 1U] << 8U);
        uint32_t pos = addr + i;
        if (*(volatile uint16_t *)pos == hw) continue;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, pos, (uint64_t)hw) != HAL_OK ||
            *(volatile uint16_t *)pos != hw) {
            ok = false;
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    return ok;
}
#endif
