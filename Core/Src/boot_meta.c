/* boot_meta：共享的 meta 页格式与 Flash 分区计算实现。 */
#include "boot_meta.h"
#include "flash_program.h"
#include "swa_catalog.h"

#include <string.h>

#include "stm32f1xx_hal.h"

#define BOOT_PAGE_SIZE ((uint32_t)FLASH_PAGE_SIZE)

uint32_t BootMeta_FlashEnd(void)
{
    /* Flash 末端取板级地址区间的终止地址。 */
    return BOOT_FLASH_END_ADDR;
}

uint32_t BootMeta_PageSize(void)
{
    return BOOT_PAGE_SIZE;
}

uint32_t BootMeta_AppBase(void)
{
    return BOOT_FW_HEADER_ADDR;
}

uint32_t BootMeta_DataEnd(void)
{
    return BootMeta_FlashEnd() - BOOT_SYSTEM_PAGES * BOOT_PAGE_SIZE;
}

uint32_t BootMeta_CfgPage(void)
{
    return BootMeta_FlashEnd() - 4U * BOOT_PAGE_SIZE;
}

uint32_t BootMeta_CatPage(void)
{
    return BootMeta_FlashEnd() - 3U * BOOT_PAGE_SIZE;
}

uint32_t BootMeta_MetaPage(void)
{
    return BootMeta_FlashEnd() - 2U * BOOT_PAGE_SIZE;
}

uint32_t BootMeta_SessionPage(void)
{
    return BootMeta_FlashEnd() - BOOT_PAGE_SIZE;
}

static uint32_t BootMeta_Crc32(const BootMeta_t *meta)
{
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *p = (const uint8_t *)meta;

    for (uint32_t i = 0U; i < BOOT_META_SIZE - 4U; ++i) {
        crc = SwaCatalog_Crc32Update(crc, p[i]);
    }
    return crc ^ 0xFFFFFFFFUL;
}

void BootMeta_Read(BootMeta_t *meta)
{
    memcpy(meta, (const void *)BootMeta_MetaPage(), sizeof(*meta));
}

/* 直接读取 meta 页并校验页 CRC；不经栈上副本，供分区推导函数复用。 */
static const BootMeta_t *boot_meta_raw(void)
{
    return (const BootMeta_t *)BootMeta_MetaPage();
}

static bool boot_meta_crc_ok(const BootMeta_t *meta)
{
    return (meta->magic == BOOT_META_MAGIC) &&
           (BootMeta_Crc32(meta) == meta->crc32);
}

/* 策略记录有效：落在固件末端之后、数据区之内，不要求页对齐。 */
static bool boot_meta_strategy_valid(const BootMeta_t *meta, uint32_t program_end)
{
    uint32_t data_end = BootMeta_DataEnd();

    if (meta->strategy_addr == 0U || meta->strategy_size == 0U) return false;
    if (meta->strategy_addr < program_end || meta->strategy_addr > data_end) return false;
    return meta->strategy_size <= data_end - meta->strategy_addr;
}

bool BootMeta_PageCrcOk(const BootMeta_t *meta)
{
    return boot_meta_crc_ok(meta);
}

bool BootMeta_FirmwareValid(const BootMeta_t *meta)
{
    uint32_t room;
    uint32_t crc;
    const uint8_t *p;

    if (!BootMeta_PageCrcOk(meta)) return false;
    if (meta->fw_size == 0U) return false;
    room = BootMeta_DataEnd() - BootMeta_AppBase();
    if (meta->fw_size > room) return false;
    crc = 0xFFFFFFFFUL;
    p = (const uint8_t *)BootMeta_AppBase();
    for (uint32_t i = 0U; i < meta->fw_size; ++i) {
        crc = SwaCatalog_Crc32Update(crc, p[i]);
    }
    return (crc ^ 0xFFFFFFFFUL) == meta->fw_crc32;
}

bool BootMeta_Write(const BootMeta_t *meta)
{
    BootMeta_t tmp = *meta;
    uint32_t addr = BootMeta_MetaPage();

    tmp.crc32 = BootMeta_Crc32(&tmp);
    return FlashProgram_ErasePage(addr) &&
           FlashProgram_WriteBytes(addr + 4U, (const uint8_t *)&tmp + 4U,
                                   BOOT_META_SIZE - 4U) &&
           FlashProgram_WriteBytes(addr, (const uint8_t *)&tmp.magic, 4U);
}

bool BootMeta_WriteFirmware(uint32_t fw_size, uint32_t fw_crc32, uint32_t version)
{
    BootMeta_t meta;
    BootMeta_Read(&meta);
    /* 擦除态或损坏的旧记录字段不可沿用，先整体清零再写入。 */
    if (!boot_meta_crc_ok(&meta)) {
        memset(&meta, 0, sizeof(meta));
    }

    meta.magic = BOOT_META_MAGIC;
    meta.fw_size = fw_size;
    meta.fw_crc32 = fw_crc32;
    meta.version = version;
    /* 固件记录写入即表示固件刚更新（串口更新或 SWD 烧录后的修复），
       App 首次启动据此执行一次性布局整理。 */
    meta.reserved = BOOT_META_FLAG_FW_UPDATED;
    /* 固件尺寸变化时旧策略区可能已与固件重叠，记录一并清除。 */
    {
        uint32_t end = BootMeta_AppBase() +
                       ((fw_size + BOOT_PAGE_SIZE - 1U) & ~(BOOT_PAGE_SIZE - 1U));
        if (meta.strategy_addr != 0U && meta.strategy_size != 0U &&
            meta.strategy_addr < end) {
            meta.strategy_addr = 0U;
            meta.strategy_size = 0U;
            meta.strategy_crc32 = 0U;
        }
    }
    return BootMeta_Write(&meta);
}

bool BootMeta_WriteStrategy(uint32_t addr, uint32_t size, uint32_t crc32)
{
    BootMeta_t meta;
    BootMeta_Read(&meta);
    /* 擦除态或损坏的旧记录字段不可沿用，先整体清零再写入。 */
    if (!boot_meta_crc_ok(&meta)) {
        memset(&meta, 0, sizeof(meta));
    }

    meta.magic = BOOT_META_MAGIC;
    meta.strategy_addr = (size != 0U) ? addr : 0U;
    meta.strategy_size = size;
    meta.strategy_crc32 = crc32;
    return BootMeta_Write(&meta);
}

bool BootMeta_FwUpdatedPending(void)
{
    const BootMeta_t *meta = boot_meta_raw();

    return boot_meta_crc_ok(meta) && meta->reserved == BOOT_META_FLAG_FW_UPDATED;
}

bool BootMeta_ClearFwUpdated(void)
{
    BootMeta_t meta;

    /* 二值标志：reserved 非 0（含旧固件遗留的魔数）一律清零回写。 */
    if (!boot_meta_crc_ok(boot_meta_raw()) ||
        boot_meta_raw()->reserved == 0U) {
        return true;
    }
    BootMeta_Read(&meta);
    meta.reserved = 0U;
    return BootMeta_Write(&meta);
}

uint32_t BootMeta_FirmwareSize(void)
{
    const BootMeta_t *meta = boot_meta_raw();

    return boot_meta_crc_ok(meta) ? meta->fw_size : 0U;
}

uint32_t BootMeta_ProgramEnd(void)
{
    const BootMeta_t *meta = boot_meta_raw();
    uint32_t room = BootMeta_DataEnd() - BootMeta_AppBase();

    if (!boot_meta_crc_ok(meta) || meta->fw_size == 0U || meta->fw_size > room) {
        return BootMeta_AppBase();
    }
    return BootMeta_AppBase() +
           ((meta->fw_size + BOOT_PAGE_SIZE - 1U) & ~(BOOT_PAGE_SIZE - 1U));
}

uint32_t BootMeta_StrategyAddr(void)
{
    const BootMeta_t *meta = boot_meta_raw();

    return (boot_meta_crc_ok(meta) &&
            boot_meta_strategy_valid(meta, BootMeta_ProgramEnd())) ?
           meta->strategy_addr : 0U;
}

uint32_t BootMeta_StrategySize(void)
{
    const BootMeta_t *meta = boot_meta_raw();

    return (boot_meta_crc_ok(meta) &&
            boot_meta_strategy_valid(meta, BootMeta_ProgramEnd())) ?
           meta->strategy_size : 0U;
}

uint32_t BootMeta_StrategyStart(void)
{
    const BootMeta_t *meta = boot_meta_raw();
    uint32_t program_end = BootMeta_ProgramEnd();
    uint32_t data_end = BootMeta_DataEnd();
    uint32_t start;

    if (boot_meta_crc_ok(meta) &&
        boot_meta_strategy_valid(meta, program_end)) {
        /* 策略区按固定容量预留：镜像增长时不挪动开关角表，
           页末端向上取整，表擦除不会波及策略所在的页。 */
        uint32_t span = (meta->strategy_size > BOOT_STRATEGY_RESERVE_BYTES) ?
                        meta->strategy_size : BOOT_STRATEGY_RESERVE_BYTES;
        start = (meta->strategy_addr + span + BOOT_PAGE_SIZE - 1U) &
                ~(BOOT_PAGE_SIZE - 1U);
    } else {
        start = program_end + BOOT_STRATEGY_RESERVE_BYTES;
    }
    if (start < program_end) start = program_end;
    if (start > data_end) start = data_end;
    return start;
}

uint32_t BootMeta_TableLimit(void)
{
    return BootMeta_StrategyStart();
}

uint32_t BootMeta_StrategyRoom(void)
{
    uint32_t start = BootMeta_StrategyStart();
    uint32_t data_end = BootMeta_DataEnd();

    return (data_end > start) ? (data_end - start) : 0U;
}