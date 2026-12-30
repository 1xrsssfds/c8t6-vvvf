/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : modifiy_flash.c
  * @brief          : Modulation strategy flash persistence implementation.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "modifiy.h"
#include "modifiy_flash.h"
#include "boot_meta.h"
#include "flash_program.h"
#include "main.h"
#include "stm32f1xx_hal.h"
#include <stddef.h>
#include <string.h>
#include <stdint.h>

typedef struct
{
    uint32_t magic;
    uint32_t crc32;
    uint16_t version;
    uint16_t seq;
    uint16_t acc_count;
    uint16_t acc_tier_count;
    uint16_t dec_count;
    uint16_t dec_tier_count;
    uint16_t same_for_both;
    uint16_t reserved;
    uint32_t image_size;
    uint32_t reserved2;
} ModFlashHeader_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModFlashHeader_t) == MODFLASH_HEADER_SIZE,
               "ModFlashHeader_t size must remain stable");
_Static_assert(sizeof(ModifiyPackedParameter_t) == 108U,
               "Packed parameter size must remain stable");
_Static_assert(sizeof(ModifiyPackedCascadeTier_t) == 48U,
               "Packed cascade tier size must remain stable");
#endif

/* 策略区基址：沿用 meta 记录的有效地址（搬运后仍可定位）；
   无记录时为固件末端，即分配算法为策略预留区域的首地址。 */
static uint32_t modflash_base(void)
{
    uint32_t addr = BootMeta_StrategyAddr();

    return (addr != 0U) ? addr : BootMeta_ProgramEnd();
}

/* 策略槽可用容量 = 表区下界（策略预留区页末端）减策略区基址，
   预留容量覆盖最大镜像，镜像增长时不挤占开关角表。 */
static uint32_t modflash_slot_size(void)
{
    uint32_t base = modflash_base();
    uint32_t limit = BootMeta_TableLimit();

    return (limit > base) ? (limit - base) : 0U;
}

static uint32_t modflash_expected_size(const ModFlashHeader_t *h)
{
    uint32_t size = MODFLASH_HEADER_SIZE;
    size += (uint32_t)h->acc_count * sizeof(ModifiyPackedParameter_t) +
            (uint32_t)h->acc_tier_count * sizeof(ModifiyPackedCascadeTier_t);
    if (h->same_for_both == 0U) {
        size += (uint32_t)h->dec_count * sizeof(ModifiyPackedParameter_t) +
                (uint32_t)h->dec_tier_count * sizeof(ModifiyPackedCascadeTier_t);
    }
    return size;
}

static uint32_t modflash_crc_update(uint32_t crc, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 1UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
        }
    }
    return crc;
}

static bool modflash_header_valid(uint32_t slot, ModFlashHeader_t *out)
{
    uint32_t crc = 0xFFFFFFFFUL;
    memcpy(out, (const void *)slot, sizeof(*out));
    if (out->magic != MODFLASH_MAGIC || out->version != MODFLASH_VERSION ||
        out->same_for_both > 1U || out->image_size < MODFLASH_HEADER_SIZE ||
        out->image_size > modflash_slot_size() ||
        out->image_size != modflash_expected_size(out)) {
        return false;
    }
    if (out->acc_count == 0U || out->acc_count > MODIFIY_PARAMETER_CAPACITY ||
        out->dec_count == 0U || out->dec_count > MODIFIY_PARAMETER_CAPACITY ||
        out->acc_tier_count > MODIFIY_CASCADE_TIER_CAPACITY ||
        out->dec_tier_count > MODIFIY_CASCADE_TIER_CAPACITY) {
        return false;
    }
    if (out->same_for_both != 0U &&
        (out->acc_count != out->dec_count || out->acc_tier_count != out->dec_tier_count)) {
        return false;
    }
    crc = modflash_crc_update(crc, (const uint8_t *)out + 8U, 24U);
    crc = modflash_crc_update(crc, (const uint8_t *)(slot + MODFLASH_HEADER_SIZE),
                              out->image_size - MODFLASH_HEADER_SIZE);
    return (crc ^ 0xFFFFFFFFUL) == out->crc32;
}

/* 单槽：基址处头部有效即活动。 */
static bool modflash_active(ModFlashHeader_t *active_hdr)
{
    return modflash_header_valid(modflash_base(), active_hdr);
}

static uint32_t modflash_record_offset(const ModFlashHeader_t *h,
                                       bool deceleration, bool tier, uint16_t index)
{
    uint32_t offset = MODFLASH_HEADER_SIZE;
    uint32_t acc_param_bytes = (uint32_t)h->acc_count * sizeof(ModifiyPackedParameter_t);
    uint32_t acc_tier_bytes = (uint32_t)h->acc_tier_count * sizeof(ModifiyPackedCascadeTier_t);
    if (deceleration) {
        if (h->same_for_both != 0U) return 0xFFFFFFFFUL;
        offset += acc_param_bytes + acc_tier_bytes;
        return tier ? (offset + (uint32_t)h->dec_count * sizeof(ModifiyPackedParameter_t) +
                       (uint32_t)index * sizeof(ModifiyPackedCascadeTier_t))
                    : (offset + (uint32_t)index * sizeof(ModifiyPackedParameter_t));
    }
    return tier ? (offset + acc_param_bytes + (uint32_t)index * sizeof(ModifiyPackedCascadeTier_t))
                : (offset + (uint32_t)index * sizeof(ModifiyPackedParameter_t));
}

/* 策略区擦写：覆盖范围按页边界展开，允许任意字节起始地址。 */
static bool modflash_erase_pages(uint32_t start, uint32_t size)
{
    uint32_t page_size = (uint32_t)FLASH_PAGE_SIZE;
    uint32_t addr = start & ~(page_size - 1U);
    uint32_t end = (start + size + page_size - 1U) & ~(page_size - 1U);
    for (; addr < end; addr += page_size) {
        if (!FlashProgram_ErasePage(addr)) return false;
    }
    return true;
}

static bool modflash_write_bytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    return FlashProgram_WriteBytes(addr, data, len);
}

/* 策略镜像固定大小结构与打包记录使用静态暂存，避免占用调用栈。 */
static ModFlashHeader_t s_fs_active;
static ModFlashHeader_t s_fs_want;
static ModifiyPackedParameter_t s_fs_param;
static ModifiyPackedCascadeTier_t s_fs_tier;

/* 记录内容与头部字段逐项比对，完全相同时不执行擦写。 */
static bool modflash_content_equal(uint32_t slot, const ModFlashHeader_t *want)
{
    ModFlashHeader_t *cur = &s_fs_active;
    if (!modflash_header_valid(slot, cur)) return false;
    if (cur->version != want->version || cur->acc_count != want->acc_count ||
        cur->acc_tier_count != want->acc_tier_count || cur->dec_count != want->dec_count ||
        cur->dec_tier_count != want->dec_tier_count ||
        cur->same_for_both != want->same_for_both || cur->image_size != want->image_size) {
        return false;
    }
    for (uint16_t idx = 0U; idx < want->acc_count; ++idx) {
        if (!Modifiy_ExportPackedRecord(false, false, idx, &s_fs_param) ||
            memcmp((const void *)(slot + modflash_record_offset(want, false, false, idx)),
                   (const uint8_t *)&s_fs_param, sizeof(s_fs_param)) != 0) {
            return false;
        }
    }
    for (uint16_t idx = 0U; idx < want->acc_tier_count; ++idx) {
        if (!Modifiy_ExportPackedRecord(false, true, idx, &s_fs_tier) ||
            memcmp((const void *)(slot + modflash_record_offset(want, false, true, idx)),
                   (const uint8_t *)&s_fs_tier, sizeof(s_fs_tier)) != 0) {
            return false;
        }
    }
    if (want->same_for_both == 0U) {
        for (uint16_t idx = 0U; idx < want->dec_count; ++idx) {
            if (!Modifiy_ExportPackedRecord(true, false, idx, &s_fs_param) ||
                memcmp((const void *)(slot + modflash_record_offset(want, true, false, idx)),
                       (const uint8_t *)&s_fs_param, sizeof(s_fs_param)) != 0) {
                return false;
            }
        }
        for (uint16_t idx = 0U; idx < want->dec_tier_count; ++idx) {
            if (!Modifiy_ExportPackedRecord(true, true, idx, &s_fs_tier) ||
                memcmp((const void *)(slot + modflash_record_offset(want, true, true, idx)),
                       (const uint8_t *)&s_fs_tier, sizeof(s_fs_tier)) != 0) {
                return false;
            }
        }
    }
    return true;
}

bool ModifiyFlash_Init(void)
{
    ModFlashHeader_t h;
    uint32_t slot;
    uint32_t crc;
    uint16_t total, idx = 0U;

    if (!modflash_active(&h)) return false;
    slot = modflash_base();
    if (!Modifiy_BeginPackedFlashLoad(h.acc_count, h.acc_tier_count,
                                      h.dec_count, h.dec_tier_count,
                                      h.same_for_both != 0U)) {
        return false;
    }
    total = (uint16_t)(h.acc_count + h.acc_tier_count +
                       ((h.same_for_both != 0U) ? 0U : (h.dec_count + h.dec_tier_count)));
    crc = 0xFFFFFFFFUL;
    crc = modflash_crc_update(crc, (const uint8_t *)slot + 8U, 24U);
    crc = modflash_crc_update(crc, (const uint8_t *)slot + MODFLASH_HEADER_SIZE,
                              h.image_size - MODFLASH_HEADER_SIZE);
    if ((crc ^ 0xFFFFFFFFUL) != h.crc32) {
        Modifiy_Reset();
        return false;
    }
    for (uint16_t i = 0U; i < h.acc_count; ++i, ++idx) {
        if (!Modifiy_PushPackedFlashRecord(false, false, i,
                (const void *)(slot + modflash_record_offset(&h, false, false, i)))) {
            Modifiy_Reset();
            return false;
        }
    }
    for (uint16_t i = 0U; i < h.acc_tier_count; ++i, ++idx) {
        if (!Modifiy_PushPackedFlashRecord(false, true, i,
                (const void *)(slot + modflash_record_offset(&h, false, true, i)))) {
            Modifiy_Reset();
            return false;
        }
    }
    if (h.same_for_both == 0U) {
        for (uint16_t i = 0U; i < h.dec_count; ++i, ++idx) {
            if (!Modifiy_PushPackedFlashRecord(true, false, i,
                    (const void *)(slot + modflash_record_offset(&h, true, false, i)))) {
                Modifiy_Reset();
                return false;
            }
        }
        for (uint16_t i = 0U; i < h.dec_tier_count; ++i, ++idx) {
            if (!Modifiy_PushPackedFlashRecord(true, true, i,
                    (const void *)(slot + modflash_record_offset(&h, true, true, i)))) {
                Modifiy_Reset();
                return false;
            }
        }
    }
    if (idx != total || !Modifiy_EndPackedFlashLoad()) {
        Modifiy_Reset();
        return false;
    }
    return true;
}

bool ModifiyFlash_Save(void)
{
    ModFlashHeader_t *want = &s_fs_want;
    ModFlashHeader_t *active_hdr = &s_fs_active;
    uint16_t acc_count, acc_tier_count, dec_count, dec_tier_count;
    bool same;
    bool has_active;
    uint32_t slot, crc;
    uint32_t magic = MODFLASH_MAGIC;

    Modifiy_GetAccelerationParameters(&acc_count);
    Modifiy_GetAccelerationCascadeTiers(&acc_tier_count);
    Modifiy_GetDecelerationParameters(&dec_count);
    Modifiy_GetDecelerationCascadeTiers(&dec_tier_count);
    same = Modifiy_AreAccelerationDecelerationSame();

    memset(want, 0, sizeof(*want));
    want->version = MODFLASH_VERSION;
    want->acc_count = acc_count;
    want->acc_tier_count = acc_tier_count;
    want->dec_count = dec_count;
    want->dec_tier_count = dec_tier_count;
    want->same_for_both = same ? 1U : 0U;
    want->image_size = modflash_expected_size(want);
    slot = modflash_base();
    /* 槽容量已扣除策略预留区与开关角表区，容量检查同时阻止覆盖表区。 */
    if (want->image_size > modflash_slot_size()) return false;

    has_active = modflash_active(active_hdr);
    if (has_active && active_hdr->image_size == want->image_size &&
        modflash_content_equal(slot, want)) return true;
    if (has_active) {
        want->seq = (uint16_t)(active_hdr->seq + 1U);
        if (want->seq == 0U) want->seq = 1U;
    } else {
        want->seq = 1U;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) return false;

    /* 擦除范围覆盖新旧镜像较大者，避免旧镜像尾页残留。 */
    {
        uint32_t erase_size = want->image_size;
        if (has_active && active_hdr->image_size > erase_size) {
            erase_size = active_hdr->image_size;
        }
        if (!modflash_erase_pages(slot, erase_size)) {
            (void)HAL_FLASH_Lock();
            return false;
        }
    }

    crc = 0xFFFFFFFFUL;
    crc = modflash_crc_update(crc, (const uint8_t *)&want->version, 24U);
    for (uint16_t i = 0U; i < want->acc_count; ++i) {
        uint32_t offset = modflash_record_offset(want, false, false, i);
        if (!Modifiy_ExportPackedRecord(false, false, i, &s_fs_param) ||
            !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_param,
                                  sizeof(s_fs_param))) {
            (void)HAL_FLASH_Lock();
            return false;
        }
        crc = modflash_crc_update(crc, (const uint8_t *)&s_fs_param, sizeof(s_fs_param));
    }
    for (uint16_t i = 0U; i < want->acc_tier_count; ++i) {
        uint32_t offset = modflash_record_offset(want, false, true, i);
        if (!Modifiy_ExportPackedRecord(false, true, i, &s_fs_tier) ||
            !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_tier,
                                  sizeof(s_fs_tier))) {
            (void)HAL_FLASH_Lock();
            return false;
        }
        crc = modflash_crc_update(crc, (const uint8_t *)&s_fs_tier, sizeof(s_fs_tier));
    }
    if (want->same_for_both == 0U) {
        for (uint16_t i = 0U; i < want->dec_count; ++i) {
            uint32_t offset = modflash_record_offset(want, true, false, i);
            if (!Modifiy_ExportPackedRecord(true, false, i, &s_fs_param) ||
                !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_param,
                                      sizeof(s_fs_param))) {
                (void)HAL_FLASH_Lock();
                return false;
            }
            crc = modflash_crc_update(crc, (const uint8_t *)&s_fs_param, sizeof(s_fs_param));
        }
        for (uint16_t i = 0U; i < want->dec_tier_count; ++i) {
            uint32_t offset = modflash_record_offset(want, true, true, i);
            if (!Modifiy_ExportPackedRecord(true, true, i, &s_fs_tier) ||
                !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_tier,
                                      sizeof(s_fs_tier))) {
                (void)HAL_FLASH_Lock();
                return false;
            }
            crc = modflash_crc_update(crc, (const uint8_t *)&s_fs_tier, sizeof(s_fs_tier));
        }
    }
    want->crc32 = crc ^ 0xFFFFFFFFUL;
    {
        bool ok = modflash_write_bytes(slot + 8U, (const uint8_t *)&want->version, 24U) &&
                  modflash_write_bytes(slot + 4U, (const uint8_t *)&want->crc32, 4U) &&
                  modflash_write_bytes(slot, (const uint8_t *)&magic, 4U);
        (void)HAL_FLASH_Lock();
        if (!ok) return false;
    }
    /* meta 记录策略区位置与校验值，掉电后据此定位；失败时策略视为丢失。 */
    if (!BootMeta_WriteStrategy(slot, want->image_size, want->crc32)) return false;
    {
        uint16_t seq = want->seq;
        return modflash_header_valid(slot, active_hdr) && active_hdr->seq == seq;
    }
}

bool ModifiyFlash_Erase(void)
{
    ModFlashHeader_t *h = &s_fs_active;
    uint32_t base = modflash_base();
    uint32_t size;
    bool has_active = modflash_active(h);

    /* 无活动镜像时只擦策略预留区，绝不波及已分配的开关角表。 */
    size = has_active ? h->image_size : BOOT_STRATEGY_RESERVE_BYTES;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    {
        bool ok = modflash_erase_pages(base, size);
        (void)HAL_FLASH_Lock();
        if (!ok) return false;
    }
    return BootMeta_WriteStrategy(0U, 0U, 0U);
}

uint32_t ModifiyFlash_ImageSize(void)
{
    ModFlashHeader_t h;
    if (!modflash_active(&h)) return 0U;
    return h.image_size;
}

/* 按当前参数配置计算策略镜像所需字节数，不执行 Flash 操作。 */
uint32_t ModifiyFlash_NeededSize(void)
{
    ModFlashHeader_t want;
    uint16_t acc_count, acc_tier_count, dec_count, dec_tier_count;

    Modifiy_GetAccelerationParameters(&acc_count);
    Modifiy_GetAccelerationCascadeTiers(&acc_tier_count);
    Modifiy_GetDecelerationParameters(&dec_count);
    Modifiy_GetDecelerationCascadeTiers(&dec_tier_count);

    memset(&want, 0, sizeof(want));
    want.version = MODFLASH_VERSION;
    want.acc_count = acc_count;
    want.acc_tier_count = acc_tier_count;
    want.dec_count = dec_count;
    want.dec_tier_count = dec_tier_count;
    want.same_for_both = Modifiy_AreAccelerationDecelerationSame() ? 1U : 0U;
    return modflash_expected_size(&want);
}

uint32_t ModifiyFlash_SlotSize(void)
{
    return modflash_slot_size();
}

void ModifiyFlash_Info(uint8_t *valid, uint16_t *seq, uint32_t *size, uint32_t *crc32)
{
    ModFlashHeader_t h;
    if (!modflash_active(&h)) {
        if (valid) *valid = 0U;
        if (seq) *seq = 0U;
        if (size) *size = 0U;
        if (crc32) *crc32 = 0U;
        return;
    }
    if (valid) *valid = 1U;
    if (seq) *seq = h.seq;
    if (size) *size = h.image_size;
    if (crc32) *crc32 = h.crc32;
}

bool ModifiyFlash_ReadBytes(uint32_t offset, uint8_t *dst, uint32_t len)
{
    ModFlashHeader_t h;
    if (!modflash_active(&h) || dst == NULL || len == 0U ||
        offset > h.image_size || len > h.image_size - offset) {
        return false;
    }
    memcpy(dst, (const void *)(modflash_base() + offset), len);
    return true;
}