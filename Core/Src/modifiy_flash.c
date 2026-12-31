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
#include "app_switchangle.h"
#include "boot_meta.h"
#include "flash_program.h"
#include "main.h"
#include "stm32f1xx_hal.h"
#include <stddef.h>
#include <string.h>
#include <stdint.h>

/* bank 名称区每条记录固定字节数，与 SWA_NAME_LEN 一致。 */
#define MODFLASH_NAME_LEN 16U

typedef struct
{
    uint16_t seq;
    uint16_t acc_count;
    uint16_t acc_tier_count;
    uint16_t dec_count;
    uint16_t dec_tier_count;
    uint16_t same_for_both;
    uint32_t image_size;
} ModFlashHeader_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(ModFlashHeader_t) == MODFLASH_HEADER_SIZE,
               "ModFlashHeader_t size must remain stable");
_Static_assert(sizeof(ModifiyPackedParameter_t) == 68U,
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

/* 基础镜像字节数：头 + 打包参数/级联记录（不含 bank 名称区）。 */
static uint32_t modflash_base_size(const ModFlashHeader_t *h)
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

/* bank 名称区记录数：每个参数段与级联段各一条。 */
static uint32_t modflash_name_count(const ModFlashHeader_t *h)
{
    uint32_t count = (uint32_t)h->acc_count + (uint32_t)h->acc_tier_count;
    if (h->same_for_both == 0U) {
        count += (uint32_t)h->dec_count + (uint32_t)h->dec_tier_count;
    }
    return count;
}

/* 镜像总字节数（含 bank 名称区）。 */
static uint32_t modflash_expected_size(const ModFlashHeader_t *h)
{
    return modflash_base_size(h) + modflash_name_count(h) * MODFLASH_NAME_LEN;
}

/* 镜像是否携带 bank 名称区：新镜像等于总大小，旧镜像只有基础区。 */
static bool modflash_has_names(const ModFlashHeader_t *h)
{
    return h->image_size == modflash_expected_size(h);
}

/* 某条名称记录在名称区内的序号：加速参数、加速级联、减速参数、减速级联。 */
static uint32_t modflash_name_index(const ModFlashHeader_t *h,
                                    bool deceleration, bool tier, uint16_t index)
{
    if (!deceleration) {
        return tier ? ((uint32_t)h->acc_count + index) : (uint32_t)index;
    }
    {
        uint32_t base = (uint32_t)h->acc_count + h->acc_tier_count;
        return base + (tier ? ((uint32_t)h->dec_count + index) : (uint32_t)index);
    }
}

/* 开关角段引用的表名：仅开关角调制且指定具体表时写入，其余留空。 */
static void modflash_bank_name(ModMode_t mode, uint16_t bank,
                               char out[MODFLASH_NAME_LEN])
{
    const char *name = NULL;

    memset(out, 0, MODFLASH_NAME_LEN);
    if (mode != MOD_Switchangle || bank == MODIFIY_SWITCHANGLE_AUTO_BANK) return;
    if (bank < SWITCHANGLE_COMPUTED_COUNT) {
        name = SwitchAngle_ComputedBankName(bank);
    } else if (bank >= SWITCHANGLE_DYNAMIC_BASE) {
        name = SwitchAngle_DynamicBankName((uint16_t)(bank - SWITCHANGLE_DYNAMIC_BASE));
    }
    if (name != NULL) strncpy(out, name, MODFLASH_NAME_LEN - 1U);
}

static bool modflash_header_valid(uint32_t slot, ModFlashHeader_t *out)
{
    uint32_t base_size;

    memcpy(out, (const void *)slot, sizeof(*out));
    if (out->same_for_both > 1U || out->image_size < MODFLASH_HEADER_SIZE ||
        out->image_size > modflash_slot_size()) {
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
    /* 接受旧镜像（仅基础区）与带 bank 名称区的新镜像。 */
    base_size = modflash_base_size(out);
    if (out->image_size != base_size &&
        out->image_size != modflash_expected_size(out)) {
        return false;
    }
    return true;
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

/* 生成第 n 条名称记录对应的表名；条目顺序与头部计数一致。 */
static bool modflash_name_at(const ModFlashHeader_t *h, uint32_t n,
                             char out[MODFLASH_NAME_LEN])
{
    uint16_t ac = 0U, atc = 0U, dc = 0U, dtc = 0U;
    const ModifiyParameter_t *ap;
    const ModifiyCascadeTier_t *at;
    uint32_t off = n;

    memset(out, 0, MODFLASH_NAME_LEN);
    ap = Modifiy_GetAccelerationParameters(&ac);
    at = Modifiy_GetAccelerationCascadeTiers(&atc);
    if (off < h->acc_count) {
        if (off >= ac) return false;
        modflash_bank_name(ap[off].mode, ap[off].switchangle_bank, out);
        return true;
    }
    off -= h->acc_count;
    if (off < h->acc_tier_count) {
        if (off >= atc) return false;
        modflash_bank_name(at[off].mode, at[off].switchangle_bank, out);
        return true;
    }
    off -= h->acc_tier_count;
    if (h->same_for_both != 0U) return false;
    if (off < h->dec_count) {
        const ModifiyParameter_t *dp = Modifiy_GetDecelerationParameters(&dc);
        if (off >= dc) return false;
        modflash_bank_name(dp[off].mode, dp[off].switchangle_bank, out);
        return true;
    }
    off -= h->dec_count;
    {
        const ModifiyCascadeTier_t *dt = Modifiy_GetDecelerationCascadeTiers(&dtc);
        if (off >= h->dec_tier_count || off >= dtc) return false;
        modflash_bank_name(dt[off].mode, dt[off].switchangle_bank, out);
        return true;
    }
}

/* 名称区与当前参数所引用的表名逐条比对（含尾部零填充）。 */
static bool modflash_names_equal(uint32_t slot, const ModFlashHeader_t *h)
{
    uint32_t base = modflash_base_size(h);
    uint32_t count = modflash_name_count(h);
    char want[MODFLASH_NAME_LEN], have[MODFLASH_NAME_LEN];

    for (uint32_t n = 0U; n < count; ++n) {
        if (!modflash_name_at(h, n, want)) return false;
        memcpy(have, (const void *)(slot + base + n * MODFLASH_NAME_LEN),
               MODFLASH_NAME_LEN);
        if (memcmp(want, have, MODFLASH_NAME_LEN) != 0) return false;
    }
    return true;
}

/* 写入名称区，记录每个开关角段当前引用的表名。 */
static bool modflash_write_names(uint32_t slot, const ModFlashHeader_t *h)
{
    uint32_t base = modflash_base_size(h);
    uint32_t count = modflash_name_count(h);
    char name[MODFLASH_NAME_LEN];

    for (uint32_t n = 0U; n < count; ++n) {
        if (!modflash_name_at(h, n, name)) return false;
        if (!modflash_write_bytes(slot + base + n * MODFLASH_NAME_LEN,
                                  (const uint8_t *)name, MODFLASH_NAME_LEN)) {
            return false;
        }
    }
    return true;
}

/* 策略镜像固定大小结构与打包记录使用静态暂存，避免占用调用栈。 */
static ModFlashHeader_t s_fs_active;
static ModFlashHeader_t s_fs_want;
static ModifiyPackedParameter_t s_fs_param;
static ModifiyPackedCascadeTier_t s_fs_tier;

/* 表丢失降级记录：一次加载期间累积，供上位机查询并在对应段提示。 */
#define MODFLASH_LOST_MAX 16U
static ModFlashLostEntry_t s_fs_lost[MODFLASH_LOST_MAX];
static uint16_t s_fs_lost_count;

static void modflash_lost_record(bool deceleration, bool tier,
                                 uint16_t index, const char *name)
{
    ModFlashLostEntry_t *e;

    if (s_fs_lost_count >= MODFLASH_LOST_MAX) return;
    e = &s_fs_lost[s_fs_lost_count++];
    e->deceleration = deceleration ? 1U : 0U;
    e->tier = tier ? 1U : 0U;
    e->index = index;
    memset(e->name, 0, sizeof(e->name));
    strncpy(e->name, name, sizeof(e->name) - 1U);
}

/* 记录内容与头部字段逐项比对，完全相同时不执行擦写。 */
static bool modflash_content_equal(uint32_t slot, const ModFlashHeader_t *want)
{
    ModFlashHeader_t *cur = &s_fs_active;
    if (!modflash_header_valid(slot, cur)) return false;
    if (cur->acc_count != want->acc_count ||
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
    /* 带名称区的镜像还须逐段比对引用表名。 */
    if (modflash_has_names(want) && !modflash_names_equal(slot, want)) return false;
    return true;
}

/* 把打包参数记录降级为 ASYNC 固定载波 1000 Hz（0.1 Hz 单位 10000）。
   保留波形、调制比与 HFI 等其余字段，仅切模式、关自动/随机载波并设固定载波。 */
static void modflash_demote_param(ModifiyPackedParameter_t *rec)
{
    rec->control = (uint8_t)((rec->control & 0xF8U) | (uint8_t)MOD_ASYN);
    rec->flags = (uint8_t)(rec->flags & (uint8_t)~0x03U);
    rec->carrier_start_x10 = 10000U;
    rec->carrier_end_x10 = 10000U;
    if (rec->carrier_slope_exp_x1000 == 0U) rec->carrier_slope_exp_x1000 = 1000U;
    rec->mode_specific_value = 0U;
}

static void modflash_demote_tier(ModifiyPackedCascadeTier_t *rec)
{
    rec->control = (uint8_t)((rec->control & 0xF8U) | (uint8_t)MOD_ASYN);
    rec->flags = (uint8_t)(rec->flags & (uint8_t)~0x03U);
    rec->carrier_start_x10 = 10000U;
    rec->carrier_end_x10 = 10000U;
    if (rec->carrier_slope_exp_x1000 == 0U) rec->carrier_slope_exp_x1000 = 1000U;
    rec->sync_ratio = 1U;
    rec->switchangle_bank = MODIFIY_SWITCHANGLE_AUTO_BANK;
}

/* 加载时校验开关角段引用的表：
   - 名称区记录了表名且目录中仍存在：按名称恢复绑定（删除其它表导致 ID 重排时修正）；
   - 名称找不到或旧镜像的 bank ID 越界：该段改为 ASYNC 固定 1000 Hz。
   changed 在记录被修改时置 true，供加载完成后回写策略槽。 */
static void modflash_fix_record(const ModFlashHeader_t *h, bool has_names,
                                uint32_t slot, bool deceleration, bool tier,
                                uint16_t index, void *record, bool *changed)
{
    char saved[MODFLASH_NAME_LEN];
    uint16_t mode_field, bank;
    uint16_t resolved = 0U;

    if (tier) {
        mode_field = (uint16_t)(((ModifiyPackedCascadeTier_t *)record)->control & 0x07U);
        bank = ((ModifiyPackedCascadeTier_t *)record)->switchangle_bank;
    } else {
        mode_field = (uint16_t)(((ModifiyPackedParameter_t *)record)->control & 0x07U);
        bank = ((ModifiyPackedParameter_t *)record)->mode_specific_value;
    }
    if (mode_field != (uint16_t)MOD_Switchangle ||
        bank == MODIFIY_SWITCHANGLE_AUTO_BANK) return;

    if (has_names) {
        uint32_t offset = modflash_base_size(h) +
            modflash_name_index(h, deceleration, tier, index) * MODFLASH_NAME_LEN;
        memcpy(saved, (const void *)(slot + offset), MODFLASH_NAME_LEN);
        saved[MODFLASH_NAME_LEN - 1U] = '\0';
        if (saved[0] != '\0') {
            if (SwitchAngle_BankByName(saved, &resolved)) {
                if (resolved != bank) {
                    if (tier) {
                        ((ModifiyPackedCascadeTier_t *)record)->switchangle_bank = resolved;
                    } else {
                        ((ModifiyPackedParameter_t *)record)->mode_specific_value = resolved;
                    }
                    *changed = true;
                }
                return;
            }
            /* 目录中找不到原表：该表已被删除，本段降级为 ASYNC 固定 1000 Hz，
               并记录位置与表名，供上位机在对应段提示开关角表丢失。 */
            modflash_lost_record(deceleration, tier, index, saved);
        } else if (bank < SWITCHANGLE_TOTAL ||
                   bank < SWITCHANGLE_DYNAMIC_BASE + SwitchAngle_DynamicBankCount()) {
            /* 名称区为空（计算型策略或历史记录）且 ID 仍有效：保留原绑定。 */
            return;
        }
    } else if (bank < SWITCHANGLE_TOTAL ||
               bank < SWITCHANGLE_DYNAMIC_BASE + SwitchAngle_DynamicBankCount()) {
        /* 旧镜像无名称区：ID 在合法范围内即保留，越界才降级。 */
        return;
    }

    if (tier) modflash_demote_tier((ModifiyPackedCascadeTier_t *)record);
    else modflash_demote_param((ModifiyPackedParameter_t *)record);
    *changed = true;
}

bool ModifiyFlash_Init(void)
{
    ModFlashHeader_t h;
    uint32_t slot;
    uint16_t total, idx = 0U;
    bool has_names, changed = false;

    /* 每次加载重新统计降级条目；旧记录不代表当前目录状态。 */
    s_fs_lost_count = 0U;
    if (!modflash_active(&h)) return false;
    slot = modflash_base();
    has_names = modflash_has_names(&h);
    if (!Modifiy_BeginPackedFlashLoad(h.acc_count, h.acc_tier_count,
                                      h.dec_count, h.dec_tier_count,
                                      h.same_for_both != 0U)) {
        return false;
    }
    total = (uint16_t)(h.acc_count + h.acc_tier_count +
                       ((h.same_for_both != 0U) ? 0U : (h.dec_count + h.dec_tier_count)));
    for (uint16_t i = 0U; i < h.acc_count; ++i, ++idx) {
        ModifiyPackedParameter_t rec;
        memcpy(&rec, (const void *)(slot + modflash_record_offset(&h, false, false, i)),
               sizeof(rec));
        modflash_fix_record(&h, has_names, slot, false, false, i, &rec, &changed);
        if (!Modifiy_PushPackedFlashRecord(false, false, i, &rec)) {
            Modifiy_Reset();
            return false;
        }
    }
    for (uint16_t i = 0U; i < h.acc_tier_count; ++i, ++idx) {
        ModifiyPackedCascadeTier_t rec;
        memcpy(&rec, (const void *)(slot + modflash_record_offset(&h, false, true, i)),
               sizeof(rec));
        modflash_fix_record(&h, has_names, slot, false, true, i, &rec, &changed);
        if (!Modifiy_PushPackedFlashRecord(false, true, i, &rec)) {
            Modifiy_Reset();
            return false;
        }
    }
    if (h.same_for_both == 0U) {
        for (uint16_t i = 0U; i < h.dec_count; ++i, ++idx) {
            ModifiyPackedParameter_t rec;
            memcpy(&rec, (const void *)(slot + modflash_record_offset(&h, true, false, i)),
                   sizeof(rec));
            modflash_fix_record(&h, has_names, slot, true, false, i, &rec, &changed);
            if (!Modifiy_PushPackedFlashRecord(true, false, i, &rec)) {
                Modifiy_Reset();
                return false;
            }
        }
        for (uint16_t i = 0U; i < h.dec_tier_count; ++i, ++idx) {
            ModifiyPackedCascadeTier_t rec;
            memcpy(&rec, (const void *)(slot + modflash_record_offset(&h, true, true, i)),
                   sizeof(rec));
            modflash_fix_record(&h, has_names, slot, true, true, i, &rec, &changed);
            if (!Modifiy_PushPackedFlashRecord(true, true, i, &rec)) {
                Modifiy_Reset();
                return false;
            }
        }
    }
    if (idx != total || !Modifiy_EndPackedFlashLoad()) {
        Modifiy_Reset();
        return false;
    }
    /* 绑定修正或降级结果写回策略槽（新镜像同时建立名称区），保证下次上电一致。 */
    if (changed) (void)ModifiyFlash_Save();
    return true;
}

bool ModifiyFlash_Save(void)
{
    ModFlashHeader_t *want = &s_fs_want;
    ModFlashHeader_t *active_hdr = &s_fs_active;
    uint16_t acc_count, acc_tier_count, dec_count, dec_tier_count;
    bool same;
    bool has_active;
    uint32_t slot;

    Modifiy_GetAccelerationParameters(&acc_count);
    Modifiy_GetAccelerationCascadeTiers(&acc_tier_count);
    Modifiy_GetDecelerationParameters(&dec_count);
    Modifiy_GetDecelerationCascadeTiers(&dec_tier_count);
    same = Modifiy_AreAccelerationDecelerationSame();

    memset(want, 0, sizeof(*want));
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

    for (uint16_t i = 0U; i < want->acc_count; ++i) {
        uint32_t offset = modflash_record_offset(want, false, false, i);
        if (!Modifiy_ExportPackedRecord(false, false, i, &s_fs_param) ||
            !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_param,
                                  sizeof(s_fs_param))) {
            (void)HAL_FLASH_Lock();
            return false;
        }
    }
    for (uint16_t i = 0U; i < want->acc_tier_count; ++i) {
        uint32_t offset = modflash_record_offset(want, false, true, i);
        if (!Modifiy_ExportPackedRecord(false, true, i, &s_fs_tier) ||
            !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_tier,
                                  sizeof(s_fs_tier))) {
            (void)HAL_FLASH_Lock();
            return false;
        }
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
        }
        for (uint16_t i = 0U; i < want->dec_tier_count; ++i) {
            uint32_t offset = modflash_record_offset(want, true, true, i);
            if (!Modifiy_ExportPackedRecord(true, true, i, &s_fs_tier) ||
                !modflash_write_bytes(slot + offset, (const uint8_t *)&s_fs_tier,
                                      sizeof(s_fs_tier))) {
                (void)HAL_FLASH_Lock();
                return false;
            }
        }
    }
    /* bank 名称区：记录各开关角段引用的表名，供目录重排/删表后恢复或降级。 */
    if (!modflash_write_names(slot, want)) {
        (void)HAL_FLASH_Lock();
        return false;
    }
    /* 记录写入完成后再落头部，避免半写镜像被当作有效加载。 */
    {
        bool ok = modflash_write_bytes(slot, (const uint8_t *)want, sizeof(*want));
        (void)HAL_FLASH_Lock();
        if (!ok) return false;
    }
    /* meta 记录策略区位置与字节数，掉电后据此定位；失败时策略视为丢失。 */
    if (!BootMeta_WriteStrategy(slot, want->image_size, 0U)) return false;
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

void ModifiyFlash_Info(uint8_t *valid, uint16_t *seq, uint32_t *size)
{
    ModFlashHeader_t h;
    if (!modflash_active(&h)) {
        if (valid) *valid = 0U;
        if (seq) *seq = 0U;
        if (size) *size = 0U;
        return;
    }
    if (valid) *valid = 1U;
    if (seq) *seq = h.seq;
    if (size) *size = h.image_size;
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

uint16_t ModifiyFlash_GetLostEntries(const ModFlashLostEntry_t **entries)
{
    if (entries != NULL) *entries = s_fs_lost;
    return s_fs_lost_count;
}