/* 内嵌开关角表与 meta 固件记录的上电供给实现。
 *
 * 固件镜像内嵌的开关角表在启动时由本模块放置到开关角表区：
 * 存放地址由紧凑排布算法规划（4 字节对齐、不填充页尾），
 * 按页事务擦写，保证同页多张表的数据完整。
 */
#include "swa_provision.h"
#include "embedded_swa_tables.h"
#include "boot_meta.h"
#include "flash_program.h"
#include "swa_catalog.h"
#include "wave_capture.h"
#include "stm32f1xx_hal.h"
#include <string.h>

/* 固件镜像加载区末端（链接脚本 PROVIDE 符号），用于取实际镜像尺寸。 */
extern uint32_t __data_source_end;

/* 表镜像写入：偶数长度直接写，奇数长度尾部半字补 0xFF。 */
static bool swa_prov_write_blob(uint32_t addr, const uint8_t *blob, uint32_t size)
{
    if ((size & 1U) == 0U) return FlashProgram_WriteBytes(addr, blob, size);
    if (size == 1U) {
        return FlashProgram_WriteHalfword(addr, (uint16_t)blob[0] | 0xFF00U);
    }
    if (!FlashProgram_WriteBytes(addr, blob, size - 1U)) return false;
    return FlashProgram_WriteHalfword(addr + size - 1U,
                                      (uint16_t)blob[size - 1U] | 0xFF00U);
}

static uint32_t swa_prov_align_up(uint32_t value, uint32_t alignment)
{
    return (value + alignment - 1U) & ~(alignment - 1U);
}

static bool swa_prov_pages_hit(uint32_t a_first, uint32_t a_end,
                               uint32_t b_first, uint32_t b_end)
{
    return (a_first < b_end) && (b_first < a_end);
}

static void swa_prov_iwdg_kick(void)
{
    IWDG->KR = 0xAAAAU;
}

/* 固件镜像实际字节数：.data 加载区末端减固件头基址。 */
static uint32_t swa_prov_fw_size(void)
{
    return (uint32_t)&__data_source_end - BootMeta_AppBase();
}

static uint32_t swa_prov_fw_crc32(uint32_t size)
{
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *p = (const uint8_t *)BootMeta_AppBase();

    for (uint32_t i = 0U; i < size; ++i) {
        crc = SwaCatalog_Crc32Update(crc, p[i]);
    }
    return crc ^ 0xFFFFFFFFUL;
}

/* meta 固件记录与运行镜像不一致时按实际尺寸与 CRC 修复。 */
static bool swa_prov_meta_repair(void)
{
    BootMeta_t meta;
    uint32_t size = swa_prov_fw_size();

    BootMeta_Read(&meta);
    if (meta.fw_size == size && BootMeta_FirmwareValid(&meta)) return true;
    return BootMeta_WriteFirmware(size, swa_prov_fw_crc32(size),
                                  BootMeta_PageCrcOk(&meta) ? meta.version : 0U);
}

static bool swa_prov_name_in_embedded(const char *name)
{
    for (uint16_t i = 0U; i < embedded_swa_table_count; ++i) {
        if (strncmp(embedded_swa_tables[i].name, name, SWA_NAME_LEN) == 0) return true;
    }
    return false;
}

static void swa_prov_read_entry(uint16_t idx, SwaCatEntry_t *out)
{
    memcpy(out, (const void *)(BootMeta_CatPage() + sizeof(SwaCatHeader_t) +
                               (size_t)idx * sizeof(SwaCatEntry_t)),
           sizeof(*out));
}

/* 按 4 字节对齐顺序排列内嵌表，返回紧凑区末端地址。 */
static uint32_t swa_prov_compact_addrs(uint32_t lo, uint32_t *addrs)
{
    uint32_t cursor = swa_prov_align_up(lo, 4U);

    for (uint16_t i = 0U; i < embedded_swa_table_count; ++i) {
        addrs[i] = cursor;
        cursor += embedded_swa_tables[i].size;
    }
    return cursor;
}

/* 用户表与紧凑区共享擦除页时，按 4 字节逐字复制到紧凑区以上的空闲页。 */
static bool swa_prov_relocate_user(uint32_t page, uint32_t compact_hi,
                                   uint32_t hi, const SwaCatEntry_t *old,
                                   uint16_t old_count,
                                   const SwaCatEntry_t *live, uint16_t live_count,
                                   SwaCatEntry_t *out)
{
    uint32_t cand = swa_prov_align_up(compact_hi, page);

    while (cand + old->size <= hi) {
        uint32_t c_first = cand & ~(page - 1U);
        uint32_t c_end = swa_prov_align_up(cand + old->size, page);
        uint32_t skip_to = cand;
        bool clash = false;

        for (uint16_t i = 0U; i < live_count; ++i) {
            uint32_t e_first = live[i].addr & ~(page - 1U);
            uint32_t e_end = swa_prov_align_up(live[i].addr + live[i].size, page);
            if (swa_prov_pages_hit(c_first, c_end, e_first, e_end)) {
                clash = true;
                if (e_end > skip_to) skip_to = e_end;
            }
        }
        for (uint16_t i = 0U; i < old_count; ++i) {
            SwaCatEntry_t e;
            uint32_t e_first, e_end;

            swa_prov_read_entry(i, &e);
            if (e.size == 0U || swa_prov_name_in_embedded(e.name) ||
                strncmp(e.name, old->name, SWA_NAME_LEN) == 0) continue;
            e_first = e.addr & ~(page - 1U);
            e_end = swa_prov_align_up(e.addr + e.size, page);
            if (swa_prov_pages_hit(c_first, c_end, e_first, e_end)) {
                clash = true;
                if (e_end > skip_to) skip_to = e_end;
            }
        }
        if (!clash) break;
        cand = skip_to;
    }
    if (cand + old->size > hi) return false;

    {
        uint32_t first = cand & ~(page - 1U);
        uint32_t last = swa_prov_align_up(cand + old->size, page);
        for (uint32_t p = first; p < last; p += page) {
            swa_prov_iwdg_kick();
            if (!FlashProgram_ErasePage(p)) return false;
        }
    }
    for (uint32_t off = 0U; off < old->size; off += 4U) {
        uint32_t remain = old->size - off;
        uint32_t word = 0xFFFFFFFFUL;
        uint32_t dst = cand + off;

        if (remain >= 4U) {
            word = *(const volatile uint32_t *)(old->addr + off);
        } else {
            for (uint32_t k = 0U; k < remain; ++k) {
                ((uint8_t *)&word)[k] = *(const volatile uint8_t *)(old->addr + off + k);
            }
        }
        if (!FlashProgram_WriteHalfword(dst, (uint16_t)word) ||
            !FlashProgram_WriteHalfword(dst + 2U, (uint16_t)(word >> 16))) {
            return false;
        }
    }
    if (SwaCatalog_TableCrc32(cand, old->size) != old->crc32) return false;
    *out = *old;
    out->addr = cand;
    return true;
}

/* 按页事务提交：擦除一页后写入该页内所有 present 内嵌表的片段，再逐表回读校验。
 * present 为 0 的内嵌表已被用户删除，不写入也不校验，其地址保持擦除态。 */
static bool swa_prov_commit(uint32_t page, uint32_t first, uint32_t last,
                            const uint32_t *addrs, const uint8_t *present)
{
    for (uint32_t p = first; p < last; p += page) {
        uint32_t p_end = p + page;

        swa_prov_iwdg_kick();
        if (!FlashProgram_ErasePage(p)) return false;
        for (uint16_t i = 0U; i < embedded_swa_table_count; ++i) {
            const EmbeddedSwaTable_t *t = &embedded_swa_tables[i];
            uint32_t a = addrs[i];
            uint32_t end = a + t->size;
            uint32_t lo = (a > p) ? a : p;
            uint32_t hi = (end < p_end) ? end : p_end;

            if (!present[i] || hi <= lo) continue;
            if (!swa_prov_write_blob(lo, t->blob + (lo - a), hi - lo)) {
                return false;
            }
        }
    }
    for (uint16_t i = 0U; i < embedded_swa_table_count; ++i) {
        if (!present[i]) continue;
        if (SwaCatalog_TableCrc32(addrs[i], embedded_swa_tables[i].size) !=
            embedded_swa_tables[i].crc32) {
            return false;
        }
    }
    return true;
}

/* 目录页重建：头部字段与表项先写入，magic 最后从擦除态编程。 */
static bool swa_prov_catalog_write(const SwaCatEntry_t *entries, uint16_t count,
                                   uint16_t seq, uint32_t program_size)
{
    uint32_t page = BootMeta_PageSize();
    uint32_t cat = BootMeta_CatPage();
    uint32_t len = (uint32_t)sizeof(SwaCatHeader_t) +
                   (uint32_t)count * sizeof(SwaCatEntry_t);
    uint32_t magic = SWA_CAT_MAGIC;
    SwaCatHeader_t hdr;

    if (len > page) return false;
    memset(&hdr, 0, sizeof(hdr));
    hdr.version = SWA_CAT_VERSION;
    hdr.seq = seq;
    hdr.count = count;
    hdr.crc16 = SwaCatalog_CatCrc(&hdr, entries);
    hdr.program_size = program_size;

    swa_prov_iwdg_kick();
    if (!FlashProgram_ErasePage(cat)) return false;
    if (!FlashProgram_WriteBytes(cat + 4U, (const uint8_t *)&hdr + 4U,
                                 (uint32_t)sizeof(SwaCatHeader_t) - 4U)) return false;
    if (!FlashProgram_WriteBytes(cat + sizeof(SwaCatHeader_t),
                                 (const uint8_t *)entries,
                                 (uint32_t)count * sizeof(SwaCatEntry_t))) return false;
    if (!FlashProgram_WriteBytes(cat, (const uint8_t *)&magic, 4U)) return false;
    {
        SwaCatHeader_t verify;
        return SwaCatalog_CatValid(cat, &verify);
    }
}

bool SwaProvision_Run(void)
{
    uint32_t page = BootMeta_PageSize();
    uint32_t lo, hi, compact_end, first, last, program_size;
    WaveCaptureScratch_t *scratch = WaveCapture_ProvisionScratch();
    SwaCatHeader_t *old_hdr = &scratch->old_hdr;
    SwaCatEntry_t *entries = scratch->entries;
    uint32_t *addrs = scratch->addrs;
    uint8_t present[SWA_CAT_MAX];
    bool old_valid, unchanged = true, fw_updated;
    uint16_t old_count, count = 0U;

    if (!swa_prov_meta_repair()) return false;
    if (embedded_swa_table_count == 0U ||
        embedded_swa_table_count > SWA_CAT_MAX) return false;
    memset(present, 0, sizeof(present));
    /* 仅在固件刚更新（串口更新或 SWD 烧录后的 meta 修复）时整理内嵌表布局；
       日常上电只校验并沿用现有目录，不主动搬移或重建。 */
    fw_updated = BootMeta_FwUpdatedPending();

    lo = BootMeta_TableLimit();
    hi = BootMeta_DataEnd();
    compact_end = swa_prov_compact_addrs(lo, addrs);
    first = addrs[0] & ~(page - 1U);
    last = swa_prov_align_up(compact_end, page);
    if (last > hi) return false;

    old_valid = SwaCatalog_CatValid(BootMeta_CatPage(), old_hdr);
    old_count = old_valid ? old_hdr->count : 0U;

    for (uint16_t i = 0U; i < embedded_swa_table_count; ++i) {
        const EmbeddedSwaTable_t *t = &embedded_swa_tables[i];
        SwaCatEntry_t entry, cur;
        bool listed = false;
        bool valid = false;

        memset(&entry, 0, sizeof(entry));
        memset(&cur, 0, sizeof(cur));
        if (old_valid) {
            for (uint16_t e = 0U; e < old_count; ++e) {
                SwaCatEntry_t item;
                swa_prov_read_entry(e, &item);
                if (strncmp(item.name, t->name, SWA_NAME_LEN) != 0) continue;
                cur = item;
                listed = true;
                if (cur.addr == addrs[i] && cur.size == t->size &&
                    cur.crc32 == t->crc32 &&
                    SwaCatalog_TableCrc32(cur.addr, cur.size) == cur.crc32) {
                    entry = cur;
                    valid = true;
                }
                break;
            }
            if (!listed && !fw_updated) {
                /* 目录有效但缺少该内嵌表且非固件更新：视为用户已手动删除，
                   保持删除状态不供给；固件更新时落入下方按规划地址重建。 */
                continue;
            }
        }
        if (!valid && old_valid && !fw_updated) {
            /* 非固件更新：目录中已有同名内嵌表时保持其现有地址与数据，
               不主动搬移或重建，碎片按原样保留。 */
            entries[count++] = cur;
            continue;
        }
        if (!valid) {
            /* 首次供给（目录无效）或固件更新后按规划地址重建同名内嵌表。 */
            entry.addr = addrs[i];
            entry.size = t->size;
            entry.crc32 = t->crc32;
            entry.a_num = t->a_num;
            entry.seg_num = t->seg_num;
            strncpy(entry.name, t->name, SWA_NAME_LEN - 1U);
            unchanged = false;
        }
        present[i] = 1U;
        entries[count++] = entry;
    }

    for (uint16_t e = 0U; e < old_count && count < SWA_CAT_MAX; ++e) {
        SwaCatEntry_t cur;

        swa_prov_read_entry(e, &cur);
        if (swa_prov_name_in_embedded(cur.name) || cur.name[0] == '\0') continue;
        if (cur.size < SWA_TBL_HEADER_SIZE ||
            (cur.addr & 3U) != 0U ||
            cur.addr < lo || cur.addr > hi || cur.size > hi - cur.addr) continue;
        if (!SwaCatalog_TableHeaderValid(cur.addr, cur.size, hi - cur.addr,
                                         &scratch->hdr)) continue;
        if (strncmp(scratch->hdr.name, cur.name, SWA_NAME_LEN) != 0) continue;
        if (SwaCatalog_TableCrc32(cur.addr,
                                  SWA_TBL_HEADER_SIZE + scratch->hdr.data_size) !=
            cur.crc32) continue;
        if (swa_prov_pages_hit(cur.addr & ~(page - 1U),
                               swa_prov_align_up(cur.addr + cur.size, page),
                               first, last)) {
            /* 内嵌表无需重建时紧凑区不会擦写，共享页的用户表保持原位；
               只有需要重写紧凑区页时才把同页用户表搬到区外。 */
            if (!unchanged) {
                if (!swa_prov_relocate_user(page, last, hi, &cur, old_count,
                                            entries, count, &entries[count])) {
                    return false;
                }
            } else {
                entries[count] = cur;
            }
        } else {
            entries[count] = cur;
        }
        count++;
    }

    if (!unchanged && !swa_prov_commit(page, first, last, addrs, present)) return false;

    program_size = swa_prov_align_up(swa_prov_fw_size(), page);
    if (old_valid && old_hdr->count == count &&
        old_hdr->program_size == program_size &&
        memcmp((const void *)(BootMeta_CatPage() + sizeof(SwaCatHeader_t)),
               entries, (size_t)count * sizeof(SwaCatEntry_t)) == 0) {
        return true;
    }
    {
        uint16_t seq = old_valid ? (uint16_t)(old_hdr->seq + 1U) : 1U;
        if (seq == 0U) seq = 1U;
        return swa_prov_catalog_write(entries, count, seq, program_size);
    }
}
