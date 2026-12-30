#include "swa_catalog.h"
#include <string.h>

uint16_t SwaCatalog_Crc16Update(uint16_t crc, const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) :
                                    (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

uint32_t SwaCatalog_Crc32Update(uint32_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t b = 0U; b < 8U; ++b) {
        crc = (crc & 1UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
    }
    return crc;
}

uint32_t SwaCatalog_TableCrc32(uint32_t addr, uint32_t data_size)
{
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *p = (const uint8_t *)addr;

    for (uint32_t i = 0U; i < data_size; ++i) {
        uint8_t b = p[i];
        if (i >= 28U && i < 32U) b = 0U;
        crc = SwaCatalog_Crc32Update(crc, b);
    }
    return crc ^ 0xFFFFFFFFUL;
}

uint16_t SwaCatalog_CatCrc(const SwaCatHeader_t *hdr, const SwaCatEntry_t *entries)
{
    uint16_t crc = 0U;
    if (hdr->count > SWA_CAT_MAX) return 0U;
    crc = SwaCatalog_Crc16Update(crc, (const uint8_t *)&hdr->version, 6U);
    return SwaCatalog_Crc16Update(crc, (const uint8_t *)entries,
                                  (uint16_t)((uint32_t)hdr->count * sizeof(SwaCatEntry_t)));
}

bool SwaCatalog_CatValid(uint32_t slot, SwaCatHeader_t *hdr)
{
    const uint8_t *p = (const uint8_t *)slot;
    uint16_t crc;

    memcpy(hdr, p, sizeof(*hdr));
    if (hdr->magic != SWA_CAT_MAGIC || hdr->version != SWA_CAT_VERSION ||
        hdr->count > SWA_CAT_MAX) {
        return false;
    }
    crc = SwaCatalog_Crc16Update(0U, p + 4U, 6U);
    return hdr->crc16 == SwaCatalog_Crc16Update(
        crc, p + 16U, (uint16_t)((uint32_t)hdr->count * sizeof(SwaCatEntry_t)));
}

bool SwaCatalog_TableHeaderValid(uint32_t addr, uint32_t size,
                                 uint32_t max_size, SwaTableHeader_t *out)
{
    const uint8_t *p = (const uint8_t *)addr;
    uint32_t data_size;

    if (size < SWA_TBL_HEADER_SIZE || size > max_size) return false;
    memcpy(out, p, sizeof(*out));
    if (out->magic != SWA_TBL_MAGIC || out->version != SWA_TBL_VERSION) return false;
    if (out->data_size > size - SWA_TBL_HEADER_SIZE) return false;
    data_size = SWA_TBL_HEADER_SIZE + out->data_size;
    return SwaCatalog_TableCrc32(addr, data_size) == out->crc32;
}
