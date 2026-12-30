/* 开关角表目录与表头解析接口。 */
#ifndef SWA_CATALOG_H
#define SWA_CATALOG_H

#include <stdint.h>
#include <stdbool.h>

#ifdef SWA_CATALOG_BOOTLOADER
#include "bootloader.h"
#else
#include "poly_model.h"
#endif

uint16_t SwaCatalog_Crc16Update(uint16_t crc, const uint8_t *data, uint16_t len);
uint32_t SwaCatalog_Crc32Update(uint32_t crc, uint8_t byte);
uint32_t SwaCatalog_TableCrc32(uint32_t addr, uint32_t data_size);
uint16_t SwaCatalog_CatCrc(const SwaCatHeader_t *hdr, const SwaCatEntry_t *entries);
bool SwaCatalog_CatValid(uint32_t slot, SwaCatHeader_t *hdr);
bool SwaCatalog_TableHeaderValid(uint32_t addr, uint32_t size,
                                 uint32_t max_size, SwaTableHeader_t *out);

#endif
