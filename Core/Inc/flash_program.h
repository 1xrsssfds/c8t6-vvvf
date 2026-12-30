/* Flash 擦写接口。 */
#ifndef FLASH_PROGRAM_H
#define FLASH_PROGRAM_H

#include <stdint.h>
#include <stdbool.h>

bool FlashProgram_PageErased(uint32_t addr);
bool FlashProgram_ErasePage(uint32_t addr);
bool FlashProgram_WriteHalfword(uint32_t addr, uint16_t hw);
bool FlashProgram_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len);

#endif
