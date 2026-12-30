/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : modifiy_flash.h
  * @brief          : Modulation strategy flash persistence interface.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MODIFIY_FLASH_H
#define __MODIFIY_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/

/* 调制策略固化：单槽存储于固件末端起的策略区，CRC 校验，
   位置与校验值记录在 meta 页，上电自动加载已保存策略。 */
#define MODFLASH_MAGIC          0x56444F4DUL  /* 'M', 'O', 'D', 'V' */
#define MODFLASH_VERSION        1U
#define MODFLASH_HEADER_SIZE    32U

/* Exported functions prototypes ---------------------------------------------*/

bool ModifiyFlash_Init(void);
bool ModifiyFlash_Save(void);
bool ModifiyFlash_Erase(void);
uint32_t ModifiyFlash_ImageSize(void);
/* 策略固化容量信息：NeededSize 为当前参数打包后所需镜像字节数，
   SlotSize 为单个存储槽容量；NeededSize 超过 SlotSize 时禁止固化。 */
uint32_t ModifiyFlash_NeededSize(void);
uint32_t ModifiyFlash_SlotSize(void);
void ModifiyFlash_Info(uint8_t *valid, uint16_t *seq, uint32_t *size, uint32_t *crc32);
bool ModifiyFlash_ReadBytes(uint32_t offset, uint8_t *dst, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* __MODIFIY_FLASH_H */