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

/* 调制策略固化：单槽存储于固件末端起的策略区，
   位置与字节数记录在 meta 页，上电自动加载已保存策略。
   镜像头不含魔数、版本号与校验字段，有效性仅由头部结构约束判定。 */
#define MODFLASH_HEADER_SIZE    16U

/* 表丢失上报条目：策略镜像加载期间，引用了已删除开关角表的
   分段被降级为 ASYNC 固定 1000 Hz，按位置与表名记录供上位机提示。 */
typedef struct {
    uint8_t deceleration;   /* 0 = 加速组，1 = 减速组 */
    uint8_t tier;           /* 0 = 参数段，1 = 级联子策略 */
    uint16_t index;         /* 参数段编号，或级联全局序号 */
    char name[16];          /* 被删除的开关角表名 */
} ModFlashLostEntry_t;

/* Exported functions prototypes ---------------------------------------------*/

bool ModifiyFlash_Init(void);
bool ModifiyFlash_Save(void);
bool ModifiyFlash_Erase(void);
uint32_t ModifiyFlash_ImageSize(void);
/* 策略固化容量信息：NeededSize 为当前参数打包后所需镜像字节数，
   SlotSize 为单个存储槽容量；NeededSize 超过 SlotSize 时禁止固化。 */
uint32_t ModifiyFlash_NeededSize(void);
uint32_t ModifiyFlash_SlotSize(void);
void ModifiyFlash_Info(uint8_t *valid, uint16_t *seq, uint32_t *size);
bool ModifiyFlash_ReadBytes(uint32_t offset, uint8_t *dst, uint32_t len);
/* 返回本次加载记录的表丢失降级条目数；entries 非空时指向内部数组。
   数组在下次 ModifiyFlash_Init 前保持有效。 */
uint16_t ModifiyFlash_GetLostEntries(const ModFlashLostEntry_t **entries);

#ifdef __cplusplus
}
#endif

#endif /* __MODIFIY_FLASH_H */