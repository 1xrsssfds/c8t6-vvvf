/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "modifiy.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef enum
{
    CMD_STOP = 0,
    CMD_FREQ_UP_STEP,
    CMD_FREQ_DOWN_STEP,
    CMD_KEEP
} SysCommand_t;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
/* App 区起始地址。 */
extern const uint32_t g_app_flash_base;
/* Flash 末端地址：由 HAL 容量寄存器推得，换芯片自动适配。 */
uint32_t Flash_EndAddress(void);
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
/* True while a command reply is still queued waiting for TX room. The waveform
 * pump yields the link completely while this is set, so a control command
 * never waits behind a burst of scope frames. Implemented in main.c. */
bool UART_ControlReplyPending(void);
/* Emit one VESC COMM_CUSTOM_APP_DATA frame. The payload keeps the existing
 * A5 5A waveform record layout so the host decoder does not change. */
bool VescComm_SendCustomData(const uint8_t *data, uint16_t length);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
