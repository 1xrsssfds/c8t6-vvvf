/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f1xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_switchangle.h"
#include "adc_measurement.h"
#include "protection.h"
#include "encoder.h"
#include "usart2_io.h"
#include "wave_capture.h"
#include "spwm.h"
#include "dtc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M3 Processor Interruption and Exception Handlers          */
/******************************************************************************/

/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  /*
   * A fault used to look exactly like "the MCU stopped talking on USART2":
   * the loop died silently and the host only saw a timeout. Push one line out
   * by polling, with interrupts and the TX ring bypassed, so the cause is
   * visible on the terminal. BRR keeps the rate that was active when the
   * fault happened. Most faults seen on this target were stack overflows.
   */
  {
      const char *p = "ERR,HARDFAULT\r\n";

      USART2->CR1 = USART_CR1_TE | USART_CR1_UE;   /* IRQs and TXEIE off */
      USART2->CR3 = 0U;                            /* no DMA competing for DR */
      do {
          while ((USART2->SR & USART_SR_TXE) == 0U) { }
          USART2->DR = (uint16_t)*p;
      } while (*p++ != '\0');
  }
  /* USER CODE END HardFault_IRQn 0 */
  /* USER CODE BEGIN HardFault_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END HardFault_IRQn 1 */
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  /* USER CODE BEGIN MemoryManagement_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END MemoryManagement_IRQn 1 */
}

/**
  * @brief This function handles Prefetch fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  /* USER CODE BEGIN BusFault_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END BusFault_IRQn 1 */
}

/**
  * @brief This function handles Usage fault.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  /* USER CODE BEGIN UsageFault_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END UsageFault_IRQn 1 */
}

/**
  * @brief This function handles Supervisor call interrupt.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F1xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                     */
/* please refer to the startup file (startup_stm32f1xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles TIM1 update interrupt.
  */
void TIM1_UP_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_UP_IRQn 0 */

  if (!SwitchAngle_IsRunning())
  {
    HAL_TIM_IRQHandler(&htim1);
  }

  /* USER CODE END TIM1_UP_IRQn 0 */
  /* USER CODE BEGIN TIM1_UP_IRQn 1 */

  /* USER CODE END TIM1_UP_IRQn 1 */
}

/**
  * @brief This function handles TIM1 capture compare interrupt.
  */
void TIM1_CC_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_CC_IRQn 0 */

  if (!SwitchAngle_IsRunning())
  {
    /* SPWM capture is sampled on UPDATE from CCR1/CCR2/CCR3; no compare-edge IRQs
       or three-phase GPIO event stream are needed. */
    HAL_TIM_IRQHandler(&htim1);
  }

  /* USER CODE END TIM1_CC_IRQn 0 */
  /* USER CODE BEGIN TIM1_CC_IRQn 1 */

  /* USER CODE END TIM1_CC_IRQn 1 */
}

/**
  * @brief This function handles TIM2 global interrupt.
  */
void TIM2_IRQHandler(void)
{
  /* USER CODE BEGIN TIM2_IRQn 0 */
  /* TIM2 is now dedicated to the switch-angle engine. */
  if (SwitchAngle_IsRunning())
  {
    SwitchAngle_TIM2_IRQHandler();
    if (WaveCapture_StreamActive() &&
        WaveCapture_StreamMode() == WAVE_CAPTURE_SWITCHANGLE_PHASE &&
        SwitchAngle_IsRunning())
    {
      uint8_t state_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
      WaveCapture_PhaseService(SwitchAngle_GetPhaseQ32(), state_mask, DWT->CYCCNT);
    }
    return;
  }
  /* USER CODE END TIM2_IRQn 0 */
  HAL_TIM_IRQHandler(&htim2);
  /* USER CODE BEGIN TIM2_IRQn 1 */

  /* USER CODE END TIM2_IRQn 1 */
}

/**
  * @brief TIM3 global interrupt - DTC control loop (20 kHz).
  * @note TIM3 owns the DTC tick exclusively; TIM2 stays with switch-angle.
  */
void TIM3_IRQHandler(void)
{
  if (DTC_IsRunning())
  {
    if ((TIM3->SR & TIM_SR_UIF) != 0U)
    {
      TIM3->SR &= ~TIM_SR_UIF;
      DTC_TIM3_IRQHandler();
    }
    if (WaveCapture_StreamActive() &&
        WaveCapture_StreamMode() == WAVE_CAPTURE_SWITCHANGLE_PHASE &&
        DTC_IsRunning())
    {
      /* Service phase on EVERY DTC tick, even when no bridge edge occurs.
         This inserts the MCU's exact electrical-phase marker once per turn and
         records any real gate transition in the same 16-bit EVENT stream. The
         ISR only appends to SRAM; USART2 transmission remains foreground-only.
         DTC gate state is taken from the DSC decision (not GPIOA->IDR), which
         can lag the 20 kHz tick because TIM1 outputs are COM-latched. */
      WaveCapture_PhaseService(DTC_GetPhaseQ32(), DTC_GetSwitchState(), DWT->CYCCNT);
    }
    return;
  }
  if ((TIM3->SR & TIM_SR_UIF) != 0U)
  {
    TIM3->SR &= ~TIM_SR_UIF;
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
 * @brief USART2 global interrupt handler.
 * @note RX is buffered; received bytes are echoed without blocking the main loop.
 */
void USART2_IRQHandler(void)
{
    USART2_IO_IRQHandler();
}

/**
 * @brief DMA1 channel 7: USART2 TX transfer complete.
 * @note Channel 7 is the only DMA request line mapped to USART2_TX on
 *       STM32F1 and no other module in this firmware uses a DMA channel, so
 *       there is no conflict. Each block is a contiguous run inside the TX
 *       ring; the handler advances the ring tail and starts the next run.
 */
void DMA1_Channel7_IRQHandler(void)
{
    USART2_TX_DMA_IRQHandler();
}

/**
  * @brief ADC1/ADC2 global interrupt: injected group end of conversion.
  * @note The injected group is started by TIM1_CC4 inside the common low-side
  *       conduction window of each carrier period, so the three phase shunts
  *       are read together inside the ISR and published as one frame.
  */
void ADC1_2_IRQHandler(void)
{
    ADC_MeasurementJEOCIRQ();
}

/**
  * @brief TIM1 break input: the IPM fault line (PB12) has tripped.
  */
void TIM1_BRK_IRQHandler(void)
{
    Protection_BreakIRQ();
}

/**
  * @brief EXTI9_5: PB9 ENC_Z index pulse of the quadrature encoder.
  */
void EXTI9_5_IRQHandler(void)
{
    Encoder_IndexIRQ();
}
