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
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define ETHINT_Pin GPIO_PIN_1
#define ETHINT_GPIO_Port GPIOB
#define ETHRST_Pin GPIO_PIN_11
#define ETHRST_GPIO_Port GPIOD
#define STAT_LED_Pin GPIO_PIN_9
#define STAT_LED_GPIO_Port GPIOE
#define FACT_RES_Pin GPIO_PIN_10
#define FACT_RES_GPIO_Port GPIOE

/* ---- 8AOV analog board (DAC80508 + MCP3008 readback, ±15 V DPBW06F) ----- */
/* SPI1: SCLK = PA5, MISO = PA6, MOSI = PB5 (all AF5). Configured in spi_bus.c.
 * Both SPI slaves sit behind the digital isolators on the isolated side.
 * MCP_CS (PD8) selects the MCP3008 readback ADC on this board. Wiring tables
 * of the channels: Application/board/board_pins.h. */

/* Chip-selects (active-low, idle high). */
#define DAC_CS_Pin          GPIO_PIN_12
#define DAC_CS_GPIO_Port    GPIOA
#define MCP_CS_Pin          GPIO_PIN_8
#define MCP_CS_GPIO_Port    GPIOD

/* Isolated ±15 V supply (Mean Well DPBW06F-15) remote ON/OFF. The DAC, the
 * MCP3008 and 5V_ISO are powered from it.
 * Datasheet: ON/OFF is active-high and current driven — pin open = ON,
 * 2..4 mA sourced INTO the pin (referenced to -Vin = GND) = OFF.
 * Logic used here: PVD_CTRL = 1 -> current into CTRL -> OFF; 0 / MCU in reset
 * -> pin open -> ON.
 * Board of 13.11.2026: PB7 -> 2k2 -> AO3400A (gate 10k to GND) whose drain
 * only shorts CTRL to GND. That never sources current, so the converter stays
 * ON for either level and the DC/DC restart has no effect on this revision.
 * It needs a current source into CTRL (GPIO -> resistor, or a high-side
 * switch). With a non-inverting fix these levels stay; with an inverting one
 * flip these two lines only. */
#define PVD_CTRL_Pin        GPIO_PIN_7
#define PVD_CTRL_GPIO_Port  GPIOB
#define PVD_CTRL_ON_LEVEL   GPIO_PIN_RESET
#define PVD_CTRL_OFF_LEVEL  GPIO_PIN_SET

/* Per-channel status LED (active-high). */
#define AO0_STAT_Pin        GPIO_PIN_15
#define AO0_STAT_GPIO_Port  GPIOB
#define AO1_STAT_Pin        GPIO_PIN_14
#define AO1_STAT_GPIO_Port  GPIOB
#define AO2_STAT_Pin        GPIO_PIN_10
#define AO2_STAT_GPIO_Port  GPIOB
#define AO3_STAT_Pin        GPIO_PIN_15
#define AO3_STAT_GPIO_Port  GPIOE
#define AO4_STAT_Pin        GPIO_PIN_14
#define AO4_STAT_GPIO_Port  GPIOE
#define AO5_STAT_Pin        GPIO_PIN_13
#define AO5_STAT_GPIO_Port  GPIOE
#define AO6_STAT_Pin        GPIO_PIN_12
#define AO6_STAT_GPIO_Port  GPIOE
#define AO7_STAT_Pin        GPIO_PIN_11
#define AO7_STAT_GPIO_Port  GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
