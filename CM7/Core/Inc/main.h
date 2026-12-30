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
#include "stm32h7xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define POT_SPEED_Pin GPIO_PIN_3
#define POT_SPEED_GPIO_Port GPIOA
#define RGB_R_Pin GPIO_PIN_8
#define RGB_R_GPIO_Port GPIOE
#define RGB_G_Pin GPIO_PIN_10
#define RGB_G_GPIO_Port GPIOE
#define RGB_B_Pin GPIO_PIN_12
#define RGB_B_GPIO_Port GPIOE
#define DS_AMBIENT_Pin GPIO_PIN_13
#define DS_AMBIENT_GPIO_Port GPIOE
#define DS18B20_DQ_Pin GPIO_PIN_14
#define DS18B20_DQ_GPIO_Port GPIOE
#define BTN_RESET_Pin GPIO_PIN_5
#define BTN_RESET_GPIO_Port GPIOD
#define BTN_STOP_Pin GPIO_PIN_6
#define BTN_STOP_GPIO_Port GPIOD
#define BTN_START_Pin GPIO_PIN_7
#define BTN_START_GPIO_Port GPIOD
#define BUZZER_Pin GPIO_PIN_14
#define BUZZER_GPIO_Port GPIOG

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
