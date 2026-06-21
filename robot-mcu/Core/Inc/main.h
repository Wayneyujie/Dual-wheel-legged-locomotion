/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f1xx_hal.h"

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
#define MOTOR_POWER_Pin GPIO_PIN_13
#define MOTOR_POWER_GPIO_Port GPIOC
#define PANIC_BUTTON_Pin GPIO_PIN_14
#define PANIC_BUTTON_GPIO_Port GPIOC
#define WHEEL_SENSOR_POWER_Pin GPIO_PIN_15
#define WHEEL_SENSOR_POWER_GPIO_Port GPIOC
#define GAS_Pin GPIO_PIN_1
#define GAS_GPIO_Port GPIOA
#define RB_LIGHT_Pin GPIO_PIN_3
#define RB_LIGHT_GPIO_Port GPIOA
#define MODE_LIGHT_Pin GPIO_PIN_0
#define MODE_LIGHT_GPIO_Port GPIOB
#define HORN_Pin GPIO_PIN_1
#define HORN_GPIO_Port GPIOB
#define HIGH_SPEED_Pin GPIO_PIN_10
#define HIGH_SPEED_GPIO_Port GPIOB
#define LOW_SPEED_Pin GPIO_PIN_11
#define LOW_SPEED_GPIO_Port GPIOB
#define POWER_ERROR_Pin GPIO_PIN_12
#define POWER_ERROR_GPIO_Port GPIOB
#define BACK_Pin GPIO_PIN_13
#define BACK_GPIO_Port GPIOB
#define BRAKE_IN_Pin GPIO_PIN_14
#define BRAKE_IN_GPIO_Port GPIOB
#define BRAKE_OUT_Pin GPIO_PIN_15
#define BRAKE_OUT_GPIO_Port GPIOB
#define MODE_BUTTON_Pin GPIO_PIN_11
#define MODE_BUTTON_GPIO_Port GPIOA
#define BRAKE_POWER_Pin GPIO_PIN_12
#define BRAKE_POWER_GPIO_Port GPIOA
#define DEBUG_LIGHT_Pin GPIO_PIN_15
#define DEBUG_LIGHT_GPIO_Port GPIOA
#define AUTO_LOW_Pin GPIO_PIN_4
#define AUTO_LOW_GPIO_Port GPIOB
#define LB_LIGHT_Pin GPIO_PIN_5
#define LB_LIGHT_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

void process_packet(uint32_t id, uint8_t *data, uint8_t len);

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
