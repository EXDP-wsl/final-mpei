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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define sharp_Pin GPIO_PIN_0
#define sharp_GPIO_Port GPIOA
#define bateria_Pin GPIO_PIN_1
#define bateria_GPIO_Port GPIOA
#define echo_Pin GPIO_PIN_4
#define echo_GPIO_Port GPIOA
#define TRIG_Pin GPIO_PIN_5
#define TRIG_GPIO_Port GPIOA
#define PWM1_ENA_Pin GPIO_PIN_6
#define PWM1_ENA_GPIO_Port GPIOA
#define PWM2_ENB_Pin GPIO_PIN_7
#define PWM2_ENB_GPIO_Port GPIOA
#define IN1_MOTOR_A_Pin GPIO_PIN_0
#define IN1_MOTOR_A_GPIO_Port GPIOB
#define IN2_MOTOR_A_Pin GPIO_PIN_1
#define IN2_MOTOR_A_GPIO_Port GPIOB
#define in3motorb_Pin GPIO_PIN_12
#define in3motorb_GPIO_Port GPIOB
#define sensor_borde_iz_Pin GPIO_PIN_13
#define sensor_borde_iz_GPIO_Port GPIOB
#define sensor_borde_der_Pin GPIO_PIN_14
#define sensor_borde_der_GPIO_Port GPIOB
#define in4motorb_Pin GPIO_PIN_15
#define in4motorb_GPIO_Port GPIOB
#define servo1_Pin GPIO_PIN_8
#define servo1_GPIO_Port GPIOA
#define impacto_Pin GPIO_PIN_11
#define impacto_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
