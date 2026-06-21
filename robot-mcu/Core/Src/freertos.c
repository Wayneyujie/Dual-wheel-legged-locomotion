/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId canprocessHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void canProcess(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  CAN_Fliter_Config();
  HAL_GPIO_WritePin(MOTOR_POWER_GPIO_Port, MOTOR_POWER_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(WHEEL_SENSOR_POWER_GPIO_Port, WHEEL_SENSOR_POWER_Pin, GPIO_PIN_SET);
  // HAL_GPIO_WritePin(RB_LIGHT_GPIO_Port, RB_LIGHT_Pin, GPIO_PIN_SET);
  // HAL_GPIO_WritePin(MODE_LIGHT_GPIO_Port, MODE_LIGHT_Pin, GPIO_PIN_SET);
  // HAL_GPIO_WritePin(HORN_GPIO_Port, HORN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BRAKE_POWER_GPIO_Port, BRAKE_POWER_Pin, GPIO_PIN_SET);
  // HAL_GPIO_WritePin(AUTO_LOW_GPIO_Port, AUTO_LOW_Pin, GPIO_PIN_SET);
  // HAL_GPIO_WritePin(LB_LIGHT_GPIO_Port, LB_LIGHT_Pin, GPIO_PIN_SET);
  BootSet();
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of canprocess */
  osThreadDef(canprocess, canProcess, osPriorityRealtime, 0, 512);
  canprocessHandle = osThreadCreate(osThread(canprocess), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */

  for(;;)
  {
    osDelay(1000);
    LED_FLIP();
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_canProcess */
/**
* @brief Function implementing the canprocess thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_canProcess */
void canProcess(void const * argument)
{
  /* USER CODE BEGIN canProcess */
  osEvent event;
  uint32_t id, flag;
  uint8_t data[8];
  /* Infinite loop */
  for(;;)
  {
    event = osSignalWait(1, osWaitForever);
    if (event.status == osEventSignal) {
      while (CAN_Read(&id, data)) {
        process_packet(id, data, 8);
      }
    }
  }
  /* USER CODE END canProcess */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

