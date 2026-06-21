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
#include "shell.h"
#include "usart.h"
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
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */

void reboot(char argc, char *argv)
{
    HAL_NVIC_SystemReset();
}

void uptime(char argc, char *argv)
{
    uint64_t uptimems = HAL_GetTick();

    printf(" %02lu:%02lu:%02lu up %lu days\r\n",
        (uint32_t)(uptimems / 3600000),
        (uint32_t)((uptimems % 3600000) / 60000),
        (uint32_t)((uptimems % 60000) / 1000),
        (uint32_t)(uptimems / 86400000));
}

void gpiocmd(char argc, char *argv)
{
    if (argc < 4)
    {
        printf("Usage: gpio <w/r> <A/B/C/D> <pin> <value>\r\n");
        return;
    }
    uint8_t iport = argv[(uint8_t)argv[2]] - 'A';
    uint8_t pin = atoi(&argv[(uint8_t)argv[3]]);
    GPIO_TypeDef *port[] = {GPIOA, GPIOB, GPIOC, GPIOD};
    if (argv[(uint8_t)argv[1]] ==  'w')
    {
        uint8_t value = atoi(&argv[(uint8_t)argv[4]]);
        HAL_GPIO_WritePin(port[iport], (uint16_t)(1 << pin), value);
    }
    else if (argv[(uint8_t)argv[1]] == 'r')
    {
        printf("%d\r\n", HAL_GPIO_ReadPin(port[iport], (uint16_t)(1 << pin)));
    }
}

void Led_Flip()
{
  static uint8_t state = 0;
  state++;
  HAL_GPIO_WritePin(DEBUG_LED_GPIO_Port, DEBUG_LED_Pin, state % 2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

const static_cmd_st static_cmd[] = {
    {"reboot", &reboot},
    {"uptime", &uptime},
    {"gpio",   &gpiocmd},
    {"led",    &Led_Flip},
    {"\0",     NULL}};

/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  uint8_t cmd[256];
  uint16_t len = 0;
  shell_init();
  /* Infinite loop */
  for(;;)
  {
      if (HAL_UARTEx_ReceiveToIdle(&huart1, cmd, sizeof(cmd), &len, 1000) == HAL_OK)
      {
          Led_Flip();
          for (uint16_t i = 0; i < len; i++)
              shell(cmd[i]);
      }
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

