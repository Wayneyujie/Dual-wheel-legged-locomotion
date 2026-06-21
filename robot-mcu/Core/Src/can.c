/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
#include "can.h"

/* USER CODE BEGIN 0 */
#include "FreeRTOS.h"
#include "common.h"
#include "fifo.h"

#define CAN_PACKNUM 8
#define BUFFER_SIZE 0x200

struct {
  struct
  {
    struct __kfifo data_fifo;
    uint8_t buffer[BUFFER_SIZE];
    uint8_t busy;
  }rx_buffer, tx_buffer;
} g_can_handle;

void CAN_Fliter_Config(void)
{
  CAN_FilterTypeDef hcan_filterconfig;
  hcan_filterconfig.FilterBank = 0;
  hcan_filterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
  hcan_filterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
  hcan_filterconfig.FilterIdHigh = 0x0000;
  hcan_filterconfig.FilterIdLow = 0x0000;
  hcan_filterconfig.FilterMaskIdHigh = 0x0000;
  hcan_filterconfig.FilterMaskIdLow = 0x0000;
  hcan_filterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  hcan_filterconfig.FilterActivation = ENABLE;
  hcan_filterconfig.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan, &hcan_filterconfig);
  g_can_handle.rx_buffer.busy = 0;
  g_can_handle.tx_buffer.busy = 0;
  kfifo_init(&g_can_handle.rx_buffer.data_fifo,
              g_can_handle.rx_buffer.buffer,
              sizeof(g_can_handle.rx_buffer.buffer),
              sizeof(g_can_handle.rx_buffer.buffer[0]));
  kfifo_init(&g_can_handle.tx_buffer.data_fifo,
              g_can_handle.tx_buffer.buffer,
              sizeof(g_can_handle.tx_buffer.buffer),
              sizeof(g_can_handle.tx_buffer.buffer[0]));
  HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
                                      CAN_IT_TX_MAILBOX_EMPTY);
  HAL_CAN_Start(&hcan);
}

void CAN_HalSend(uint32_t id, uint8_t *pMsg)
{
  CAN_TxHeaderTypeDef Header;
  uint32_t mailbox;
  Header.StdId = id;
  Header.RTR = CAN_RTR_DATA;
  Header.IDE = CAN_ID_STD;
  Header.DLC = CAN_PACKNUM;
  Header.TransmitGlobalTime = DISABLE;
  HAL_CAN_AddTxMessage(&hcan, &Header, pMsg, &mailbox);
}

void LED_FLIP(void)
{
  static uint32_t count = 0;
  count++;
  HAL_GPIO_WritePin(DEBUG_LIGHT_GPIO_Port, DEBUG_LIGHT_Pin, count % 2);
}

void CAN_SendOver(void)
{
  if (kfifo_is_empty(&g_can_handle.tx_buffer.data_fifo)) {
    g_can_handle.tx_buffer.busy = 0;
    return;
  }
  uint8_t buf[CAN_PACKNUM + sizeof(uint32_t)];
  kfifo_out(&g_can_handle.tx_buffer.data_fifo, buf, sizeof(buf));
  uint32_t id = *(uint32_t*)buf;
  CAN_HalSend(id, &buf[sizeof(uint32_t)]);
}

void CAN_Write(uint32_t id, uint8_t *pMsg, uint8_t len)
{
  for (uint32_t i = 0; i < len; i += CAN_PACKNUM) {
    kfifo_in(&g_can_handle.tx_buffer.data_fifo, (uint8_t*)&id, sizeof(id));
    kfifo_in(&g_can_handle.tx_buffer.data_fifo, &pMsg[i], CAN_PACKNUM);
  }
  if (g_can_handle.tx_buffer.busy == 0) {
    g_can_handle.tx_buffer.busy = 1;
    uint8_t buf[CAN_PACKNUM + sizeof(uint32_t)];
    kfifo_out(&g_can_handle.tx_buffer.data_fifo, buf, sizeof(buf));
    uint32_t id = *(uint32_t*)buf;
    CAN_HalSend(id, &buf[sizeof(uint32_t)]);
  }
}

int CAN_Read(uint32_t *id, uint8_t *pMsg)
{
  if (kfifo_is_empty(&g_can_handle.rx_buffer.data_fifo))
   return 0;
  uint8_t buf[CAN_PACKNUM + sizeof(uint32_t)];
  kfifo_out(&g_can_handle.rx_buffer.data_fifo, buf, sizeof(buf));
  *id = *(uint32_t*)buf;
  memcpy(pMsg, &buf[sizeof(uint32_t)], CAN_PACKNUM);
  return 1;
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
  CAN_Fliter_Config();
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
  CAN_SendOver();
}

#include "cmsis_os.h"
extern osThreadId canprocessHandle;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef Header;
  uint8_t buf[CAN_PACKNUM];
  if(hcan->Instance == CAN1) {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &Header, buf) == HAL_OK) {
      kfifo_in(&g_can_handle.rx_buffer.data_fifo, (uint8_t*)&Header.StdId, sizeof(Header.StdId));
      kfifo_in(&g_can_handle.rx_buffer.data_fifo, buf, CAN_PACKNUM);
      osSignalSet(canprocessHandle, 1);
    }
  }
}

/* USER CODE END 0 */

CAN_HandleTypeDef hcan;

/* CAN init function */
void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN GPIO Configuration
    PB8     ------> CAN_RX
    PB9     ------> CAN_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    __HAL_AFIO_REMAP_CAN1_2();

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(USB_HP_CAN1_TX_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);
    HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN GPIO Configuration
    PB8     ------> CAN_RX
    PB9     ------> CAN_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8|GPIO_PIN_9);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
