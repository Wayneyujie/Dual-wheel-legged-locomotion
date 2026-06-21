#include "main.h"

#include <string.h>
#include "can.h"
#include "usart.h"
#include "tim.h"
#include "common.h"

static struct
{
    uint32_t id;
    uint8_t buffer[0x100];
    uint32_t len;
} s_handle_id[] = {
    {MCU_CANID, {0}, 0}
};
static uint8_t s_uart_buffer[0x100];

void handle_gpio(cmd_gpio_t *packet)
{
    GPIO_TypeDef *ports[] = {
        GPIOA, GPIOB, GPIOC
    };
    uint16_t pin = 1 << packet->pin;
    GPIO_TypeDef *port = ports[packet->port - 'A'];
    if (packet->rw == 'W' || packet->rw == 'w') {
        HAL_GPIO_WritePin(port, pin, packet->value);
    } else if (packet->rw == 'R' || packet->rw == 'r') {
        uint8_t sendbuffer[sizeof(cmd_gpio_t) + sizeof(cmd_packet_t)];
        cmd_packet_t *sendpacket = (cmd_packet_t*)sendbuffer;
        sendpacket->cmd = CMD_GPIO;
        sendpacket->size = sizeof(cmd_gpio_t);
        packet->value = HAL_GPIO_ReadPin(port, pin);
        memcpy(sendpacket->data, packet, sizeof(cmd_gpio_t));
        sendpacket->crc = crc_count(sendbuffer + 2, sendpacket->size + 2);
        CAN_Write(ORIN_CANID, sendbuffer, sizeof(sendbuffer));
    }
}

void handle_pwm(cmd_pwm_t *packet)
{
    SetPwm(packet->start, packet->pct);
}

void handle_sys(char* cmd)
{
    if (strcmp(cmd, "reboot") == 0) {
        HAL_NVIC_SystemReset();
    } else if (strcmp(cmd, "test") == 0) {
        CAN_Write(ORIN_CANID, "test", 4);
    }
}
void process_cmd_packet(cmd_packet_t *packet)
{
    switch (packet->cmd) {
        case CMD_SYS:
            handle_sys((char*)packet->data);
            break;
        case CMD_GPIO:
            handle_gpio((cmd_gpio_t*)packet->data);
            break;
        case CMD_UART:
            memcpy(s_uart_buffer, packet->data, packet->size);
            HAL_UART_Transmit_IT(&huart1, s_uart_buffer, packet->size);
            break;
        case CMD_PWM:
            handle_pwm((cmd_pwm_t*)packet->data);
            break;
        default:
            break;
    }
}

void process_packet(uint32_t id, uint8_t *data, uint8_t len)
{
    for (uint32_t i = 0; i < sizeof(s_handle_id) / sizeof(s_handle_id[0]); i++) {
        if (s_handle_id[i].id == id) {
            memcpy(s_handle_id[i].buffer + s_handle_id[i].len, data, len);
            s_handle_id[i].len += len;
            if (s_handle_id[i].len >= ((cmd_packet_t*)s_handle_id[i].buffer)->size) {
                uint16_t crc = crc_count(s_handle_id[i].buffer + 2, ((cmd_packet_t*)s_handle_id[i].buffer)->size + 2);
                if (crc == ((cmd_packet_t*)s_handle_id[i].buffer)->crc)
                    process_cmd_packet((cmd_packet_t*)s_handle_id[i].buffer);
                s_handle_id[i].len = 0;
            }
        }
    }
}