#ifndef __MCU_COMMON_H__
#define __MCU_COMMON_H__

#define MCU_CANID 0x378
#define ORIN_CANID 0x783

#define PACKET_MAX_SIZE 256

#ifdef ORIN_NODE
#define MOTOR_POWER_Pin 13
#define MOTOR_POWER_GPIO_Port 'C'
#define PANIC_BUTTON_Pin 14
#define PANIC_BUTTON_GPIO_Port 'C'
#define WHEEL_SENSOR_POWER_Pin 15
#define WHEEL_SENSOR_POWER_GPIO_Port 'C'
#define GAS_Pin 1
#define GAS_GPIO_Port 'A'
#define RB_LIGHT_Pin 3
#define RB_LIGHT_GPIO_Port 'A'
#define MODE_LIGHT_Pin 0
#define MODE_LIGHT_GPIO_Port 'B'
#define HORN_Pin 1
#define HORN_GPIO_Port 'B'
#define HIGH_SPEED_Pin 10
#define HIGH_SPEED_GPIO_Port 'B'
#define LOW_SPEED_Pin 11
#define LOW_SPEED_GPIO_Port 'B'
#define POWER_ERROR_Pin 12
#define POWER_ERROR_GPIO_Port 'B'
#define BACK_Pin 13
#define BACK_GPIO_Port 'B'
#define BRAKE_IN_Pin 14
#define BRAKE_IN_GPIO_Port 'B'
#define BRAKE_OUT_Pin 15
#define BRAKE_OUT_GPIO_Port 'B'
#define MODE_BUTTON_Pin 11
#define MODE_BUTTON_GPIO_Port 'A'
#define BRAKE_POWER_Pin 12
#define BRAKE_POWER_GPIO_Port 'A'
#define DEBUG_LIGHT_Pin 15
#define DEBUG_LIGHT_GPIO_Port 'A'
#define AUTO_LOW_Pin 4
#define AUTO_LOW_GPIO_Port 'B'
#define LB_LIGHT_Pin 5
#define LB_LIGHT_GPIO_Port 'B'
#endif

inline uint16_t crc_count(uint8_t* pbuf, uint32_t num)
{
    uint32_t i, j;
    uint16_t wcrc=0xffff;
    for (i = 0; i < num; i++) {
        wcrc ^= (uint16_t)(pbuf[i]);
        for (j = 0; j < 8; j++) {
            if (wcrc & 0x0001) {
                wcrc >>= 1;
                wcrc ^= 0xa001;
            } else
                wcrc >>= 1;
        }
    }
    return wcrc;
}

#pragma pack(1)

#define CMD_SYS    0
#define CMD_GPIO   1
#define CMD_UART   2
#define CMD_PWM    3
#define CMD_REPORT 4

typedef struct {
    char port;
    uint8_t pin;
    char rw;
    uint8_t value;
} cmd_gpio_t;

typedef struct {
    uint8_t start;
    uint8_t pct;
} cmd_pwm_t;

typedef struct {
    uint16_t crc;
    uint8_t cmd;
    uint8_t size;
    uint8_t data[0];
} cmd_packet_t;

#pragma pack()

#endif // __MCU_COMMON_H__