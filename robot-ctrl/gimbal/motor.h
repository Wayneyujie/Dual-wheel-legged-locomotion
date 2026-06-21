#pragma once

#include "can_raw.h"

typedef enum : uint8_t {
    CMD_SET = 1,
    CMD_GET,
    CMD_REBOOT,
    CMD_SETCONFIG,
    CMD_UPDATEBOOT,
    CMD_CLEARCONFIG,
    CMD_FLASHCONFIG,
    CMD_OPENCLOSE,
    CMD_END
} CMD_TYPE;

typedef enum : uint8_t {
    CONFIG_MAGIC = 0,
    VOLTAGE_POWER_SUPPLY,
    VOLTAGE_LIMIT,
    CONTROLLER,
    PID_VELOCITY_P,
    PID_VELOCITY_I,
    PID_VELOCITY_D,
    PID_VELOCITY_RAMP,
    LPF_VELOCITY_FILTER_TF,
    PID_ANGLE_P,
    PID_ANGLE_I,
    PID_ANGLE_D,
    SENSOR_DIRECTION,
    ZERO_ELECTRIC_ANGLE,
    MECHANICAL_ANGLE,
    CONFIG_END
} CONFIG_TYPE;

struct MotorInfo {
    uint8_t checksum;
    uint8_t magic;
    CMD_TYPE cmd;
    union {
        struct __attribute__((packed)) {
            CONFIG_TYPE config_type;
            float config_value;
        } setconfig_data;
        struct __attribute__((packed)) {
            float angle;
        } set_data;
        struct __attribute__((packed)) {
            uint8_t openclose;
        } openclose_data;
    } data;
};

class Motor {
public:
    Motor(uint8_t id) : motor_id(id) { }
    ~Motor() {
        disable();
    }

    void SetAngle(float angle) {
        std::vector<uint8_t> data(8);
        struct MotorInfo* pMotorInfo = (struct MotorInfo*)data.data();
        pMotorInfo->magic = m_magic;
        pMotorInfo->cmd = CMD_SET;
        pMotorInfo->data.set_data.angle = angle;
        pMotorInfo->checksum = checksum(data.data() + 1, data.size() - 1);
        CanRaw::GetInstance().Send(motor_id, data);
    }

    void enable() {
        openClose(1);
    }

    void disable() {
        openClose(0);
    }

    float GetMechanicalAngle() {
        std::vector<uint8_t> data(8);
        struct MotorInfo* pMotorInfo = (struct MotorInfo*)data.data();
        pMotorInfo->magic = m_magic;
        pMotorInfo->cmd = CMD_GET;
        pMotorInfo->data.setconfig_data.config_type = MECHANICAL_ANGLE;
        pMotorInfo->checksum = checksum(data.data() + 1, data.size() - 1);
        CanRaw::GetInstance().Send(motor_id, data);
        uint32_t receive_id = 0;
        std::vector<uint8_t> receive_data(8);
        CanRaw::GetInstance().Read(receive_id, receive_data);
        if (receive_id != master_id)
            return 1000.0f;
        struct MotorInfo* pReceiveMotorInfo = (struct MotorInfo*)receive_data.data();
        if (pReceiveMotorInfo->magic != m_magic)
            return 1000.0f;
        if (pReceiveMotorInfo->checksum != checksum(receive_data.data() + 1, receive_data.size() - 1))
            return 1000.0f;
        if (pReceiveMotorInfo->cmd != CMD_GET)
            return 1000.0f;
        if (pReceiveMotorInfo->data.setconfig_data.config_type != MECHANICAL_ANGLE)
            return 1000.0f;
        return pReceiveMotorInfo->data.setconfig_data.config_value;
    }
private:

    uint8_t checksum(const uint8_t* data, size_t size) {
        uint8_t checksum = 0;
        for (size_t i = 0; i < size; i++) {
            checksum ^= data[i];
        }
        return checksum;
    }

    void openClose(uint8_t openclose) {
        std::vector<uint8_t> data(8);
        struct MotorInfo* pMotorInfo = (struct MotorInfo*)data.data();
        pMotorInfo->magic = m_magic;
        pMotorInfo->cmd = CMD_OPENCLOSE;
        pMotorInfo->data.openclose_data.openclose = openclose;
        pMotorInfo->checksum = checksum(data.data() + 1, data.size() - 1);
        CanRaw::GetInstance().Send(motor_id, data);
    }

    const uint8_t master_id = 0x8;
    uint8_t motor_id;
    const uint8_t m_magic = 0x5a;
};