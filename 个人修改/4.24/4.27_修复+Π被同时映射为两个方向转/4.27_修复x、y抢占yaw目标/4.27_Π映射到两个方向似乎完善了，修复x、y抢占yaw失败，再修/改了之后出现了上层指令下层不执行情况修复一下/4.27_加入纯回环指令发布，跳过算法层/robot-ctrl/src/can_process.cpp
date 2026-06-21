#include <iostream>

#include "can_process.h"

int CanProcess::RecvCanMsg()
{
    struct can_frame frame;

    std::cout << "Waiting for CAN messages..." << std::endl;
    while (true) {
        /* receive frame */
        if (read(s, &frame, sizeof(frame)) < 0) {
            std::cout << "Error reading CAN frame" << std::endl;
            continue;
        }
        std::cout << "ID: " << frame.can_id << " Data: ";
        for (int i = 0; i < frame.can_dlc; i++) {
            std::cout << std::hex << (int)frame.data[i] << " ";
        }
        std::cout << std::endl;
    }
    return 0;
}

int CanProcess::Cmd(std::vector<std::string>& cmd)
{
    uint8_t buffer[1024];
    cmd_packet_t *packet = (cmd_packet_t*)buffer;
    if (cmd[0] == "sys" && cmd.size() >= 2) {
        packet->cmd = CMD_SYS;
        packet->size = cmd[1].size();
        memcpy(packet->data, cmd[1].c_str(), packet->size);
        packet->crc = crc_count(buffer + 2, packet->size + 2);
    } else if (cmd[0] == "gpio" && cmd.size() >= 4) {
        packet->cmd = CMD_GPIO;
        packet->size = sizeof(cmd_gpio_t);
        cmd_gpio_t *gpio = (cmd_gpio_t*)packet->data;
        gpio->rw = cmd[1][0];
        gpio->port = cmd[2][0];
        gpio->pin = std::stoi(cmd[3]);
        if ((gpio->rw == 'W' || gpio->rw == 'w') && cmd.size() >= 5)
            gpio->value =std::stoi(cmd[4]);
        else if (gpio->rw != 'R' && gpio->rw != 'r') {
            std::cout << "Invalid GPIO command" << std::endl;
            return 1;
        }
        packet->crc = crc_count(buffer + 2, packet->size + 2);
    } else if (cmd[0] == "pwm" && cmd.size() >= 3) {
        packet->cmd = CMD_PWM;
        packet->size = sizeof(cmd_pwm_t);
        cmd_pwm_t *pwm = (cmd_pwm_t*)packet->data;
        pwm->start = cmd[1] == "open" ? 1 : 0;
        pwm->pct = std::stoi(cmd[2]);
        packet->crc = crc_count(buffer + 2, packet->size + 2);
    } else if (cmd[0] == "uart" && cmd.size() >= 2) {
        return 1;
    } else {
        std::cout << "Invalid command" << std::endl;
        return 1;
    }
    return SendCanMsg(std::vector<uint8_t>(buffer, buffer + sizeof(cmd_packet_t) + packet->size));
}

int CanProcess::SendCanMsg(std::vector<uint8_t> msg)
{
    struct can_frame frame;

    memset(&frame, 0, sizeof(frame));
    frame.can_id = MCU_CANID;
    frame.can_dlc = 8;
    for (int i = 0; i < msg.size(); i+=8) {
        int copylen = std::min(8, (int)(msg.size() - i));
        memcpy(frame.data, msg.data() + i, copylen);
        /* send frame */
        if (write(s, &frame, sizeof(frame)) != sizeof(frame)) {
            perror("write");
            return 1;
        }
    }
    return 0;
}
