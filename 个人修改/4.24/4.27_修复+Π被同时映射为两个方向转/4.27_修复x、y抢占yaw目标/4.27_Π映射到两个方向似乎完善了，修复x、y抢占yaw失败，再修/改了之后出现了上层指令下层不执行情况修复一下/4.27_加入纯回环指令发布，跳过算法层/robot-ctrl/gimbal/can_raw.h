#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>

#include <iostream>
#include <string>
#include <cmath>
#include <vector>
#include <sstream>
#include <thread>

class CanRaw {
private:
    CanRaw() {
        if ((s = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
            perror("socket");
            exit(0);
        }

        strcpy(ifr.ifr_name, "can0");
        ifr.ifr_ifindex = if_nametoindex(ifr.ifr_name);
        if (!ifr.ifr_ifindex) {
            perror("if_nametoindex");
            exit(0);
        }

        memset(&addr, 0, sizeof(addr));
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            perror("bind");
            exit(0);
        }
    }
    CanRaw(const CanRaw&) = delete;
    CanRaw& operator=(const CanRaw&) = delete;

    int s; /* can raw socket */
    struct sockaddr_can addr;
    struct ifreq ifr;

public:
    static CanRaw& GetInstance() {
        static CanRaw instance;
        return instance;
    }

    int Send(uint32_t id, const uint8_t* msg, int len) {
        struct can_frame frame;

        memset(&frame, 0, sizeof(frame));
        frame.can_id = id;
        frame.can_dlc = 8;
        for (int i = 0; i < len; i+=8) {
            int copylen = std::min(8, (int)(len - i));
            memcpy(frame.data, msg + i, copylen);
            /* send frame */
            if (write(s, &frame, sizeof(frame)) != sizeof(frame)) {
                perror("write");
                return 1;
            }
        }
        usleep(10000);
        return 0;
    }

    int Send(uint32_t id, std::vector<uint8_t> msg) {
        struct can_frame frame;

        memset(&frame, 0, sizeof(frame));
        frame.can_id = id;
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
        usleep(10000);
        return 0;
    }

    int Read(uint32_t& id, std::vector<uint8_t>& msg, uint32_t timeout_ms = 30) {
        struct can_frame frame;
        memset(&frame, 0, sizeof(frame));
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = timeout_ms * 1000;
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof(tv));
        if (read(s, &frame, sizeof(frame)) < 0) {
            return 1;
        }
        id = frame.can_id;
        msg.resize(frame.can_dlc);
        memcpy(msg.data(), frame.data, frame.can_dlc);
        return 0;
    }
};
