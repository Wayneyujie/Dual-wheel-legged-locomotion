#pragma once

#define ORIN_NODE
#include "common.h"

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

class CanProcess {
public:
    CanProcess(){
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
        recv_thread = std::thread(&CanProcess::RecvCanMsg, this);
    }
    ~CanProcess(){}

    int Cmd(std::vector<std::string>& cmd);

private:
    int s; /* can raw socket */
    struct sockaddr_can addr;
    struct ifreq ifr;

    std::thread recv_thread;
    int RecvCanMsg();
    int SendCanMsg(std::vector<uint8_t> msg);
};