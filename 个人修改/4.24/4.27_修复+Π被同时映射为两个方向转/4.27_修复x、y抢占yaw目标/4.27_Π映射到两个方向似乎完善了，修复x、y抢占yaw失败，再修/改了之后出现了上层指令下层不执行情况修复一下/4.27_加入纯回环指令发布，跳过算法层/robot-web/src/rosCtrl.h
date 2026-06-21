#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <cstring>
#include <cmath>
#include <iostream>
#include <sstream>
#include <memory>
#include <vector>
#include <map>
#include <thread>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <mntent.h>
#include <errno.h>

class rosCtrl {
public:
    rosCtrl () {
    }
    ~rosCtrl() {}

    std::string HandleCommand(const std::string &command) {
        std::cout << "Command: " << command << std::endl;
        if (command.find("reboot") != std::string::npos) {
            system("/opt/deeproute/robot/restart.sh &");
            return "success";
        } else if (command.find("start") != std::string::npos)
            return execCommand("/opt/deeproute/robot/record.sh start");
        else if (command.find("webstop") != std::string::npos) {
            return execCommand("/opt/deeproute/robot/record.sh stop");
        } else if (command.find("stop") != std::string::npos) {
            return "success";
        }
        return "faild";
    }

private:

    std::string execCommand(const std::string& command) {
        std::array<char, 1024> buffer;
        std::string result;
        std::shared_ptr<FILE> pipe(popen(command.c_str(), "r"), [](FILE* fp) { if (fp) fclose(fp); });

        if (!pipe) {
            throw std::runtime_error("popen() failed!");
        }
        while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
            result += buffer.data();
        }
        return result;
    }
};