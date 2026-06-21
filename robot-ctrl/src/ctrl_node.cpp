#include "ctrl_node.h"

std::shared_ptr<CanProcess> g_can_process;

void help() {
    std::cout << "cmd: sys/gpio/pwm/uart " << std::endl;
    std::cout << "     sys reboot" << std::endl;
    std::cout << "     gpio <w/r> <port> <pin> <1/0>" << std::endl;
    std::cout << "          MOTOR_POWER(转向电机供电控制)\t: " << MOTOR_POWER_GPIO_Port << " " << MOTOR_POWER_Pin << std::endl;
    std::cout << "          PANIC_BUTTON(紧急按钮输入)\t: " << PANIC_BUTTON_GPIO_Port << " " << PANIC_BUTTON_Pin << std::endl;
    std::cout << "          WHEEL_SENSOR_POWER(轮速传感器供电)\t: " << WHEEL_SENSOR_POWER_GPIO_Port << " " << WHEEL_SENSOR_POWER_Pin << std::endl;
    std::cout << "          RB_LIGHT(右后灯)\t: " << RB_LIGHT_GPIO_Port << " " << RB_LIGHT_Pin << std::endl;
    std::cout << "          MODE_LIGHT(模式灯)\t: " << MODE_LIGHT_GPIO_Port << " " << MODE_LIGHT_Pin << std::endl;
    std::cout << "          HORN(喇叭)\t: " << HORN_GPIO_Port << " " << HORN_Pin << std::endl;
    std::cout << "          HIGH_SPEED(高速模式)\t: " << HIGH_SPEED_GPIO_Port << " " << HIGH_SPEED_Pin << std::endl;
    std::cout << "          LOW_SPEED(低速模式)\t: " << LOW_SPEED_GPIO_Port << " " << LOW_SPEED_Pin << std::endl;
    std::cout << "          POWER_ERROR(轮速传感器过流)\t: " << POWER_ERROR_GPIO_Port << " " << POWER_ERROR_Pin << std::endl;
    std::cout << "          BACK(倒车使能)\t: " << BACK_GPIO_Port << " " << BACK_Pin << std::endl;
    std::cout << "          BRAKE_IN(原车刹车输入)\t: " << BRAKE_IN_GPIO_Port << " " << BRAKE_IN_Pin << std::endl;
    std::cout << "          BRAKE_OUT(刹车输出)\t: " << BRAKE_OUT_GPIO_Port << " " << BRAKE_OUT_Pin << std::endl;
    std::cout << "          MODE_BUTTON(模式按钮)\t: " << MODE_BUTTON_GPIO_Port << " " << MODE_BUTTON_Pin << std::endl;
    std::cout << "          BRAKE_POWER(刹车供电使能)\t: " << BRAKE_POWER_GPIO_Port << " " << BRAKE_POWER_Pin << std::endl;
    std::cout << "          AUTO_LOW(继电器的控制信号)\t: " << AUTO_LOW_GPIO_Port << " " << AUTO_LOW_Pin << std::endl;
    std::cout << "          LB_LIGHT(左后灯)\t: " << LB_LIGHT_GPIO_Port << " " << LB_LIGHT_Pin << std::endl;
    std::cout << "     pwm <open/close> <gas(0-100)> " << std::endl;
    std::cout << "     uart <data> " << std::endl;
    std::cout << "          uart 01.02.03.04" << std::endl;
}

std::vector<std::string> split(const std::string &s, char delimiter=' ') {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(s);
    while (std::getline(tokenStream, token, delimiter)) {
        tokens.push_back(token);
    }
    return tokens;
}

void CmdCallback(const std_msgs::String::ConstPtr& msg)
{
    std::string cmd = msg->data;
    ROS_INFO("Received command: %s", cmd.c_str());
    std::vector<std::string> tokens = split(cmd);
    if (tokens.size() == 0) {
        ROS_WARN("Invalid command: %s", cmd.c_str());
        return;
    }
    if (g_can_process != nullptr)
        g_can_process->Cmd(tokens);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_ctrl");
    ros::NodeHandle nh("~");

    g_can_process = std::make_shared<CanProcess>();

    if (argc > 1 && std::string(argv[1]) == "help") {
        help();
        return 0;
    }
    if (argc > 1) {
        std::vector<std::string> cmd;
        for (int i = 1; i < argc; i++) {
            cmd.push_back(std::string(argv[i]));
            std::cout << "cmd: " << cmd.back() << std::endl;
        }
        g_can_process->Cmd(cmd);
        ROS_INFO("Node exited");
        usleep(100000); // wait for can bus to process command
    } else {
        ros::Subscriber sub = nh.subscribe("cmd", 10, CmdCallback);
        ROS_INFO("Node spin");
        ros::spin();
    }
    return 0;
}
