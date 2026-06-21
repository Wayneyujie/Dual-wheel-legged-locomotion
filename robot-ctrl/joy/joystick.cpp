// Serial Joystick Publisher Node
// 接收串口HEX数据，解析后发布到joy_stick topic
// 数据格式: AA(1字节header) + X(2字节,小端序) + Y(2字节,小端序) + Button(1字节) + KEY1(1字节) + KEY2(1字节) + KEY3(1字节) + Checksum(1字节)
// X和Y是4位HEX，即2字节 uint16_t (0-65535)，映射到 -1.0 ~ 1.0

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cstdint>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>
#include <cstring>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

using namespace std::chrono_literals;

// 数据包结构 (共10字节)
// | Header | X_L | X_H | Y_L | Y_H | Button | KEY1 | KEY2 | KEY3 | Checksum |
// |  0xAA  |  uint16_t |  uint16_t |  uint8_t | uint8_t | uint8_t | uint8_t | uint8_t |
// X和Y为小端序（低字节在前）
constexpr uint8_t HEADER_BYTE = 0xAA;
constexpr size_t PACKET_SIZE = 10;  // 1 + 2 + 2 + 1 + 1 + 1 + 1 + 1 = 10 bytes

// 默认校准值
constexpr uint16_t DEFAULT_MIN_VALUE_X = 0;      // 最小值
constexpr uint16_t DEFAULT_CENTER_VALUE_X = 34000;  // 中心值
constexpr uint16_t DEFAULT_MAX_VALUE_X = 65535;  // 最大值
constexpr uint16_t DEFAULT_MIN_VALUE_Y = 0;      // 最小值
constexpr uint16_t DEFAULT_CENTER_VALUE_Y = 33000;  // 中心值
constexpr uint16_t DEFAULT_MAX_VALUE_Y = 65535;  // 最大值

class SerialJoystick : public rclcpp::Node
{
public:
    SerialJoystick()
    : Node("serial_joystick"), serial_fd_(-1)
    {
        // 声明参数
        this->declare_parameter<std::string>("serial_port", "/dev/ttyTHS1");
        this->declare_parameter<int>("baud_rate", 9600);
        
        // X轴校准参数
        this->declare_parameter<int>("x_min", DEFAULT_MIN_VALUE_X);      // X轴最小值
        this->declare_parameter<int>("x_center", DEFAULT_CENTER_VALUE_X); // X轴中心值
        this->declare_parameter<int>("x_max", DEFAULT_MAX_VALUE_X);      // X轴最大值
        
        // Y轴校准参数
        this->declare_parameter<int>("y_min", DEFAULT_MIN_VALUE_Y);      // Y轴最小值
        this->declare_parameter<int>("y_center", DEFAULT_CENTER_VALUE_Y); // Y轴中心值
        this->declare_parameter<int>("y_max", DEFAULT_MAX_VALUE_Y);      // Y轴最大值
        
        // 死区阈值
        this->declare_parameter<double>("dead_zone", 0.03);  // 死区阈值，消除中心漂移
        
        // 获取参数
        serial_port_ = this->get_parameter("serial_port").as_string();
        baud_rate_ = this->get_parameter("baud_rate").as_int();
        
        x_min_ = this->get_parameter("x_min").as_int();
        x_center_ = this->get_parameter("x_center").as_int();
        x_max_ = this->get_parameter("x_max").as_int();
        
        y_min_ = this->get_parameter("y_min").as_int();
        y_center_ = this->get_parameter("y_center").as_int();
        y_max_ = this->get_parameter("y_max").as_int();
        
        dead_zone_ = this->get_parameter("dead_zone").as_double();
        
        // 验证参数有效性
        if (x_min_ >= x_center_ || x_center_ >= x_max_) {
            RCLCPP_ERROR(this->get_logger(), "X轴参数无效: min(%d) < center(%d) < max(%d)", 
                        x_min_, x_center_, x_max_);
        }
        if (y_min_ >= y_center_ || y_center_ >= y_max_) {
            RCLCPP_ERROR(this->get_logger(), "Y轴参数无效: min(%d) < center(%d) < max(%d)", 
                        y_min_, y_center_, y_max_);
        }
        
        // 创建发布者 - 发布到joy_stick topic (摇杆数据，x/y映射到-1~1)
        joy_publisher_ = this->create_publisher<sensor_msgs::msg::Joy>("/robot/joy", 10);
        
        // 初始化串口
        if (!init_serial()) {
            RCLCPP_ERROR(this->get_logger(), "无法初始化串口 %s", serial_port_.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "串口 %s 已打开，波特率: %d", serial_port_.c_str(), baud_rate_);
            RCLCPP_INFO(this->get_logger(), "X轴校准: min=%d, center=%d, max=%d", x_min_, x_center_, x_max_);
            RCLCPP_INFO(this->get_logger(), "Y轴校准: min=%d, center=%d, max=%d", y_min_, y_center_, y_max_);
            RCLCPP_INFO(this->get_logger(), "死区阈值: %.3f", dead_zone_);
            RCLCPP_INFO(this->get_logger(), "发布topic: /joy_stick");
        }
        
        // 创建定时器，定期读取串口数据
        timer_ = this->create_wall_timer(
            10ms, std::bind(&SerialJoystick::read_serial_callback, this));
    }
    
    ~SerialJoystick()
    {
        if (serial_fd_ >= 0) {
            close(serial_fd_);
            RCLCPP_INFO(this->get_logger(), "串口已关闭");
        }
    }

private:
    bool init_serial()
    {
        // 打开串口
        serial_fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (serial_fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "打开串口失败: %s", strerror(errno));
            return false;
        }
        
        // 配置串口
        struct termios tty;
        memset(&tty, 0, sizeof(tty));
        
        if (tcgetattr(serial_fd_, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "获取串口属性失败: %s", strerror(errno));
            close(serial_fd_);
            serial_fd_ = -1;
            return false;
        }
        
        // 设置波特率
        speed_t baud;
        switch (baud_rate_) {
            case 9600:   baud = B9600;   break;
            case 19200:  baud = B19200;  break;
            case 38400:  baud = B38400;  break;
            case 57600:  baud = B57600;  break;
            case 115200: baud = B115200; break;
            case 230400: baud = B230400; break;
            case 460800: baud = B460800; break;
            default:     baud = B9600; break;
        }
        cfsetispeed(&tty, baud);
        cfsetospeed(&tty, baud);
        
        // 8N1 配置
        tty.c_cflag &= ~PARENB;        // 无校验
        tty.c_cflag &= ~CSTOPB;        // 1位停止位
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;            // 8位数据位
        tty.c_cflag &= ~CRTSCTS;       // 无硬件流控
        tty.c_cflag |= CREAD | CLOCAL; // 启用接收，忽略调制解调器控制线
        
        // 原始模式
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
        tty.c_oflag &= ~OPOST;
        
        // 非阻塞读取
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        
        if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "设置串口属性失败: %s", strerror(errno));
            close(serial_fd_);
            serial_fd_ = -1;
            return false;
        }
        
        // 清空输入输出缓冲区
        tcflush(serial_fd_, TCIOFLUSH);
        
        return true;
    }
    
    void read_serial_callback()
    {
        if (serial_fd_ < 0) {
            return;
        }
        
        uint8_t byte;
        ssize_t n;
        
        // 读取所有可用数据
        while ((n = read(serial_fd_, &byte, 1)) > 0) {
            // 状态机处理数据
            process_byte(byte);
        }
    }
    
    void process_byte(uint8_t byte)
    {
        switch (parse_state_) {
            case ParseState::WAIT_HEADER:
                if (byte == HEADER_BYTE) {
                    buffer_[0] = byte;
                    buffer_index_ = 1;
                    parse_state_ = ParseState::READ_DATA;
                }
                break;
                
            case ParseState::READ_DATA:
                buffer_[buffer_index_++] = byte;
                if (buffer_index_ >= PACKET_SIZE) {
                    // 数据包完整，验证并处理
                    if (validate_checksum()) {
                        parse_and_publish();
                    } else {
                        RCLCPP_WARN(this->get_logger(), "校验和错误");
                    }
                    parse_state_ = ParseState::WAIT_HEADER;
                    buffer_index_ = 0;
                }
                break;
        }
    }
    
    bool validate_checksum()
    {
        // 校验和计算: 所有字节之和（除了最后的校验和本身）
        // checksum = header + X_L + X_H + Y_L + Y_H + button + KEY1 + KEY2 + KEY3
        
        uint8_t calculated_sum = buffer_[0] +   // header
                                 buffer_[1] +   // X低字节
                                 buffer_[2] +   // X高字节
                                 buffer_[3] +   // Y低字节
                                 buffer_[4] +   // Y高字节
                                 buffer_[5] +   // button
                                 buffer_[6] +   // KEY1
                                 buffer_[7] +   // KEY2
                                 buffer_[8];    // KEY3
        
        // 读取接收到的校验和
        uint8_t received_sum = buffer_[9];
        
        return calculated_sum == received_sum;
    }
    
    // 将uint16_t值映射到 -1.0 ~ 1.0 范围，并应用死区校准
    // min_value: 最小值，映射到 -1.0
    // center_value: 中心值，映射到 0.0
    // max_value: 最大值，映射到 1.0
    float map_to_normalized(uint16_t raw_value, uint16_t min_value, uint16_t center_value, uint16_t max_value)
    {
        float normalized = 0.0f;
        
        // 限制在有效范围内
        if (raw_value <= min_value) {
            normalized = -1.0f;
        } else if (raw_value >= max_value) {
            normalized = 1.0f;
        } else if (raw_value <= center_value) {
            // 在 [min, center] 范围内，线性映射到 [-1.0, 0.0]
            if (center_value > min_value) {
                double range = static_cast<double>(center_value) - static_cast<double>(min_value);
                double offset = static_cast<double>(raw_value) - static_cast<double>(min_value);
                normalized = static_cast<float>(-1.0 + (offset / range));  // -1.0 到 0.0
            } else {
                normalized = 0.0f;
            }
        } else {
            // 在 [center, max] 范围内，线性映射到 [0.0, 1.0]
            if (max_value > center_value) {
                double range = static_cast<double>(max_value) - static_cast<double>(center_value);
                double offset = static_cast<double>(raw_value) - static_cast<double>(center_value);
                normalized = static_cast<float>(offset / range);  // 0.0 到 1.0
            } else {
                normalized = 0.0f;
            }
        }
        
        // 应用死区：如果绝对值小于死区阈值，则归零
        if (std::abs(normalized) < dead_zone_) {
            return 0.0f;
        }
        return normalized;
    }
    
    void parse_and_publish()
    {
        // 解析X值（小端序：低字节在前）
        uint16_t x = static_cast<uint16_t>(buffer_[1]) |
                    (static_cast<uint16_t>(buffer_[2]) << 8);
        
        // 解析Y值（小端序：低字节在前）
        uint16_t y = static_cast<uint16_t>(buffer_[3]) |
                    (static_cast<uint16_t>(buffer_[4]) << 8);
        
        // 解析Button值（1字节）
        uint8_t button = buffer_[5];
        
        // 解析KEY1, KEY2, KEY3（各1字节）
        uint8_t key1 = buffer_[6];
        uint8_t key2 = buffer_[7];
        uint8_t key3 = buffer_[8];
        
        // 创建并发布Joy消息
        auto joy_msg = sensor_msgs::msg::Joy();
        joy_msg.header.stamp = this->now();
        joy_msg.header.frame_id = "joy_stick";
        
        // axes: x和y映射到 -1.0 ~ 1.0
        // axes[0] = x, axes[1] = y
        joy_msg.axes.resize(2);
        joy_msg.axes[0] = map_to_normalized(x, x_min_, x_center_, x_max_);  // X轴: -1.0 ~ 1.0
        joy_msg.axes[1] = map_to_normalized(y, y_min_, y_center_, y_max_);  // Y轴: -1.0 ~ 1.0
        
        // buttons: button, key1, key2, key3
        // buttons[0] = button, buttons[1] = key1, buttons[2] = key2, buttons[3] = key3
        joy_msg.buttons.resize(4);
        joy_msg.buttons[0] = static_cast<int32_t>(button);
        joy_msg.buttons[1] = static_cast<int32_t>(key1);
        joy_msg.buttons[2] = static_cast<int32_t>(key2);
        joy_msg.buttons[3] = static_cast<int32_t>(key3);
        
        joy_publisher_->publish(joy_msg);
        
        // 日志输出
        // RCLCPP_INFO(this->get_logger(), "Joy: axes[%.3f, %.3f] buttons[%d, %d, %d, %d]", 
        //             joy_msg.axes[0], joy_msg.axes[1],
        //             joy_msg.buttons[0], joy_msg.buttons[1], joy_msg.buttons[2], joy_msg.buttons[3]);
    }
    
    // 串口相关
    int serial_fd_;
    std::string serial_port_;
    int baud_rate_;
    
    // 校准参数
    int x_min_;      // X轴最小值
    int x_center_;   // X轴中心值
    int x_max_;      // X轴最大值
    
    int y_min_;      // Y轴最小值
    int y_center_;   // Y轴中心值
    int y_max_;      // Y轴最大值
    
    double dead_zone_;    // 死区阈值
    
    // 解析状态机
    enum class ParseState {
        WAIT_HEADER,
        READ_DATA
    };
    ParseState parse_state_ = ParseState::WAIT_HEADER;
    uint8_t buffer_[PACKET_SIZE];
    size_t buffer_index_ = 0;
    
    // ROS2相关
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_publisher_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SerialJoystick>());
    rclcpp::shutdown();
    return 0;
}
