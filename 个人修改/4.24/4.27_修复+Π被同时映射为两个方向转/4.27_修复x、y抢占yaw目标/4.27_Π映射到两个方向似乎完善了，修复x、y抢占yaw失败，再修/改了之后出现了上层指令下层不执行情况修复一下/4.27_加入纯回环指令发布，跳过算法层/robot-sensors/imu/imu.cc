#include <iostream>
#include <fstream>
#include <bits/stdc++.h>
#include <string.h>
#include <thread>
#include <libserial/SerialPort.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#define CRC_BITNUM 8

using namespace std;

#define CRC32_POLYNOMIAL 0xEDB88320L

class IMUNode : public rclcpp::Node {
public:
    IMUNode(std::string name) : Node(name) {
        this->declare_parameter("port", "/dev/ttyACM1");
        usb_name_ = this->get_parameter("port").as_string();
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/robot/imu_raw", 10);

        bool port_opened = false;
        int max_retries = 10;
        int retry_delay_ms = 1000;

        for (int retry = 0; retry < max_retries && !port_opened; retry++) {
            std::ifstream test_file(usb_name_);
            if (!test_file.good()) {
                RCLCPP_WARN(this->get_logger(), "device file %s not found (%d/%d), waiting %d ms...",
                           usb_name_.c_str(), retry + 1, max_retries, retry_delay_ms);
                std::this_thread::sleep_for(std::chrono::milliseconds(retry_delay_ms));
                retry_delay_ms = std::min(retry_delay_ms * 2, 5000);
                continue;
            }

            try {
                sp_.Open(usb_name_);
                sp_.SetBaudRate(LibSerial::BaudRate::BAUD_230400);
                sp_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
                sp_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
                sp_.SetParity(LibSerial::Parity::PARITY_NONE);
                sp_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
                port_opened = true;
            } catch(const LibSerial::OpenFailed& e) {
                RCLCPP_ERROR(this->get_logger(), "failed to open port: %s (%d/%d)", e.what(), retry + 1, max_retries);
                if (sp_.IsOpen()) {
                    sp_.Close();
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(retry_delay_ms));
                retry_delay_ms = std::min(retry_delay_ms * 2, 5000);
            } catch(const LibSerial::AlreadyOpen& e) {
                RCLCPP_ERROR(this->get_logger(), "port already opened: %s", e.what());
                port_opened = true;
            } catch(const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "failed to open port: %s (%d/%d)", e.what(), retry + 1, max_retries);
                std::this_thread::sleep_for(std::chrono::milliseconds(retry_delay_ms));
                retry_delay_ms = std::min(retry_delay_ms * 2, 5000);
            }
        }

        if(!port_opened) {
            RCLCPP_ERROR(this->get_logger(), "达到最大重试次数，无法打开串口 %s", usb_name_.c_str());
            return;
        }
        
        if(sp_.IsOpen()) {
            RCLCPP_INFO(this->get_logger(), "port open success......");
        } else {
            RCLCPP_ERROR(this->get_logger(), "failed to open port");
            return;
        }

        gvalue_ = 9.81007;
        dvalue_ = M_PI / 180.0;
        serial_cnt_ = 39;
        updatetime_ = this->now();
        imutime_ = 0.0;
        reopen_ = false;
        thread_ = std::thread(&IMUNode::process, this);
    }

    ~IMUNode() {
        if(sp_.IsOpen()) {
            sp_.Close();
        }
        if(thread_.joinable()) {
            thread_.join();
        }
    }

private:
    void process() {
        while (rclcpp::ok()) {
            try {
                if (!sp_.IsOpen()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    continue;
                }

                // 检查是否有数据可读
                if (sp_.GetNumberOfBytesAvailable() == 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }

                size_t readcnt = sp_.GetNumberOfBytesAvailable();
                LibSerial::DataBuffer dataBuffer;
                
                // 读取数据，设置100ms超时
                sp_.Read(dataBuffer, readcnt, 100);
                
                // 将 DataBuffer 转换为 vector<uint8_t>
                std::vector<uint8_t> tmpbuf(dataBuffer.begin(), dataBuffer.end());

                tmpbuf.erase(std::remove(tmpbuf.begin(), tmpbuf.end(), '\r'), tmpbuf.end());
                tmpbuf.erase(std::remove(tmpbuf.begin(), tmpbuf.end(), '\n'), tmpbuf.end());

                buff_.insert(buff_.end(), tmpbuf.begin(), tmpbuf.end());
                auto msg_begin = std::find(buff_.begin(), buff_.end(), (uint8_t)'#');
                auto msg_end = std::find(buff_.begin(), buff_.end(), (uint8_t)'*');

                if (msg_begin == buff_.end() || msg_end == buff_.end())
                    continue;
                if (msg_end < msg_begin) {
                    buff_.erase(buff_.begin(), msg_end + 1);
                    RCLCPP_INFO(this->get_logger(), "drop data.");
                    continue;
                }
                if (buff_.end() - msg_end <= CRC_BITNUM)
                    continue;
                if (msg_begin != buff_.begin())
                    RCLCPP_INFO(this->get_logger(), "drop head.");
                std::string msg(msg_begin, msg_end + CRC_BITNUM + 1);
                try {
                    if (msg.compare(0, 8, "#RAWIMUA") == 0 && imutime_ > 1.0) {
                        uint32_t calcrc = CalcBlockCRC32((uint8_t*)msg.data() + 1, msg.size() - CRC_BITNUM - 2);
                        uint32_t msgcrc = static_cast<uint32_t>(std::stoul(GetSubstr(msg, '*', 1), nullptr, 16));
                        if (calcrc == msgcrc) {
                            int data[8];
                            double msgsec;
                            char comma;
                            std::stringstream ss(GetSubstr(msg, ';', '*'));
                            ss >> data[0] >> comma >> msgsec >> comma >> std::hex >> data[1] >> std::dec >> comma >> data[2] >> comma
                            >> data[3] >> comma >> data[4] >> comma >> data[5] >> comma >> data[6] >> comma >> data[7];
                            sensor_msgs::msg::Imu imu_data;
                            imu_data.header.stamp = updatetime_ + rclcpp::Duration::from_seconds(msgsec - imutime_);
                            imu_data.header.frame_id = "imu_frame";
                            imu_data.angular_velocity.x = dvalue_ * 1.52587890625e-05 * (double)data[7];
                            imu_data.angular_velocity.y = dvalue_ * -1.52587890625e-05 * (double)data[6];
                            imu_data.angular_velocity.z = dvalue_ * 2.31193773674242e-05 * (double)data[5];
                            imu_data.linear_acceleration.x = 7.48188018798828e-06 * (double)data[4];
                            imu_data.linear_acceleration.y = -7.48188018798828e-06 * (double)data[3];
                            imu_data.linear_acceleration.z = 7.48188018798828e-06 * (double)data[2];
                            imu_pub_->publish(imu_data);
                        } else {
                            RCLCPP_INFO(this->get_logger(), "RAWIMUA crc error, msgcrc:0x%08x, calcrc:0x%08x.", msgcrc, calcrc);
                        }
                    }
                    else if (msg.compare(0, 13, "#CORRIMUDATAA") == 0 && imutime_ > 1.0)
                    {
                        uint32_t calcrc = CalcBlockCRC32((uint8_t*)msg.data() + 1, msg.size() - CRC_BITNUM - 2);
                        uint32_t msgcrc = static_cast<uint32_t>(std::stoul(GetSubstr(msg, '*', 1), nullptr, 16));
                        if (calcrc == msgcrc)
                        {
                            char comma;
                            unsigned int week;
                            double msgsec;
                            double pitchrate, rollrate, yawrate;
                            double xacc, yacc, zacc;
                            std::stringstream ss(GetSubstr(msg, ';', '*'));
                            ss >> week >> comma >> msgsec >> comma >> pitchrate >> comma
                            >> rollrate >> comma >> yawrate >> comma >> xacc >> comma >> yacc >> comma >> zacc;
                            sensor_msgs::msg::Imu imu_data;
                            imu_data.header.stamp = updatetime_ + rclcpp::Duration::from_seconds(msgsec - imutime_);
                            imu_data.header.frame_id = "imu_frame";
                            imu_data.angular_velocity.x = pitchrate * 100.0f;
                            imu_data.angular_velocity.y = rollrate * 100.0f;
                            imu_data.angular_velocity.z = yawrate * 100.0f;
                            imu_data.linear_acceleration.x = xacc * 100.0f;
                            imu_data.linear_acceleration.y = yacc * 100.0f;
                            imu_data.linear_acceleration.z = zacc * 100.0f;
                            imu_pub_->publish(imu_data);
                        }
                        else
                            RCLCPP_INFO(this->get_logger(), "CORRIMUDATAA crc error, msgcrc:0x%08x, calcrc:0x%08x.", msgcrc, calcrc);
                    }
                    else if (msg.compare(0, 6, "#TIMEA") == 0)
                    {
                        uint32_t calcrc = CalcBlockCRC32((uint8_t*)msg.data() + 1, msg.size() - CRC_BITNUM - 2);
                        uint32_t msgcrc = static_cast<uint32_t>(std::stoul(GetSubstr(msg, '*', 1), nullptr, 16));
                        if (calcrc == msgcrc)
                        {
                            updatetime_ = this->now();
                            imutime_ = std::stod(GetSubstr(msg, ',', 6));
                        }
                        else
                            RCLCPP_INFO(this->get_logger(), "TIMEA crc error, msgcrc:0x%08x, calcrc:0x%08x.", msgcrc, calcrc);
                    }
                    else if (imutime_ > 1.0)
                        RCLCPP_INFO(this->get_logger(), "unkown msg: %s", msg.c_str());
                } catch (const std::invalid_argument& e) {
                    std::cerr << "[Error] Invalid input. Please enter a valid number." << std::endl;
                    reopen_ = true;
                } catch (const std::out_of_range& e) {
                    std::cerr << "[Error] Input is out of range for unsigned long." << std::endl;
                    reopen_ = true;
                }
                buff_.erase(buff_.begin(), msg_end + CRC_BITNUM + 1);
                if (reopen_) {
                    sp_.Close();
                    try {
                        sp_.Open(usb_name_);
                        sp_.SetBaudRate(LibSerial::BaudRate::BAUD_460800);
                        sp_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
                        sp_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
                        sp_.SetParity(LibSerial::Parity::PARITY_NONE);
                        sp_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
                    } catch(const std::exception& e) {
                        RCLCPP_ERROR(this->get_logger(), "Unable to reopen port: %s", e.what());
                        return;
                    }
                }
                reopen_ = false;
            } catch(const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Serial communication error: %s", e.what());
                reopen_ = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
        }
    }

    /* --------------------------------------------------------------------------
    Calculate a CRC value
    value: Value
    -------------------------------------------------------------------------- */
    unsigned long CalcCRC32Value(int value) {
        int i;
        unsigned long ulCRC;
        ulCRC = value;
        for ( i = 8 ; i > 0; --i ) {
            if ( ulCRC & 1 )
                ulCRC = ( ulCRC >> 1 ) ^ CRC32_POLYNOMIAL;
            else
                ulCRC >>= 1;
        }
        return ulCRC;
    }
    /* --------------------------------------------------------------------------
    Calculates the CRC-32 of a data block
    ulCount: Number of bytes in the data block
    ucBuff: Data block
    -------------------------------------------------------------------------- */
    unsigned long CalcBlockCRC32( uint8_t *ucBuff, unsigned long ulCount) {
        unsigned long ulTmp1;
        unsigned long ulTmp2;
        unsigned long ulCRC = 0;
        while ( ulCount-- != 0 ) {
            ulTmp1 = ( ulCRC >> 8 ) & 0x00FFFFFFL;
            ulTmp2 = CalcCRC32Value( ((int) ulCRC ^ *ucBuff++ ) & 0xFF );
            ulCRC = ulTmp1 ^ ulTmp2;
        }
        return ulCRC;
    }

    std::string GetSubstr(std::string& cmd, char first, char last)
    {
        size_t firstpos = cmd.find(first);
        size_t lastpos = cmd.find(last);
        if (firstpos != std::string::npos && lastpos != std::string::npos)
            return std::string(cmd.begin() + firstpos + 1, cmd.begin() + lastpos);
        return std::string("null");
    }

    std::string GetSubstr(std::string& cmd, char split, int first, int last = 0)
    {
        size_t pos = cmd.find(split);
        size_t lastpos = 0;
        while (pos != std::string::npos && first > 1) {
            pos = cmd.find(split, pos + 1);
            first--;
        }
        lastpos = cmd.find(split, pos + 1);
        while (lastpos != std::string::npos && last > 1) {
            lastpos = cmd.find(split, lastpos + 1);
            last--;
        }
        if (pos != std::string::npos)
            return std::string(cmd.begin() + pos + 1, lastpos != std::string::npos ? (cmd.begin() + lastpos) : cmd.end());
        return std::string("null");
    }

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    std::thread thread_;
    LibSerial::SerialPort sp_;
    std::vector<uint8_t> buff_;
    std::string usb_name_;
    rclcpp::Time updatetime_;
    double gvalue_, dvalue_, imutime_;
    uint32_t serial_cnt_;
    bool reopen_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<IMUNode>("robot_imu");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}