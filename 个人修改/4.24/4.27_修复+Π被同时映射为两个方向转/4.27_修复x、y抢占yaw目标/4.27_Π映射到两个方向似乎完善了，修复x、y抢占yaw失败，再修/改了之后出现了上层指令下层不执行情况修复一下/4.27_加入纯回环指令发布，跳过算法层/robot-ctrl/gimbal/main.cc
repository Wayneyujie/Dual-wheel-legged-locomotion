#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>

#include "motor.h"
#include "Fusion.h"

class GimbalNode : public rclcpp::Node
{
public:
    GimbalNode()
    : Node("gimbal_node")
    {
        // Declare and get parameters
        this->declare_parameter<std::string>("imu_topic", "/robot/imu_raw");
        this->declare_parameter<uint8_t>("yaw_motor", 4);
        this->declare_parameter<uint8_t>("pitch_motor", 2);
        this->declare_parameter<uint8_t>("roll_motor", 1);
        this->declare_parameter<double>("yaw_mechanical_angle", 270.0f);  // rad/s
        // Initialize parameters
        imu_topic_ = this->get_parameter("imu_topic").as_string();
        m_yaw_motor_ = std::make_shared<Motor>(this->get_parameter("yaw_motor").as_int());
        m_pitch_motor_ = std::make_shared<Motor>(this->get_parameter("pitch_motor").as_int());
        m_roll_motor_ = std::make_shared<Motor>(this->get_parameter("roll_motor").as_int());
        yaw_mechanical_angle_ = this->get_parameter("yaw_mechanical_angle").as_double();
        FusionAhrsInitialise(&ahrs_);
        float yaw = yaw_mechanical_angle_ * M_PI / 180.0f - m_yaw_motor_->GetMechanicalAngle();
        usleep(10000);
        m_yaw_motor_->SetAngle(-yaw);
        m_pitch_motor_->SetAngle(0);
        m_roll_motor_->SetAngle(0);
        m_yaw_motor_->enable();
        m_pitch_motor_->enable();
        m_roll_motor_->enable();
        // Subscriber: IMU feedback (optional, for demonstration)
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, 10, std::bind(&GimbalNode::imu_callback, this, std::placeholders::_1));
        mode_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/robot/mode", 10, std::bind(&GimbalNode::mode_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Gimbal node started.");
    }

private:
    void mode_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        if (msg->data == "head")
            m_yaw_motor_->SetAngle(0);
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        FusionVector gyroscope, accelerometer;
        gyroscope.axis.x = msg->angular_velocity.x * 180.0 / M_PI;
        gyroscope.axis.y = msg->angular_velocity.y * 180.0 / M_PI;
        gyroscope.axis.z = msg->angular_velocity.z * 180.0 / M_PI;
        accelerometer.axis.x = msg->linear_acceleration.x / 9.81;
        accelerometer.axis.y = msg->linear_acceleration.y / 9.81;
        accelerometer.axis.z = msg->linear_acceleration.z / 9.81;
        FusionAhrsUpdateNoMagnetometer(&ahrs_, gyroscope, accelerometer, 0.01f);
        const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs_));
        set_motor(euler);
    }

    void set_motor(const FusionEuler& euler)
    {
        float threshold = 3.0f * M_PI / 180.0f;
        float roll = (euler.angle.roll + target_roll_) * M_PI / 180.0f;
        float pitch = (euler.angle.pitch + target_pitch_) * M_PI / 180.0f;
        m_roll_motor_->SetAngle(roll);
        m_pitch_motor_->SetAngle(-pitch);
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;

    float target_yaw_ = 0, target_pitch_ = 0, target_roll_ = 0;
    std::string imu_topic_;
    std::shared_ptr<Motor> m_yaw_motor_, m_pitch_motor_, m_roll_motor_;

    FusionAhrs ahrs_;
    float yaw_mechanical_angle_ = 260.0f;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GimbalNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
