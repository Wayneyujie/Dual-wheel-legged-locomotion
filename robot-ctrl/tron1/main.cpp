#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <nav_msgs/msg/path.hpp>
#include "rclcpp/rclcpp.hpp"
#include <tf2/LinearMath/Quaternion.h> 
#include <tf2/LinearMath/Matrix3x3.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>  


#include <Eigen/Dense>
#include <queue>

#include "tron1.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

using namespace TronRobot; 

#define MOVE_MEMBERS \
    X(M0_STATIC, 0)  \
    X(M1_FORWARD)    \
    X(M1_FAST)       \
    X(M2_CLIMB)      \
    X(M3_SPIN)       \
    X(M4_CURVE)      \
    X(S0_POSITION)   \
    X(S1_POSSTATIC) 


enum MOVE_LISTS {
#define X(name, ...) name,  
    MOVE_MEMBERS
#undef X
    MOVE_MAX
};

const std::string MOVE_NAME[MOVE_MAX] = {
#define X(name, ...) #name,  
    MOVE_MEMBERS
#undef X
};

template<typename T>
T dclr_get_param(rclcpp::Node* node, const std::string & name, const T& value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, value);
    }
    return node->get_parameter(name).get_value<T>();
}


class PIDCtrl {
public:
    struct PIDParam {
        double p, i, d, min_output, max_output, max_speed, max_val;
        double integral_time, dt;
        double mode;
    };

    PIDCtrl(PIDParam param)
        : param_(param) { }

    double calc(double error) {
        integral_.push(error * param_.dt);
        integral_sum_ += error * param_.dt;
        if ((double)integral_.size() > param_.integral_time / param_.dt) {
            integral_sum_ -= integral_.front();
            integral_.pop();
        }
        double derivative = (error - last_error_) / param_.dt;
        double output = param_.p * error + param_.i * integral_sum_ + param_.d * derivative;
        last_error_ = error;
        return std::clamp(output, param_.min_output, param_.max_output);
    }

    double output(double error) {
        if (param_.mode < 1.0)
            return calc(error);
        else
            return calc_add(error);
    }

    double calc_add(double error) {
        // 标准增量式PID公式：Δu = KpΔe + Ki e(k) + Kd(Δe - Δe_prev)
        double delta_e = error - last_error_;  // Δe = e(k) - e(k-1)
        double delta_e_prev = last_error_ - last_last_error_;  // Δe_prev = e(k-1) - e(k-2)
        double increase = param_.p * delta_e + param_.i * error + param_.d * (delta_e - delta_e_prev);

        // 更新偏差历史
        last_last_error_ = last_error_;
        last_error_ = error;

        // 累加增量并限制输出范围
        last_output_ = std::clamp(last_output_ + increase, param_.min_output, param_.max_output);
        return last_output_;
    }

    void clear() {
        last_error_ = 0.;
        integral_sum_ = 0.;
        last_output_ = 0.;
        last_last_error_ = 0.;
        std::queue<double> empty_queue;
        integral_.swap(empty_queue);
    }

    void updateParam(const PIDParam& new_param) {
        this->param_ = new_param;
    }

    PIDParam param_;

private:
    double last_error_ = 0., integral_sum_ = 0.;
    double last_output_ = 0., last_last_error_ = 0.;
    std::queue<double> integral_;
};

class Tron1Node : public TronRobot, public rclcpp::Node {
public:
    Tron1Node() : TronRobot(), Node("tron1_node") {
        parse_parameters();
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/robot/odom", 10);
        mode_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot/mode", 10,
            std::bind(&Tron1Node::ModeCallback, this, std::placeholders::_1));
        joy_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot/remote_joy", 10,
            std::bind(&Tron1Node::JoyCallback, this, std::placeholders::_1));
        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/planner/path", 10,
            std::bind(&Tron1Node::PathCallback, this, std::placeholders::_1));
        yaw_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/robot/remote_angle", 10,
            std::bind(&Tron1Node::YawCallback, this, std::placeholders::_1));

        speed_gain_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/robot/remote_speed", 10,
            std::bind(&Tron1Node::SpeedGainCallback, this, std::placeholders::_1));

        // point_sub_ = create_subscription<std_msgs::msg::String>(
        //     "/robot/remote_point", 10,
        //     std::bind(&Tron1Node::PointCallback, this, std::placeholders::_1));

        x_linear_pub_ = this->create_publisher<std_msgs::msg::Float64>("/x_linear", 10);
        z_angular_pub_ = this->create_publisher<std_msgs::msg::Float64>("/z_angular", 10);

        x_output_pub_ = this->create_publisher<std_msgs::msg::Float64>("/x_output", 10);
        z_output_pub_ = this->create_publisher<std_msgs::msg::Float64>("/z_output", 10); 
        
        // 位置和角度偏差发布器
        pos_error_pub_ = this->create_publisher<std_msgs::msg::Float64>("/position_error", 10);
        x_speed_pub_ = this->create_publisher<std_msgs::msg::Float64>("/x_speed", 10);
        // 相对目标点信息发布器
        target_rel_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/target_relative", 10);
        target_abs_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/target_absolute", 10);

        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&Tron1Node::on_parameter_change, this, std::placeholders::_1));

        target_abs_.x() = 0;
        target_abs_.y() = 0;

    }

    void JoyCallback(const std_msgs::msg::String::SharedPtr msg) {
        try {
            auto json_msg = json::parse(msg->data);
            if (json_msg.contains("axes") && json_msg.contains("buttons")) {
                std::vector<double> axes;//left: x, left:y, right: x, right:y
                std::vector<int> buttons;//[A,B,0,X,Y,0,L1,R1,L2,R2,0,0,0,0,0]
                for (const auto& axis : json_msg["axes"])
                    axes.push_back(axis.get<double>());
                for (const auto& button : json_msg["buttons"])
                    buttons.push_back(button.get<int>());
                if (std::abs(axes[1]) > 1e-6 || std::abs(axes[2]) > 1e-6)
                    set_mode(Mode::TWIST, -axes[1] * max_x_output, 0, -axes[2] * max_z_output);
                int L1 = buttons[6], R1 = buttons[7], L2 = buttons[8], R2 = buttons[9];
                int A = buttons[0], B = buttons[1], X = buttons[3], Y = buttons[4];
                if (L1 && B) set_mode(Mode::STAND);
                if (L1 && Y) set_mode(Mode::WALK);
                if (L1 && A) set_mode(Mode::SIT);
                if (L1 && X) set_mode(Mode::RECOVER);
                if (R2) set_mode(Mode::STOP);
                if (L2 && Y) set_mode(Mode::HEIGHT, 1);
                if (L2 && A) set_mode(Mode::HEIGHT, -1);
            } else {
                RCLCPP_WARN(this->get_logger(), "JoyCallback: no axes or buttons");
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "JoyCallback: %s", e.what());
        }
    }

    void DebugPathQueue() {
        static rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr debug_path_pub_ = nullptr;
        if (!debug_path_pub_)
            debug_path_pub_ = create_publisher<nav_msgs::msg::Path>("/debug/path", 10);
        nav_msgs::msg::Path path;
        path.header.stamp = now();
        path.header.frame_id = "map";
        for (const auto& pose : path_queue_) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.pose.position.x = pose.x();
            pose_stamped.pose.position.y = pose.y();
            pose_stamped.pose.position.z = pose.z();
            path.poses.push_back(pose_stamped);
        }
        debug_path_pub_->publish(path);
    }

    void PathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "PathCallback: %ld poses", msg->poses.size());
        std::unique_lock<std::mutex> lock(path_queue_mutex_);
        path_queue_.clear();
        if (SetPath(msg, path_queue_)) {
            lock.unlock();
            DebugPathQueue();
            PushPoint();
            RCLCPP_INFO(get_logger(), "PathCallback: success");
        }
        else
            RCLCPP_ERROR(get_logger(), "PathCallback: failed");
    }

    void YawCallback(const std_msgs::msg::Int32::SharedPtr message) {
        target_abs_yaw_ = rotate_z_now_ - (static_cast<double>(message->data) / 180.0) * M_PI;
        RotateOn();
        RCLCPP_INFO(get_logger(), "Received yaw: %f ", target_abs_yaw_);
    }

    void SpeedGainCallback(const std_msgs::msg::Int32::SharedPtr message) {
        double gain = static_cast<double>(message->data);

        speed_gain_ = (gain > 10.0 && gain < 100.1 ) ? (3.0 * gain / 100.0) : 0.0;

        RCLCPP_INFO(get_logger(), "Received speed gain: %f, %f ", gain, speed_gain_);
    }

    void ModeCallback(const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "ModeCallback: %s", msg->data.c_str()); 
        if (msg->data == "stand") {
            stand();
        } else if (msg->data == "walk") {
            walk();
        } else if (msg->data == "sit") {
            sit();
        } else if (msg->data == "stair on") {
            stair(true);
        } else if (msg->data == "stair off") {
            stair(false);
        } else if (msg->data == "stop") {
            stop();
        } else if (msg->data == "odometry") {
            set_mode(Mode::ODOMETRY, true);
        } else if (msg->data == "imu") {
            set_mode(Mode::IMU, true);
        } else if (msg->data == "start") {
            stand();
            walk();
            start_move_ = true;
        } else if (msg->data == "end") {
            start_move_ = false;
        } else if (msg->data == "static") {
            {
                std::lock_guard<std::mutex> path_queue_lock(path_queue_mutex_);
                std::lock_guard<std::mutex> odom_lock(odom_mutex_);
                path_queue_.clear();
                path_queue_.push_back(Eigen::Vector3d(now_odom_.pose.pose.position.x, now_odom_.pose.pose.position.y, GetYaw(now_odom_)));
            }
            start_move_ = true;
        }
    } 

    void PointCallback(const std_msgs::msg::String::SharedPtr message) {
        json json_message = json::parse(message->data);

        target_abs_.x() = json_message["x"].get<double>();
        target_abs_.y() = json_message["y"].get<double>();

        target_abs_yaw_ = calculateRelativeAngle(json_message["x"].get<double>() - shift_x_now_, json_message["y"].get<double>() - shift_y_now_);

        PositionOn();
        RCLCPP_INFO(get_logger(), "Received points: %f %f", target_abs_.x(), target_abs_.y());

    }

    void received_message(const std::string& message) {
        json json_message = json::parse(message);
        if (json_message["title"].get<std::string>().find("response") != std::string::npos)
            RCLCPP_INFO(get_logger(), "received_message: %s", message.c_str());
        if (json_message["title"] == "notify_robot_info") {
            std::string status = json_message["data"]["status"].get<std::string>();
            int battery = std::stoi(json_message["data"]["battery"].get<std::string>());
            // RCLCPP_DEBUG(get_logger(), "status: %s, battery: %d", status.c_str(), battery);
            if (mode_map_.count(status)) {
                std::lock_guard<std::mutex> lock(mode_mutex_);
                mode_ = mode_map_.at(status);
                battery_ = battery;
                mode_cv_.notify_all();
            }
            else if (status == "ERROR_FALLOVER" || status == "ERROR_RECOVER") {
                set_mode(Mode::RECOVER);
            } else if (status == "UNKNOW") {
                set_mode(Mode::STAND);
            }
            if (!has_odom_)
                set_mode(Mode::ODOMETRY, true);
        } else if (json_message["title"] == "notify_odom") {
            has_odom_ = true;
            PublishOdom(json_message["data"]);
        }
    }

    bool walk() {
        return wait_for_mode(Mode::WALK);
    }

    bool sit() {
        return wait_for_mode(Mode::SIT);
    }

    bool stand() {
        return wait_for_mode(Mode::STAND);
    }

    bool stair(bool enable) {
        set_mode(Mode::STAIR, enable);
        return wait_for_mode(Mode::STAIR);
    }

    bool stop() {
        set_mode(Mode::STOP);
        return true;
    }

private:
    Eigen::Vector2d relativeToAbsolute(double x_rel, double y_rel, double current_x, double current_y, double yaw) {
        Eigen::Vector2d abs_coord;
        abs_coord.x() = current_x + x_rel * cos(yaw) - y_rel * sin(yaw);
        abs_coord.y() = current_y + x_rel * sin(yaw) + y_rel * cos(yaw);
        return abs_coord;
    }

    double calculateDistance(double x1, double y1, double x2, double y2) {
        return sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
    }

    double calculateRelativeAngle(double x_rel, double y_rel) {
        return atan2(y_rel, x_rel);  // 范围: [-π, π]
    }

    bool wait_for_mode(Mode mode) {
        set_mode(mode);
        std::unique_lock<std::mutex> lock(mode_mutex_);
        mode_cv_.wait_for(lock, std::chrono::seconds(5), [this, mode]() { return mode_ == mode; });
        return mode_ == mode;
    }

    void parse_parameters() {
        position_ctl_on_ = dclr_get_param<int>(this, "position_ctl_on", 0);
        sx_target_ = dclr_get_param<double>(this, "sx_target", 0.0);  // 相对x目标 (前方为正)
        sy_target_ = dclr_get_param<double>(this, "sy_target", 0.0);  // 相对y目标 (左方为正)
        sz_target_ = dclr_get_param<double>(this, "sz_target", 0.0);  // 相对y目标 (左方为正)

        vx_target_ = dclr_get_param<double>(this, "ax_target", 0.0);          
        vz_target_ = dclr_get_param<double>(this, "az_target", 0.0);
        pid_rate_x_ = dclr_get_param<double>(this, "axpid_rate", 0.02);
        pid_rate_z_ = dclr_get_param<double>(this, "azpid_rate", 0.02);  
        static_yaw_ = dclr_get_param<double>(this, "static_yaw", 0.0);      
        static_distance_threshold_ = dclr_get_param<double>(this, "static_distance_threshold", 0.05); // 距离控制阈值 (m)
        static_yaw_threshold_ = dclr_get_param<double>(this, "static_yaw_threshold", 0.05); // 角度控制阈值 (rad)

        for (int i = 0; i < MOVE_MAX; ++i) {
            std::string m_prefix = MOVE_NAME[i];
            PIDCtrl::PIDParam x_pid_param;
            x_pid_param.mode =          dclr_get_param<double>(this, m_prefix + ".x_pid.pid_mode",       0);
            x_pid_param.p =             dclr_get_param<double>(this, m_prefix + ".x_pid.kp",             4.0);          
            x_pid_param.i =             dclr_get_param<double>(this, m_prefix + ".x_pid.ki",             0.2);          
            x_pid_param.d =             dclr_get_param<double>(this, m_prefix + ".x_pid.kd",             0.001);        
            x_pid_param.integral_time = dclr_get_param<double>(this, m_prefix + ".x_pid.integral_time",  1.0);
            x_pid_param.dt =            dclr_get_param<double>(this, m_prefix + ".x_pid.dt",             0.01); 
            x_pid_param.min_output =    dclr_get_param<double>(this, m_prefix + ".x_pid.min_output",     -0.5);
            x_pid_param.max_output =    dclr_get_param<double>(this, m_prefix + ".x_pid.max_output",     0.5); 
            x_pid_param.max_speed =     dclr_get_param<double>(this, m_prefix + ".x_pid.max_speed",      2.0);
            x_pid_param.max_val =       dclr_get_param<double>(this, m_prefix + ".x_pid.max_val",      2.0);

            pid_ctrl_[m_prefix + ".x_pid"] = std::make_unique<PIDCtrl>(x_pid_param); // 位置控制X-PID

            PIDCtrl::PIDParam z_pid_param;
            z_pid_param.mode =          dclr_get_param<double>(this, m_prefix + ".z_pid.pid_mode",       0);
            z_pid_param.p =             dclr_get_param<double>(this, m_prefix + ".z_pid.kp",             1.5);          
            z_pid_param.i =             dclr_get_param<double>(this, m_prefix + ".z_pid.ki",             0.05);         
            z_pid_param.d =             dclr_get_param<double>(this, m_prefix + ".z_pid.kd",             0.05);         
            z_pid_param.integral_time = dclr_get_param<double>(this, m_prefix + ".z_pid.integral_time",  1.0);
            z_pid_param.dt =            dclr_get_param<double>(this, m_prefix + ".z_pid.dt",             0.1);         
            z_pid_param.min_output =    dclr_get_param<double>(this, m_prefix + ".z_pid.min_output",     -0.99); 
            z_pid_param.max_output =    dclr_get_param<double>(this, m_prefix + ".z_pid.max_output",     0.99);  
            z_pid_param.max_speed =     dclr_get_param<double>(this, m_prefix + ".z_pid.max_speed",      2.0);
            z_pid_param.max_val =       dclr_get_param<double>(this, m_prefix + ".z_pid.max_val",      2.0);

            pid_ctrl_[m_prefix + ".z_pid"] = std::make_unique<PIDCtrl>(z_pid_param);  // 位置控制Z-PID
        }
    }

    void update_pid_param(PIDCtrl::PIDParam& pid_param, const std::string& param_type, 
                                double value, const std::string& pid_name) {
        if (param_type == "kp") {
            pid_param.p = value;
        } else if (param_type == "ki") {
            pid_param.i = value;
        } else if (param_type == "kd") {
            pid_param.d = value;
        } else if (param_type == "integral_time") {
            pid_param.integral_time = value;
        } else if (param_type == "dt") {
            pid_param.dt = value;
        } else if (param_type == "min_output") {
            pid_param.min_output = value;
        } else if (param_type == "max_output") {
            pid_param.max_output = value;
        } else if (param_type == "max_speed") {
            pid_param.max_speed = value;
        } else if (param_type == "max_val") {
            pid_param.max_val = value;
        } else {
            RCLCPP_WARN(this->get_logger(), "[动态参数] %s 未知类型: %s", pid_name.c_str(), param_type.c_str());
        }
        RCLCPP_INFO(this->get_logger(), "[动态参数] %s = %.4f", pid_name.c_str(), value);
    }

    rcl_interfaces::msg::SetParametersResult on_parameter_change(
        const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "参数更新成功";

        for (const auto& param : params) {
            const std::string& param_name = param.get_name();

            // 处理全局参数
            if (param_name == "ax_target") {
                vx_target_ = param.as_double();
                position_ctl_stat_ = 0;
                RCLCPP_INFO(this->get_logger(), "[动态参数] x_target = %.4f", param.as_double());
                continue;
            } else if (param_name == "az_target") {
                vz_target_ = param.as_double();
                position_ctl_stat_ = 0;
                RCLCPP_INFO(this->get_logger(), "[动态参数] z_target = %.4f", param.as_double());
                continue;
            } else if (param_name == "axpid_rate") {
                pid_rate_x_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] xpid_rate = %.4f", param.as_double());
                continue;
            } else if (param_name == "azpid_rate") {
                pid_rate_z_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] zpid_rate = %.4f", param.as_double());
                continue;
            } else if (param_name == "static_yaw") {
                static_yaw_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] static_yaw = %.4f", param.as_double());
                continue;
            } else if (param_name == "static_distance_threshold") {
                static_distance_threshold_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] static_distance_threshold = %.4f", param.as_double());
                continue;
            } else if (param_name == "static_yaw_threshold") {
                static_yaw_threshold_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] static_yaw_threshold = %.4f", param.as_double());
                continue;
            } else if (param_name == "sx_target") {
                sx_target_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] sx_target = %.4f, 重置位置控制状态", param.as_double());
                PositionOn();
                continue;
            } else if (param_name == "sy_target") {  // 新增：处理sy_target参数
                sy_target_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] sy_target = %.4f, 重置位置控制状态", param.as_double());
                PositionOn();
                continue;
            } else if (param_name == "sz_target") {  // 新增：处理sy_target参数
                sz_target_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "[动态参数] sy_target = %.4f, 重置位置控制状态", param.as_double());
                target_abs_yaw_ = rotate_z_now_ + sz_target_;
                RotateOn();
                continue;
            } else if (param_name == "position_ctl_on") {  // 新增：处理sy_target参数
                position_ctl_on_ = param.as_int();
                RCLCPP_INFO(this->get_logger(), "[动态参数] position_ctl_on = %.4ld", param.as_int());
                if (position_ctl_on_ == 0) {
                    sx_target_ = 0; sy_target_ = 0; sz_target_ = 0; vx_target_ = 0; vz_target_ = 0;
                } else {
                    target_abs_.x() = shift_x_now_;
                    target_abs_.y() = shift_y_now_;
                    target_abs_yaw_ = rotate_z_now_;
                    PositionOn();
                }
                continue;
            }

            size_t lastDotPos = param_name.find_last_of('.');
            std::string param_type = param_name.substr(lastDotPos + 1);
            auto pid = pid_ctrl_.find(param_name.substr(0, lastDotPos));
            if (pid == pid_ctrl_.end()) {
                result.successful = false;
                result.reason = param_name + " 控制器未初始化";
                RCLCPP_WARN(this->get_logger(), "[动态参数] 未初始化 忽略未知参数: %s", param_name.c_str());
                return result;
            }
            

            PIDCtrl::PIDParam new_param = pid->second->param_;
            update_pid_param(new_param, param_type, param.as_double(), param_name.c_str());
            pid->second->updateParam(new_param);
        }
        return result;
    }

    double GetYaw(const nav_msgs::msg::Odometry& odom) {
        tf2::Quaternion quat(odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
        return yaw;
    }

    bool PushPoint() {
        if (path_queue_.empty())
            return false;
        std::lock_guard<std::mutex> lock(path_queue_mutex_);
        auto point = path_queue_.front();
        path_queue_.pop_front();
        target_abs_.x() = point.x();
        target_abs_.y() = point.y();
        target_abs_yaw_ = calculateRelativeAngle(point.x() - shift_x_now_, point.y() - shift_y_now_);
        PositionOn();
        return true;
    }

    bool SetPath(const nav_msgs::msg::Path::SharedPtr msg, std::deque<Eigen::Vector3d>& queue) {
        if (msg->poses.empty())
            return false;
        try {
            std::deque<Eigen::Vector3d> point_queue;
            nav_msgs::msg::Odometry now_odom;
            {
                std::lock_guard<std::mutex> lock(odom_mutex_);
                now_odom = now_odom_;
            }
            auto position = now_odom.pose.pose.position;
            auto yaw = GetYaw(now_odom);
            for (auto& point : msg->poses) {
                Eigen::Vector3d point_3d(point.pose.position.x, point.pose.position.y, point.pose.position.z);
                Eigen::Matrix2d rot;
                rot << cos(yaw), -sin(yaw), sin(yaw), cos(yaw);
                Eigen::Vector2d abs_xy = rot * Eigen::Vector2d(point_3d.x(), point_3d.y())
                                         + Eigen::Vector2d(position.x, position.y);
                point_queue.push_back(Eigen::Vector3d(abs_xy.x(), abs_xy.y(), point_3d.z()));
            }
            if (point_queue.size() > 0)
                queue.swap(point_queue);
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "PathCallback: %s", e.what());
            return false; 
        }
    }

    void Outputflater(double &output, double &output_prev, double &pid_rate) {
        if(std::fabs(pid_rate) > EPS ){
            // 限制加速度，平滑输出
            float output_rate = (output - output_prev);
            if (output_rate > pid_rate) 
                output = output_prev + pid_rate;
            else if (output_rate < - pid_rate)
                output = output_prev - pid_rate;
        } 
    }  

    void MoveControl(const nav_msgs::msg::Odometry& odom) {
        static int flag = 0, pre_flag = 0, sta_pos_flag = 0;

        if (!start_move_)
            return;

        shift_x_now_ = odom.pose.pose.position.x;
        shift_y_now_ = odom.pose.pose.position.y; 
        rotate_z_now_ = GetYaw(odom); 

        x_linear_ = odom.twist.twist.linear.x;
        z_angular_ = odom.twist.twist.angular.z;

        if (position_ctl_on_ != 0) {
            if (position_ctl_stat_ == 1 || position_ctl_stat_ == 2)
                PositionControl();
            else if (position_ctl_stat_ == 3)
                PositionStatic();
        }
            

        // 根据目标速度选择控制模式
        if (std::fabs(vx_target_) < EPS && std::fabs(vz_target_) < EPS) {
            StaticControl(x_linear_, z_angular_);
            flag = 1;
        // } else if (std::fabs(vz_target_) < EPS) {
        //     if (vz_target_ <= 0.12)
        //         ForwardControl(x_linear_, z_angular_);
        //     else
        //         FastControl(x_linear_, z_angular_);
        //     flag = 2;
        } else if (std::fabs(vx_target_) < EPS) {
            SpinControl(x_linear_, z_angular_);
            flag = 3;
        } else {
            CurveControl(x_linear_, z_angular_);
            flag = 4;
        }

        if(flag != pre_flag)
            RCLCPP_INFO(get_logger(), "控制模式: %d, abs目标xy: (%.3f, %.3f), 当前xy: (%.3f,%.3f), 目标速度vx: %.3f, vz: %.3f", 
                      flag, target_abs_.x(), target_abs_.y(), shift_x_now_, shift_x_now_, vx_target_, vz_target_);

        pre_flag= flag;

        // 平滑输出
        Outputflater(x_output_, x_output_pre_, pid_rate_x_); 
        Outputflater(z_output_, z_output_pre_, pid_rate_z_);

        // 设置机器人模式和输出
        set_mode(Mode::TWIST, x_output_, 0, z_output_);
        
        // 发布状态信息
        // 发布目标点信息
        publishTargetInfo();

        auto x_msg = std_msgs::msg::Float64();
        x_msg.data = x_linear_;
        x_linear_pub_->publish(x_msg);

        auto z_msg = std_msgs::msg::Float64();
        z_msg.data = z_angular_;
        z_angular_pub_->publish(z_msg);

        auto xo_msg = std_msgs::msg::Float64();
        xo_msg.data = x_output_;
        x_output_pub_->publish(xo_msg);

        auto zo_msg = std_msgs::msg::Float64();
        zo_msg.data = z_output_;
        z_output_pub_->publish(zo_msg);

        // 更新前次输出值
        x_output_pre_ = x_output_;
        z_output_pre_ = z_output_;
    }

    void PositionOn() {
        std::string name = MOVE_NAME[S0_POSITION];
        if (position_ctl_on_ == 1)
            target_abs_ = relativeToAbsolute(sx_target_, sy_target_, shift_x_now_, shift_y_now_, rotate_z_now_);

        RCLCPP_INFO(get_logger(), "开始位置控制 - 相对目标: (%.3f, %.3f), 绝对目标: (%.3f, %.3f, %.3f)",
            sx_target_, sy_target_,
            target_abs_.x(), target_abs_.y(), target_abs_yaw_);
            
        // 初始化标志和PID
        position_ctl_stat_ = 1;
        pid_ctrl_[name + ".x_pid"]->clear();
        pid_ctrl_[name + ".z_pid"]->clear();
    }

    void RotateOn() {
        std::string name = MOVE_NAME[S0_POSITION];

        RCLCPP_INFO(get_logger(), "开始角度控制 - 相对目标: (%.3f, %.3f), 绝对目标: (%.3f, %.3f, %.3f)",
            sx_target_, sy_target_,
            target_abs_.x(), target_abs_.y(), target_abs_yaw_);

        position_ctl_stat_ = 2;
        pid_ctrl_[name + ".x_pid"]->clear();
        pid_ctrl_[name + ".z_pid"]->clear();
    }

    void PositionControl() {
        std::string name = MOVE_NAME[S0_POSITION];
        
        double current_distance = 0, current_yaw_target = 0;

        if (position_ctl_stat_ == 1) {
            current_yaw_target = calculateRelativeAngle(target_abs_.x() - shift_x_now_, target_abs_.y() - shift_y_now_);
            current_distance = calculateDistance(shift_x_now_, shift_y_now_, target_abs_.x(), target_abs_.y());

            // 标准化角度到[-π, π]
            if (current_yaw_target > M_PI) current_yaw_target -= 2 * M_PI;
            else if (current_yaw_target < -M_PI) current_yaw_target += 2 * M_PI;

            // 计算当前角度与目标角度的偏差
            double yaw_error = current_yaw_target - rotate_z_now_;
            // 标准化角度偏差到[-π, π]
            if (yaw_error > M_PI) yaw_error -= 2 * M_PI;
            else if (yaw_error < -M_PI) yaw_error += 2 * M_PI;
            
            // position static_yaw_
            if ((std::fabs(vz_target_) < static_yaw_) && std::fabs(current_distance) > static_distance_threshold_) {
                vx_target_ = pid_ctrl_[name + ".x_pid"]->output(current_distance) * speed_gain_;
            } else {
                vx_target_ = 0.0;
            }
            
            // yaw
            if (std::fabs(yaw_error) > static_yaw_threshold_) {
                vz_target_ = pid_ctrl_[name + ".z_pid"]->output(yaw_error);
            } else {
                vz_target_ = 0.0;
            }
            
            // 检查是否同时到达距离和角度目标
            if (std::fabs(current_distance) <= static_distance_threshold_ ) {
                if (!PushPoint()) {
                    // 重置位置控制状态
                    sx_target_ = 0.0;
                    sy_target_ = 0.0;
                    sz_target_ = 0.0;
                    vx_target_ = 0.0;
                    vz_target_ = 0.0;
                    position_ctl_stat_ = 2;
                    pid_ctrl_[name + ".x_pid"]->clear();
                    pid_ctrl_[name + ".z_pid"]->clear();
                    RCLCPP_INFO(get_logger(), "位置控制完成! 剩余距离: %.3f m", current_distance);
                }
            }

        } else if (position_ctl_stat_ == 2) {
            current_yaw_target = target_abs_yaw_;

            // 计算当前角度与目标角度的偏差
            double yaw_error = current_yaw_target - rotate_z_now_;
            // 标准化角度偏差到[-π, π]
            if (yaw_error > M_PI) yaw_error -= 2 * M_PI;
            else if (yaw_error < -M_PI) yaw_error += 2 * M_PI;

            // yaw
            vz_target_ = pid_ctrl_[name + ".z_pid"]->output(yaw_error);
            vx_target_ = 0.0;

            // 检查是否同时到达距离和角度目标
            if (std::fabs(yaw_error) <= static_yaw_threshold_ ) {
                // 重置位置控制状态
                sx_target_ = 0.0;
                sy_target_ = 0.0;
                sz_target_ = 0.0;
                vx_target_ = 0.0;
                position_ctl_stat_ = 3;
                pid_ctrl_[name + ".x_pid"]->clear();
                pid_ctrl_[name + ".z_pid"]->clear();
                RCLCPP_INFO(get_logger(), "角度控制完成! 剩余角度: %.3f rad", yaw_error);
            }
        } 

        // 发布偏差信息
        auto pos_err_msg = std_msgs::msg::Float64();
        pos_err_msg.data = current_distance;
        pos_error_pub_->publish(pos_err_msg);

        auto x_speed_msg = std_msgs::msg::Float64();
        x_speed_msg.data = vx_target_;
        x_speed_pub_->publish(x_speed_msg);

        RCLCPP_DEBUG(get_logger(), "<%s>: 当前距:%.3f| 当前标:(%.3f %.3f),  目标标:%.3f %.3f, 目标速vx:%.3f! 目标角:%.3f, 当前角:%.3f, 目标角速 :%.3f", 
                    name.c_str(), current_distance,
                    shift_x_now_, shift_y_now_,
                    target_abs_.x(), target_abs_.y(), 
                    vx_target_, current_yaw_target, rotate_z_now_, vz_target_);
    }   

    void PositionStatic() {
        std::string name = MOVE_NAME[S1_POSSTATIC];
        
        // 计算目标点相对于当前位置的坐标差
        double dx = target_abs_.x() - shift_x_now_;
        double dy = target_abs_.y() - shift_y_now_;
        
        // 计算目标点在机器人X轴（中轴）上的投影距离
        // 需要考虑机器人当前的旋转角度rotate_z_now_
        // 投影公式：proj = dx * cos(θ) + dy * sin(θ)
        double robot_angle = rotate_z_now_; 
        double projected_distance = dx * cos(robot_angle) + dy * sin(robot_angle);

        double yaw_err = target_abs_yaw_ - rotate_z_now_;
        // 此时projected_distance带正负：正为前方，负为后方
        
        // 当投影距离绝对值超过阈值时，更新目标位置为当前位置
        if (std::fabs(projected_distance) > pid_ctrl_[name + ".x_pid"]->param_.max_val ||
            std::fabs(yaw_err) > pid_ctrl_[name + ".z_pid"]->param_.max_val) {
            target_abs_.x() = shift_x_now_;
            target_abs_.y() = shift_y_now_;
            target_abs_yaw_ = rotate_z_now_;
            // 重置PID控制器，避免积分饱和
            pid_ctrl_[name + ".x_pid"]->clear();
            pid_ctrl_[name + ".z_pid"]->clear();

            // 日志输出详细信息
            RCLCPP_INFO(get_logger(), "<%s>: 投影距离:%.3f | "
                        "目标坐标:(%.3f %.3f), 当前坐标:(%.3f %.3f) | "
                        "机器人角度:%.3f | 目标速度vx:%.3f", 
                        name.c_str(), projected_distance,
                        target_abs_.x(), target_abs_.y(),
                        shift_x_now_, shift_y_now_,
                        robot_angle, vx_target_);
        }
        
        // X方向位置PID控制（使用带符号的投影距离作为误差
        if (std::fabs(projected_distance) <= static_distance_threshold_ / 3)
            vx_target_ = pid_ctrl_[name + ".x_pid"]->output(projected_distance);

        if (std::fabs(yaw_err) <= static_yaw_threshold_ / 3)
            vz_target_ = pid_ctrl_[name + ".z_pid"]->output(yaw_err);
    }

    // 发布目标点的相对和绝对坐标信息
    void publishTargetInfo() {
        // 发布相对目标点
        geometry_msgs::msg::PoseStamped rel_target;
        rel_target.header.stamp = rclcpp::Clock().now();
        rel_target.header.frame_id = "base_link";  // 机器人坐标系
        rel_target.pose.position.x = sx_target_;
        rel_target.pose.position.y = sy_target_;
        rel_target.pose.position.z = 0.0;
        
        target_rel_pub_->publish(rel_target);
        
        // 发布绝对目标点
        geometry_msgs::msg::PoseStamped abs_target;
        abs_target.header.stamp = rclcpp::Clock().now();
        abs_target.header.frame_id = "world";  // 地图坐标系
        abs_target.pose.position.x = target_abs_.x();
        abs_target.pose.position.y = target_abs_.y();
        abs_target.pose.position.z = 0.0; 
        // 设置目标朝向
        tf2::Quaternion quat;
        quat.setRPY(0, 0, target_abs_yaw_);
        abs_target.pose.orientation.x = quat.x();
        abs_target.pose.orientation.y = quat.y();
        abs_target.pose.orientation.z = quat.z();
        abs_target.pose.orientation.w = quat.w();
        target_abs_pub_->publish(abs_target);
    }

    void StaticControl(double x_linear_, double z_angular_) {
        static int sta_pos_flag = 0;
        std::string name = MOVE_NAME[M0_STATIC];
            
        // if (x_linear_ < pid_ctrl_[name + ".x_pid"]->param_.max_speed) {
        //     if (sta_pos_flag == 0) {
        //         target_abs_.x() = shift_x_now_;
        //         target_abs_.y() = shift_y_now_;
        //     }
        //     PositionControl();
        //     sta_pos_flag = 1;
        //     return;
        // }

        x_output_ = pid_ctrl_[name + ".x_pid"]->output(vx_target_ - x_linear_);  // 速度PID
        z_output_ = pid_ctrl_[name + ".z_pid"]->output(vz_target_ - z_angular_);  // 速度PID
        sta_pos_flag = 0;
    }

    void CurveControl(double x_linear_, double z_angular_) {
        std::string name = MOVE_NAME[M4_CURVE];
        x_output_ = pid_ctrl_[name + ".x_pid"]->output(vx_target_ - x_linear_);  // 速度PID
        z_output_ = pid_ctrl_[name + ".z_pid"]->output(vz_target_ - z_angular_);  // 速度PID
    }

    void ForwardControl(double x_linear_, double z_angular_) {
        std::string name = MOVE_NAME[M1_FORWARD];
        if (std::fabs(vx_target_) < EPS) {
            pid_ctrl_[name + ".x_pid"]->clear();
            x_output_ = 0.0;
        } else { 
            x_output_ = pid_ctrl_[name + ".x_pid"]->output(vx_target_ - x_linear_);  // 速度PID
        }
        z_output_ = pid_ctrl_[name + ".z_pid"]->output(vz_target_ - z_angular_);  // 速度PID
    }

    void FastControl(double x_linear_, double z_angular_) {
        std::string name = MOVE_NAME[M1_FAST];
        if (std::fabs(vx_target_) < EPS) {
            pid_ctrl_[name + ".x_pid"]->clear();
            x_output_ = 0.0;
        } else {
            x_output_ = pid_ctrl_[name + ".x_pid"]->output(vx_target_ - x_linear_);  // 速度PID
        }
        z_output_ = pid_ctrl_[name + ".z_pid"]->output(vz_target_ - z_angular_);  // 速度PID
    }

    void SpinControl(double x_linear_, double z_angular_) {
        std::string name = MOVE_NAME[M3_SPIN];
        x_output_ = pid_ctrl_[name + ".x_pid"]->output(vx_target_ - x_linear_);  // 速度PID
        z_output_ = pid_ctrl_[name + ".z_pid"]->output(vz_target_ - z_angular_);  // 速度PID
    }

    void PublishOdom(const json& json_message) {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = "map";
        try {
            odom.pose.pose.orientation.x = json_message["pose_orientation"][0];
            odom.pose.pose.orientation.y = json_message["pose_orientation"][1];
            odom.pose.pose.orientation.z = json_message["pose_orientation"][2];
            odom.pose.pose.orientation.w = json_message["pose_orientation"][3];
            odom.pose.pose.position.x = json_message["pose_position"][0];
            odom.pose.pose.position.y = json_message["pose_position"][1];
            odom.pose.pose.position.z = json_message["pose_position"][2];
            odom.twist.twist.angular.x = json_message["twist_angular"][0];
            odom.twist.twist.angular.y = json_message["twist_angular"][1];
            odom.twist.twist.angular.z = json_message["twist_angular"][2];
            odom.twist.twist.linear.x = json_message["twist_linear"][0];
            odom.twist.twist.linear.y = json_message["twist_linear"][1];
            odom.twist.twist.linear.z = json_message["twist_linear"][2];
            odom_pub_->publish(odom);
            std::lock_guard<std::mutex> lock(odom_mutex_);
            now_odom_ = odom;
            MoveControl(odom); 
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "PublishOdom: %s", e.what());
        }
    }

    bool has_odom_ = false;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_, joy_sub_, point_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr yaw_sub_, speed_gain_sub_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_linear_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_angular_pub_; 

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_output_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_output_pub_; 
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pos_error_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_speed_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_rel_pub_;  // 相对目标点发布器
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_abs_pub_;  // 绝对目标点发布器
    
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    const std::map<std::string, Mode> mode_map_ = {
        {"STAND", Mode::STAND},
        {"WALK", Mode::WALK},
        {"SIT", Mode::SIT},
        {"STAIR", Mode::STAIR}
    };
    nav_msgs::msg::Odometry now_odom_;
    std::mutex odom_mutex_, path_queue_mutex_;
    std::deque<Eigen::Vector3d> path_queue_;
    std::atomic<Mode> mode_;
    std::atomic<int> battery_;
    std::atomic<bool> start_move_ = false;
    std::mutex mode_mutex_;
    std::condition_variable mode_cv_;
    std::map<std::string, std::unique_ptr<PIDCtrl>> pid_ctrl_;

    double static_yaw_ = 0.0;
    double static_distance_threshold_ = 0.05;  // 距离控制阈值 (米)
    double static_yaw_threshold_ = 0.05;  // 角度控制阈值 (弧度)
    const double max_x_output = 0.8, max_z_output = 0.5;

    // 相对目标点参数 (机器人坐标系)
    int position_ctl_on_ = 0;
    double sx_target_ = 0;  // x方向目标 (前方为正)
    double sy_target_ = 0;  // y方向目标 (左方为正)
    double sz_target_ = 0;  // y方向目标 (左方为正)
    
    // 位置控制相关变量
    double shift_x_now_ = 0;  // 当前x位置 (绝对坐标)
    double shift_y_now_ = 0;  // 当前y位置 (绝对坐标)
    double rotate_z_now_ = 0;  // 当前偏航角

    double x_linear_;
    double z_angular_;

    Eigen::Vector2d target_abs_;  // 目标点绝对坐标
    double target_abs_yaw_ = 0;  // 目标点绝对角度
    // double target_rel_angle_ = 0;  // 目标点相对机器人的角度
    double target_distance_ = 0;  // 到目标点的距离
    int position_ctl_stat_ = 0;  // 位置控制是否已启动

    // 速度控制相关变量
    volatile double vx_target_ = 0;  // 位置PID输出的x方向目标速度
    volatile double vz_target_ = 0;  // 位置PID输出的z方向目标角速度
    double pid_rate_x_ = 0;          // x方向输出变化率限制
    double pid_rate_z_ = 0;          // z方向输出变化率限制
    double x_output_ = 0;            // 速度PID输出的x方向控制量
    double z_output_ = 0;            // 速度PID输出的z方向控制量
    double x_output_pre_ = 0;        // 上一时刻x方向输出
    double z_output_pre_ = 0;        // 上一时刻z方向输出
    double speed_gain_ = 1.0;     // 输出增益

    double EPS = 1e-9;  // 极小值，用于比较
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto tron1_node = std::make_shared<Tron1Node>();
    rclcpp::spin(tron1_node);
    rclcpp::shutdown();
    return 0;
}
