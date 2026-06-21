#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <nav_msgs/msg/path.hpp>
#include "rclcpp/rclcpp.hpp"
#include <tf2/LinearMath/Quaternion.h> 
#include <tf2/LinearMath/Matrix3x3.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>  


#include <Eigen/Dense>
#include <queue>

#include "../tron1/tron1.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

using namespace TronRobot;

#define TARGET_END_YAW_INVALID -1000.0

template<typename T>
T dclr_get_param(rclcpp::Node* node, const std::string & name, const T& value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, value);
    }
    return node->get_parameter(name).get_value<T>();
}

class LowPassFilter {
public:
    LowPassFilter(float alpha = 0.5f)
    : alpha(alpha), y_prev(0.0f), timestamp_prev(0) {}

    float operator()(float x, unsigned long timestamp_ms = 0) {
        float dt = (timestamp_ms - timestamp_prev) * 1e-6f;

        if (dt < 0.0f)
            dt = 1e-3f;
        else if (dt > 0.3f) {
            y_prev = x;
            timestamp_prev = timestamp_ms;
            return x;
        }

        float y = alpha * y_prev + (1.0f - alpha) * x;
        y_prev = y;
        timestamp_prev = timestamp_ms;
        return y;
    }

    void reset(float y = 0.0f) {
        y_prev = y;
        timestamp_prev = 0;
    }

private:
    float alpha;
    float y_prev;
    unsigned long timestamp_prev;
};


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
        return output_filter_(std::clamp(output, param_.min_output, param_.max_output));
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

        increase = std::clamp(increase, param_.min_output * param_.dt, param_.max_output * param_.dt);
        // 更新偏差历史
        last_last_error_ = last_error_;
        last_error_ = error;

        double threshold = param_.max_speed * 0.05;
        if (std::abs(error) > threshold && std::abs(last_error_) > threshold && std::abs(last_last_error_) > threshold)
            last_output_ = std::clamp(last_output_ + increase, param_.min_output, param_.max_output);
        last_output_ = output_filter_(last_output_);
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

    void setTarget(double target) {
        target_ = std::clamp(target, -param_.max_speed, param_.max_speed);
    }

    PIDParam param_;

private:
    double last_error_ = 0., integral_sum_ = 0.;
    double last_output_ = 0., last_last_error_ = 0.;
    std::queue<double> integral_;
    LowPassFilter output_filter_{0.3f};
    double target_ = 0.;
};

class CtrlNode : public TronRobot, public rclcpp::Node {
    enum CtrlMode {
        IDLE,
        STATIC,
        START,
    };
public:
    CtrlNode() : TronRobot(), Node("ctrl_node") {
        pid_ctrl_["velocity.x_pid"] = nullptr;
        pid_ctrl_["velocity.z_pid"] = nullptr;
        pid_ctrl_["position.x_pid"] = nullptr;
        pid_ctrl_["position.z_pid"] = nullptr;
        parse_parameters();
        ctrl_mode_ = IDLE;
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/robot/odom", 10);
        mode_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot/mode", 10,
            std::bind(&CtrlNode::ModeCallback, this, std::placeholders::_1));
        joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
            "/robot/joy", 10,
            std::bind(&CtrlNode::JoyCallback, this, std::placeholders::_1));
        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/planner/path", 10,
            std::bind(&CtrlNode::PathCallback, this, std::placeholders::_1));
        yaw_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/robot/remote_angle", 10,
            std::bind(&CtrlNode::YawCallback, this, std::placeholders::_1));

        speed_gain_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/robot/remote_speed", 10,
            std::bind(&CtrlNode::SpeedGainCallback, this, std::placeholders::_1));

        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                "/robot/remote_goal", 10,
                std::bind(&CtrlNode::GoalCallback, this, std::placeholders::_1));

        request_id_sub_ = create_subscription<std_msgs::msg::String>(
                "/robot/request_id", 10,
                std::bind(&CtrlNode::RequestIdCallback, this, std::placeholders::_1));

        x_linear_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/x_linear", 10);
        z_angular_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/z_angular", 10);
        x_linear_filtered_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/x_linear_filtered", 10);
        z_angular_filtered_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/z_angular_filtered", 10);

        x_output_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/x_output", 10);
        z_output_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ctrl/z_output", 10); 
        twist_cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/ctrl/twist_cmd", 10);
        twist_cmd_trace_pub_ = this->create_publisher<std_msgs::msg::String>("/ctrl/twist_cmd_trace", 10);
        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&CtrlNode::on_parameter_change, this, std::placeholders::_1));

        action_done_pub_ = this->create_publisher<std_msgs::msg::Int32>("/robot/action_done", 10);
        initialized_ = true;
        while (!has_odom_)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        setStaticPosition();
        ctrl_mode_ = START;
        RCLCPP_INFO(get_logger(), "CtrlNode initialized");
    }

    void RequestIdCallback(const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(request_id_mutex_);
        current_request_id_ = msg ? msg->data : "";
    }

    void PublishTwistCmd(float x, float z) {
        if (!twist_cmd_pub_)
            return;
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = this->now();
        {
            std::lock_guard<std::mutex> lock(request_id_mutex_);
            cmd.header.frame_id = current_request_id_;
        }
        cmd.twist.linear.x = x;
        cmd.twist.linear.y = 0.0;
        cmd.twist.linear.z = 0.0;
        cmd.twist.angular.x = 0.0;
        cmd.twist.angular.y = 0.0;
        cmd.twist.angular.z = z;
        twist_cmd_pub_->publish(cmd);
    }

    void PublishTwistCmdTrace(
        const nav_msgs::msg::Odometry& odom,
        float x,
        float z,
        float target_z_angular,
        float z_linear_now) {
        if (!twist_cmd_trace_pub_)
            return;
        const double yaw_now = GetYaw(odom);
        double yaw_error = ShortestAngularDistance(yaw_now, target_abs_yaw_);

        json j;
        j["request_id"] = current_request_id_;
        j["x"] = x;
        j["z"] = z;
        j["yaw_now"] = yaw_now;
        j["target_abs_yaw"] = target_abs_yaw_;
        j["yaw_error"] = yaw_error;
        j["target_z_angular"] = target_z_angular;
        j["z_linear_now"] = z_linear_now;

        std_msgs::msg::String msg;
        msg.data = j.dump();
        twist_cmd_trace_pub_->publish(msg);
    }

    void JoyCallback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        static sensor_msgs::msg::Joy last_joy_msg;
        static std::vector<builtin_interfaces::msg::Time> key_up_time =
            std::vector<builtin_interfaces::msg::Time>(msg->buttons.size(), rclcpp::Time(0));
        if (last_joy_msg.header.frame_id == msg->header.frame_id) {
            for (size_t i = 0; i < msg->buttons.size(); i++)
                if (last_joy_msg.buttons[i] == 0 && msg->buttons[i] == 1)
                    key_up_time[i] = msg->header.stamp;
            if (key_up_time[3] == msg->header.stamp) {
                ctrl_mode_ = ctrl_mode_ != IDLE ? IDLE : STATIC;
                if (STATIC == ctrl_mode_)
                    setStaticPosition();
                m_can_move_ = 0;
                key_up_time[3] = rclcpp::Time(0);
            }
            double gap_time = rclcpp::Time(key_up_time[1]).seconds() - rclcpp::Time(key_up_time[2]).seconds();
            if ((msg->header.stamp == key_up_time[1] || msg->header.stamp == key_up_time[2])
            && abs(gap_time) < 0.5) {
                if (mode_ != Mode::WALK) {
                    stand();
                    walk();
                    setStaticPosition();
                    ctrl_mode_ = START;
                    m_can_move_ = 0;
                } else
                    sit();
                key_up_time[1] = key_up_time[2] = rclcpp::Time(0);
            }
        }
        if (msg->axes.size() == 2 && (abs(msg->axes[0]) > 0.1 || abs(msg->axes[1]) > 0.1)) {
            double x_linear = msg->axes[1] * -0.6f;
            double z_angular = msg->axes[0] * -1.0f;
            if (joy_mutex_.try_lock()) {
                PublishTwistCmd(static_cast<float>(x_linear), static_cast<float>(z_angular));
                set_mode(Mode::TWIST, x_linear, 0, z_angular);
                joy_mutex_.unlock();
            }
        }
        last_joy_msg = *msg;
    }

    void GoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "GoalCallback: %f, %f", msg->pose.position.x, msg->pose.position.y);
    
        std::unique_lock<std::mutex> lock(odom_mutex_);
        auto odom = now_odom_;
        lock.unlock();

        const double goal_dx = msg->pose.position.x - odom.pose.pose.position.x;
        const double goal_dy = msg->pose.position.y - odom.pose.pose.position.y;
        const double goal_dist = std::hypot(goal_dx, goal_dy);
        constexpr double kStopGoalDistanceThreshold = 0.35;
        const bool explicit_stop_goal = msg->header.frame_id == "stop_goal";
        if (explicit_stop_goal || goal_dist <= kStopGoalDistanceThreshold) {
            const double yaw = GetYaw(odom);
            {
                std::lock_guard<std::mutex> plock(path_queue_mutex_);
                path_queue_.clear();
                path_queue_.push_back(Eigen::Vector3d(
                    odom.pose.pose.position.x,
                    odom.pose.pose.position.y,
                    0.0));
            }
            target_abs_yaw_ = yaw;
            target_end_yaw_ = TARGET_END_YAW_INVALID;
            final_target_yaw_ = yaw;
            path_follow_yaw_ = yaw;
            xy_heading_lock_yaw_ = yaw;
            xy_heading_lock_active_ = false;
            xy_final_align_active_ = false;
            xy_done_streak_ = 0;
            xy_soft_done_streak_ = 0;
            xy_distance_to_goal_ = 0.0;
            xy_last_x_target_ = 0.0;
            if (pid_ctrl_["position.x_pid"])
                pid_ctrl_["position.x_pid"]->clear();
            if (pid_ctrl_["velocity.x_pid"])
                pid_ctrl_["velocity.x_pid"]->clear();
            std_msgs::msg::Int32 done_msg;
            done_msg.data = 1;
            action_done_pub_->publish(done_msg);
            action_done_latched_ = true;
            ctrl_mode_ = IDLE;
            active_xy_goal_valid_ = false;
            RCLCPP_INFO(
                get_logger(),
                "[xy-debug] stop_goal odom=(%.3f, %.3f, %.3f) goal=(%.3f, %.3f) dist=%.3f keep_yaw=%.3f",
                odom.pose.pose.position.x,
                odom.pose.pose.position.y,
                yaw,
                msg->pose.position.x,
                msg->pose.position.y,
                goal_dist,
                target_abs_yaw_);
            return;
        }
    
        target_end_yaw_ = calculateRelativeAngle(
            goal_dx,
            goal_dy
        );
        final_target_yaw_ = NormalizeAnglePi(target_end_yaw_);
        path_follow_yaw_ = final_target_yaw_;
        xy_heading_lock_yaw_ = NormalizeAnglePi(target_end_yaw_);
        xy_heading_lock_active_ = false;
        target_abs_yaw_ = final_target_yaw_;
        xy_final_align_active_ = false;
        xy_done_streak_ = 0;
        xy_soft_done_streak_ = 0;
        xy_distance_to_goal_ = goal_dist;
        xy_last_x_target_ = 0.0;
        action_done_latched_ = false;
        active_xy_goal_valid_ = true;
        active_xy_goal_x_ = msg->pose.position.x;
        active_xy_goal_y_ = msg->pose.position.y;
        if (pid_ctrl_["position.x_pid"])
            pid_ctrl_["position.x_pid"]->clear();
        if (pid_ctrl_["velocity.x_pid"])
            pid_ctrl_["velocity.x_pid"]->clear();
        RCLCPP_INFO(
            get_logger(),
            "[xy-debug] goal odom=(%.3f, %.3f, %.3f) goal=(%.3f, %.3f) target_end_yaw=%.3f lock_yaw=%.3f",
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            GetYaw(odom),
            msg->pose.position.x,
            msg->pose.position.y,
            target_end_yaw_,
            xy_heading_lock_yaw_);

        {
            std::lock_guard<std::mutex> plock(path_queue_mutex_);
            path_queue_.clear();
            path_queue_.push_back(Eigen::Vector3d(
                msg->pose.position.x,
                msg->pose.position.y,
                0.0));
        }
        RCLCPP_INFO(
            get_logger(),
            "[xy-debug] goal_fallback_path target=(%.3f, %.3f) dist=%.3f target_yaw=%.3f",
            msg->pose.position.x,
            msg->pose.position.y,
            goal_dist,
            target_abs_yaw_);
        m_can_move_ = 0;
    
        // 新goal一来，始终允许planner新路径接管
        ctrl_mode_ = START;
    
        // 只有“上一条是大角度yaw”时，才真正清旧状态
        if (large_yaw_command_active_) {
            m_can_move_ = 0;
        }
    
        // 当前xy goal消费掉这个标记
        large_yaw_command_active_ = false;
    }
    
   
    
        
        

    void PathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
        if (ctrl_mode_ != START)
            return;
        RCLCPP_INFO(get_logger(), "PathCallback: %ld poses", msg->poses.size());
        if (msg->poses.empty()) {
            RCLCPP_WARN(get_logger(), "[xy-debug] reject empty path");
            return;
        }
        std::unique_lock<std::mutex> lock(odom_mutex_);
        auto odom = now_odom_;
        lock.unlock();
        auto end_pose = msg->poses.back();
        double distance = calculateDistance(0, 0, end_pose.pose.position.x, end_pose.pose.position.y);
        if (distance < static_distance_threshold_)
            return;
        std::deque<Eigen::Vector3d> path_queue;
        for (const auto& pose : msg->poses) {
            auto abs_pose = relativeToAbsolute(
                pose.pose.position.x, pose.pose.position.y,
                odom.pose.pose.position.x, odom.pose.pose.position.y,
                GetYaw(odom));
            path_queue.push_back(Eigen::Vector3d(abs_pose.x(), abs_pose.y(), 0.0));
        }
        if (active_xy_goal_valid_ && !path_queue.empty()) {
            const auto& abs_tail = path_queue.back();
            const double tail_goal_dist = calculateDistance(
                abs_tail.x(),
                abs_tail.y(),
                active_xy_goal_x_,
                active_xy_goal_y_);
            const double accept_dist = std::max(0.8, xy_distance_to_goal_ * 0.35);
            if (tail_goal_dist > accept_dist) {
                RCLCPP_WARN(
                    get_logger(),
                    "[xy-debug] reject path tail far from active goal tail=(%.3f, %.3f) goal=(%.3f, %.3f) tail_goal_dist=%.3f accept=%.3f poses=%ld",
                    abs_tail.x(),
                    abs_tail.y(),
                    active_xy_goal_x_,
                    active_xy_goal_y_,
                    tail_goal_dist,
                    accept_dist,
                    msg->poses.size());
                return;
            }
        }
        std::lock_guard<std::mutex> plock(path_queue_mutex_);
        path_queue_.swap(path_queue);
        const auto tail = msg->poses.back().pose.position;
        RCLCPP_INFO(
            get_logger(),
            "[xy-debug] path poses=%ld tail_rel=(%.3f, %.3f) odom_yaw=%.3f queue_size=%zu",
            msg->poses.size(),
            tail.x,
            tail.y,
            GetYaw(odom),
            path_queue_.size());
    }

    void YawCallback(const std_msgs::msg::Int32::SharedPtr message) {
        std::unique_lock<std::mutex> lock(odom_mutex_);
        auto odom = now_odom_;
        lock.unlock();
        // 将角度从度转换为弧度
        setStaticPosition();
    
        double angle_deg = static_cast<double>(message->data);
        double angle_rad = angle_deg * M_PI / 180.0;
    
        // 记录：上一条yaw命令是否为大角度
        large_yaw_command_active_ = std::abs(angle_deg) > 30.0;
        xy_heading_lock_active_ = false;
        xy_final_align_active_ = false;
        xy_done_streak_ = 0;
        xy_soft_done_streak_ = 0;
        xy_distance_to_goal_ = 0.0;
        xy_last_x_target_ = 0.0;
        action_done_latched_ = false;
        active_xy_goal_valid_ = false;

        target_end_yaw_ = TARGET_END_YAW_INVALID;
        final_target_yaw_ = TARGET_END_YAW_INVALID;
        path_follow_yaw_ = TARGET_END_YAW_INVALID;
        // 统一语义：remote_angle 表示“有符号相对旋转角(弧度)”，正值为左转(CCW)
        target_abs_yaw_ = NormalizeAnglePi(GetYaw(odom) + angle_rad);
        ctrl_mode_ = START;
        m_can_move_ = 0;
        RCLCPP_INFO(get_logger(), "Received yaw: %f , %d", target_abs_yaw_, message->data);
    }

    void SpeedGainCallback(const std_msgs::msg::Int32::SharedPtr message) {
        double gain = static_cast<double>(message->data);

        // speed_gain_ = (gain > 10.0 && gain < 100.1 ) ? (3.0 * gain / 100.0) : 0.0;

        // RCLCPP_INFO(get_logger(), "Received speed gain: %f, %f ", gain, speed_gain_);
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
            setStaticPosition();
            ctrl_mode_ = START;
            m_can_move_ = 0;
        } else if (msg->data == "end") {
            ForceStopCurrentControl("mode_end", false);
        } else if (msg->data == "static") {
            setStaticPosition();
            ctrl_mode_ = STATIC;
            m_can_move_ = 0;
        }
    }

    void received_message(const std::string& message) {
        if (!initialized_)
            return;
        json json_message = json::parse(message);
        if (json_message["title"].get<std::string>().find("response") != std::string::npos)
            RCLCPP_INFO(get_logger(), "received_message: %s", message.c_str());
        if (json_message["title"] == "notify_robot_info") {
            std::string status = json_message["data"]["status"].get<std::string>();
            int battery = std::stoi(json_message["data"]["battery"].get<std::string>());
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

    void ForceStopCurrentControl(const std::string& reason, bool publish_action_done = false) {
        nav_msgs::msg::Odometry odom;
        {
            std::lock_guard<std::mutex> lock(odom_mutex_);
            odom = now_odom_;
        }
        const double yaw = GetYaw(odom);
        {
            std::lock_guard<std::mutex> plock(path_queue_mutex_);
            path_queue_.clear();
            path_queue_.push_back(Eigen::Vector3d(
                odom.pose.pose.position.x,
                odom.pose.pose.position.y,
                0.0));
        }
        for (auto& pid : pid_ctrl_)
            pid.second->clear();
        target_abs_yaw_ = yaw;
        final_target_yaw_ = yaw;
        path_follow_yaw_ = yaw;
        xy_heading_lock_yaw_ = yaw;
        active_xy_goal_valid_ = false;
        ResetXyTrackingState(true);
        m_can_move_ = 0;
        ctrl_mode_ = IDLE;
        if (joy_mutex_.try_lock()) {
            PublishTwistCmd(0.0, 0.0);
            PublishTwistCmdTrace(odom, 0.0, 0.0, 0.0, odom.twist.twist.angular.z);
            set_mode(Mode::TWIST, 0.0, 0.0, 0.0);
            joy_mutex_.unlock();
        }
        if (publish_action_done && !action_done_latched_) {
            std_msgs::msg::Int32 msg;
            msg.data = 1;
            action_done_pub_->publish(msg);
            action_done_latched_ = true;
        }
        RCLCPP_INFO(
            get_logger(),
            "[xy-debug] force_stop reason=%s odom=(%.3f, %.3f, %.3f)",
            reason.c_str(),
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            yaw);
    }

    void ResetXyTrackingState(bool keep_current_yaw_target = false) {
        xy_heading_lock_active_ = false;
        xy_final_align_active_ = false;
        xy_done_streak_ = 0;
        xy_soft_done_streak_ = 0;
        xy_distance_to_goal_ = 0.0;
        xy_last_x_target_ = 0.0;
        action_done_latched_ = false;
        if (!keep_current_yaw_target) {
            target_end_yaw_ = TARGET_END_YAW_INVALID;
            final_target_yaw_ = target_abs_yaw_;
            path_follow_yaw_ = target_abs_yaw_;
        }
    }

    void FinishCurrentXyAction(const nav_msgs::msg::Odometry& odom, double yaw, double final_yaw_error) {
        std_msgs::msg::Int32 msg;
        msg.data = 1;
        size_t path_size = 0;
        {
            std::lock_guard<std::mutex> plock(path_queue_mutex_);
            path_size = path_queue_.size();
            path_queue_.clear();
            path_queue_.push_back(Eigen::Vector3d(
                odom.pose.pose.position.x,
                odom.pose.pose.position.y,
                0.0));
        }
        RCLCPP_INFO(
            get_logger(),
            "[xy-debug] action_done xy odom=(%.3f, %.3f, %.3f) dist=%.3f final_yaw_err=%.3f speed=%.3f final_target=%.3f path_q=%zu",
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            yaw,
            xy_distance_to_goal_,
            final_yaw_error,
            odom.twist.twist.linear.x,
            final_target_yaw_,
            path_size);
        action_done_pub_->publish(msg);
        target_abs_yaw_ = final_target_yaw_;
        ResetXyTrackingState();
        action_done_latched_ = true;
        ctrl_mode_ = IDLE;
        active_xy_goal_valid_ = false;
    }

    void setStaticPosition() {
        std::lock_guard<std::mutex> plock(path_queue_mutex_), lock(odom_mutex_);
        path_queue_.clear();
        path_queue_.push_back(Eigen::Vector3d(now_odom_.pose.pose.position.x, now_odom_.pose.pose.position.y, 0.0));
        target_abs_yaw_ = GetYaw(now_odom_);
        final_target_yaw_ = target_abs_yaw_;
        path_follow_yaw_ = target_abs_yaw_;
        xy_heading_lock_yaw_ = target_abs_yaw_;
        active_xy_goal_valid_ = false;
        ResetXyTrackingState(true);
        for (auto& pid : pid_ctrl_)
            pid.second->clear();
    }

    Eigen::Vector2d relativeToAbsolute(double x_rel, double y_rel, double current_x, double current_y, double yaw) {
        Eigen::Vector2d abs_coord;
        abs_coord.x() = current_x + x_rel * cos(yaw) - y_rel * sin(yaw);
        abs_coord.y() = current_y + x_rel * sin(yaw) + y_rel * cos(yaw);
        return abs_coord;
    }

    Eigen::Vector2d absoluteToRelative(double x_abs, double y_abs, double current_x, double current_y, double yaw) {
        Eigen::Vector2d rel_coord;
        double dx = x_abs - current_x;
        double dy = y_abs - current_y;
        rel_coord.x() = dx * cos(-yaw) - dy * sin(-yaw);
        rel_coord.y() = dx * sin(-yaw) + dy * cos(-yaw);
        return rel_coord;
    }

    double calculateDistance(double x1, double y1, double x2, double y2) {
        return sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
    }

    double calculateRelativeAngle(double x_rel, double y_rel) {
        return atan2(y_rel, x_rel);  // 范围: [-π, π]
    }

    static double NormalizeAnglePi(double a) {
        return std::atan2(std::sin(a), std::cos(a));  // (-pi, pi]
    }

    static double ShortestAngularDistance(double from, double to) {
        return NormalizeAnglePi(to - from);  // 误差：从 from 旋到 to 的最短角差
    }

    static double BlendAngle(double from, double to, double ratio) {
        return NormalizeAnglePi(from + ShortestAngularDistance(from, to) * std::clamp(ratio, 0.0, 1.0));
    }

    static double ClampAbs(double value, double limit) {
        return std::clamp(value, -limit, limit);
    }

    bool wait_for_mode(Mode mode) {
        set_mode(mode);
        std::unique_lock<std::mutex> lock(mode_mutex_);
        mode_cv_.wait_for(lock, std::chrono::seconds(5), [this, mode]() { return mode_ == mode; });
        return mode_ == mode;
    }

    void parse_parameters() {
        static_distance_threshold_ = dclr_get_param<double>(this, "static_distance_threshold", 0.2);
        static_yaw_threshold_ = dclr_get_param<double>(this, "static_yaw_threshold", 0.05);
        RCLCPP_INFO(get_logger(), "static_distance_threshold: %f, static_yaw_threshold: %f", static_distance_threshold_, static_yaw_threshold_);
        for (auto& [prefix, pid_ctrl] : pid_ctrl_) {
            PIDCtrl::PIDParam pid_param;
            pid_param.mode =          dclr_get_param<double>(this, prefix + ".pid_mode",       0);
            pid_param.p =             dclr_get_param<double>(this, prefix + ".kp",             4.0);          
            pid_param.i =             dclr_get_param<double>(this, prefix + ".ki",             0.2);          
            pid_param.d =             dclr_get_param<double>(this, prefix + ".kd",             0.001);        
            pid_param.integral_time = dclr_get_param<double>(this, prefix + ".integral_time",  1.0);
            pid_param.dt =            dclr_get_param<double>(this, prefix + ".dt",             0.01); 
            pid_param.min_output =    dclr_get_param<double>(this, prefix + ".min_output",     -0.5);
            pid_param.max_output =    dclr_get_param<double>(this, prefix + ".max_output",     0.5); 
            pid_param.max_speed =     dclr_get_param<double>(this, prefix + ".max_speed",      2.0);
            pid_param.max_val =       dclr_get_param<double>(this, prefix + ".max_val",      2.0);
            pid_ctrl = std::make_unique<PIDCtrl>(pid_param);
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

    float GetTargetXLinear(const nav_msgs::msg::Odometry& odom) {
        uint64_t now_ms = rclcpp::Time(odom.header.stamp).nanoseconds() / 1e8;
        static uint64_t last_ms = 0;
        static float last_x_output = 0.0;
        if (path_queue_.size() == 0) {
            last_x_output = 0.0;
            xy_last_x_target_ = 0.0;
            last_ms = now_ms;
            return last_x_output;
        }
        if (now_ms != last_ms) {
            // 统一锁顺序：先 odom_mutex_ 后 path_queue_mutex_（避免与 PathCallback 反序死锁）
            std::unique_lock<std::mutex> lock(odom_mutex_);
            std::unique_lock<std::mutex> plock(path_queue_mutex_);
            auto odom = now_odom_;
            float distance = calculateDistance(odom.pose.pose.position.x,
                                                odom.pose.pose.position.y,
                                                path_queue_.front().x(),
                                                path_queue_.front().y());
            while (path_queue_.size() > 1) {
                distance = calculateDistance(
                    odom.pose.pose.position.x, odom.pose.pose.position.y,
                    path_queue_.front().x(), path_queue_.front().y());
                if (distance < static_distance_threshold_)
                    path_queue_.pop_front();
                else
                    break;
            };
            auto path_queue = path_queue_;
            lock.unlock();plock.unlock();
            const double path_z0 = path_queue.empty() ? 0.0 : path_queue.front().z();
            auto yaw = GetYaw(odom);
            auto rel_coord = absoluteToRelative(
                path_queue.front().x(), path_queue.front().y(),
                odom.pose.pose.position.x, odom.pose.pose.position.y,
                yaw);
            auto rel_angle = calculateRelativeAngle(rel_coord.x(), rel_coord.y());
            double heading_error = rel_angle;
            if (distance > static_distance_threshold_) {
                distance = calculateDistance(
                    odom.pose.pose.position.x, odom.pose.pose.position.y,
                    path_queue.back().x(), path_queue.back().y());
                xy_distance_to_goal_ = distance;
                const bool final_align_now =
                    (distance < xy_final_align_distance_threshold_) ||
                    ((path_queue.size() <= 2) && (distance < xy_small_queue_final_align_distance_));
                xy_final_align_active_ = final_align_now;
                const bool terminal_single_point = path_queue.size() <= 1;
                const bool terminal_target_behind = terminal_single_point && rel_coord.x() < -0.05;
                const bool terminal_behind_near_goal =
                    terminal_target_behind && distance <= xy_terminal_behind_finish_distance_;
                const bool final_align_target_behind =
                    final_align_now &&
                    target_end_yaw_ != TARGET_END_YAW_INVALID &&
                    rel_coord.x() < -0.05;
                const bool final_align_behind_near_goal =
                    final_align_target_behind &&
                    distance <= xy_terminal_behind_finish_distance_;
                if (terminal_single_point && target_end_yaw_ == TARGET_END_YAW_INVALID) {
                    last_x_output = 0.0;
                    xy_distance_to_goal_ = 0.0;
                    xy_last_x_target_ = 0.0;
                    if (target_abs_yaw_ == TARGET_END_YAW_INVALID) {
                        target_abs_yaw_ = yaw;
                        final_target_yaw_ = yaw;
                        path_follow_yaw_ = yaw;
                        xy_heading_lock_yaw_ = yaw;
                    }
                    plock.lock();
                    if (path_queue_.size() == 1) {
                        path_queue_[0].x() = odom.pose.pose.position.x;
                        path_queue_[0].y() = odom.pose.pose.position.y;
                        path_queue_[0].z() = 0.0;
                    }
                    plock.unlock();
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        500,
                        "[xy-debug] suppress invalid-xy xctrl odom=(%.3f, %.3f, %.3f) target=(%.3f, %.3f) rel=(%.3f, %.3f) dist=%.3f target_yaw=%.3f",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        path_queue.front().x(),
                        path_queue.front().y(),
                        rel_coord.x(),
                        rel_coord.y(),
                        distance,
                        target_abs_yaw_);
                    last_ms = now_ms;
                    return last_x_output;
                }
                if (final_align_target_behind && !final_align_behind_near_goal) {
                    last_x_output = 0.0;
                    xy_last_x_target_ = 0.0;
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        500,
                        "[xy-debug] final-align target behind but far, finish/replan odom=(%.3f, %.3f, %.3f) target=(%.3f, %.3f) rel=(%.3f, %.3f) dist=%.3f final_target=%.3f q=%zu",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        path_queue.back().x(),
                        path_queue.back().y(),
                        rel_coord.x(),
                        rel_coord.y(),
                        distance,
                        final_target_yaw_,
                        path_queue.size());
                    if (!action_done_latched_)
                        FinishCurrentXyAction(odom, yaw, ShortestAngularDistance(yaw, final_target_yaw_));
                    last_ms = now_ms;
                    return last_x_output;
                }
                if (final_align_target_behind && final_align_behind_near_goal) {
                    last_x_output = 0.0;
                    xy_last_x_target_ = 0.0;
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        500,
                        "[xy-debug] final-align target behind, finish xy odom=(%.3f, %.3f, %.3f) target=(%.3f, %.3f) rel=(%.3f, %.3f) dist=%.3f final_target=%.3f q=%zu",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        path_queue.back().x(),
                        path_queue.back().y(),
                        rel_coord.x(),
                        rel_coord.y(),
                        distance,
                        final_target_yaw_,
                        path_queue.size());
                    if (!action_done_latched_)
                        FinishCurrentXyAction(odom, yaw, ShortestAngularDistance(yaw, final_target_yaw_));
                    last_ms = now_ms;
                    return last_x_output;
                }
                if (terminal_target_behind && !terminal_behind_near_goal && target_end_yaw_ != TARGET_END_YAW_INVALID) {
                    last_x_output = 0.0;
                    xy_last_x_target_ = 0.0;
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        500,
                        "[xy-debug] terminal target behind but far, finish/replan odom=(%.3f, %.3f, %.3f) target=(%.3f, %.3f) rel=(%.3f, %.3f) dist=%.3f finish_dist=%.3f final_target=%.3f",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        path_queue.back().x(),
                        path_queue.back().y(),
                        rel_coord.x(),
                        rel_coord.y(),
                        distance,
                        xy_terminal_behind_finish_distance_,
                        final_target_yaw_);
                    if (!action_done_latched_)
                        FinishCurrentXyAction(odom, yaw, ShortestAngularDistance(yaw, final_target_yaw_));
                    last_ms = now_ms;
                    return last_x_output;
                }
                if (terminal_target_behind && target_end_yaw_ != TARGET_END_YAW_INVALID) {
                    last_x_output = 0.0;
                    xy_last_x_target_ = 0.0;
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        500,
                        "[xy-debug] terminal target behind, finish xy odom=(%.3f, %.3f, %.3f) target=(%.3f, %.3f) rel=(%.3f, %.3f) dist=%.3f final_target=%.3f",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        path_queue.back().x(),
                        path_queue.back().y(),
                        rel_coord.x(),
                        rel_coord.y(),
                        distance,
                        final_target_yaw_);
                    if (!action_done_latched_)
                        FinishCurrentXyAction(odom, yaw, ShortestAngularDistance(yaw, final_target_yaw_));
                    last_ms = now_ms;
                    return last_x_output;
                }
                if (final_align_now) {
                    const bool terminal_queue = path_queue.size() <= 2;
                    const bool close_enough_for_final_only = distance < xy_final_align_heading_only_distance_;
                    if (terminal_queue || close_enough_for_final_only) {
                        path_follow_yaw_ = final_target_yaw_;
                        target_abs_yaw_ = final_target_yaw_;
                    } else {
                        const double blend_ratio =
                            1.0 - std::clamp(distance / xy_final_align_distance_threshold_, 0.0, 1.0);
                        const double desired_path_yaw = NormalizeAnglePi(yaw + rel_angle);
                        path_follow_yaw_ = BlendAngle(
                            path_follow_yaw_,
                            desired_path_yaw,
                            xy_path_yaw_blend_ratio_);
                        target_abs_yaw_ = BlendAngle(path_follow_yaw_, final_target_yaw_, blend_ratio);
                    }
                    heading_error = ShortestAngularDistance(yaw, final_target_yaw_);
                } else if (path_queue.size() > 1 || (path_queue.size() == 1 && path_z0 < 1.0)) {
                    const double desired_path_yaw = NormalizeAnglePi(yaw + rel_angle);
                    path_follow_yaw_ = BlendAngle(
                        path_follow_yaw_,
                        desired_path_yaw,
                        xy_path_yaw_blend_ratio_);
                    target_abs_yaw_ = path_follow_yaw_;
                    heading_error = ShortestAngularDistance(yaw, path_follow_yaw_);
                } else if (xy_heading_lock_active_) {
                    path_follow_yaw_ = xy_heading_lock_yaw_;
                    target_abs_yaw_ = path_follow_yaw_;
                    heading_error = ShortestAngularDistance(yaw, path_follow_yaw_);
                } else if (std::abs(odom.twist.twist.linear.x) > 0.2) {
                    if (path_queue.size() == 1 && path_z0 >= 10.0) {
                        plock.lock();
                        if (path_queue_.size() == 1 && path_queue_[0].z() >= 10.0) {
                            path_queue_[0].x() = odom.pose.pose.position.x;
                            path_queue_[0].y() = odom.pose.pose.position.y;
                            path_queue_[0].z() = 0.0;
                        }
                        plock.unlock();
                    }
                }
                if (std::abs(heading_error) >= M_PI / 2) {
                    last_x_output = 0.0;
                    if (path_queue.size() > 1) {
                        plock.lock();
                        if (path_queue_.size() > 1)
                            path_queue_.pop_front();
                        plock.unlock();
                        target_abs_yaw_ = yaw;
                    } else if (target_end_yaw_ == TARGET_END_YAW_INVALID && path_queue.size() == 1 && path_z0 >= 10.0)
                        last_x_output = pid_ctrl_["position.x_pid"]->output(-distance);
                } else {
                    last_x_output = pid_ctrl_["position.x_pid"]->output(distance);
                    last_x_output *= ((M_PI / 2.0) - std::abs(heading_error));
                    last_x_output /= (M_PI / 2.0);
                    if (final_align_now) {
                        const double abs_heading_error = std::abs(heading_error);
                        if (abs_heading_error > xy_final_align_heading_hold_rad_)
                            last_x_output = 0.0;
                        else if (abs_heading_error > xy_final_align_heading_soft_rad_)
                            last_x_output *= 0.35f;
                        else if (distance < xy_final_align_heading_only_distance_)
                            last_x_output = 0.0;
                        else if (distance < xy_final_align_soft_slowdown_distance_)
                            last_x_output *= 0.35f;
                        else if (distance < xy_final_align_slowdown_distance_)
                            last_x_output *= 0.55f;
                    } else if (target_end_yaw_ != TARGET_END_YAW_INVALID) {
                        const double abs_heading_error = std::abs(heading_error);
                        if (distance < xy_near_goal_heading_hold_distance_ &&
                            abs_heading_error > xy_near_goal_heading_hold_rad_) {
                            last_x_output = 0.0;
                        } else if (distance < xy_near_goal_heading_soft_distance_ &&
                                   abs_heading_error > xy_near_goal_heading_soft_rad_) {
                            last_x_output *= 0.45f;
                        }
                    }
                    if (distance > static_distance_threshold_ && std::abs(heading_error) < (M_PI / 2.0))
                        last_x_output = std::max(0.0f, last_x_output);
                }
                if (final_align_now)
                    last_x_output = ClampAbs(last_x_output, xy_final_align_max_x_output_);
                if (target_end_yaw_ != TARGET_END_YAW_INVALID)
                    last_x_output = std::max(0.0f, last_x_output);
                RCLCPP_INFO_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    500,
                    "[xy-debug] xctrl odom=(%.3f, %.3f, %.3f) front=(%.3f, %.3f) back=(%.3f, %.3f) rel=(%.3f, %.3f) rel_angle=%.3f heading_error=%.3f dist=%.3f target_yaw=%.3f x_out=%.3f q=%zu",
                    odom.pose.pose.position.x,
                    odom.pose.pose.position.y,
                    yaw,
                    path_queue.front().x(),
                    path_queue.front().y(),
                    path_queue.back().x(),
                    path_queue.back().y(),
                    rel_coord.x(),
                    rel_coord.y(),
                    rel_angle,
                    heading_error,
                    distance,
                    target_abs_yaw_,
                    last_x_output,
                    path_queue.size());
            } else {
                last_x_output = 0.0;
                xy_distance_to_goal_ = distance;
                if (path_queue.size() == 1) {
                    plock.lock();
                    if (path_queue_.size() == 1)
                        path_queue_[0].z() = path_queue_[0].z() + 1.0;
                    plock.unlock();
                    xy_heading_lock_active_ = false;
                    // if (target_end_yaw_ != TARGET_END_YAW_INVALID)
                    //     target_abs_yaw_ = target_end_yaw_;
                }
            }
            xy_last_x_target_ = last_x_output;
        }
        last_ms = now_ms;
        return last_x_output;
    }

    float GetTargetZAngular(const nav_msgs::msg::Odometry& odom) {
        uint64_t now_ms = rclcpp::Time(odom.header.stamp).nanoseconds() / 1e8;
        static uint64_t last_ms = 0;
        static float last_z_output = 0.0;
        static bool last_xy_mode_active = false;
        static bool last_xy_done_dist_ok = false;
        static bool last_xy_done_speed_ok = false;
        static bool last_xy_done_yaw_ok = false;
        static bool last_xy_final_align_active = false;
        if (now_ms != last_ms) {
            auto yaw = GetYaw(odom);
            double error = ShortestAngularDistance(yaw, target_abs_yaw_);
            double final_yaw_error = target_end_yaw_ == TARGET_END_YAW_INVALID
                ? error
                : ShortestAngularDistance(yaw, final_target_yaw_);
            const bool xy_mode_active = target_end_yaw_ != TARGET_END_YAW_INVALID;
            const bool xy_done_dist_ok = xy_distance_to_goal_ <= xy_done_distance_threshold_;
            const bool xy_done_speed_ok = std::abs(odom.twist.twist.linear.x) <= xy_done_speed_threshold_ &&
                                          std::abs(xy_last_x_target_) <= xy_done_x_target_threshold_;
            const bool xy_done_yaw_ok = std::abs(final_yaw_error) <= xy_done_yaw_threshold_;
            const bool xy_soft_done_dist_ok = xy_distance_to_goal_ <= xy_soft_done_distance_threshold_;
            const bool xy_soft_done_candidate =
                xy_mode_active &&
                xy_final_align_active_ &&
                xy_soft_done_dist_ok &&
                xy_done_speed_ok &&
                xy_done_yaw_ok &&
                std::abs(xy_last_x_target_) <= xy_soft_done_x_target_threshold_;
            if (std::abs(error) > static_yaw_threshold_ * M_PI / 180.0)
                last_z_output = pid_ctrl_["position.z_pid"]->output(error);
            else {
                last_z_output = 0.0;
                if (!xy_mode_active) {
                    if (action_done_latched_) {
                        last_ms = now_ms;
                        return last_z_output;
                    }
                    std_msgs::msg::Int32 msg;
                    msg.data = 1;
                    size_t path_size = 0;
                    {
                        std::lock_guard<std::mutex> plock(path_queue_mutex_);
                        path_size = path_queue_.size();
                    }
                    RCLCPP_INFO(
                        get_logger(),
                        "[xy-debug] action_done odom=(%.3f, %.3f, %.3f) target_yaw=%.3f path_q=%zu",
                        odom.pose.pose.position.x,
                        odom.pose.pose.position.y,
                        yaw,
                        target_abs_yaw_,
                        path_size);
                    action_done_pub_->publish(msg);
                    {
                        std::lock_guard<std::mutex> plock(path_queue_mutex_);
                        path_queue_.clear();
                        path_queue_.push_back(Eigen::Vector3d(
                            odom.pose.pose.position.x,
                            odom.pose.pose.position.y,
                            0.0));
                    }
                    final_target_yaw_ = target_abs_yaw_;
                    path_follow_yaw_ = target_abs_yaw_;
                    target_end_yaw_ = TARGET_END_YAW_INVALID;
                    xy_heading_lock_active_ = false;
                    xy_final_align_active_ = false;
                    xy_done_streak_ = 0;
                    xy_soft_done_streak_ = 0;
                    xy_distance_to_goal_ = 0.0;
                    xy_last_x_target_ = 0.0;
                    action_done_latched_ = true;
                    ctrl_mode_ = IDLE;
                }
                else {
                    if (xy_done_dist_ok && xy_done_speed_ok && xy_done_yaw_ok)
                        xy_done_streak_++;
                    else
                        xy_done_streak_ = 0;
                    if (xy_soft_done_candidate)
                        xy_soft_done_streak_++;
                    else
                        xy_soft_done_streak_ = 0;
                    const bool done_state_changed =
                        last_xy_mode_active != xy_mode_active ||
                        last_xy_done_dist_ok != xy_done_dist_ok ||
                        last_xy_done_speed_ok != xy_done_speed_ok ||
                        last_xy_done_yaw_ok != xy_done_yaw_ok ||
                        last_xy_final_align_active != xy_final_align_active_;
                    if (done_state_changed || !xy_done_dist_ok || !xy_done_speed_ok || !xy_done_yaw_ok) {
                        RCLCPP_INFO_THROTTLE(
                            get_logger(),
                            *get_clock(),
                            1000,
                            "[xy-debug] done-check final_align=%d dist=%.3f dist_ok=%d speed=%.3f x_tgt=%.3f speed_ok=%d final_yaw_err=%.3f yaw_ok=%d streak=%d/%d",
                            xy_final_align_active_ ? 1 : 0,
                            xy_distance_to_goal_,
                            xy_done_dist_ok ? 1 : 0,
                            odom.twist.twist.linear.x,
                            xy_last_x_target_,
                            xy_done_speed_ok ? 1 : 0,
                            final_yaw_error,
                            xy_done_yaw_ok ? 1 : 0,
                            xy_done_streak_,
                            xy_done_streak_required_);
                    }
                    if (xy_done_streak_ >= xy_done_streak_required_) {
                        if (action_done_latched_) {
                            last_ms = now_ms;
                            return last_z_output;
                        }
                        FinishCurrentXyAction(odom, yaw, final_yaw_error);
                    } else if (xy_soft_done_streak_ >= xy_soft_done_streak_required_) {
                        if (action_done_latched_) {
                            last_ms = now_ms;
                            return last_z_output;
                        }
                        RCLCPP_WARN(
                            get_logger(),
                            "[xy-debug] soft-finish xy odom=(%.3f, %.3f, %.3f) dist=%.3f speed=%.3f x_tgt=%.3f final_yaw_err=%.3f streak=%d/%d",
                            odom.pose.pose.position.x,
                            odom.pose.pose.position.y,
                            yaw,
                            xy_distance_to_goal_,
                            odom.twist.twist.linear.x,
                            xy_last_x_target_,
                            final_yaw_error,
                            xy_soft_done_streak_,
                            xy_soft_done_streak_required_);
                        FinishCurrentXyAction(odom, yaw, final_yaw_error);
                    }
                }
                if (ctrl_mode_ == STATIC && target_end_yaw_ == target_abs_yaw_)
                    ctrl_mode_ = START;
            }
            const bool yaw_stall_suspected =
                xy_mode_active &&
                xy_final_align_active_ &&
                xy_done_dist_ok &&
                xy_done_speed_ok &&
                !xy_done_yaw_ok &&
                std::abs(last_z_output) > 0.5;
            if (yaw_stall_suspected) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    1500,
                    "[xy-debug] yaw-stall yaw=%.3f final_target=%.3f final_yaw_err=%.3f z_out=%.3f dist=%.3f speed=%.3f",
                    yaw,
                    final_target_yaw_,
                    final_yaw_error,
                    last_z_output,
                    xy_distance_to_goal_,
                    odom.twist.twist.linear.x);
            } else if (!xy_mode_active || std::abs(last_z_output) > 0.2) {
                RCLCPP_INFO_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    1000,
                    "[xy-debug] zctrl yaw=%.3f target_yaw=%.3f yaw_err=%.3f z_out=%.3f",
                    yaw,
                    target_abs_yaw_,
                    error,
                    last_z_output);
            }
            last_xy_mode_active = xy_mode_active;
            last_xy_done_dist_ok = xy_done_dist_ok;
            last_xy_done_speed_ok = xy_done_speed_ok;
            last_xy_done_yaw_ok = xy_done_yaw_ok;
            last_xy_final_align_active = xy_final_align_active_;
        }
        last_ms = now_ms;
        return last_z_output;
    }

    void MoveControl(const nav_msgs::msg::Odometry& odom) {
        std_msgs::msg::Float64 msg;
        float x_linear_now = x_linear_filter_(odom.twist.twist.linear.x, rclcpp::Time(odom.header.stamp).nanoseconds() / 1e6);
        float z_linear_now = z_angular_filter_(odom.twist.twist.angular.z, rclcpp::Time(odom.header.stamp).nanoseconds() / 1e6);
        msg.data = x_linear_now;
        x_linear_filtered_pub_->publish(msg);
        msg.data = z_linear_now;
        z_angular_filtered_pub_->publish(msg);

        if (ctrl_mode_ == IDLE)
            return;
        float target_x_linear = 0.0, target_z_angular = 0.0;
        target_x_linear = GetTargetXLinear(odom);
        target_z_angular = GetTargetZAngular(odom);

        float x_error = target_x_linear - x_linear_now;
        float z_error = target_z_angular - z_linear_now;
        float x_output = pid_ctrl_["velocity.x_pid"]->output(x_error);
        float z_output = pid_ctrl_["velocity.z_pid"]->output(z_error);
        if (joy_mutex_.try_lock()) {
            PublishTwistCmd(x_output, z_output);
            PublishTwistCmdTrace(odom, x_output, z_output, target_z_angular, z_linear_now);
            set_mode(Mode::TWIST, x_output, 0, z_output);
            joy_mutex_.unlock();
        }

        if ((x_output > pid_ctrl_["velocity.x_pid"]->param_.max_output * 0.5 && x_linear_now < 0.2)) {
            m_can_move_++;
            if (m_can_move_ > 10) {
                if (target_end_yaw_ != TARGET_END_YAW_INVALID) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        1000,
                        "[xy-debug] move-stall detected but keep xy active x_output=%.3f x_now=%.3f dist=%.3f x_tgt=%.3f final_target=%.3f",
                        x_output,
                        x_linear_now,
                        xy_distance_to_goal_,
                        xy_last_x_target_,
                        final_target_yaw_);
                } else {
                    ctrl_mode_ = IDLE;
                }
                m_can_move_ = 0;
            }
        } else
            m_can_move_ = 0;

        msg.data = x_output;
        x_linear_pub_->publish(msg);
        msg.data = z_output;
        z_angular_pub_->publish(msg);

        msg.data = target_x_linear;
        x_output_pub_->publish(msg);
        msg.data = target_z_angular;
        z_output_pub_->publish(msg);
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
            {
                std::lock_guard<std::mutex> lock(odom_mutex_);
                now_odom_ = odom;
            }
            MoveControl(odom);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "PublishOdom: %s", e.what());
        }
    }

    bool has_odom_ = false;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr yaw_sub_, speed_gain_sub_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_id_sub_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_linear_pub_, x_linear_filtered_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_angular_pub_, z_angular_filtered_pub_; 

    LowPassFilter x_linear_filter_, z_angular_filter_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr x_output_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_output_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr twist_cmd_trace_pub_;
    
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr action_done_pub_;

    const std::map<std::string, Mode> mode_map_ = {
        {"STAND", Mode::STAND},
        {"WALK", Mode::WALK},
        {"SIT", Mode::SIT},
        {"STAIR", Mode::STAIR}
    };
    nav_msgs::msg::Odometry now_odom_;
    std::mutex odom_mutex_, path_queue_mutex_;
    std::mutex request_id_mutex_;
    std::deque<Eigen::Vector3d> path_queue_;
    std::atomic<Mode> mode_;
    std::atomic<int> battery_;
    CtrlMode ctrl_mode_ = IDLE;
    std::mutex mode_mutex_, joy_mutex_;
    std::condition_variable mode_cv_;
    std::map<std::string, std::unique_ptr<PIDCtrl>> pid_ctrl_;

    int m_can_move_ = 0;
    double static_time_ = -1.0;
    double static_distance_threshold_ = 0.2, static_yaw_threshold_ = 0.05;
    double target_abs_yaw_ = 0.0, target_end_yaw_ = TARGET_END_YAW_INVALID;
    double final_target_yaw_ = 0.0, path_follow_yaw_ = 0.0;
    double xy_heading_lock_yaw_ = 0.0;
    double xy_distance_to_goal_ = 0.0, xy_last_x_target_ = 0.0;
    const double xy_final_align_distance_threshold_ = 0.65;
    const double xy_small_queue_final_align_distance_ = 1.10;
    const double xy_final_align_slowdown_distance_ = 0.80;
    const double xy_final_align_soft_slowdown_distance_ = 0.50;
    const double xy_final_align_heading_only_distance_ = 0.32;
    const double xy_final_align_max_x_output_ = 0.45;
    const double xy_final_align_heading_hold_rad_ = 6.0 * M_PI / 180.0;
    const double xy_final_align_heading_soft_rad_ = 3.0 * M_PI / 180.0;
    const double xy_near_goal_heading_hold_distance_ = 0.60;
    const double xy_near_goal_heading_hold_rad_ = 12.0 * M_PI / 180.0;
    const double xy_near_goal_heading_soft_distance_ = 1.20;
    const double xy_near_goal_heading_soft_rad_ = 20.0 * M_PI / 180.0;
    const double xy_terminal_behind_finish_distance_ = 0.60;
    const double xy_done_distance_threshold_ = 0.32;
    const double xy_done_speed_threshold_ = 0.16;
    const double xy_done_x_target_threshold_ = 0.08;
    const double xy_done_yaw_threshold_ = 0.12;
    const int xy_done_streak_required_ = 4;
    const double xy_soft_done_distance_threshold_ = 0.32;
    const double xy_soft_done_x_target_threshold_ = 0.02;
    const int xy_soft_done_streak_required_ = 3;
    const double xy_path_yaw_blend_ratio_ = 0.25;
    bool large_yaw_command_active_ = false;
    bool xy_heading_lock_active_ = false;
    bool xy_final_align_active_ = false;
    int xy_done_streak_ = 0;
    int xy_soft_done_streak_ = 0;
    bool action_done_latched_ = false;
    bool active_xy_goal_valid_ = false;
    double active_xy_goal_x_ = 0.0, active_xy_goal_y_ = 0.0;
    const double max_x_output = 0.8, max_z_output = 0.5;
    std::string current_request_id_ = "";
    bool initialized_ = false;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto ctrl_node = std::make_shared<CtrlNode>();
    rclcpp::spin(ctrl_node);
    rclcpp::shutdown();
    return 0;
}
