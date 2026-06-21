#include <iostream>
#include <fstream>
#include <regex>
#include <string>
#include <chrono>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <netdb.h>
#include <sys/select.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "mqtt/async_client.h"
#include "mqtt/properties.h"
#include "MQTTAsync.h"
#include <Eigen/Dense>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "json.hpp"
#include "GPub.h"
using json = nlohmann::json;

const int QOS = 1;
const int N_RETRY_ATTEMPTS = 5;

void mqtt_trace_callback(enum MQTTASYNC_TRACE_LEVELS level, char* message) {
    const char* level_str[] = {
        "", "MAXIMUM", "MEDIUM", "MINIMUM", "PROTOCOL", "ERROR", "SEVERE", "FATAL"
    };
    std::cout << "[MQTT TRACE] [" << level_str[level] << "] " << message << std::endl;
}

void enable_mqtt_debug_log() {
    MQTTAsync_setTraceLevel(MQTTASYNC_TRACE_PROTOCOL);
    MQTTAsync_setTraceCallback(mqtt_trace_callback);
    std::cout << "[MQTT DEBUG] Debug logging enabled" << std::endl;
}

class action_listener : public virtual mqtt::iaction_listener
{
    std::string name_;

    void on_failure(const mqtt::token& tok) override
    {
        std::cout << name_ << " failure";
        if (tok.get_message_id() != 0)
            std::cout << " for token: [" << tok.get_message_id() << "]" << std::endl;
        std::cout << std::endl;
    }

    void on_success(const mqtt::token& tok) override
    {
        std::cout << name_ << " success";
        if (tok.get_message_id() != 0)
            std::cout << " for token: [" << tok.get_message_id() << "]" << std::endl;
        auto top = tok.get_topics();
        if (top && !top->empty())
            std::cout << "\ttoken topic: '" << (*top)[0] << "', ..." << std::endl;
        std::cout << std::endl;
    }

public:
    action_listener(const std::string& name) : name_(name) {}
};

class RobotClient : public virtual mqtt::callback, public virtual mqtt::iaction_listener
{
    // Counter for the number of connection retries
    int nretry_;
    // The MQTT client
    mqtt::async_client& cli_;
    // Options to use if we need to reconnect
    mqtt::connect_options& connOpts_;
    // An action listener to display the result of actions.
    action_listener subListener_;
    // Callback to notify RemoteNode about connection loss
    std::function<void()> connection_lost_callback_;

    // This deomonstrates manually reconnecting to the broker by calling
    // connect() again. This is a possibility for an application that keeps
    // a copy of it's original connect_options, or if the app wants to
    // reconnect with different options.
    // Another way this can be done manually, if using the same options, is
    // to just call the async_client::reconnect() method.
    void reconnect()
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        try {
            cli_.connect(connOpts_, nullptr, *this);
        }
        catch (const mqtt::exception& exc) {
            std::cerr << "Error: " << exc.what() << std::endl;
        }
    }

    // Re-connection failure
    void on_failure(const mqtt::token& tok) override
    {
        std::cout << "Connection attempt failed" << std::endl;
        reconnect();
    }

    // (Re)connection success
    // Either this or connected() can be used for callbacks.
    void on_success(const mqtt::token& tok) override {}

    // (Re)connection success
    void connected(const std::string& cause) override
    {
        std::cout << "\nConnection success" << std::endl;
        std::cout << "\nSubscribing to topic '" << cli_.get_client_id() << "'\n"
                  << "\tfor client " << cli_.get_client_id() << " using QoS" << QOS << std::endl;

        cli_.subscribe("robot/" + cli_.get_client_id() + "/command", QOS, nullptr, subListener_);
        cli_.subscribe("robot/" + cli_.get_client_id() + "/media", QOS, nullptr, subListener_);
    }

    // Callback for when the connection is lost.
    // RemoteNode will handle reconnection via its timer.
    void connection_lost(const std::string& cause) override
    {
        std::cout << "\n[RobotClient] Connection lost callback triggered (thread: " 
                  << std::this_thread::get_id() << ")" << std::endl;
        if (!cause.empty())
            std::cout << "\tcause: " << cause << std::endl;

        // Notify RemoteNode about connection loss
        // RemoteNode will handle reconnection via reconnect_timer_
        if (connection_lost_callback_) {
            connection_lost_callback_();
        } else {
            std::cout << "[RobotClient] WARNING: connection_lost_callback_ is null!" << std::endl;
        }
    }

    // Callback for when a message arrives.
    void message_arrived(mqtt::const_message_ptr msg) override
    {
        std::cout << "\nMessage arrived" << std::endl;
        std::cout << "\ttopic: '" << msg->get_topic() << "'" << std::endl;
        std::cout << "\tpayload: '" << msg->to_string() << std::endl;
        if (message_arrived_callback_)
            message_arrived_callback_(msg);
    }

    void delivery_complete(mqtt::delivery_token_ptr token) override {}

    std::function<void(mqtt::const_message_ptr)> message_arrived_callback_ = nullptr;
public:
    RobotClient(mqtt::async_client& cli, mqtt::connect_options& connOpts,
                std::function<void(mqtt::const_message_ptr)> message_arrived_callback = nullptr,
                std::function<void()> connection_lost_callback = nullptr)
        : nretry_(0), cli_(cli), connOpts_(connOpts), subListener_("Subscription"),
          message_arrived_callback_(message_arrived_callback),
          connection_lost_callback_(connection_lost_callback)
    {
    }

    // Public method to manually trigger connection_lost callback
    void trigger_connection_lost(const std::string& cause = "") {
        connection_lost(cause);
    }
};

class RemoteNode : public rclcpp::Node {
public:
    RemoteNode() : Node("remote_node") {
        this->declare_parameter("server_uri", "");
        this->declare_parameter("stream_url", "");
        this->declare_parameter("debug_mqtt", false);
        server_uri_ = this->get_parameter("server_uri").as_string();
        stream_url_ = this->get_parameter("stream_url").as_string();
        debug_mqtt_ = this->get_parameter("debug_mqtt").as_bool();
        if (debug_mqtt_)
            enable_mqtt_debug_log();
        if (server_uri_.empty() || stream_url_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "server_uri or stream_url is not set");
            return;
        }
        const char* robot_id_env = getenv("ROBOT_ID");
        client_id_ = robot_id_env ? robot_id_env : "default_robot_id";
        std::cout << "server_uri: " << server_uri_ << std::endl;
        std::cout << "client_id: " << client_id_ << std::endl;
        m_remote_goal_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/robot/remote_goal", 10);
        m_joy_publisher_ = this->create_publisher<std_msgs::msg::String>("/robot/remote_joy", 10);
        m_remote_point_publisher_ = this->create_publisher<std_msgs::msg::String>("/robot/remote_point", 10);
        m_remote_angle_publisher_ = this->create_publisher<std_msgs::msg::Int32>("/robot/remote_angle", 10);
        m_remote_speed_publisher_ = this->create_publisher<std_msgs::msg::Int32>("/robot/remote_speed", 10);
        m_remote_message_publisher_ = this->create_publisher<std_msgs::msg::String>("/robot/remote_message_input", 10);
        m_pixel_target_subscriber_ = this->create_subscription<std_msgs::msg::String>("/robot/pixel_target", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                json json_tmp = json::parse(msg->data);
                uint64_t pts = json_tmp["pts"].get<uint64_t>();
                double x = json_tmp["x"].get<double>();
                double y = json_tmp["y"].get<double>();
                handle_mouse_click(pts, x, y);
            });
        m_remote_message_subscriber_ = this->create_subscription<std_msgs::msg::String>("/robot/remote_message_output", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                send_message("send: " + msg->data);
            });
        reconnect_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(reconnect_delay_ms_),
            std::bind(&RemoteNode::reconnect_timer_callback, this)
        );
        mqtt_consume_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&RemoteNode::mqtt_consume_callback, this)
        );
        connect_mqtt();

        m_get_params_client_ = this->create_subscription<std_msgs::msg::String>("/robot/sensors/params",
            rclcpp::QoS(10).reliable().transient_local(), [this](const std_msgs::msg::String::SharedPtr msg) {
                std::regex regex("left_x:(\\d+),right_x:(\\d+),width:(\\d+),height:(\\d+)");
                std::smatch match;
                if (std::regex_search(msg->data, match, regex)) {
                    m_stitch_params_.left_x = std::stoi(match[1]);
                    m_stitch_params_.right_x = std::stoi(match[2]);
                    m_stitch_params_.width = std::stoi(match[3]);
                    m_stitch_params_.height = std::stoi(match[4]);
                }
            });
        m_robot_odom_ = this->create_subscription<nav_msgs::msg::Odometry>("/robot/odom",
            10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                std::unique_lock<std::mutex> lock(m_robot_odom_mutex_);
                m_robot_odom_buffer_.push_back(*msg);
                auto limit_time = rclcpp::Time(msg->header.stamp) - rclcpp::Duration(5, 0);
                while (rclcpp::Time(m_robot_odom_buffer_.front().header.stamp) < limit_time)
                    m_robot_odom_buffer_.erase(m_robot_odom_buffer_.begin());
            });
    }

    ~RemoteNode() { }

    void message_arrived(mqtt::const_message_ptr msg)
    {
        try {
            std::string msg_str = msg->to_string();
            json json_msg = json::parse(msg_str);
            if (msg->get_topic().find(client_id_) == std::string::npos) {
                RCLCPP_WARN(this->get_logger(), "Message from other robot: %s", msg->get_topic().c_str());
                return;
            }
            std::string cmd = json_msg["cmd"];
            json data = json_msg["data"];
            if (msg->get_topic().find("command") != std::string::npos) {
                if (cmd == "move_click") {
                    uint64_t ntp_timestamp = data["ntp_timestamp"].get<uint64_t>();
                    double x = data["x"].get<double>();
                    double y = data["y"].get<double>();
                    bool turn_only = data.value("turn_only", false);
                    if (turn_only)
                        handle_mouse_click_turn_only(x, y);
                    else
                        handle_mouse_click(ntp_timestamp / 1e6, x, y);
                } else if (cmd == "angle_click") {
                    double angle = data["angle"].get<double>();
                    std_msgs::msg::Int32 angle_msg;
                    angle_msg.data = (int)angle;
                    m_remote_angle_publisher_->publish(angle_msg);
                } else if (cmd == "max_speed") {
                    double speed = data["speed"].get<double>();
                    std_msgs::msg::Int32 speed_msg;
                    speed_msg.data = (int)speed;
                    m_remote_speed_publisher_->publish(speed_msg);
                } else if (cmd == "message") {
                    std_msgs::msg::String message_msg;
                    message_msg.data = data["message"].get<std::string>();
                    m_remote_message_publisher_->publish(message_msg);
                }
            } else if (msg->get_topic().find("media") != std::string::npos) {
                if (cmd == "stream_start") {
                    std::string stream_token = data["token"].get<std::string>();
                    std::string stream_name = data["stream"].get<std::string>();
                    handle_stream(stream_token, stream_name, true);
                } else if (cmd == "stream_stop") {
                    std::string stream_name = data["stream"].get<std::string>();
                    handle_stream("stop", stream_name, false);
                }
            }
        } catch (const std::exception& e) {
            std::cerr << "Error: " << e.what() << std::endl;
        }
    }

private:
    std::map<std::string, rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> m_stream_subscriber_;
    std::map<std::string, std::shared_ptr<GPub>> m_stream_gpub_;
    std::map<std::string, std::string> m_stream_token_map_ = {
        {"camera_move", ""},
        {"camera_grab", ""},
        {"camera_monitor", ""}
    };
    const std::map<std::string, std::string> m_stream_map_ = {
        {"camera_move", "/stitch/image_raw"},
        {"camera_grab", "/stitch/image_raw"},
        {"camera_monitor", "/stitch/image_raw"}
    };

    void stream_image_callback(std::string stream_name, const sensor_msgs::msg::Image::SharedPtr msg) {
        if (m_stream_gpub_.count(stream_name) > 0) {
            uint64_t pts = msg->header.stamp.nanosec + msg->header.stamp.sec * 1e9;
            std::string format = "RGB";
            if (msg->encoding == "rgb8") format = "RGB";
            if (msg->encoding == "bgr8") format = "BGR";
            m_stream_gpub_[stream_name]->pushImage(msg->data.data(), msg->data.size(), msg->width, msg->height, format.c_str(), pts);
        } else {
            RCLCPP_WARN(this->get_logger(), "Stream %s not found", stream_name.c_str());
        }
    }

    void handle_stream(std::string stream_token, std::string stream_name, bool need_start) {
        if (m_stream_map_.count(stream_name) == 0) {
            RCLCPP_WARN(this->get_logger(), "Stream %s not found", stream_name.c_str());
            return;
        }
        bool is_new_stream = need_start && (m_stream_token_map_.at(stream_name) != stream_token);
        if (!is_new_stream) {
            if (!need_start) {
                m_stream_subscriber_.erase(stream_name);
                m_stream_gpub_.erase(stream_name);
            }
            return;
        }
        // RTP caps for each mono L16 channel from audio_bridge.py
        std::string rtp_caps = "application/x-rtp,media=audio,clock-rate=44100,encoding-name=L16,channels=1,payload=96";

        std::string stream_pipeline =
            // Video: Jetson HW-accelerated H.264 encoding
            "videoconvert ! video/x-raw,format=BGRx ! nvvidconv ! "
            "video/x-raw(memory:NVMM),format=NV12 ! "
            "nvv4l2h264enc bitrate=1000000 insert-sps-pps=1 idrinterval=30 ! h264parse "
            // Audio: 8-channel audiomixer -> webrtcdsp (noise suppression + AGC) -> Opus
            "audiomixer name=mix ! "
            "audioconvert ! audioresample ! "
            "audio/x-raw,rate=48000,format=S16LE,channels=1 ! "
            "webrtcdsp "
            "  echo-cancel=false "
            "  noise-suppression=true "
            "  noise-suppression-level=2 "
            "  gain-control=true "
            "  target-level-dbfs=3 ! "
            "audioconvert ! audioresample ! "
            "opusenc bitrate=64000 ";

        // 8 mic inputs, each on a separate UDP port, attenuated to prevent clipping
        for (int ch = 0; ch < 8; ch++) {
            stream_pipeline +=
                "udpsrc port=" + std::to_string(5005 + ch) + " caps=\"" + rtp_caps + "\" ! "
                "rtpL16depay ! audioconvert ! "
                "volume volume=0.15 ! mix. ";
        }
        m_stream_gpub_[stream_name] = std::make_shared<GPub>();
        int ret = m_stream_gpub_[stream_name]->create(stream_url_.c_str(), stream_token.c_str(), stream_pipeline.c_str(), true);
        if (ret < 0) {
            m_stream_gpub_.erase(stream_name);
            RCLCPP_ERROR(this->get_logger(), "Failed to create publisher for stream %s", stream_name.c_str());
            return;
        }
        ret = m_stream_gpub_[stream_name]->start();
        if (ret < 0) {
            m_stream_gpub_.erase(stream_name);
            RCLCPP_ERROR(this->get_logger(), "Failed to start publisher for stream %s", stream_name.c_str());
            return;
        }
        m_stream_token_map_[stream_name] = stream_token;
        m_stream_subscriber_[stream_name] = this->create_subscription<sensor_msgs::msg::Image>(
            m_stream_map_.at(stream_name), 10,
            [this, stream_name](const sensor_msgs::msg::Image::SharedPtr msg) {
                stream_image_callback(stream_name, msg);
            });
        RCLCPP_INFO(this->get_logger(), "Started stream %s", stream_name.c_str());
    }

    void send_message(const std::string& message) {
        json json_send;
        json_send["cmd"] = "message";
        json_send["data"] = message;
        if (!remote_id_.empty() && cli_)
            cli_->publish(remote_id_, json_send.dump());
    }

    Eigen::Vector2d relativeToAbsolute(double x_rel, double y_rel, double current_x, double current_y, double yaw) {
        Eigen::Vector2d abs_coord;
        abs_coord.x() = current_x + x_rel * cos(yaw) - y_rel * sin(yaw);
        abs_coord.y() = current_y + x_rel * sin(yaw) + y_rel * cos(yaw);
        return abs_coord;
    }

    double GetYaw(const nav_msgs::msg::Odometry& odom) {
        tf2::Quaternion quat(odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
        return yaw;
    }

    void handle_mouse_click_turn_only(double x, double y) {
        int angle_deg = static_cast<int>((x - 0.5) * 180.0);
        RCLCPP_INFO(this->get_logger(), "Turn only: angle=%d deg", angle_deg);
        std_msgs::msg::Int32 angle_msg;
        angle_msg.data = angle_deg;
        m_remote_angle_publisher_->publish(angle_msg);
    }

    void handle_mouse_click(uint64_t timestamp, double x, double y) {
        if (m_stitch_params_.width > 0 && m_robot_odom_buffer_.size() > 1) {
            const int width = 640;
            double nx = x * m_stitch_params_.width;
            double ny = y * m_stitch_params_.height;
            if (nx > m_stitch_params_.left_x) {
                nx -= m_stitch_params_.left_x;
                nx += m_stitch_params_.right_x;
            }
            nx = std::min(nx, (double)width);
            double focal_gen = width / M_PI;
            nx = std::tan((nx - width / 2) / focal_gen) * focal_gen;
            ny = (ny - m_stitch_params_.height / 2) * std::sqrt(nx*nx + focal_gen*focal_gen) / focal_gen;
            if (timestamp > 0) {
                Eigen::Vector3d point(focal_gen, -nx, -ny);
                nav_msgs::msg::Odometry nearest_odom;
                std::unique_lock<std::mutex> lock(m_robot_odom_mutex_);
                for (size_t i = 1; i < m_robot_odom_buffer_.size(); i++) {
                    uint64_t odom_time = rclcpp::Time(m_robot_odom_buffer_[i].header.stamp).nanoseconds() / 1000000;
                    uint64_t last_odom_time = rclcpp::Time(m_robot_odom_buffer_[i - 1].header.stamp).nanoseconds() / 1000000;
                    if (odom_time >= timestamp && last_odom_time < timestamp) {
                        nearest_odom = m_robot_odom_buffer_[i];
                        break;
                    }
                }
                lock.unlock();
                if (nearest_odom.header.stamp.sec == timestamp / 1000) {
                    auto npoint_robot = point.normalized();
                    double target_z = 1.2;
                    double scale = 10.0f;
                    if (std::abs(npoint_robot.z()) > 0.01)
                        scale = target_z / std::abs(npoint_robot.z());
                    npoint_robot = npoint_robot * scale;
                    if (sqrt(npoint_robot.x()*npoint_robot.x() + npoint_robot.y()*npoint_robot.y()) > 10) {
                        RCLCPP_WARN(this->get_logger(), "Point out of target zone");
                        npoint_robot = npoint_robot.normalized() * 10.0;
                    }
                    auto npoint_robot_abs = relativeToAbsolute(npoint_robot.x(), npoint_robot.y(),
                        nearest_odom.pose.pose.position.x, nearest_odom.pose.pose.position.y, GetYaw(nearest_odom));
                    json json_send;
                    json_send["cmd"] = "remote_point";
                    json_send["x"] = npoint_robot_abs.x();
                    json_send["y"] = npoint_robot_abs.y();
                    std_msgs::msg::String point_msg;
                    point_msg.data = json_send.dump();
                    m_remote_point_publisher_->publish(point_msg);
                    geometry_msgs::msg::PoseStamped goal_msg;
                    goal_msg.header.stamp = this->now();
                    goal_msg.header.frame_id = "world";
                    goal_msg.pose.position.x = npoint_robot_abs.x();
                    goal_msg.pose.position.y = npoint_robot_abs.y();
                    goal_msg.pose.position.z = 0.0;
                    goal_msg.pose.orientation.x = 0.0;
                    goal_msg.pose.orientation.y = 0.0;
                    goal_msg.pose.orientation.z = 0.0;
                    goal_msg.pose.orientation.w = 1.0;
                    m_remote_goal_publisher_->publish(goal_msg);
                } else
                    RCLCPP_WARN(this->get_logger(), "Nearest odom time is not found");
            } else
                RCLCPP_WARN(this->get_logger(), "Failed to get timestamp");
        } else
            RCLCPP_WARN(this->get_logger(), "Stitch params are not set");
    }

    int remote_port_ = 0;
    std::string server_uri_, client_id_, remote_id_, stream_url_;
    std::unique_ptr<RobotClient> client_;
    std::unique_ptr<mqtt::async_client> cli_;
    mqtt::connect_options connOpts_;
    bool debug_mqtt_ = false;
    bool connected_ = false;
    int reconnect_delay_ms_ = 3000;
    rclcpp::TimerBase::SharedPtr reconnect_timer_;
    rclcpp::TimerBase::SharedPtr mqtt_consume_timer_;

    void connect_mqtt() {
        if (connected_) {
            return;
        }

        std::cout << "[MQTT] Attempting to connect to " << server_uri_ << "..." << std::endl;

        try {
            cli_ = std::make_unique<mqtt::async_client>(server_uri_, client_id_);
            // Build connect options with session expiry interval
            // Session expiry interval: 600 seconds (10 minutes)
            auto builder = mqtt::connect_options_builder::v5();
            builder.clean_start(true);
            // Set session expiry interval through properties
            // Note: properties::add() expects a property object, not code and value separately
            mqtt::properties props;
            props.add(mqtt::property(mqtt::property::SESSION_EXPIRY_INTERVAL, 30U));
            builder.properties(props);
            connOpts_ = builder.finalize();
            connOpts_.set_user_name("test");
            connOpts_.set_password("test123");
            connOpts_.set_keep_alive_interval(5);
            connOpts_.set_automatic_reconnect(false);

            client_ = std::make_unique<RobotClient>(*cli_, connOpts_,
                std::bind(&RemoteNode::message_arrived, this, std::placeholders::_1),
                std::bind(&RemoteNode::on_mqtt_connection_lost, this));
            cli_->set_callback(*client_);
            auto tok = cli_->connect(connOpts_);
            tok->wait();
            if (tok->is_complete() && tok->get_return_code() == mqtt::ReasonCode::SUCCESS) {
                std::cout << "[MQTT] Connected successfully!" << std::endl;
                connected_ = true;
                cli_->start_consuming();
            } else {
                int rc = tok->get_return_code();
                std::cerr << "[MQTT] Connection failed, return code: " << rc << ", will retry in " << reconnect_delay_ms_ << "ms..." << std::endl;
                try {
                    if (cli_) {
                        cli_->disconnect();
                    }
                } catch (...) {}
                cli_.reset();
                client_.reset();
            }
        } catch (const mqtt::exception& exc) {
            std::cerr << "[MQTT] Connection error: " << exc.what() << ", will retry in " << reconnect_delay_ms_ << "ms..." << std::endl;
        } catch (const std::exception& exc) {
            std::cerr << "[MQTT] Error: " << exc.what() << ", will retry in " << reconnect_delay_ms_ << "ms..." << std::endl;
        }
    }

    void reconnect_timer_callback() {
        if (!connected_) {
            std::cout << "[MQTT] Reconnecting..." << std::endl;
            connect_mqtt();
        }
    }

    void mqtt_consume_callback() {
        // Check if connection was lost (set by connection_lost callback in library's thread)
        if (!connected_ && cli_) {
            // Connection was lost, safely stop consuming in the main thread
            try {
                cli_->stop_consuming();
            } catch (const mqtt::exception& exc) {
                // Ignore exceptions - queue might already be closed
            } catch (...) {
                // Ignore all exceptions
            }
            return;
        }

        if (connected_ && cli_ && client_) {
            try {
                // Check connection status first
                // Note: is_connected() may not immediately reflect DISCONNECT packet
                // because the library's internal thread needs to process it first
                bool is_conn = cli_->is_connected();
                
                // Debug: Log connection status periodically (every 10 calls = 1 second)
                static int call_count = 0;
                if (++call_count % 10 == 0) {
                    std::cout << "[MQTT DEBUG] Connection status: is_connected()=" << is_conn 
                              << ", connected_=" << connected_ << std::endl;
                }
                
                if (!is_conn) {
                    std::cout << "[MQTT] Connection status check: disconnected (is_connected()=" << is_conn 
                              << "), triggering connection_lost callback" << std::endl;
                    // Manually trigger connection_lost callback since library didn't trigger it
                    // This is a workaround for the library's internal thread not triggering the callback
                    client_->trigger_connection_lost("Connection check failed: is_connected() returned false");
                    return;
                }
                // try_consume_message() processes network events and may trigger callbacks
                // It returns true if a message was consumed, false otherwise
                // IMPORTANT: try_consume_message() does NOT trigger connection_lost callback
                // The callback should be triggered by the library's internal network thread
                // when it processes the DISCONNECT packet
                mqtt::const_message_ptr msg;
                bool got_msg = cli_->try_consume_message(&msg);
            } catch (const mqtt::exception& exc) {
                std::cerr << "[MQTT] Exception during message consumption: " << exc.what() << std::endl;
                // If we get an exception, connection might be lost
                if (connected_ && client_) {
                    std::string cause = "MQTT exception: " + std::string(exc.what());
                    client_->trigger_connection_lost(cause);
                }
            } catch (const std::exception& exc) {
                std::cerr << "[MQTT] Standard exception during message consumption: " << exc.what() << std::endl;
                if (connected_ && client_) {
                    std::string cause = "Standard exception: " + std::string(exc.what());
                    client_->trigger_connection_lost(cause);
                }
            }
        }
    }

    void on_mqtt_connection_lost() {
        std::cout << "[MQTT] Connection lost detected, updating state..." << std::endl;
        // Only set the flag here - don't call stop_consuming() from the library's internal thread
        // The mqtt_consume_callback will detect the disconnection and handle it safely in the main thread
        connected_ = false;
        // Note: stop_consuming() will be called in mqtt_consume_callback when it detects connected_ is false
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_remote_goal_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr
        m_joy_publisher_, m_remote_point_publisher_, m_remote_message_publisher_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr
        m_remote_angle_publisher_, m_remote_speed_publisher_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
        m_get_params_client_, m_remote_message_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_robot_odom_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_pixel_target_subscriber_;
    std::mutex m_robot_odom_mutex_;
    std::vector<nav_msgs::msg::Odometry> m_robot_odom_buffer_;
    struct {
        int left_x = 0;
        int right_x = 0;
        int width = 0;
        int height = 0;
    } m_stitch_params_;
};

std::shared_ptr<RemoteNode> node_ptr = nullptr;

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    node_ptr = std::make_shared<RemoteNode>();
    
    try {
        rclcpp::spin(node_ptr);
    } catch (const std::exception& e) {
        std::cerr << "Node execution error: " << e.what() << std::endl;
    }
    node_ptr.reset();
    rclcpp::shutdown();
    return 0;
}
