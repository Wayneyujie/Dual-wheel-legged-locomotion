#pragma once
#include <iostream>
#include <atomic>
#include <string>
#include <thread>
#include <chrono>
#include <websocketpp/client.hpp>
#include <websocketpp/config/asio.hpp> 
#include <nlohmann/json.hpp>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

using json = nlohmann::json;
using websocketpp::client;
using websocketpp::connection_hdl;

namespace TronRobot { 

enum class Mode {
    STAND,
    WALK,
    TWIST,
    SIT,
    STAIR,
    STOP,
    RECOVER,
    ODOMETRY,
    IMU,
    HEIGHT,
    MAXMODE
};


class WebSocketClient {
public:
    WebSocketClient(const std::string& url) : ws_uri_(url) {
        ws_client_.init_asio();
        ws_client_.clear_access_channels(websocketpp::log::alevel::all);
        ws_client_.set_open_handler([this](connection_hdl hdl) { this->on_open(hdl); });
        ws_client_.set_message_handler([this](connection_hdl hdl, client<websocketpp::config::asio>::message_ptr msg) { this->received_message(msg->get_payload()); });
        ws_client_.set_close_handler([this](connection_hdl hdl) { this->on_close(hdl); });
        ws_client_.set_fail_handler([this](connection_hdl hdl) { this->on_close(hdl); });
        run_thread_ = std::thread([this]() { this->run(); });
    }

    ~WebSocketClient() {
        ws_exit_ = true;
        if (!current_hdl_.expired())
            close_connection(current_hdl_);
        ws_client_.stop();
        if (run_thread_.joinable())
            run_thread_.join();
    }

    bool send(const std::string& message) {
        std::lock_guard<std::mutex> lock(send_mutex_);
        if (current_hdl_.expired()
        || ws_client_.get_con_from_hdl(current_hdl_)->get_state() != websocketpp::session::state::open) {
            return false;
        }
        try {
            ws_client_.send(current_hdl_, message, websocketpp::frame::opcode::text);
        } catch (const std::exception& e) {
            // std::cout << "Send failed: " << e.what() << std::endl;
            return false;
        }
        return true;
    }

    virtual void received_message(const std::string& message) {
        std::lock_guard<std::mutex> lock(message_mutex_);
        message_ = message;
        message_cv_.notify_all();
    }

    virtual void on_open(void) {}

    std::string read(int timeout = 1000) {
        std::unique_lock<std::mutex> lock(message_mutex_);
        message_cv_.wait_for(lock, std::chrono::milliseconds(timeout), [this]() { return !message_.empty(); });
        std::string message = message_;
        message_.clear();
        return message;
    }

private:

    bool is_connected() {
        return !current_hdl_.expired();
    }

    void on_open(connection_hdl hdl) {
        current_hdl_ = hdl;
        on_open();
    }

    void on_close(connection_hdl hdl) {
        std::cout << "Connection closed." << std::endl;
        current_hdl_.reset();
        if (ws_exit_) return;
        std::this_thread::sleep_for(std::chrono::seconds(1));
        connect();
    }

    void close_connection(connection_hdl hdl) {
        ws_client_.close(hdl, websocketpp::close::status::normal, "Normal closure");
    }

    void connect() {
        if (ws_exit_) return;
        websocketpp::lib::error_code ec;
        auto con = ws_client_.get_connection(ws_uri_, ec);
        if (ec) {
            std::cout << "Error: " << ec.message() << std::endl;
            return;
        }
        current_hdl_ = con->get_handle();
        ws_client_.connect(con);
    }

    void run() {
        while (!ws_exit_) {
            connect();
            ws_client_.run();
        }
    }

    std::mutex message_mutex_, send_mutex_;
    std::condition_variable message_cv_;
    std::string message_;
    std::string ws_uri_;
    client<websocketpp::config::asio> ws_client_;
    connection_hdl current_hdl_;
    std::thread run_thread_;
    bool ws_exit_ = false;
};

class RosClient : public WebSocketClient {
public:
    RosClient(const std::string& url, const std::string& topic)
    : topic_(topic), WebSocketClient(url) {
    }

    virtual void on_open(void) {
        json message;
        message["op"] = "subscribe";
        message["topic"] = topic_;
        send(message.dump());
    }

private:
    std::string topic_;
};

class TronRobot : public WebSocketClient {
public:
    TronRobot(const std::string& accid = "WF_TRON1A_111", const std::string& ws_uri = "ws://10.192.1.2:5000")
        : accid_(accid), WebSocketClient(ws_uri) {
    }

    ~TronRobot() {
    }

    void set_mode(Mode mode) {
        switch (mode) {
            case Mode::STAND:
                send_request("request_stand_mode");
                break;
            case Mode::WALK:
                send_request("request_walk_mode");
                break;
            case Mode::SIT:
                send_request("request_sitdown");
                break;
            case Mode::STOP:
                send_request("request_emgy_stop");
                break;
            case Mode::RECOVER:
                send_request("request_recover");
                break;
            default:
                std::cout << "Invalid mode" << std::endl;
                break;
        }
    }

    void set_mode(Mode mode, bool enable) {
        switch (mode) {
            case Mode::STAIR:
                send_request("request_stair_mode", {{"enable", enable}});
                break;
            case Mode::ODOMETRY:
                send_request("request_enable_odom", {{"enable", enable}});
                break;
            case Mode::IMU:
                send_request("request_enable_imu", {{"enable", enable}});
                break;
            default:
                std::cout << "Invalid mode" << std::endl;
                break;
        }
    }

    void set_mode(Mode mode, int direction) {
        switch (mode) {
            case Mode::HEIGHT:
                send_request("request_base_height", {{"direction", direction}});
                break;
            default:
                std::cout << "Invalid mode" << std::endl;
                break;
        }
    }

    void set_mode(Mode mode, float x, float y, float z) {
        switch (mode) {
            case Mode::TWIST:
                send_request("request_twist", {{"x", x}, {"y", y}, {"z", z}});
                break;
            default:
                std::cout << "Invalid mode" << std::endl;
                break;
        }
    }

    virtual void received_message(const std::string& message) {
        std::cout << "Received message: " << message << std::endl;
    }

private:
    std::string generate_guid() {
        boost::uuids::random_generator gen;
        boost::uuids::uuid u = gen();
        return boost::uuids::to_string(u);
    }

    void send_request(const std::string& title, const json& data = json::object()) {
        json message;
        message["accid"] = accid_;
        message["title"] = title;
        message["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                                    std::chrono::system_clock::now().time_since_epoch()).count();
        message["guid"] = generate_guid();
        message["data"] = data;
        std::string message_str = message.dump();
        send(message_str);
    }

    std::string accid_;
};


}
