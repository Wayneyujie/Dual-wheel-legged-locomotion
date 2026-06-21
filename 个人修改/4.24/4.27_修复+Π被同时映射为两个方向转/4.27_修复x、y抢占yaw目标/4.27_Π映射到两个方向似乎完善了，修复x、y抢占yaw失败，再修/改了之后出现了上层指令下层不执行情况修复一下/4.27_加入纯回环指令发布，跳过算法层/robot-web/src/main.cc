#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <iomanip>
#include <chrono>
#include <ctime>
#include <sys/time.h>
#include "httplib.h"
#include "robot.pb.h"
#include "rosCtrl.h"
#include "json.hpp"

using json = nlohmann::json;

const std::string g_html_path = "/opt/deeproute/robot/share/robot_web/web.html";
std::shared_ptr<rosCtrl> g_rosCtrl;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr g_naviinfo_pub;
rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr g_navipic_pub;
rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr g_geo_pub;

std::string read_file(const std::string& filePath) {
    std::ifstream inputFile(filePath, std::ios::binary | std::ios::ate);
    if (!inputFile.is_open()) {
        throw std::runtime_error("未能打开文件: " + filePath);
    }
    std::streamsize size = inputFile.tellg();
    inputFile.seekg(0, std::ios::beg);
    if (size == 0) {
        return "";
    }
    std::string buffer(size, '\0');
    if (!inputFile.read(&buffer[0], size)) {
        throw std::runtime_error("读取文件失败: " + filePath);
    }
    return buffer;
}

void handle_get(const httplib::Request& req, httplib::Response& res) {
    std::string html = read_file(g_html_path);
    std::string rosbridge_port = "9090";
    const char* env_port = nullptr;
    std::ifstream port_file("/tmp/rosbridge_port");
    if (port_file.is_open()) {
        std::string line;
        if (std::getline(port_file, line)) {
            line.erase(line.find_last_not_of(" \n\r\t")+1);
            if (!line.empty()) {
                env_port = strdup(line.c_str());
            }
        }
        port_file.close();
    }
    if (req.remote_addr == "127.0.0.1" && env_port != nullptr)
        rosbridge_port = env_port;
    html.replace(html.find("rosbridge_port"), strlen("rosbridge_port"), rosbridge_port);
    html.replace(html.find("ROBOT_ID"), strlen("ROBOT_ID"), std::string(getenv("ROBOT_ID")));
    res.set_content(html, "text/html");
}

std::vector<uint8_t> string2uint8Array(const std::string& input)
{
    std::vector<uint8_t> uint8Array;
    std::stringstream ss;
    std::string temp;
    if (!input.empty() && input.front() == '[' && input.back() == ']')
        ss = std::stringstream(input.substr(1, input.size() - 2));
    else
        ss = std::stringstream(input);

    while (std::getline(ss, temp, ',')) {
        uint8_t number = static_cast<uint8_t>(std::stoi(temp));
        uint8Array.push_back(number);
    }
    return uint8Array;
}

void process_proto(const::std::string& input)
{
    json json_obj;
    deeproute::robot::NaviInfo navi_info;
    std::string response = "nothing";
    std::cout << "receive proto: " << input << std::endl;
    if (navi_info.ParseFromString(input)) {
        response = "\"";
        if (navi_info.point_size()) {
            response += "Poi size: " + std::to_string(navi_info.point_size()) + "\n";
            for (uint32_t i = 0; i < navi_info.point_size(); i++) {
                auto poi = navi_info.point(i);
                response += "\tname: " + poi.name() + "\n";
                response += "\tlatlon_point: " + poi.latlon_point() + "\n";
                response += "\taddress: " + poi.address() + "\n";
                response += "\ttypecode: " + poi.typecode() + "\n";
                response += "\ttypedes: " + poi.typedes() + "\n";
                response += "\n";
                json_obj["poi_" + std::to_string(i)] = {
                    {"name", poi.name()},
                    {"latlon_point", poi.latlon_point()},
                    {"address", poi.address()},
                    {"typecode", poi.typecode()},
                    {"typedes", poi.typedes()}
                };
            }
        }
        if (navi_info.navidata() != "") {
            response += "navidata:\n";
            response += navi_info.navidata() + "\n";
            json_obj["navidata"] = navi_info.navidata();
        }
        for (int i = 0; i < navi_info.shotpoints_size(); i++) {
            auto point = navi_info.shotpoints(i);
            response += "shotpoint_" + std::to_string(i) + ":\n";
            response += "\tname: " + point.name() + "\n";
            response += "\tlat: " + std::to_string(point.lat()) + "\n";
            response += "\tlon: " + std::to_string(point.lon()) + "\n";
            json_obj["shotpoint_" + std::to_string(i)] = {
                {"name", point.name()},
                {"lat", point.lat()},
                {"lon", point.lon()}
            };
        }
    }
    std::cout << response << std::endl;
    auto msg = std::make_unique<std_msgs::msg::String>();
    msg->data = json_obj.dump();
    g_naviinfo_pub->publish(std::move(msg));
}

void handle_post2(const httplib::Request& req, httplib::Response& res) {
    for (auto& filemap : req.files) {
        std::cout << "key:" << filemap.first << std::endl;
        auto& file = filemap.second;
        if (file.name == "file")
        {
            auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
            msg->header.stamp = rclcpp::Clock().now();
            msg->header.frame_id = file.filename;
            msg->format = "jpg";
            msg->data.assign(file.content.begin(), file.content.end());
            g_navipic_pub->publish(std::move(msg));
        }
        if (file.name == "navidata")
            process_proto(file.content);
    }
    if (req.files.empty())
        res.set_content("\"unsupport protobuf\"", "text/plain");
    else
        res.set_content("\"success\"", "text/plain");
}

void submit_post(const httplib::Request& req, httplib::Response& res) {
    res.set_content("\"" + g_rosCtrl->HandleCommand(req.body) + "\"", "text/plain");
}

void handle_gps(const httplib::Request& req, httplib::Response& res) {
    if (req.body.empty()) {
        res.status = 400;
        res.set_content("No data received", "text/plain");
        return;
    }
    deeproute::robot::RobotGeo geo;

    auto buffer = string2uint8Array(req.body);
    if (geo.ParseFromArray((const void *)buffer.data(), buffer.size())) {
        auto gpsMsg = std::make_unique<sensor_msgs::msg::NavSatFix>();
        gpsMsg->header.frame_id = std::to_string(geo.timestamp());
        gpsMsg->header.stamp = rclcpp::Clock().now();
        gpsMsg->latitude = geo.lat();
        gpsMsg->longitude = geo.lon();
        gpsMsg->altitude = 0.0;
        g_geo_pub->publish(std::move(gpsMsg));
        std::cout << "receive gps: " << geo.lat() << ", " << geo.lon() << std::endl;
        res.set_content("\"success\"", "text/plain");

        static bool bFirst = true;
        if (bFirst) {
            bFirst = false;
            struct timeval tv;
            tv.tv_sec = geo.timestamp() / 1000;
            tv.tv_usec = 0;
            if (settimeofday(&tv, NULL) == -1)
                std::cerr << "settimeofday failed" << std::endl;
            else
                std::cout << "settimeofday success" << std::endl;
        }
    }
}

httplib::Server svr;

void signal_handler(int signum) {
    std::cout << "receive interrupt signal, exiting..." << std::endl;
    svr.stop();
    rclcpp::shutdown();
}

void setup_signal_handlers() {
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
}


int main(int argc, char* argv[]) {
    setup_signal_handlers();
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("robot_server");
    g_naviinfo_pub = node->create_publisher<std_msgs::msg::String>("/robot/navi_info", 10);
    g_navipic_pub = node->create_publisher<sensor_msgs::msg::CompressedImage>("/robot/navi_screenshot/compressed", 10);
    g_geo_pub = node->create_publisher<sensor_msgs::msg::NavSatFix>("/robot/gps", 10);
    g_rosCtrl = std::make_shared<rosCtrl>();
    svr.Post("/upload2", handle_post2);
    svr.Post("/gps", handle_gps);
    svr.Post("/submit", submit_post);
    svr.Get("/", handle_get);

    auto server_thread = std::thread([&]() {
        std::cout << "Server is listening on port 8080..." << std::endl;
        svr.listen("0.0.0.0", 8080);
    });
    rclcpp::spin(node);
    if (server_thread.joinable())
        server_thread.join();
    g_naviinfo_pub.reset();
    g_navipic_pub.reset();
    g_geo_pub.reset();
    g_rosCtrl.reset();
    std::cout << "Server exited" << std::endl;
    return 0;
}