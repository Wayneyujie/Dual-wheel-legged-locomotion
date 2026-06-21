#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <std_msgs/msg/int32.hpp>
#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <queue>
#include <algorithm>
#include <iostream>
#include <string>
#include <sstream>
#include <fstream>

#include "Astar.h"

class PlannerNode : public rclcpp::Node {
public:
    PlannerNode() : Node("planner_node") {
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/planner/path", 10);
        occ_grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/robot/occupancy_grid", 10,
            std::bind(&PlannerNode::occGridCallback, this, std::placeholders::_1)
        );

        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1)
        );
        remote_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/robot/remote_goal", 10,
            std::bind(&PlannerNode::remoteGoalCallback, this, std::placeholders::_1)
        );
        goal_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/robot/odom", 10,
            std::bind(&PlannerNode::goalOdomCallback, this, std::placeholders::_1)
        );
        yaw_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "/robot/remote_angle", 10,
            std::bind(&PlannerNode::YawCallback, this, std::placeholders::_1));
    }

private:

    std::vector<std::vector<float>> smoothPath(const std::vector<Point>& path) {
        // 轨迹平滑处理：使用简单的三点均值滤波，本地窗口平滑，保留起点和终点
        std::vector<std::vector<float>> smoothPath;
        if (path.size() < 3) {
            // 点太少无法平滑，直接转为二维float数组
            for (const auto& pt : path) {
                smoothPath.push_back({static_cast<float>(pt.x), static_cast<float>(pt.y)});
            }
            return smoothPath;
        }
        // 保留起点
        smoothPath.push_back({static_cast<float>(path.front().x), static_cast<float>(path.front().y)});
        for (size_t i = 1; i < path.size() - 1; ++i) {
            float x = (path[i-1].x + path[i].x + path[i+1].x) / 3.0f;
            float y = (path[i-1].y + path[i].y + path[i+1].y) / 3.0f;
            smoothPath.push_back({x, y});
        }
        // 保留终点
        smoothPath.push_back({static_cast<float>(path.back().x), static_cast<float>(path.back().y)});
        return smoothPath;
    }
    int planPath(geometry_msgs::msg::PoseStamped goal, std::vector<std::vector<float>>& path_grid) {
        auto odom = odom_;
        {
            // 将goal转换成odom的相对坐标
            // odom为当前位置, goal为世界坐标, 需转换为以当前姿态为基准的相对坐标
            double dx = goal.pose.position.x - odom.pose.pose.position.x;
            double dy = goal.pose.position.y - odom.pose.pose.position.y;
            // 获取机器人当前朝向
            tf2::Quaternion q(
                odom.pose.pose.orientation.x,
                odom.pose.pose.orientation.y,
                odom.pose.pose.orientation.z,
                odom.pose.pose.orientation.w
            );
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            // 世界坐标到机器人坐标系的变换
            goal.pose.position.x = dx * cos(-yaw) - dy * sin(-yaw);
            goal.pose.position.y = dx * sin(-yaw) + dy * cos(-yaw);
            goal.pose.position.z = 0.0;
            goal.header.frame_id = "map";
            static rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr remote_goal_pub_ = nullptr;
            if (!remote_goal_pub_)
                remote_goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/robot/remote_goal_map", 10);
            remote_goal_pub_->publish(goal);
            if (goal.pose.position.x < 0.0f) {
                RCLCPP_INFO(this->get_logger(), "Goal out of range, returning empty path.");
                return -1;
            }
        }
        cv::Mat Map(occupancy_grid_.info.height, occupancy_grid_.info.width, CV_8UC1);
        int OccProb;
        for(uint32_t i = 0; i < occupancy_grid_.info.height; i++) {
            for(uint32_t j = 0; j < occupancy_grid_.info.width; j++) {
                OccProb = occupancy_grid_.data[i * occupancy_grid_.info.width + j];
                // 正确的转换：0=空闲(白色255)，100=占用(黑色0)，-1=未知(灰色128)
                Map.at<uchar>(i, j) = (OccProb == 100 || OccProb == -1) ? 0 : 255;
                // Map.at<uchar>(i, j) = OccProb <= 0 ? 255 : 0;
            }
        }
        pathplanning::Astar astar;
        astar.InitAstar(Map);
        std::vector<Point> PathList;
        Point startPoint(Map.cols/2, Map.rows/2);
        Point targetPoint;
        targetPoint.x = static_cast<int>(std::round(startPoint.x + (goal.pose.position.x / occupancy_grid_.info.resolution)));
        targetPoint.y = static_cast<int>(std::round(startPoint.y + (goal.pose.position.y / occupancy_grid_.info.resolution)));
        
        // INSERT_YOUR_CODE
        // 如果targetPoint超出FOV 120度，直接返回空
        // FOV以x轴正方向为中心，-60°到+60°为有效区域
        float dx_fov = targetPoint.x - startPoint.x;
        float dy_fov = targetPoint.y - startPoint.y;
        float angle_deg = std::atan2(dy_fov, dx_fov) * 180.0f / M_PI;
        if (std::abs(angle_deg) > 60.0f) {
            RCLCPP_INFO(this->get_logger(), "Target point out of FOV 120 degrees, returning empty path.");
            return 0;
        }

        // 边界检查
        if (targetPoint.x < 0 || targetPoint.x >= Map.cols || 
            targetPoint.y < 0 || targetPoint.y >= Map.rows) {
            // 如果targetPoint超出地图边界，选取startPoint到targetPoint的连线上在地图内最远一点作为新targetPoint
            int dx = targetPoint.x - startPoint.x;
            int dy = targetPoint.y - startPoint.y;
            float len = std::sqrt(dx * dx + dy * dy);
            if (len < 1e-5) {
                targetPoint = startPoint;
            } else {
                float step_x = dx / len;
                float step_y = dy / len;
                int last_valid_x = startPoint.x;
                int last_valid_y = startPoint.y;
                for (float t = 0.0f; t <= len; t += 1.0f) {
                    int x = static_cast<int>(std::round(startPoint.x + step_x * t));
                    int y = static_cast<int>(std::round(startPoint.y + step_y * t));
                    if (x < 0 || x >= Map.cols || y < 0 || y >= Map.rows) {
                        break;
                    }
                    last_valid_x = x;
                    last_valid_y = y;
                    // 可以考虑遇到障碍停止，但目前只关注边界
                }
                targetPoint.x = last_valid_x;
                targetPoint.y = last_valid_y;
            }
        }
        astar.PathPlanning(startPoint, targetPoint, PathList);
        // INSERT_YOUR_CODE
        // 如果规划的路径终点到目标点差值大于1直接返回空
        // if (!PathList.empty()) {
        //     int dx = PathList.back().x - targetPoint.x;
        //     int dy = PathList.back().y - targetPoint.y;
        //     float dist = std::sqrt(dx * dx + dy * dy);
        //     if (dist > 1.5f) {
        //         RCLCPP_INFO(this->get_logger(), "Planned path end too far from target (dist=%.2f > 1), returning empty path.", dist);
        //         return {};
        //     }
        // }
        for (auto& point : PathList) {
            point.x -= startPoint.x;
            point.y -= startPoint.y;
        }
        path_grid = smoothPath(PathList);
        return 0;
        #if 0
        // 保存Map图像
        // 给startPoint画蓝色的点，target画红点，并publish
        // 创建一个地图副本用于可视化点
        cv::Mat vizMap = Map.clone();
        // 格式转换：确保调试图片为BGR格式以适应调试可视化
        if (vizMap.channels() == 1) {
            cv::cvtColor(vizMap, vizMap, cv::COLOR_GRAY2BGR);
        }
        // 画起点蓝色（BGR: (255,0,0)），终点红色（BGR: (0,0,255)）
        cv::circle(vizMap, cv::Point(startPoint.x, startPoint.y), 1, cv::Scalar(255, 0, 0), -1);  // 蓝色
        cv::circle(vizMap, cv::Point(targetPoint.x, targetPoint.y), 1, cv::Scalar(0, 0, 255), -1); // 红色
        // 顺时针旋转270度相当于逆时针旋转90度
        cv::rotate(vizMap, vizMap, cv::ROTATE_90_COUNTERCLOCKWISE);
        cv::flip(vizMap, vizMap, 1);
        // 将地图resize放大到800x800用于调试显示
        cv::resize(vizMap, vizMap, cv::Size(800, 800), 0, 0, cv::INTER_NEAREST);

        // 将vizMap转换为ROS Image消息并发布
        static rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub = nullptr;
        if (!img_pub) {
            img_pub = this->create_publisher<sensor_msgs::msg::Image>("/planner/debug_map", 1);
        }

        // 转换cv::Mat到ROS Image msg
        sensor_msgs::msg::Image::SharedPtr img_msg = cv_bridge::CvImage(
            std_msgs::msg::Header(), "bgr8", vizMap).toImageMsg();
        img_msg->header.stamp = this->now();
        img_msg->header.frame_id = "map";
        img_pub->publish(*img_msg);
        #endif
    }

    void occGridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        occupancy_grid_ = *msg;
        std::unique_lock<std::mutex> lock(goal_pose_queue_mutex_);
        if (!goal_pose_queue_.empty()) {
            std::vector<std::vector<float>> path_grid;
            int ret = planPath(goal_pose_queue_.front(), path_grid);
            lock.unlock();
            if (ret < 0) {
                lock.lock();
                goal_pose_queue_.pop();
                lock.unlock();
                return;
            }
            Eigen::Vector2d last_point(0.0, 0.0);
            nav_msgs::msg::Path path_msg;
            path_msg.header.frame_id = "map";
            path_msg.header.stamp = goal_pose_queue_.front().header.stamp;
            for (const auto& point : path_grid) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header.frame_id = "map";
                pose.header.stamp = path_msg.header.stamp;
                pose.pose.position.x = point[0] * occupancy_grid_.info.resolution;
                pose.pose.position.y = point[1] * occupancy_grid_.info.resolution;
                pose.pose.position.z = 0.0;
                last_point = Eigen::Vector2d(pose.pose.position.x, pose.pose.position.y);
                pose.pose.orientation.x = 0.0;
                pose.pose.orientation.y = 0.0;
                pose.pose.orientation.z = 0.0;
                pose.pose.orientation.w = 1.0;
                path_msg.poses.push_back(pose);
            }
            if (path_msg.poses.size() > 0) {
                path_pub_->publish(path_msg);
                if (last_point.norm() < 0.3) {
                    lock.lock();
                    goal_pose_queue_.pop();
                    lock.unlock();
                }
                RCLCPP_INFO(this->get_logger(), "Path published. %ld poses", path_msg.poses.size());
            } else
                RCLCPP_INFO(this->get_logger(), "No path found.");
        }
    }

    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received Goal from RViz2: [%.2f, %.2f]", msg->pose.position.x, msg->pose.position.y);
        // 将接收到的目标点msg（假定为相对于某原点或车体的坐标），转换到odom_（里程计）的绝对坐标系
        // 假定msg->pose为相对坐标，odom_为参考坐标系的原点，进行转换
        if (!odom_.header.frame_id.empty()) {
            // 获取odom_的平移
            double base_x = odom_.pose.pose.position.x;
            double base_y = odom_.pose.pose.position.y;
            double base_yaw = 0.0;
            // 从odom_的四元数转换为yaw
            {
                const auto& q = odom_.pose.pose.orientation;
                tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
                double roll, pitch, yaw;
                tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
                base_yaw = yaw;
            }
            // 将msg->pose.position视为相对于odom_的局部坐标，先旋转后平移
            double rel_x = msg->pose.position.x;
            double rel_y = msg->pose.position.y;
            double abs_x = base_x + std::cos(base_yaw) * rel_x - std::sin(base_yaw) * rel_y;
            double abs_y = base_y + std::sin(base_yaw) * rel_x + std::cos(base_yaw) * rel_y;

            geometry_msgs::msg::PoseStamped abs_pose = *msg;
            abs_pose.pose.position.x = abs_x;
            abs_pose.pose.position.y = abs_y;
            abs_pose.pose.position.z = odom_.pose.pose.position.z; // 平面可直接用odom_高度
            std::lock_guard<std::mutex> lock(goal_pose_queue_mutex_);
            goal_pose_queue_.push(abs_pose);
            return;
        }
    }

    void remoteGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received Remote Goal: [%.2f, %.2f]", msg->pose.position.x, msg->pose.position.y);
        std::lock_guard<std::mutex> lock(goal_pose_queue_mutex_);
        if (!goal_pose_queue_.empty() && goal_pose_queue_.front().header.stamp != msg->header.stamp) {
            while (!goal_pose_queue_.empty())
                goal_pose_queue_.pop();
        }
        goal_pose_queue_.push(*msg);
    }

    void goalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_ = *msg;
    }

    void YawCallback(const std_msgs::msg::Int32::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(goal_pose_queue_mutex_);
        while (!goal_pose_queue_.empty())
            goal_pose_queue_.pop();
    }

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr occ_grid_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_, remote_goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr goal_odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr yaw_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    nav_msgs::msg::OccupancyGrid occupancy_grid_;
    std::mutex goal_pose_queue_mutex_;
    std::queue<geometry_msgs::msg::PoseStamped> goal_pose_queue_;
    nav_msgs::msg::Odometry odom_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}