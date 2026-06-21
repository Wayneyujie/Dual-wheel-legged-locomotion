#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <Eigen/Dense>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <nav_msgs/msg/occupancy_grid.hpp>

class SimplePointcloudTransformNode : public rclcpp::Node {
public:
    SimplePointcloudTransformNode() : Node("simple_pointcloud_transform_node") {
        occupancygrid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/robot/occupancy_grid", 10);
        pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/rs_lidar/points", 10,
            std::bind(&SimplePointcloudTransformNode::pointcloud_callback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/robot/odom", 10,
            std::bind(&SimplePointcloudTransformNode::odom_callback, this, std::placeholders::_1));

        transformed_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/robot/transformed_points", 10);
        latest_roll_ = 0.0;
        latest_pitch_ = 0.0;
        threshold_ = 50;
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // 要获取roll和pitch
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3 mat(q);
        mat.getRPY(roll, pitch, yaw);
        latest_roll_ = roll;
        latest_pitch_ = pitch;
        // 忽略yaw和位置
    }

    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        // 将ROS消息转为PCL格式
        pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *input_cloud);

        // 基于roll和pitch构造变换矩阵
        Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        transform.rotate(Eigen::AngleAxisf(static_cast<float>(latest_roll_), Eigen::Vector3f::UnitX()));
        transform.rotate(Eigen::AngleAxisf(static_cast<float>(latest_pitch_), Eigen::Vector3f::UnitY()));
        // 不做位置平移
        // transform.translation() << 0, 0, 0;

        pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*input_cloud, *transformed_cloud, transform);

        // 仅保留z在[-0.5, 0.5]范围内的点
        float z_min = -1.0f;
        float z_max = 0.5f;
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        for (const auto& pt : transformed_cloud->points) {
            if (pt.z >= z_min && pt.z <= z_max) {
                filtered_cloud->points.push_back(pt);
            }
        }
        filtered_cloud->width = static_cast<uint32_t>(filtered_cloud->points.size());
        filtered_cloud->height = 1;
        filtered_cloud->is_dense = true;
        // 用filtered_cloud替换transformed_cloud
        transformed_cloud = filtered_cloud;
        // INSERT_YOUR_CODE
        
        // 构建OccupancyGrid
        float resolution = 0.2f;
        float map_size = 10.0f;
        int grid_width = map_size / resolution;   // 20m范围
        int grid_height = map_size / resolution;
        float x_min = -map_size/2.0f, y_min = -map_size/2.0f;

        // 统计每个像素内的点云数
        std::vector<int> count_map(grid_width * grid_height, 0);

        for (const auto& pt : transformed_cloud->points) {
            // 投影到x-y平面
            int ix = static_cast<int>((pt.x - x_min) / resolution);
            int iy = static_cast<int>((pt.y - y_min) / resolution);
            if (ix >= 0 && ix < grid_width && iy >= 0 && iy < grid_height) {
                count_map[iy * grid_width + ix]++;
            }
        }

        nav_msgs::msg::OccupancyGrid occ_grid;
        occ_grid.header = msg->header;
        occ_grid.header.frame_id = "map";
        occ_grid.info.resolution = resolution;
        occ_grid.info.width = grid_width;
        occ_grid.info.height = grid_height;
        occ_grid.info.origin.position.x = x_min;
        occ_grid.info.origin.position.y = y_min;
        occ_grid.info.origin.position.z = 0.0;
        occ_grid.info.origin.orientation.w = 1.0;
        occ_grid.data.resize(grid_width * grid_height, 0);

        // INSERT_YOUR_CODE
        // 地图中点朝x方向,120度foc以外的部分设置为占用
        // 也就是以x轴为中心，(-60°, +60°)为可视化区域，之外均设为占用（occ_grid.data = 100）
        for (int iy = 0; iy < grid_height; ++iy) {
            for (int ix = 0; ix < grid_width; ++ix) {
                // 计算该格中心点的坐标
                float x = x_min + (ix + 0.5f) * resolution;
                float y = y_min + (iy + 0.5f) * resolution;
                float distance = std::sqrt(x * x + y * y);
                float angle = std::atan2(y, x) * 180.0f / M_PI; // 角度，x正方向为0°
                if (std::abs(angle) > 60.0f && distance > 1.0f) {
                    occ_grid.data[iy * grid_width + ix] = 100;
                }
            }
        }
        for (int i = 0; i < grid_width * grid_height; ++i) {
            if (count_map[i] > threshold_) {
                occ_grid.data[i] = 100;
            }
        }
        occupancygrid_pub_->publish(occ_grid);

        // 转回ROS消息
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*transformed_cloud, output_msg);
        output_msg.header = msg->header;
        output_msg.header.frame_id = "map";

        transformed_cloud_pub_->publish(output_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr transformed_cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancygrid_pub_;
    double latest_roll_;
    double latest_pitch_;
    int threshold_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimplePointcloudTransformNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
