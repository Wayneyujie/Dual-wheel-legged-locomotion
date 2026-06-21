#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import json
import cv2
import base64
import requests
import re
import glob
import argparse
import time
import numpy as np
import rclpy
from rclpy.node import Node
from collections import deque
from sensor_msgs.msg import Image, CompressedImage
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import websocket

class InferenceNode(Node):
    def __init__(self):
        super().__init__('inference_node')
        self.cmd_subscriber = self.create_subscription(
            String,
            '/inference/cmd',
            self.process_cmd,
            10
        )
        self.front_1_image_subscriber = self.create_subscription(
            CompressedImage,
            '/front_1/image_raw/compressed',
            self.process_image,
            10
        )
        self.front_2_image_subscriber = self.create_subscription(
            CompressedImage,
            '/front_2/image_raw/compressed',
            self.process_image,
            10
        )
        self.camera_1_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_1/image_raw/compressed',
            self.process_image,
            10
        )
        self.camera_2_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_2/image_raw/compressed',
            self.process_image,
            10
        )
        self.navi_image_subscriber = self.create_subscription(
            CompressedImage,
            '/robot/navi_screenshot/compressed',
            self.process_image,
            10
        )
        self.odom_subscriber = self.create_subscription(
            PoseStamped,
            '/vio/pose',
            self.process_odom,
            10
        )
        self.inference_result_publisher = self.create_publisher(
            String,
            '/inference/result',
            10
        )
        self.vio_image_subscriber = self.create_subscription(
            Image,
            '/vio/left_gray_image',
            self.process_vio_image,
            10
        )
        self.vio_image_jpg_publisher = self.create_publisher(
            CompressedImage,
            '/vio/left_gray_image/compressed',
            10
        )
        self.vio_image_timestamps = 0
        self.image_map = {}
        self.image_timestamps = {}  # 存储图像时间戳
        self.poses = deque(maxlen=5000)
        self.ws = websocket.create_connection("ws://10.16.11.38:9997")

    def call_api(self, model, task, images, poses = None):
        # 调用API进行推理
        try:
            # 构建请求数据
            data = {
                'model': model,
                'task': task,
                'poses': poses,
                'images': {}
            }
            for key, value in images.items():
                data['images'][key] = base64.b64encode(value).decode('utf-8')
            # 将数据转换为JSON字符串
            json_data = json.dumps(data)
            # 发送数据
            try:
                self.ws.send(json_data)
            except Exception as e:
                # 如果连接断开，尝试重连一次
                self.get_logger().warn(f'Websocket连接断开，尝试重连: {str(e)}')
                try:
                    self.ws.close()
                except Exception:
                    pass
                self.ws = websocket.create_connection("ws://10.16.11.38:9997")
                self.ws.send(json_data)
            # 接收响应
            self.ws.settimeout(5)
            result = self.ws.recv()  # 接收websocket返回的数据
            recv_json = json.loads(result)  # 将JSON字符串解析为Python字典
            if recv_json['status'] == 'success':
                message = recv_json['message']
                print(message)
                return json.loads(message)
            else:
                self.get_logger().error(f'调用API失败: {recv_json["message"]}, {recv_json["status"]}')
                return "error"
        except Exception as e:
            self.get_logger().error(f'调用API失败: {str(e)}')
            return "error"

    def get_gap_angle(self, cur_angle, last_angle):
        if last_angle is None:
            gap_angle = 0
        else:
            gap_angle = cur_angle - last_angle
        if gap_angle < -np.pi:
            gap_angle = 2 * np.pi + gap_angle
        if gap_angle > np.pi:
            gap_angle = -(2 * np.pi - gap_angle)
        return gap_angle

    def generate_poses_txt(self, poses, cur_pose, yaw = False):
        center_pose = cur_pose.pose  # 获取当前点的 Pose 对象
        # 获取中心点的位置
        cx, cy = center_pose.position.x, center_pose.position.y

        cx, cy, cz = center_pose.position.x, center_pose.position.y, center_pose.position.z
        qx = center_pose.orientation.x
        qy = center_pose.orientation.y
        qz = center_pose.orientation.z
        qw = center_pose.orientation.w
        # 计算当前位姿的yaw角度
        yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = np.arcsin(2.0 * (qw * qy - qz * qx))
        trajectory_points = []
        last_yaw = yaw

        # 遍历路径中的所有点
        for i, pose_stamped in enumerate(poses):
            if i % 5 != 0:
                continue
            pose = pose_stamped.pose
            px, py, pz = pose.position.x - cx, pose.position.y - cy, pose.position.z - cz
            local_x = px * np.cos(-yaw) - py * np.sin(-yaw)
            local_y = px * np.sin(-yaw) + py * np.cos(-yaw)
            local_z = pz
            if yaw:
                qx = pose.orientation.x
                qy = pose.orientation.y
                qz = pose.orientation.z
                qw = pose.orientation.w
                cur_yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                local_z = last_yaw + self.get_gap_angle(cur_yaw, last_yaw)
                last_yaw = cur_yaw
            trajectory_points.append([local_x, local_y, local_z])
        return trajectory_points

    def process_vlna(self, cur_pose, images):
        """处理单个帧的函数，用于并发调用"""
        # 生成提示词
        cur_time = cur_pose.header.stamp.sec + cur_pose.header.stamp.nanosec * 1e-9
        poses = [pose for pose in self.poses if pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9 < cur_time]
        # 调用API获取模型输出
        return self.call_api('vlna', None, images, self.generate_poses_txt(reversed(poses), cur_pose))

    def process_vla(self, task_description, cur_pose, images):
        if cur_pose is not None:
            cur_time = cur_pose.header.stamp.sec + cur_pose.header.stamp.nanosec * 1e-9
            right_poses = [pose for pose in self.poses if pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9 < cur_time]
            return self.call_api('vla', task_description, images, self.generate_poses_txt(reversed(right_poses), cur_pose, True))
        else:
            return self.call_api('vla', task_description, images)

    def process_vio_image(self, msg):
        if self.vio_image_timestamps != msg.header.stamp.sec:
            # Convert Image message to jpg bytes
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            _, encoded_img = cv2.imencode('.jpg', img)
            self.vio_image_jpg_publisher.publish(CompressedImage(data=encoded_img.tobytes(), format='jpeg'))
        self.vio_image_timestamps = msg.header.stamp.sec

    def process_cmd(self, msg):
        print(f"收到命令: {msg.data}")
        try:
            result = None
            closest_pose = None
            # Find pose with closest timestamp to camera_1 image
            camera_name = "camera_1"
            if msg.data == 'vlna':
                camera_name = "front_1"
            if camera_name in self.image_map and camera_name in self.image_timestamps:
                # Get timestamp of camera_1 image
                camera_time = self.image_timestamps[camera_name]
                # Find closest pose by timestamp
                min_time_diff = float('inf')
                for pose in self.poses:
                    pose_time = pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9
                    time_diff = abs(camera_time - pose_time)
                    if time_diff < min_time_diff:
                        min_time_diff = time_diff
                        closest_pose = pose
                    if pose_time < camera_time:
                        break
                print(f"min_time_diff: {min_time_diff}")
            if msg.data == 'vlna':
                images = {'front_1': self.image_map['front_1'], 'front_2': self.image_map['front_2'], 'navi': self.image_map['navi']}
                result = self.process_vlna(closest_pose, images)
            elif msg.data.split(':')[0] == 'vla':
                images = {'camera_1': self.image_map['camera_1'], 'camera_2': self.image_map['camera_2']}
                result = self.process_vla(msg.data.split(':')[1], closest_pose, images)
            elif msg.data.split(':')[0] == 'vla_new':
                self.poses.clear()
                images = {'camera_1': self.image_map['camera_1'], 'camera_2': self.image_map['camera_2']}
                result = self.process_vla(msg.data.split(':')[1], None, images)
            if result is not None and result != 'error':
                if closest_pose is not None:
                    # Calculate yaw angle from quaternion
                    qx = closest_pose.pose.orientation.x
                    qy = closest_pose.pose.orientation.y
                    qz = closest_pose.pose.orientation.z
                    qw = closest_pose.pose.orientation.w
                    yaw = np.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                    result.insert(0, [closest_pose.pose.position.x, closest_pose.pose.position.y, closest_pose.pose.position.z, yaw])
                self.inference_result_publisher.publish(String(data=json.dumps(result)))
            else:
                self.inference_result_publisher.publish(String(data='error'))
        except Exception as e:
            self.get_logger().error(f'处理命令失败: {str(e)}')
            self.inference_result_publisher.publish(String(data='error'))

    def process_image(self, msg):
        if 'camera' in msg.header.frame_id or 'front' in msg.header.frame_id:
            self.image_map[msg.header.frame_id] = msg.data
            # 存储时间戳
            self.image_timestamps[msg.header.frame_id] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        else:
            self.image_map['navi'] = msg.data
            # 存储导航图像时间戳
            self.image_timestamps['navi'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def process_odom(self, msg):
        if len(self.poses) == 0:
            self.poses.append(msg)
            return
        distance = np.sqrt((msg.pose.position.x - self.poses[0].pose.position.x)**2 + (msg.pose.position.y - self.poses[0].pose.position.y)**2)
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        yaw = np.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        qx = self.poses[0].pose.orientation.x
        qy = self.poses[0].pose.orientation.y
        qz = self.poses[0].pose.orientation.z
        qw = self.poses[0].pose.orientation.w
        yaw_old = np.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        gap_yaw = self.get_gap_angle(yaw, yaw_old)
        if distance < 0.2 and abs(gap_yaw) < 0.3:
            return
        self.poses.appendleft(msg)
        if len(self.poses) > 1:
            oldest_pose = self.poses[-1]
            distance = np.sqrt((msg.pose.position.x - oldest_pose.pose.position.x)**2 + (msg.pose.position.y - oldest_pose.pose.position.y)**2)
            if distance > 20:
                self.poses.pop()

def main():
    # 初始化ROS2节点
    rclpy.init()
    node = InferenceNode()
    rclpy.spin(node)

if __name__ == "__main__":
    main() 