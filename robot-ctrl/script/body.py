#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, String
import sys
import os
import threading

# 添加当前目录到Python路径，以便导入tron1模块
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tron1 import TronRobot

class BodyController():
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('body_controller', anonymous=True)
        
        # 初始化TronRobot
        self.tron_robot = TronRobot(self.on_message)
        self.tron_robot_thread = threading.Thread(target=self.tron_robot.run)
        self.tron_robot_thread.start()

        # 订阅者
        self.twist_sub = rospy.Subscriber('/robot_ctrl/cmd_vel', Twist, self.vel_callback)
        self.cmd_sub = rospy.Subscriber('/robot_ctrl/cmd_str', String, self.cmd_callback)
        
        # 发布者（可选，用于反馈）
        self.feedback_pub = rospy.Publisher('/robot_ctrl/cmd_feedback', String, queue_size=10)

        rospy.loginfo("Body controller node started")
        rospy.loginfo("Subscribing to /robot_ctrl/cmd_vel (Twist) and /robot_ctrl/cmd_str (String)")
        rospy.loginfo("TronRobot integration enabled")

    def on_message(self, message):
        std_msg = String()
        std_msg.data = message
        if "notify_robot_info" not in std_msg.data:
            rospy.loginfo(f"Received message: {std_msg.data}")
        self.feedback_pub.publish(std_msg)

    def vel_callback(self, msg):
        """处理Twist消息的回调函数"""
        rospy.loginfo(f"Received Twist: linear.x={msg.linear.x:.2f}, "
                     f"linear.y={msg.linear.y:.2f}, linear.z={msg.linear.z:.2f}, "
                     f"angular.x={msg.angular.x:.2f}, angular.y={msg.angular.y:.2f}, "
                     f"angular.z={msg.angular.z:.2f}")
        
        # 处理Twist消息的逻辑
        self.tron_robot.send_request("request_twist", {"x": msg.linear.x, "y": msg.linear.y, "z": msg.angular.z})

    def cmd_callback(self, msg):
        """处理String消息的回调函数"""
        rospy.loginfo(f"Received String: {msg.data}")
        
        # 处理String消息的逻辑
        self.process_cmd_command(msg.data)
    
    def process_cmd_command(self, cmd_msg):
        """处理String命令的具体逻辑"""
        # 这里添加您的机器人控制逻辑
        # 例如：根据整数值执行不同的模式切换
        
        command_value = str(cmd_msg)
        
        # 使用TronRobot发送命令
        try:
            if command_value == "stand":
                self.tron_robot.send_request("request_stand_mode")
                rospy.loginfo("Command: Stand mode")
            elif command_value == "walk":
                self.tron_robot.send_request("request_walk_mode")
                rospy.loginfo("Command: Walk mode")
            elif command_value == "up":
                self.tron_robot.send_request("request_base_height", {"direction": 1})
                rospy.loginfo("Command: Stand up")
            elif command_value == "down":
                self.tron_robot.send_request("request_base_height", {"direction": -1})
                rospy.loginfo("Command: Sit down")
            elif command_value == "sitdown":
                self.tron_robot.send_request("request_sitdown")
                rospy.loginfo("Command: Sit down")
            elif command_value == "enable_stair":
                self.tron_robot.send_request("request_stair_mode", {"enable": True})
                rospy.loginfo("Command: Stair")
            elif command_value == "disable_stair":
                self.tron_robot.send_request("request_stair_mode", {"enable": False})
                rospy.loginfo("Command: Stair")
            elif command_value == "emgy_stop":
                self.tron_robot.send_request("request_emgy_stop")
                rospy.loginfo("Command: Emergency stop")
            elif command_value == "enable_odom":
                self.tron_robot.send_request("request_odom_mode", {"enable": True})
                rospy.loginfo("Command: Odom")
            elif command_value == "disable_odom":
                self.tron_robot.send_request("request_odom_mode", {"enable": False})
                rospy.loginfo("Command: Odom")
            elif command_value == "enable_imu":
                self.tron_robot.send_request("request_enable_imu", {"enable": True})
                rospy.loginfo("Command: Enable IMU")
            elif command_value == "disable_imu":
                self.tron_robot.send_request("request_enable_imu", {"enable": False})
                rospy.loginfo("Command: Disable IMU")
            elif command_value == "recover":
                self.tron_robot.send_request("request_recover")
                rospy.loginfo("Command: Recover")
            else:
                rospy.loginfo(f"Unknown command: {command_value}")
        except Exception as e:
            rospy.logwarn(f"Failed to send command to TronRobot: {e}")
    
    def run(self):
        """主循环"""
        rate = rospy.Rate(10)  # 10Hz
        
        while not rospy.is_shutdown():
            # 这里可以添加定期执行的逻辑
            # 例如：状态监控、安全检查等
            
            rate.sleep()

    def shutdown(self):
        rospy.loginfo("Shutting down BodyController, closing TronRobot connection...")
        self.tron_robot.close_connection()
        if self.tron_robot_thread.is_alive():
            self.tron_robot_thread.join(timeout=2)

def main():
    controller = None
    try:
        controller = BodyController()
        rospy.on_shutdown(controller.shutdown)
        controller.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("Body controller node interrupted")
    except Exception as e:
        rospy.logerr(f"Error in body controller: {e}")
    finally:
        if controller is not None:
            controller.shutdown()

if __name__ == '__main__':
    main()
