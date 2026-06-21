#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
from geometry_msgs.msg import Point
from flask import Flask, jsonify, send_from_directory, request
import os
import subprocess
import shlex
import json
import numpy as np
point_pub = None
yaw_pub = None
web_ctrl = None

current_file_path = os.path.abspath(__file__)
current_dir = os.path.dirname(current_file_path)

app = Flask(__name__, static_folder=current_dir)

@app.route('/')
def index():
    print(current_dir)
    return send_from_directory(current_dir, 'index.html')

@app.route('/api/point', methods=['POST'])
def execute_point():
    try:
        data = request.get_json()
        x = data.get('x', '')
        y = data.get('y', '')
        point = []
        point.append([float(x),float(y),0])
        point_pub.publish(String(data=json.dumps(point)))
        print(x, y)
        return jsonify({'status': 'success', 'x': x, 'y': y}), 200
    except subprocess.TimeoutExpired:
        return jsonify({'error': '命令执行超时'}), 408
    except Exception as e:
        return jsonify({'error': str(e)}), 500

@app.route('/api/yaw', methods=['POST'])
def execute_yaw():
    try:
        data = request.get_json()
        yaw = float(data.get('yaw', ''))
        if yaw > np.pi:
            yaw = yaw - np.pi
        yaw = -yaw
        yaw_pub.publish(Float64(data=yaw))
        print(yaw)
        return jsonify({'status': 'success', 'yaw': yaw}), 200
    except subprocess.TimeoutExpired:
        return jsonify({'error': '命令执行超时'}), 408
    except Exception as e:
        return jsonify({'error': str(e)}), 500

if __name__ == '__main__':
    rclpy.init()
    web_ctrl = Node('web_ctrl')
    point_pub = web_ctrl.create_publisher(
        String,
        '/inference/result',
        10
    )
    yaw_pub = web_ctrl.create_publisher(
        Float64,
        '/robot/static_yaw',
        10
    )
    import threading
    def spin_thread():
        rclpy.spin(web_ctrl)
    
    thread = threading.Thread(target=spin_thread)
    thread.daemon = True
    thread.start()
    app.run(host='0.0.0.0', port=9000)
