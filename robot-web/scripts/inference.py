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

# API配置
DEFAULT_API_URL = 'http://10.16.11.38:9998/v1/chat/completions'
DEFAULT_VLNA_MODEL_NAME = 'qwen25vl_7b'
DEFAULT_VLA_MODEL_NAME = 'qwen25vl_3b'

g_map_x_path = "/opt/deeproute/robot/share/robot_web/mapx.npy"
g_map_y_path = "/opt/deeproute/robot/share/robot_web/mapy.npy"
g_map_x = np.load(g_map_x_path)
g_map_y = np.load(g_map_y_path)

def generate_vla_prompt_new(task_description, before_trajectory=None, include_history=False):
    """
    根据任务描述生成VLA模型的提示词（system role 和 user role）
    
    Args:
        task_description: 任务描述
        before_trajectory: 历史轨迹点列表 [[x, y, yaw], ...]
        include_history: 是否在提示词中包含历史轨迹信息
    
    Returns:
        dict: 包含 'system_prompt' 和 'user_prompt' 的字典
    """
    
    # 系统提示词：本体描述（与训练数据生成保持一致）
    system_content = """{
  "形态": "双足人形机器人",
  "身高": "1.3米",
  "相机": [
    {
      "位置": "头部前方偏左37.5度",
      "类型": "鱼眼等角投影",
      "HFOV": "190度"
    },
    {
      "位置": "头部前方偏右37.5度",
      "类型": "鱼眼等角投影",
      "HFOV": "190度"
    }
  ],
  "坐标系": "RFU",
  "能力": "通过相机和重叠视野理解环境准确的空间关系，并基于用户任务及历史轨迹规划空间中的移动轨迹",
  "要求": "考虑物理和本体的运动学限制，避免碰撞障碍物或其它行人",
  "输出格式": "直接输出轨迹点坐标列表，不需要任何其他解释。格式:包含三维坐标点[x,y,yaw]的嵌套列表；精度:所有坐标值保留3位小数。"
}"""

    # 处理历史轨迹信息
    history_content = ""
    if include_history and before_trajectory and len(before_trajectory) > 0:
        import json
        history_content = f"<history>{json.dumps(before_trajectory, ensure_ascii=False)}</history>\n"

    # 用户提示词：包含图像占位符、可选的历史轨迹信息和任务描述（与训练数据生成保持一致）
    # 注意：实际的图像内容由call_api函数处理，这里只放文本部分
    user_content = f"<image>\n<image>\n{history_content}{task_description}"

    return {
        "system_prompt": system_content,
        "user_prompt": user_content
    }

def generate_vla_prompt(task_description):
    """
    根据任务描述生成VLA模型的提示词（system role 和 user role）
    
    Args:
        task_description: 任务描述
    
    Returns:
        dict: 包含 'system_prompt' 和 'user_prompt' 的字典
    """
    
    # 系统提示词：本体描述
    system_content = """{
  "形态": "双足人形机器人",
  "身高": "1.8米",
  "相机": [
    {
      "位置": "头部前方偏左37.5度",
      "类型": "鱼眼等角投影",
      "HFOV": "190度"
    },
    {
      "位置": "头部前方偏右37.5度",
      "类型": "鱼眼等角投影",
      "HFOV": "190度"
    }
  ],
  "坐标系": "RFU",
  "能力": "通过相机和重叠视野理解环境准确的空间关系，并基于用户任务规划空间中的移动轨迹",
  "要求": "考虑物理和本体的运动学限制，避免碰撞障碍物或其它行人",
  "输出格式": "直接输出轨迹点坐标列表，不需要任何其他解释。格式:包含三维坐标点[x,y,z]的嵌套列表；精度:所有坐标值保留3位小数。"
}"""

    # 用户提示词：仅包含任务描述和图像占位符
    # 注意：实际的图像内容由call_api函数处理，这里只放文本部分
    user_content = f"<image>\n<image>\n{task_description}"

    return {
        "system_prompt": system_content,
        "user_prompt": user_content
    }

def generate_prompt(before_trajectory):
    """生成送餐机器人导航轨迹预测的提示词"""
    
    # 构造增强的用户提示词（强化方向一致性要求）
    user_content = f"""<image><image><image>你是一个专业的送餐机器人导航轨迹预测系统。请基于多模态输入信息，预测机器人未来的精确移动轨迹。

## 输入信息分析要求

### 视觉感知分析（重点关注）：
请仔细分析前置双目相机图像：

**图片1 (_front_1.jpg) 分析要求**：
- 道路类型识别：室内走廊、户外人行道、广场、电梯前、门口等
- 路面状况：平整度、材质（瓷砖、混凝土、地毯等）
- 通行路径：可行驶区域边界、路径宽度、转弯方向
- 障碍物检测：静态障碍物（家具、柱子、台阶、门槛）和动态障碍物（行人、宠物、其他机器人）
- 环境标识：指示牌、门牌号、楼层标识、方向指示
- 光照条件：明亮度、阴影分布、逆光情况

**图片2 (_front_2.jpg) 分析要求**：
- 与图片1的视角差异分析
- 立体视觉深度信息：距离估计、三维空间结构
- 环境细节补充：隐藏的通道、侧面障碍物
- 运动趋势判断：基于双目视觉的环境变化

**图片3 (_navi.jpg) 导航信息理解**：
- 当前位置分析：蓝色三角形标记的精确位置
- 规划路径解读：绿色线条的路径方向、转弯点、目标点
- 导航指令理解：白色箭头的具体指示（直行、左转、右转、停止）
- 环境拓扑：地图中的房间布局、走廊连接、楼层结构
- 目标导向：配送终点位置、剩余距离估算

### 历史轨迹模式分析（保留所有原始轨迹点）：
```json
{json.dumps(before_trajectory, ensure_ascii=False)}
```

基于历史轨迹，分析机器人的运动特征（轨迹点数量：{len(before_trajectory)}）：
- **运动方向分析**：识别机器人当前的主要运动方向和趋势
- **速度模式识别**：分析移动速度的变化模式和加速度特征
- **转向行为模式**：理解机器人的转向习惯和转弯半径特点
- **运动连续性**：确保预测轨迹与历史运动模式保持连续性
- **历史轨迹长度**：充分利用所有可用的历史运动信息

### 轨迹预测关键要求：

#### 🎯 方向一致性（核心要求）：
1. **运动方向连续性**：预测轨迹的起始方向必须与历史轨迹的最后几个点方向保持一致
2. **转向合理性**：如果需要转向，转向角度应该渐进平滑，避免急转弯
3. **导航方向对齐**：预测方向应与导航地图中的绿色路径方向保持一致
4. **视觉方向验证**：预测的运动方向应与前置相机观察到的可行路径方向匹配

#### 🔄 运动连续性要求：
1. **速度连续性**：相邻轨迹点间的距离应保持合理和连续
2. **加速度平滑**：避免突然的加速或减速变化
3. **物理约束遵守**：考虑机器人的运动学限制和转弯半径

#### 📐 空间合理性要求：
1. **坐标精度**：保持轨迹点坐标的合理精度（3位小数）
2. **路径可行性**：确保预测轨迹在可行驶区域内
3. **避障行为**：考虑静态和动态障碍物的避让

### 决策融合过程：
1. **历史运动分析** → 识别当前运动状态和方向趋势
2. **视觉环境理解** → 识别可行区域和障碍物约束
3. **导航信息解读** → 确定目标方向和路径规划
4. **方向一致性校验** → 确保预测方向与多模态信息一致
5. **物理约束应用** → 考虑机器人运动学限制
6. **安全策略执行** → 保持安全距离和避障行为

## 输出要求

请输出包含三维轨迹点的嵌套列表，对应机器人未来的运动轨迹：

- **坐标格式**：[x, y, z] 浮点数，保留3位小数
- **坐标系**：以当前位置为原点，x轴向前，y轴向左，z轴向上
- **方向一致性**：起始方向必须与历史轨迹末端方向连续
- **物理合理性**：相邻点间距离应在合理范围内（通常0.1-0.5米）
- **运动平滑性**：避免急转弯和突然变速

**特别注意**：预测轨迹的第一个点方向必须与历史轨迹的运动趋势保持一致，确保方向连续性！

请直接输出轨迹点坐标列表，不需要其他解释："""
    
    return user_content

def call_api(api_url, model_name, prompt_dict, images, timeout=60, max_retries=3, retry_delay=2):
    """
    调用VLA模型API
    
    Args:
        api_url: API URL
        model_name: 模型名称
        prompt_dict: 包含 'system_prompt' 和 'user_prompt' 的字典
        image_files: 图像文件路径列表
        timeout: 超时时间
        max_retries: 最大重试次数
        retry_delay: 重试延迟
        
    Returns:
        bool, str: (成功标志, 模型输出或错误信息)
    """
    image_base64_list = []
    for key, value in images.items():
        image_base64_list.append(base64.b64encode(value).decode('utf-8'))
    # 编码图片为base64
    image_contents = []
    for base64_image in image_base64_list:
        image_contents.append({
            "type": "image_url",
            "image_url": {
                "url": f"data:image/jpeg;base64,{base64_image}"
            }
        })
    # 构造请求内容
    user_content = [{"type": "text", "text": prompt_dict['user_prompt']}] + image_contents
    
    data = {
        "model": model_name,
        "messages": [
            {
                "role": "system",
                "content": prompt_dict['system_prompt']
            },
            {
                "role": "user",
                "content": user_content
            }
        ],
        "stream": False,
        "temperature": 0.00001,
        "max_tokens": 4096,
        "top_k": 1,
        "seed": 9527
    }
    
    # 发送请求
    for attempt in range(max_retries):
        try:
            response = requests.post(
                api_url,
                json=data,
                timeout=timeout,
                headers={'Content-Type': 'application/json'}
            )
            
            if response.status_code == 200:
                response_data = response.json()
                if 'choices' in response_data and len(response_data['choices']) > 0:
                    content = response_data['choices'][0]['message']['content']
                    return True, content
                else:
                    return False, f"API响应格式错误: {response_data}"
            else:
                error_msg = f"API请求失败，状态码: {response.status_code}, 响应: {response.text}"
                if attempt < max_retries - 1:
                    print(f"  第{attempt+1}次尝试失败，{retry_delay * (attempt + 1)}秒后重试: {error_msg}")
                    time.sleep(retry_delay * (attempt + 1))
                else:
                    return False, error_msg
                    
        except requests.exceptions.Timeout:
            error_msg = f"API请求超时 (超过{timeout}秒)"
            if attempt < max_retries - 1:
                print(f"  第{attempt+1}次尝试超时，{retry_delay * (attempt + 1)}秒后重试")
                time.sleep(retry_delay * (attempt + 1))
            else:
                return False, error_msg
                
        except Exception as e:
            error_msg = f"API请求异常: {e}"
            if attempt < max_retries - 1:
                print(f"  第{attempt+1}次尝试异常，{retry_delay * (attempt + 1)}秒后重试: {error_msg}")
                time.sleep(retry_delay * (attempt + 1))
            else:
                return False, error_msg
    
    return False, "所有重试均失败"

def extract_trajectory(model_output):
    """
    从模型输出中提取轨迹预测结果
    支持新的直接列表格式和旧的JSON格式
    """
    try:
        # 策略1: 优先尝试直接轨迹列表格式（新格式）
        # 查找形如 [[x1, y1, z1], [x2, y2, z2], ...] 的模式
        direct_list_pattern = r'\[\s*\[[\d\.\-\s,]+\](?:\s*,\s*\[[\d\.\-\s,]+\])*\s*\]'
        match = re.search(direct_list_pattern, model_output)
        
        if match:
            trajectory_str = match.group(0)
            try:
                trajectory = eval(trajectory_str)
                if validate_trajectory_basic(trajectory):
                    print(f"成功从直接列表格式解析轨迹: {len(trajectory)}个点")
                    return trajectory
            except Exception as e:
                print(f"直接列表格式eval解析失败: {e}")
                pass
        
        # 策略2: 尝试JSON格式解析（旧格式兼容）
        trajectory = extract_trajectory_from_json(model_output)
        if trajectory and validate_trajectory_basic(trajectory):
            print(f"成功从JSON解析轨迹: {len(trajectory)}个点")
            return trajectory
        
        # 策略3: 清理文本后再尝试直接列表解析
        cleaned_output = clean_model_output(model_output)
        match2 = re.search(direct_list_pattern, cleaned_output)
        
        if match2:
            trajectory_str = match2.group(0)
            try:
                trajectory = eval(trajectory_str)
                if validate_trajectory_basic(trajectory):
                    print(f"成功从清理后直接列表格式解析轨迹: {len(trajectory)}个点")
                    return trajectory
            except Exception as e:
                print(f"清理后直接列表格式eval解析失败: {e}")
                pass
        
        # 策略4: 逐行提取数字坐标
        trajectory = extract_coordinates_line_by_line(model_output)
        if trajectory and validate_trajectory_basic(trajectory):
            print(f"成功从逐行提取轨迹: {len(trajectory)}个点")
            return trajectory
        
        # 如果所有策略都失败，记录详细错误信息
        print(f"无法从模型输出中提取有效轨迹，已尝试所有策略")
        print(f"模型输出长度: {len(model_output)} 字符")
        print(f"模型输出前300字符: {model_output[:300]}...")
        return None
    
    except Exception as e:
        print(f"提取轨迹时出错: {str(e)}")
        return None

def clean_model_output(text):
    """清理模型输出中的噪声字符，增强解析成功率"""
    # 移除常见的噪声词汇和字符
    noise_patterns = [
        r'what\b', r'twenty\s+\w+', r'addCriterion', r'自动生成\.\.\.', 
        r'coord\[\'[^\']+\'\]', r'```json', r'```', r'</s>', r'<s>', 
        r'根据提供的信息.*?以下是', r'基于.*?预测结果', r'轨迹预测结果.*?：',
        r'[a-zA-Z]+\s*=\s*', r'console\.log\(.*?\)', r'print\(.*?\)',
        r'//.*?\n', r'/\*.*?\*/', r'#.*?\n'  # 移除注释
    ]
    
    cleaned = text
    for pattern in noise_patterns:
        cleaned = re.sub(pattern, '', cleaned, flags=re.IGNORECASE | re.DOTALL)
    
    # 移除无效的控制字符
    cleaned = re.sub(r'[\x00-\x1f\x7f-\x9f]', '', cleaned)
    
    # 移除或替换全角字符
    cleaned = cleaned.replace('０', '0').replace('１', '1').replace('２', '2').replace('３', '3').replace('４', '4')
    cleaned = cleaned.replace('５', '5').replace('６', '6').replace('７', '7').replace('８', '8').replace('９', '9')
    cleaned = cleaned.replace('：', ':').replace('，', ',').replace('。', '.').replace('（', '(').replace('）', ')')
    cleaned = cleaned.replace('【', '[').replace('】', ']').replace('｛', '{').replace('｝', '}')
    
    # 修复常见的格式问题
    cleaned = re.sub(r'(\d+)\s+(\d+)', r'\1, \2', cleaned)  # 修复缺失逗号
    cleaned = re.sub(r'(\])\s*(\[)', r'\1, \2', cleaned)    # 修复数组间缺失逗号
    cleaned = re.sub(r'\s+', ' ', cleaned)                   # 标准化空格
    
    # 修复常见的JSON格式问题
    cleaned = re.sub(r'([{,]\s*)(\w+)(\s*:)', r'\1"\2"\3', cleaned)  # 给键加引号
    cleaned = re.sub(r':\s*([a-zA-Z_]\w*(?:\s+[a-zA-Z_]\w*)*)', r': "\1"', cleaned)  # 给字符串值加引号
    
    # 修复数组中缺失的逗号
    cleaned = re.sub(r'(\])\s*(\[)', r'\1,\2', cleaned)
    cleaned = re.sub(r'(\d+\.?\d*)\s+(\d+\.?\d*)\s+(\d+\.?\d*)', r'[\1, \2, \3]', cleaned)
    
    # 修复JSON中的引号问题
    cleaned = re.sub(r'(["\'])\s*(["\'])', r'\1,\2', cleaned)  # 修复连续引号间缺失逗号
    
    # 移除多余的逗号
    cleaned = re.sub(r',\s*([}\]])', r'\1', cleaned)
    cleaned = re.sub(r',\s*,+', r',', cleaned)  # 移除连续逗号
    
    # 确保JSON格式正确
    cleaned = cleaned.strip()
    
    return cleaned

def extract_coordinates_line_by_line(text):
    """逐行提取坐标点，增强提取能力，优先支持新格式的直接轨迹列表"""
    trajectory = []
    
    # 新增：优先尝试提取完整的轨迹列表格式
    # 查找类似 [[x1, y1, z1], [x2, y2, z2], ...] 的完整列表
    full_trajectory_patterns = [
        # 标准完整列表格式
        r'\[\s*\[[-+]?\d*\.?\d+\s*,\s*[-+]?\d*\.?\d+\s*,\s*[-+]?\d*\.?\d+\]\s*(?:,\s*\[[-+]?\d*\.?\d+\s*,\s*[-+]?\d*\.?\d+\s*,\s*[-+]?\d*\.?\d+\]\s*)*\]',
        # 更宽松的格式（允许不同的空格分布）
        r'\[\s*\[[-+]?\d*\.?\d+[,\s]+[-+]?\d*\.?\d+[,\s]+[-+]?\d*\.?\d+\][,\s]*(?:\[[-+]?\d*\.?\d+[,\s]+[-+]?\d*\.?\d+[,\s]+[-+]?\d*\.?\d+\][,\s]*)*\]',
        # 科学计数法支持
        r'\[\s*\[[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\s*,\s*[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\s*,\s*[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\]\s*(?:,\s*\[[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\s*,\s*[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\s*,\s*[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\]\s*)*\]'
    ]
    
    for pattern in full_trajectory_patterns:
        match = re.search(pattern, text)
        if match:
            try:
                trajectory_str = match.group(0)
                # 尝试直接解析
                trajectory = eval(trajectory_str)
                if isinstance(trajectory, list) and len(trajectory) > 0:
                    # 验证是否为有效的轨迹点列表
                    valid_trajectory = []
                    for point in trajectory:
                        if isinstance(point, list) and len(point) == 3:
                            try:
                                x, y, z = float(point[0]), float(point[1]), float(point[2])
                                if abs(x) <= 100 and abs(y) <= 100 and abs(z) <= 10:
                                    valid_trajectory.append([x, y, z])
                            except (ValueError, TypeError):
                                continue
                    
                    if len(valid_trajectory) >= 5:  # 至少5个有效点
                        print(f"成功从完整轨迹列表格式提取: {len(valid_trajectory)}个点")
                        return valid_trajectory
            except Exception as e:
                print(f"完整轨迹列表解析失败: {e}")
                continue
    
    # 查找所有形如 [x, y, z] 的模式，增强正则表达式
    coordinate_patterns = [
        # 标准格式：[x, y, z]
        r'\[\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*\]',
        # 空格分隔：[x y z]
        r'\[\s*([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s*\]',
        # 科学计数法
        r'\[\s*([-+]?\d*\.?\d+[eE][-+]?\d+|\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+[eE][-+]?\d+|\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+[eE][-+]?\d+|\d*\.?\d+)\s*\]',
        # 带括号的：(x, y, z)
        r'\(\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*\)',
        # 混合分隔：[x, y z] 或 [x y, z]
        r'\[\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s*\]',
        r'\[\s*([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*\]',
        # 缺少括号的：x, y, z
        r'([-+]?\d+\.?\d*)\s*,\s*([-+]?\d+\.?\d*)\s*,\s*([-+]?\d+\.?\d*)',
    ]
    
    for pattern in coordinate_patterns:
        matches = re.findall(pattern, text)
        
        for match in matches:
            try:
                x, y, z = float(match[0]), float(match[1]), float(match[2])
                
                # 检查坐标是否在合理范围内
                if abs(x) <= 100 and abs(y) <= 100 and abs(z) <= 10:  # 放宽范围
                    # 检查是否已经存在相同的点（避免重复）
                    is_duplicate = False
                    for existing_point in trajectory:
                        if (abs(existing_point[0] - x) < 0.001 and 
                            abs(existing_point[1] - y) < 0.001 and 
                            abs(existing_point[2] - z) < 0.001):
                            is_duplicate = True
                            break
                    
                    if not is_duplicate:
                        trajectory.append([x, y, z])
                else:
                    print(f"跳过超出范围的坐标点: [{x}, {y}, {z}]")
                    
            except ValueError as e:
                print(f"坐标转换失败: {match}, 错误: {e}")
                continue
        
        # 如果已经找到了有效的轨迹点，就不再尝试其他模式
        if len(trajectory) >= 5:  # 至少5个点才认为是有效的
            break
    
    # 如果仍然没有找到足够的点，尝试从数字序列中提取
    if len(trajectory) < 5:
        print("尝试从数字序列中提取坐标...")
        # 查找所有数字（包括负数和小数）
        numbers = re.findall(r'[-+]?\d*\.?\d+', text)
        
        # 如果数字个数是3的倍数，尝试按组解析
        if len(numbers) >= 9 and len(numbers) % 3 == 0:  # 至少3个点
            trajectory = []  # 重新开始
            for i in range(0, len(numbers), 3):
                try:
                    x, y, z = float(numbers[i]), float(numbers[i+1]), float(numbers[i+2])
                    
                    # 检查坐标是否在合理范围内
                    if abs(x) <= 100 and abs(y) <= 100 and abs(z) <= 10:
                        trajectory.append([x, y, z])
                    else:
                        print(f"跳过超出范围的数字序列: [{x}, {y}, {z}]")
                        
                except (ValueError, IndexError) as e:
                    print(f"数字序列解析失败: {numbers[i:i+3]}, 错误: {e}")
                    break
    
    if trajectory:
        print(f"成功从文本中提取到{len(trajectory)}个坐标点")
    else:
        print("未能从文本中提取到有效坐标点")
    
    return trajectory if len(trajectory) > 0 else None

def extract_trajectory_from_json(text):
    """尝试从JSON格式中提取轨迹，增强解析能力 - V4.0超强版"""
    try:
        # 原有策略继续作为备选
        # 预处理：清理明显的干扰内容
        text = re.sub(r'```(?:json)?\s*', '', text)  # 移除代码块标记
        text = re.sub(r'(?:以下是|根据|基于).*?(?=\{|\[)', '', text)  # 移除前缀说明
        
        # 策略1: 多重JSON对象解析
        json_patterns = [
            r'\{(?:[^{}]|{[^{}]*})*\}',  # 标准JSON对象
            r'\{[^{}]*(?:\{[^{}]*\}[^{}]*)*\}',  # 更宽松的JSON匹配
            r'\{.*?\}',  # 最宽松的匹配
        ]
        
        for json_pattern in json_patterns:
            json_matches = re.findall(json_pattern, text, re.DOTALL)
            
            for json_str in json_matches:
                # 多层修复尝试
                for fix_level in range(4):  # 4个修复级别
                    try:
                        if fix_level == 0:
                            # 级别0：基本清理
                            cleaned_json = json_str.strip()
                        elif fix_level == 1:
                            # 级别1：标准修复
                            cleaned_json = fix_json_format(json_str.strip())
                        elif fix_level == 2:
                            # 级别2：激进修复
                            cleaned_json = aggressive_json_fix(json_str.strip())
                        else:
                            # 级别3：超激进修复
                            cleaned_json = super_aggressive_fix(json_str.strip())
                        
                        data = json.loads(cleaned_json)
                        
                        # 新格式：查找trajectory_prediction字段
                        if 'trajectory_prediction' in data and isinstance(data['trajectory_prediction'], list):
                            trajectory = data['trajectory_prediction']
                            if validate_trajectory_basic(trajectory):
                                print(f"成功从JSON trajectory_prediction字段解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                                return trajectory
                        
                        # 兼容旧格式：查找result字段
                        if 'result' in data and isinstance(data['result'], list):
                            trajectory = data['result']
                            if validate_trajectory_basic(trajectory):
                                print(f"成功从JSON result字段解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                                return trajectory
                                
                    except json.JSONDecodeError as e:
                        if fix_level == 3:  # 最后一次尝试失败
                            print(f"JSON解析失败 (所有级别): {e}")
                        continue
                    except Exception as e:
                        print(f"JSON处理出错 (级别{fix_level}): {e}")
                        continue
        
        # 策略2: 直接数组提取 - 增强版
        trajectory_patterns = [
            # 标准trajectory_prediction模式
            r'"trajectory_prediction"\s*:\s*(\[(?:[^\[\]]|\[[^\[\]]*\])*\])',
            r'trajectory_prediction\s*:\s*(\[(?:[^\[\]]|\[[^\[\]]*\])*\])',
            # 宽松模式
            r'"trajectory_prediction"\s*[:\s]*(\[.*?\])',
            r'trajectory_prediction\s*[:\s]*(\[.*?\])',
            # 超宽松模式
            r'(?:trajectory_prediction|轨迹预测)["\s:]*(\[.*?\])',
            # 任何包含trajectory的数组
            r'(?:trajectory|轨迹)[^[\]]*(\[(?:[^\[\]]|\[[^\[\]]*\])*\])',
        ]
        
        for pattern in trajectory_patterns:
            trajectory_match = re.search(pattern, text, re.DOTALL | re.IGNORECASE)
            if trajectory_match:
                trajectory_str = trajectory_match.group(1)
                
                # 多层数组修复
                for fix_level in range(3):
                    try:
                        if fix_level == 0:
                            fixed_str = fix_array_format(trajectory_str)
                        elif fix_level == 1:
                            fixed_str = advanced_array_fix(fix_array_format(trajectory_str))
                        else:
                            fixed_str = super_aggressive_array_fix(trajectory_str)
                        
                        trajectory = json.loads(fixed_str)
                        if isinstance(trajectory, list) and validate_trajectory_basic(trajectory):
                            print(f"成功从trajectory_prediction模式解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                            return trajectory
                    except json.JSONDecodeError as e:
                        if fix_level == 2:
                            print(f"trajectory_prediction数组解析失败 (所有级别): {e}")
                        continue
        
        # 策略3: 智能分段解析 - 增强版
        if len(text) > 1000:  # 如果文本很长，尝试分段解析
            trajectory_section_patterns = [
                r'trajectory_prediction.*?\[.*?\]',
                r'\[.*?\].*?prediction_confidence',
                r'轨迹预测.*?\[.*?\]',
                r'预测结果.*?\[.*?\]',
                r'\{[^{}]*trajectory[^{}]*\}',  # 包含trajectory的JSON段
            ]
            
            for pattern in trajectory_section_patterns:
                section_match = re.search(pattern, text, re.DOTALL | re.IGNORECASE)
                if section_match:
                    section_text = section_match.group(0)
                    # 递归调用解析这个section
                    trajectory = extract_trajectory_from_json(section_text)
                    if trajectory:
                        print(f"成功从分段解析获得轨迹: {len(trajectory)}个点")
                        return trajectory
                        
        # 策略4: 完整文本解析 - 增强版
        try:
            # 尝试清理和修复常见的JSON格式问题
            cleaned_text = text.strip()
            
            # 移除可能的前后缀文字
            if '{' in cleaned_text and '}' in cleaned_text:
                start_idx = cleaned_text.find('{')
                end_idx = cleaned_text.rfind('}') + 1
                cleaned_text = cleaned_text[start_idx:end_idx]
            
            # 应用多层修复
            for fix_level in range(4):
                try:
                    if fix_level == 0:
                        fixed_text = fix_json_format(cleaned_text)
                    elif fix_level == 1:
                        fixed_text = aggressive_json_fix(cleaned_text)
                    elif fix_level == 2:
                        fixed_text = super_aggressive_fix(cleaned_text)
                    else:
                        # 最后尝试：完全重建
                        fixed_text = rebuild_json_from_text(cleaned_text)
                    
                    data = json.loads(fixed_text)
                    
                    if 'trajectory_prediction' in data and isinstance(data['trajectory_prediction'], list):
                        trajectory = data['trajectory_prediction']
                        if validate_trajectory_basic(trajectory):
                            print(f"成功从完整JSON解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                            return trajectory
                    if 'result' in data and isinstance(data['result'], list):
                        trajectory = data['result']
                        if validate_trajectory_basic(trajectory):
                            print(f"成功从完整JSON result解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                            return trajectory
                except json.JSONDecodeError as e:
                    if fix_level == 3:
                        print(f"完整JSON解析失败 (所有级别): {e}")
                    continue
        except Exception as e:
            print(f"完整JSON处理出错: {e}")
            pass
        
        # 策略5: 纯数组提取 - 增强版
        array_patterns = [
            r'\[\s*\[[\d\.\-\s,]+\](?:\s*,\s*\[[\d\.\-\s,]+\])*\s*\]',  # 标准嵌套数组
            r'\[[\d\.\-\s,]+\](?:\s*,?\s*\[[\d\.\-\s,]+\])+',  # 连续的坐标数组
            r'(?:\[[\d\.\-\s,]+\]\s*,?\s*){5,}',  # 至少5个坐标数组
        ]
        
        for pattern in array_patterns:
            array_match = re.search(pattern, text)
            if array_match:
                array_str = array_match.group(0)
                
                # 多层数组修复
                for fix_level in range(3):
                    try:
                        if fix_level == 0:
                            fixed_str = fix_array_format(array_str)
                        elif fix_level == 1:
                            fixed_str = advanced_array_fix(fix_array_format(array_str))
                        else:
                            fixed_str = super_aggressive_array_fix(array_str)
                        
                        trajectory = json.loads(fixed_str)
                        if isinstance(trajectory, list) and validate_trajectory_basic(trajectory):
                            print(f"成功从纯数组格式解析轨迹 (级别{fix_level}): {len(trajectory)}个点")
                            return trajectory
                    except:
                        continue
            
    except Exception as e:
        print(f"JSON解析过程中出错: {str(e)}")
        pass
    
    print("所有JSON解析策略都失败")
    return None

def super_aggressive_fix(json_str):
    """超激进的JSON修复策略 - 最后手段"""
    # 移除所有非JSON字符，只保留基本结构
    json_str = re.sub(r'[^0-9\[\]\{\}\.,:\s"\'\-]', '', json_str)
    
    # 尝试重建基本的JSON结构
    if 'trajectory' in json_str.lower() or len(re.findall(r'\[[\d\.\-\s,]+\]', json_str)) > 3:
        # 提取所有数组
        arrays = re.findall(r'\[[\d\.\-\s,]+\]', json_str)
        if arrays:
            # 修复每个数组
            fixed_arrays = []
            for arr in arrays:
                fixed_arr = fix_array_format(arr)
                try:
                    test = json.loads(fixed_arr)
                    if isinstance(test, list) and len(test) == 3:
                        fixed_arrays.append(fixed_arr)
                except:
                    continue
            
            if len(fixed_arrays) >= 5:
                trajectory_str = '[' + ', '.join(fixed_arrays) + ']'
                return f'{{"trajectory_prediction": {trajectory_str}, "prediction_confidence": 0.6}}'
    
    return json_str

def super_aggressive_array_fix(array_str):
    """超激进的数组修复策略"""
    # 提取所有数字
    numbers = re.findall(r'-?\d+\.?\d*', array_str)
    
    if len(numbers) >= 15 and len(numbers) % 3 == 0:  # 至少5个点
        coordinates = []
        for i in range(0, len(numbers), 3):
            try:
                x, y, z = float(numbers[i]), float(numbers[i+1]), float(numbers[i+2])
                if abs(x) <= 100 and abs(y) <= 100 and abs(z) <= 10:
                    coordinates.append([x, y, z])
            except:
                break
        
        if len(coordinates) >= 5:
            return json.dumps(coordinates)
    
    return array_str

def rebuild_json_from_text(text):
    """从文本重建JSON结构"""
    # 尝试从文本中提取坐标数据
    coordinates = extract_coordinates_from_text(text)
    
    if coordinates and len(coordinates) >= 5:
        return json.dumps({
            "trajectory_prediction": coordinates,
            "prediction_confidence": 0.5,
            "reasoning": {
                "visual_analysis": "rebuilt",
                "motion_pattern": "rebuilt", 
                "navigation_guidance": "rebuilt",
                "constraints_applied": "rebuilt"
            }
        })
    
    return text

def fix_json_format(json_str):
    """修复JSON格式错误 - V3.0超强版"""
    # 移除控制字符
    json_str = re.sub(r'[\x00-\x1f\x7f-\x9f]', '', json_str)
    
    # 修复全角字符 - 更全面的替换
    char_replacements = {
        '０': '0', '１': '1', '２': '2', '３': '3', '４': '4',
        '５': '5', '６': '6', '７': '7', '８': '8', '９': '9',
        '．': '.', '：': ':', '，': ',', '。': '.', 
        '（': '(', '）': ')', '【': '[', '】': ']', 
        '｛': '{', '｝': '}', '"': '"', '"': '"', 
        ''': "'", ''': "'", '　': ' '  # 全角空格
    }
    
    for old_char, new_char in char_replacements.items():
        json_str = json_str.replace(old_char, new_char)
    
    # 0. 预处理：移除明显的非JSON内容
    json_str = re.sub(r'(?:根据|基于|以下是|这是).*?(?=[\[{])', '', json_str)
    json_str = re.sub(r'```json\s*', '', json_str)
    json_str = re.sub(r'```\s*', '', json_str)
    
    # 1. 首先修复坐标点格式（这是最常见的问题）
    # 处理各种坐标点格式：[x y z], [x,y,z], [x, y, z]
    json_str = re.sub(r'\[(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
    json_str = re.sub(r'\[(\-?\d+\.?\d*),(\-?\d+\.?\d*),(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
    json_str = re.sub(r'\[(\-?\d+\.?\d*)\s*,\s*(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
    json_str = re.sub(r'\[(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s*,\s*(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
    
    # 2. 修复数字间缺失的逗号（在括号内）
    json_str = re.sub(r'(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)', r'\1, \2, \3', json_str)
    
    # 3. 修复数组间缺失的逗号 - 多种情况
    json_str = re.sub(r'(\])\s*(\[)', r'\1, \2', json_str)  # ][
    json_str = re.sub(r'(\})\s*(\{)', r'\1, \2', json_str)  # }{
    json_str = re.sub(r'(\])\s*\n\s*(\[)', r'\1,\n\2', json_str)  # 跨行的数组
    json_str = re.sub(r'(\])\s{2,}(\[)', r'\1, \2', json_str)  # 多个空格分隔的数组
    
    # 4. 修复缺失引号的键
    json_str = re.sub(r'([{,]\s*)([a-zA-Z_]\w*)(\s*:)', r'\1"\2"\3', json_str)
    
    # 5. 修复缺失冒号的问题
    json_str = re.sub(r'(["\w]+)\s+(\[|\{|"|\d)', r'\1: \2', json_str)  # key value -> key: value
    json_str = re.sub(r'"([^"]+)"\s+"([^"]+)"', r'"\1": "\2"', json_str)  # "key" "value" -> "key": "value"
    
    # 特殊修复：确保trajectory_prediction键有引号和冒号
    json_str = re.sub(r'([{,]\s*)trajectory_prediction(\s*[:\[])', r'\1"trajectory_prediction"\2', json_str)
    json_str = re.sub(r'"trajectory_prediction"\s+(\[)', r'"trajectory_prediction": \1', json_str)
    
    # 6. 修复字符串值的引号
    json_str = re.sub(r':\s*([a-zA-Z_][a-zA-Z0-9_\s]*[a-zA-Z0-9_])(\s*[,}\]])', r': "\1"\2', json_str)
    
    # 7. 处理特殊的数字序列问题
    # 修复形如 "1.0 2.0, 3.0" 的混合格式
    json_str = re.sub(r'(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*),\s*(\-?\d+\.?\d*)', r'\1, \2, \3', json_str)
    
    # 8. 修复缺失逗号的复杂情况
    # 处理形如 "] [" 的情况
    json_str = re.sub(r'(\])\s+(\[)', r'\1, \2', json_str)
    # 处理数字后直接跟数组的情况
    json_str = re.sub(r'(\d)\s*(\[)', r'\1, \2', json_str)
    # 处理数组后直接跟数字的情况  
    json_str = re.sub(r'(\])\s*(\d)', r'\1, \2', json_str)
    
    # 9. 处理不规则的空格和换行
    json_str = re.sub(r'\s*,\s*', ', ', json_str)  # 标准化逗号周围的空格
    json_str = re.sub(r'\s*:\s*', ': ', json_str)  # 标准化冒号周围的空格
    
    # 10. 修复值缺失的问题
    json_str = re.sub(r':\s*,', ': null,', json_str)  # : , -> : null,
    json_str = re.sub(r':\s*}', ': null}', json_str)  # : } -> : null}
    json_str = re.sub(r':\s*]', ': null]', json_str)  # : ] -> : null]
    
    # 11. 移除多余的逗号
    json_str = re.sub(r',\s*([}\]])', r'\1', json_str)
    json_str = re.sub(r',\s*,+', r',', json_str)
    
    # 12. 修复不完整的数组
    json_str = re.sub(r'\[\s*,', r'[', json_str)
    json_str = re.sub(r',\s*\]', r']', json_str)
    
    # 13. 处理特殊字符
    json_str = re.sub(r'[\u200b\u200c\u200d\ufeff]', '', json_str)  # 移除零宽字符
    
    # 14. 修复嵌套括号问题
    # 确保数组内的子数组格式正确
    json_str = re.sub(r'\[\s*\[\s*', '[[', json_str)
    json_str = re.sub(r'\s*\]\s*\]', ']]', json_str)
    
    # 15. 修复科学计数法数字间的空格
    json_str = re.sub(r'(\d+\.?\d*[eE][-+]?\d+)\s+(\d+\.?\d*[eE][-+]?\d+)', r'\1, \2', json_str)
    
    # 16. 修复布尔值和null值
    json_str = re.sub(r'\btrue\b', 'true', json_str)
    json_str = re.sub(r'\bfalse\b', 'false', json_str)
    json_str = re.sub(r'\bnull\b', 'null', json_str)
    
    # 17. 修复字符串中的特殊情况
    json_str = re.sub(r'"([^"]*)"([^"]*)"', r'"\1\2"', json_str)  # 合并被分割的字符串
    
    return json_str

def fix_array_format(array_str):
    """修复数组格式错误"""
    # 移除控制字符
    array_str = re.sub(r'[\x00-\x1f\x7f-\x9f]', '', array_str)
    
    # 修复全角字符
    array_str = array_str.replace('０', '0').replace('１', '1').replace('２', '2')
    array_str = array_str.replace('３', '3').replace('４', '4').replace('５', '5')
    array_str = array_str.replace('６', '6').replace('７', '7').replace('８', '8').replace('９', '9')
    
    # 修复缺失的逗号
    array_str = re.sub(r'(\])\s*(\[)', r'\1, \2', array_str)
    array_str = re.sub(r'(\d+\.?\d*)\s+(\d+\.?\d*)\s+(\d+\.?\d*)', r'[\1, \2, \3]', array_str)
    
    # 移除多余的逗号
    array_str = re.sub(r',\s*\]', r']', array_str)
    array_str = re.sub(r'\[\s*,', r'[', array_str)
    array_str = re.sub(r',\s*,+', r',', array_str)
    
    return array_str

def aggressive_json_fix(json_str):
    """激进的JSON修复策略 - V4.0终极版，专门解决逗号分隔符和额外数据问题"""
    
    try:
        # V4.0新增: 预清理 - 移除明显的干扰内容
        json_str = re.sub(r'(?:以下是|根据.*?预测|基于.*?分析).*?(?=[\[{])', '', json_str, flags=re.DOTALL)
        json_str = re.sub(r'```(?:json)?\s*', '', json_str)
        json_str = re.sub(r'```\s*', '', json_str)
        json_str = re.sub(r'(?:轨迹预测结果|预测轨迹)[:：]?\s*', '', json_str)
        
        # V4.0新增: 清理额外数据 - 解决"Extra data"问题
        if '{' in json_str and '}' in json_str:
            start = json_str.find('{')
            end = json_str.rfind('}') + 1
            json_str = json_str[start:end]
        elif '[' in json_str and ']' in json_str:
            start = json_str.find('[')
            end = json_str.rfind(']') + 1
            json_str = json_str[start:end]
        
        # V4.0新增: 强化数组间逗号修复 - 解决"Expecting ',' delimiter"问题
        # 修复数组间缺失的逗号 - 多种模式
        json_str = re.sub(r'(\])\s*(\[)', r'\1, \2', json_str)  # ][分隔
        json_str = re.sub(r'(\])\s*\n\s*(\[)', r'\1,\n\2', json_str)  # 换行分隔  
        json_str = re.sub(r'(\])\s{2,}(\[)', r'\1, \2', json_str)  # 多空格分隔
        json_str = re.sub(r'(\])\s+(\[)', r'\1, \2', json_str)  # 单空格分隔
        json_str = re.sub(r'(\])(\[)', r'\1, \2', json_str)  # 无空格分隔
        
        # V4.0新增: 修复数组内坐标点格式 - 确保逗号分隔
        json_str = re.sub(r'\[(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
        json_str = re.sub(r'\[(\-?\d+\.?\d*),(\-?\d+\.?\d*),(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
        json_str = re.sub(r'\[(\-?\d+\.?\d*)\s*,\s*(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', json_str)
        
        # V4.0新增: 修复数字间缺失逗号
        json_str = re.sub(r'(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)', r'\1, \2, \3', json_str)
        
        # 预处理：移除明显的干扰文本
        json_str = re.sub(r'^[^{\[]*(?=[\[{])', '', json_str)  # 移除开头的非JSON文本
        json_str = re.sub(r'[^}\]]*$', '', json_str)  # 移除结尾的非JSON文本
        
        # 策略1: 尝试提取trajectory_prediction数组 - 增强版
        patterns = [
            # 标准格式
            r'"trajectory_prediction"\s*:\s*(\[(?:[^\[\]]|\[[^\[\]]*\])*\])',
            r'trajectory_prediction\s*:\s*(\[(?:[^\[\]]|\[[^\[\]]*\])*\])',
            # 宽松格式
            r'"trajectory_prediction"\s*[:\s]*(\[.*?\])',
            r'trajectory_prediction\s*[:\s]*(\[.*?\])',
        ]
        
        for pattern in patterns:
            try:
                match = re.search(pattern, json_str, re.DOTALL | re.IGNORECASE)
                if match:
                    array_content = match.group(1)
                    
                    # V4.0新增: 限制修复次数，防止死循环
                    for fix_attempt in range(3):  # 最多修复3次
                        try:
                            array_content = super_fix_array_format(array_content)
                            array_content = advanced_array_fix(array_content)
                            break  # 如果成功则跳出循环
                        except Exception as e:
                            print(f"V4.0修复尝试{fix_attempt+1}失败: {e}")
                            if fix_attempt == 2:  # 最后一次尝试
                                break
                    
                    # 验证提取的数组是否有效
                    try:
                        test_array = json.loads(array_content)
                        if isinstance(test_array, list) and len(test_array) > 0:
                            # 重构完整的JSON
                            fixed_json = f'{{"trajectory_prediction": {array_content}, "prediction_confidence": 0.9}}'
                            return fixed_json
                    except Exception as e:
                        print(f"V4.0数组验证失败: {e}")
                        continue
            except Exception as e:
                print(f"V4.0模式匹配失败: {e}")
                continue
        
        # 策略2: 快速数组提取（简化版，避免复杂匹配）
        simple_array_patterns = [
            r'\[\s*\[[\d\.\-\s,]+\](?:\s*,\s*\[[\d\.\-\s,]+\])*\s*\]',
        ]
        
        for pattern in simple_array_patterns:
            try:
                match = re.search(pattern, json_str)
                if match:
                    array_content = match.group(0)
                    
                    # 简单修复
                    array_content = re.sub(r'(\])\s*(\[)', r'\1, \2', array_content)
                    array_content = re.sub(r'(\d+\.?\d*)\s+(\d+\.?\d*)\s+(\d+\.?\d*)', r'[\1, \2, \3]', array_content)
                    
                    try:
                        test_array = json.loads(array_content)
                        if isinstance(test_array, list) and len(test_array) >= 5:
                            fixed_json = f'{{"trajectory_prediction": {array_content}, "prediction_confidence": 0.8}}'
                            return fixed_json
                    except Exception as e:
                        print(f"V4.0简单数组解析失败: {e}")
                        continue
            except Exception as e:
                print(f"V4.0简单模式失败: {e}")
                continue
        
        # 策略3: 最后的尝试 - 使用原有的coordinate extraction
        try:
            coordinate_extraction = extract_coordinates_from_text(json_str)
            if coordinate_extraction and len(coordinate_extraction) >= 5:
                array_content = json.dumps(coordinate_extraction)
                fixed_json = f'{{"trajectory_prediction": {array_content}, "prediction_confidence": 0.7}}'
                return fixed_json
        except Exception as e:
            print(f"V4.0坐标提取失败: {e}")
        
        # 策略4: 基本修复（简化版）
        try:
            cleaned = fix_json_format(json_str)
            return cleaned
        except Exception as e:
            print(f"V4.0基本修复失败: {e}")
        
    except Exception as e:
        print(f"V4.0修复过程异常: {e}")
    
    # 如果所有策略都失败，返回原字符串
    return json_str

def super_fix_array_format(array_str):
    """超强数组格式修复 - V4.0版，专门解决逗号分隔符问题"""
    if not array_str:
        return array_str
    
    try:
        # 防止死循环，限制修复次数
        max_iterations = 3
        iteration = 0
        
        while iteration < max_iterations:
            iteration += 1
            original = array_str
            
            # 清理首尾空白
            array_str = array_str.strip()
            
            # 确保最外层是数组格式
            if not array_str.startswith('['):
                array_str = '[' + array_str
            if not array_str.endswith(']'):
                array_str = array_str + ']'
            
            # V4.0新增: 修复数组间缺失逗号 - 多种情况
            array_str = re.sub(r'(\])\s*(\[)', r'\1, \2', array_str)  # ][
            array_str = re.sub(r'(\])\s*\n\s*(\[)', r'\1,\n\2', array_str)  # ]\n[
            array_str = re.sub(r'(\])\s{2,}(\[)', r'\1, \2', array_str)  # ]  [
            array_str = re.sub(r'(\])\s+(\[)', r'\1, \2', array_str)  # ] [
            array_str = re.sub(r'(\])(\[)', r'\1, \2', array_str)  # ][直接连接
            
            # V4.0新增: 修复坐标点内部格式
            array_str = re.sub(r'\[(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\]', r'[\1, \2, \3]', array_str)
            
            # V4.0新增: 修复数字间缺失逗号
            array_str = re.sub(r'(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)\s+(\-?\d+\.?\d*)', r'\1, \2, \3', array_str)
            
            # 清理多余的逗号和空白
            array_str = re.sub(r',\s*,', ',', array_str)  # 移除连续逗号
            array_str = re.sub(r',\s*\]', ']', array_str)  # 移除末尾多余逗号
            array_str = re.sub(r'\[\s*,', '[', array_str)  # 移除开头多余逗号
            
            # 如果没有变化，提前退出
            if array_str == original:
                break
        
        return array_str
        
    except Exception as e:
        print(f"super_fix_array_format异常: {e}")
        return array_str

def advanced_array_fix(array_str):
    """高级数组修复 - 简化版，防止卡住"""
    if not array_str or len(array_str) < 3:
        return array_str
    
    try:
        # 只进行基本的修复，避免复杂操作
        # 确保是数组格式
        if not array_str.startswith('['):
            array_str = '[' + array_str
        if not array_str.endswith(']'):
            array_str = array_str + ']'
        
        # 简单的坐标修复
        array_str = re.sub(r'(\d+\.?\d*)\s+(\d+\.?\d*)\s+(\d+\.?\d*)', r'[\1, \2, \3]', array_str)
        
        # 基本的数组间逗号修复
        array_str = re.sub(r'(\])\s*(\[)', r'\1, \2', array_str)
        
        # 清理基本格式问题
        array_str = re.sub(r',\s*,', ',', array_str)
        array_str = re.sub(r',\s*\]', ']', array_str)
        
        return array_str
        
    except Exception as e:
        print(f"advanced_array_fix异常: {e}")
        return array_str

def extract_coordinates_from_text(text):
    """从文本中提取坐标点，重建轨迹数组"""
    coordinates = []
    
    # 查找所有可能的数字序列
    number_sequences = re.findall(r'[\d\.\-\s,]+', text)
    
    for sequence in number_sequences:
        # 提取所有数字
        numbers = re.findall(r'-?\d+\.?\d*', sequence)
        
        # 如果数字个数是3的倍数，尝试组成坐标点
        if len(numbers) >= 3 and len(numbers) % 3 == 0:
            for i in range(0, len(numbers), 3):
                try:
                    x, y, z = float(numbers[i]), float(numbers[i+1]), float(numbers[i+2])
                    
                    # 检查坐标是否在合理范围内
                    if abs(x) <= 100 and abs(y) <= 100 and abs(z) <= 10:
                        coordinates.append([x, y, z])
                    
                    # 限制提取的点数，避免过多无效数据
                    if len(coordinates) >= 50:
                        break
                except (ValueError, IndexError):
                    break
    
    # 去重并排序
    unique_coordinates = []
    for coord in coordinates:
        is_duplicate = False
        for existing in unique_coordinates:
            if (abs(coord[0] - existing[0]) < 0.001 and 
                abs(coord[1] - existing[1]) < 0.001 and 
                abs(coord[2] - existing[2]) < 0.001):
                is_duplicate = True
                break
        if not is_duplicate:
            unique_coordinates.append(coord)
    
    return unique_coordinates if len(unique_coordinates) >= 5 else None

def validate_trajectory_basic(trajectory):
    """基础轨迹验证，不强制要求25个点"""
    if not isinstance(trajectory, list) or len(trajectory) == 0:
        return False
    
    for point in trajectory:
        if not isinstance(point, list) or len(point) != 3:
            return False
        try:
            # 确保所有坐标都是数字
            float(point[0])
            float(point[1]) 
            float(point[2])
        except (ValueError, TypeError):
            return False
    
    return True

def validate_trajectory(trajectory):
    """验证轨迹格式是否正确，接受任意长度的有效轨迹"""
    if not isinstance(trajectory, list):
        return False
    
    # 检查长度 - 至少要有1个点
    if len(trajectory) == 0:
        print(f"轨迹长度错误: 轨迹为空")
        return False
    
    # 检查每个点的格式和数值范围
    for i, point in enumerate(trajectory):
        if not isinstance(point, list) or len(point) != 3:
            print(f"第{i+1}个点格式错误: {point}")
            return False
        
        try:
            # 检查坐标是否为有效数字
            x, y, z = float(point[0]), float(point[1]), float(point[2])
            
            # 检查坐标是否在合理范围内（避免异常值）
            if abs(x) > 100 or abs(y) > 100:  # 放宽范围限制
                print(f"第{i+1}个点XY坐标超出合理范围: x={x}, y={y}")
                return False
            
            if abs(z) > 10:  # 放宽Z轴范围限制
                print(f"第{i+1}个点Z坐标超出合理范围: z={z}")
                return False
                
            # 检查是否为NaN或无穷大
            if not (abs(x) < float('inf') and abs(y) < float('inf') and abs(z) < float('inf')):
                print(f"第{i+1}个点包含NaN或无穷大值: [{x}, {y}, {z}]")
                return False
                
        except (ValueError, TypeError) as e:
            print(f"第{i+1}个点坐标转换失败: {point}, 错误: {e}")
            return False
    
    # 检查轨迹的连续性（相邻点之间距离不应过大）
    if len(trajectory) > 1:
        for i in range(1, len(trajectory)):
            prev_point = trajectory[i-1]
            curr_point = trajectory[i]
            
            # 计算相邻点间距离
            dx = curr_point[0] - prev_point[0]
            dy = curr_point[1] - prev_point[1]
            dz = curr_point[2] - prev_point[2]
            distance = (dx**2 + dy**2 + dz**2)**0.5
            
            # 如果相邻点距离过大（超过5米），可能是异常跳跃
            if distance > 5.0:  # 放宽距离限制
                print(f"检测到异常跳跃: 第{i}到{i+1}点距离{distance:.3f}米")
                # 这里不直接返回False，而是给出警告
    
    print(f"轨迹验证通过: {len(trajectory)}个有效点")
    return True

def calculate_trajectory_metrics(predicted_trajectory, ground_truth_trajectory):
    """
    计算轨迹预测的评估指标
    
    返回:
    - ade: 平均位移误差 (Average Displacement Error)
    - fde: 最终位移误差 (Final Displacement Error)  
    - valid: 是否为有效预测
    - additional_metrics: 额外的评估指标字典
    """
    if predicted_trajectory is None or ground_truth_trajectory is None:
        return None, None, False, {}
    
    if len(predicted_trajectory) == 0 or len(ground_truth_trajectory) == 0:
        return None, None, False, {}
    
    # 确保两个轨迹长度一致，取较短的长度
    min_length = min(len(predicted_trajectory), len(ground_truth_trajectory))
    max_length = max(len(predicted_trajectory), len(ground_truth_trajectory))
    pred_traj = predicted_trajectory[:min_length]
    gt_traj = ground_truth_trajectory[:min_length]
    
    # 计算每个时间步的欧几里得距离
    distances = []
    for i in range(min_length):
        pred_point = pred_traj[i]
        gt_point = gt_traj[i]
        
        # 计算3D欧几里得距离
        distance = np.sqrt(
            (pred_point[0] - gt_point[0])**2 + 
            (pred_point[1] - gt_point[1])**2 + 
            (pred_point[2] - gt_point[2])**2
        )
        distances.append(distance)
    
    # 计算基本指标
    ade = np.mean(distances)  # 平均位移误差
    fde = distances[-1] if distances else None  # 最终位移误差
    
    # 计算额外指标
    additional_metrics = {
        'min_distance': np.min(distances),
        'max_distance': np.max(distances),
        'std_distance': np.std(distances),
        'median_distance': np.median(distances),
        'length_ratio': min_length / max_length,
        'pred_length': len(predicted_trajectory),
        'gt_length': len(ground_truth_trajectory),
        'length_diff': abs(len(predicted_trajectory) - len(ground_truth_trajectory))
    }
    
    # 计算轨迹形状相似性（DTW距离）
    try:
        dtw_distance = calculate_dtw_distance(pred_traj, gt_traj)
        additional_metrics['dtw_distance'] = dtw_distance
    except:
        additional_metrics['dtw_distance'] = None
    
    # 计算方向一致性
    try:
        direction_consistency = calculate_direction_consistency(pred_traj, gt_traj)
        additional_metrics['direction_consistency'] = direction_consistency
    except:
        additional_metrics['direction_consistency'] = None
    
    return ade, fde, True, additional_metrics

def calculate_dtw_distance(traj1, traj2):
    """计算两个轨迹之间的动态时间规整(DTW)距离"""
    n, m = len(traj1), len(traj2)
    dtw_matrix = np.full((n + 1, m + 1), np.inf)
    dtw_matrix[0, 0] = 0
    
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            cost = np.sqrt(sum((traj1[i-1][k] - traj2[j-1][k])**2 for k in range(3)))
            dtw_matrix[i, j] = cost + min(dtw_matrix[i-1, j],    # insertion
                                         dtw_matrix[i, j-1],    # deletion
                                         dtw_matrix[i-1, j-1])  # match
    
    return dtw_matrix[n, m] / max(n, m)  # 归一化

def calculate_direction_consistency(traj1, traj2):
    """计算两个轨迹的方向一致性"""
    if len(traj1) < 2 or len(traj2) < 2:
        return None
    
    # 计算方向向量
    def get_directions(traj):
        directions = []
        for i in range(1, len(traj)):
            dx = traj[i][0] - traj[i-1][0]
            dy = traj[i][1] - traj[i-1][1]
            dz = traj[i][2] - traj[i-1][2]
            directions.append([dx, dy, dz])
        return directions
    
    dirs1 = get_directions(traj1)
    dirs2 = get_directions(traj2)
    
    min_len = min(len(dirs1), len(dirs2))
    if min_len == 0:
        return None
    
    # 计算方向向量的余弦相似度
    similarities = []
    for i in range(min_len):
        d1, d2 = dirs1[i], dirs2[i]
        norm1 = np.sqrt(sum(x**2 for x in d1))
        norm2 = np.sqrt(sum(x**2 for x in d2))
        
        if norm1 > 0 and norm2 > 0:
            dot_product = sum(d1[j] * d2[j] for j in range(3))
            similarity = dot_product / (norm1 * norm2)
            similarities.append(similarity)
    
    return np.mean(similarities) if similarities else None

def get_gap_angle(cur_angle, last_angle):
    if last_angle is None:
        gap_angle = 0
    else:
        gap_angle = cur_angle - last_angle
    if gap_angle < -np.pi:
        gap_angle = 2 * np.pi + gap_angle
    if gap_angle > np.pi:
        gap_angle = -(2 * np.pi - gap_angle)
    return gap_angle

def generate_poses_txt(poses, cur_pose, yaw = False):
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
            local_z = last_yaw + get_gap_angle(cur_yaw, last_yaw)
            last_yaw = cur_yaw
        trajectory_points.append([local_x, local_y, local_z])
    return trajectory_points

def process_vlna(cur_pose, images, timeout=600, max_retries=3, retry_delay=2):
    """处理单个帧的函数，用于并发调用"""
    # 生成提示词
    cur_time = cur_pose.header.stamp.sec + cur_pose.header.stamp.nanosec * 1e-9
    poses = [pose for pose in self.poses if pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9 < cur_time]
    prompt = generate_prompt(generate_poses_txt(reversed(poses), cur_pose))
    
    # 调用API获取模型输出
    model_output = call_api(DEFAULT_API_URL, DEFAULT_VLNA_MODEL_NAME, prompt, images, timeout, max_retries, retry_delay)
    if model_output is None:
        return None
    # 使用完整的模型输出进行轨迹提取
    predicted_trajectory = extract_trajectory(model_output)
    return predicted_trajectory

def process_vla(task_description, poses, cur_pose, images, timeout=600, max_retries=3, retry_delay=2):
    if cur_pose is not None:
        cur_time = cur_pose.header.stamp.sec + cur_pose.header.stamp.nanosec * 1e-9
        right_poses = [pose for pose in poses if pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9 < cur_time]
        prompt = generate_vla_prompt_new(task_description, generate_poses_txt(reversed(right_poses), cur_pose, True), True)
    else:
        prompt = generate_vla_prompt_new(task_description)
    # 调用API获取模型输出
    api_success, api_response = call_api(DEFAULT_API_URL, DEFAULT_VLA_MODEL_NAME, prompt, images, timeout, max_retries, retry_delay)
    if not api_success:
        return None
    # 使用完整的模型输出进行轨迹提取
    print(api_response)
    predicted_trajectory = extract_trajectory(api_response)
    return predicted_trajectory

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

    def remap_image(self):
        for key, value in self.image_map.items():
            if 'camera' not in key:
                continue
            img = cv2.imdecode(np.frombuffer(value, np.uint8), cv2.IMREAD_COLOR)
            img = cv2.remap(img, g_map_x, g_map_y, cv2.INTER_LINEAR)
            img = cv2.resize(img, (350, 280))
            _, encoded_img = cv2.imencode('.jpg', img)
            self.image_map[key] = encoded_img.tobytes()

    def process_vio_image(self, msg):
        if self.vio_image_timestamps != msg.header.stamp.sec:
            # Convert Image message to jpg bytes
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            _, encoded_img = cv2.imencode('.jpg', img)
            self.vio_image_jpg_publisher.publish(CompressedImage(data=encoded_img.tobytes(), format='jpeg'))
        self.vio_image_timestamps = msg.header.stamp.sec

    def process_cmd(self, msg):
        print(f"收到命令: {msg.data}")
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
            result = process_vlna(closest_pose, images)
        elif msg.data.split(':')[0] == 'vla':
            self.remap_image()
            images = {'camera_1': self.image_map['camera_1'], 'camera_2': self.image_map['camera_2']}
            result = process_vla(msg.data.split(':')[1], self.poses, closest_pose, images)
        elif msg.data.split(':')[0] == 'vla_new':
            self.poses.clear()
            self.remap_image()
            images = {'camera_1': self.image_map['camera_1'], 'camera_2': self.image_map['camera_2']}
            result = process_vla(msg.data.split(':')[1], None, None, images)
        if result is not None:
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
        gap_yaw = get_gap_angle(yaw, yaw_old)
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