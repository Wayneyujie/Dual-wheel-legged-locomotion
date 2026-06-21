#!/bin/bash
# 功能：启动两个jetson-containers容器，并在宿主机运行ros2_piper_bridge.py

# -------------------------- 1. 定义参数（可根据实际情况修改） --------------------------
# 宿主机工作目录（与容器挂载一致，用户原命令已指定，无需修改）
HOST_WORK_DIR="/home/nvidia/work"
# 宿主机Python脚本路径（用户原路径，确认正确）
ROS2_SCRIPT_PATH="/home/nvidia/work/robot-jetson-orin/robot-audio/jetson-containers/packages/speech/piper1-tts/ros2_piper_bridge.py"
# 容器名（与用户原命令一致）
FW_CONTAINER_NAME="jetson_fwisper"
PIPER_CONTAINER_NAME="jetson_piper_tts"
# 等待容器启动的时间（秒，可根据设备性能调整，默认5秒）
WAIT_TIME=2

# -------------------------- 2. 清理同名旧容器（避免启动冲突） --------------------------
echo "=== 开始清理同名旧容器 ==="
# 停止并删除faster-whisper旧容器
if docker ps -a --format "{{.Names}}" | grep -q "^${FW_CONTAINER_NAME}$"; then
  echo "删除旧容器：${FW_CONTAINER_NAME}"
  docker stop ${FW_CONTAINER_NAME} > /dev/null 2>&1
  docker rm ${FW_CONTAINER_NAME} > /dev/null 2>&1
fi
# 停止并删除piper-tts旧容器
if docker ps -a --format "{{.Names}}" | grep -q "^${PIPER_CONTAINER_NAME}$"; then
  echo "删除旧容器：${PIPER_CONTAINER_NAME}"
  docker stop ${PIPER_CONTAINER_NAME} > /dev/null 2>&1
  docker rm ${PIPER_CONTAINER_NAME} > /dev/null 2>&1
fi
echo "=== 旧容器清理完成 ==="



echo -e "\n=== 开始启动piper-tts容器 ==="
# 启动piper-tts容器（后台运行）
jetson-containers run -d \
  -v ${HOST_WORK_DIR}:/root/work \
  --name ${PIPER_CONTAINER_NAME} \
  $(autotag piper1-tts)

# 检查piper-tts容器是否启动成功
if docker ps --format "{{.Names}}" | grep -q "^${PIPER_CONTAINER_NAME}$"; then
  echo "piper-tts容器启动成功：${PIPER_CONTAINER_NAME}"
else
  echo "ERROR：piper-tts容器启动失败！"
  exit 1
fi

# -------------------------- 4. 等待容器就绪，再运行宿主机Python脚本 --------------------------
echo -e "\n=== 等待${WAIT_TIME}秒，确保容器完全就绪 ==="
sleep ${WAIT_TIME}

echo -e "\n=== 开始在宿主机运行ros2_piper_bridge.py ==="
# 执行宿主机的Python脚本
python3 ${ROS2_SCRIPT_PATH} &



# -------------------------- 3. 用jetson-containers启动两个容器 --------------------------
echo -e "\n=== 开始启动faster-whisper容器 ==="
# 启动faster-whisper容器（后台运行，避免阻塞脚本）
jetson-containers run -d \
  -v ${HOST_WORK_DIR}:/root/work \
  --name ${FW_CONTAINER_NAME} \
  $(autotag faster-whisper) \
  python3 /root/work/robot-jetson-orin/robot-audio/jetson-containers/packages/speech/faster-whisper/rtwhisper_s.py

# 检查faster-whisper容器是否启动成功
if docker ps --format "{{.Names}}" | grep -q "^${FW_CONTAINER_NAME}$"; then
  echo "faster-whisper容器启动成功：${FW_CONTAINER_NAME}"
else
  echo "ERROR：faster-whisper容器启动失败！"
  exit 1  # 启动失败则退出脚本
fi


# -------------------------- 5. 脚本结束处理 --------------------------
# 若Python脚本退出，提示用户可手动停止容器
# echo -e "\n=== ros2_piper_bridge.py已退出 ==="
# echo "可手动停止容器："
# echo "docker stop ${FW_CONTAINER_NAME} ${PIPER_CONTAINER_NAME}"
# echo "可手动删除容器："
# echo "docker rm ${FW_CONTAINER_NAME} ${PIPER_CONTAINER_NAME}"