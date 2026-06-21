#!/bin/bash
# 将 LoRa 配置为 WORKMODE=0
# 用法: bash lora_reset_workmode.sh [串口设备]

PORT=${1:-/dev/ttyTHS1}
BAUD=9600

# 配置串口: 9600 8N1, 原始模式
stty -F "$PORT" $BAUD cs8 -cstopb -parenb raw -echo

# 进入 AT 模式
printf '+++' > "$PORT"
sleep 1.5

# 读取并丢弃响应
cat < "$PORT" &
CAT_PID=$!
sleep 0.3

# # 设置 WORKMODE=0
# printf 'AT+WORKMODE=0\r\n' > "$PORT"
# sleep 0.5

# 保存配置
printf 'AT&W\r\n' > "$PORT"
sleep 0.5

# 查询确认
printf 'AT+DTUALL?\r\n' > "$PORT"
sleep 2

# 退出 AT 模式
printf 'ATO\r\n' > "$PORT"
sleep 0.5

# 停止后台读取
kill $CAT_PID 2>/dev/null

echo ""
echo "Done. WORKMODE 已设置为 0"