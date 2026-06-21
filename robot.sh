#!/bin/bash
source /etc/robot_env
ROBOT_ID=YR_ROBOT_$(cat /proc/device-tree/serial-number)
/opt/deeproute/robot/simple_pwm.py &
/opt/deeproute/robot/clock.sh --max
rmmod sgx-yuv-gmsl2 || true
systemctl restart nvargus-daemon || true
if [ "`lsmod | grep max9295`" == "" ];then
	insmod /usr/lib/modules/$(uname -r)/kernel/drivers/camera/max9295.ko
fi
if [ "`lsmod | grep max9296`" == "" ];then
	insmod /usr/lib/modules/$(uname -r)/kernel/drivers/camera/max9296.ko
fi
insmod /usr/lib/modules/$(uname -r)/kernel/drivers/camera/sgx-yuv-gmsl2.ko enable_3G=0,1,1,1
camera_dev=$(v4l2-ctl --list-devices 2>/dev/null | awk '/vi-output/{flag=1; next} /^[A-Z]/{flag=0} flag && /\/dev\/video/{gsub(/^[[:space:]]+/, ""); print}')
echo $camera_dev > /tmp/camera_dev.txt
count=0
for dev in $camera_dev; do
    echo "Processing camera device $count: $dev"
    if [ $count -le 1 ]; then
        echo "Setting camera device $count: $dev to 3840x2160"
        v4l2-ctl --set-fmt-video=width=3840,height=2160,pixelformat=UYVY -d $dev -c sensor_mode=3,trig_pin=0x00060000,trig_mode=2
    else
        echo "Setting camera device $count: $dev to 1920x1536"
        v4l2-ctl --set-fmt-video=width=1920,height=1536,pixelformat=UYVY -d $dev -c sensor_mode=1,trig_pin=0x00060008,trig_mode=2
    fi
    count=$((count + 1))
done

if [ -e /dev/ttyTHS1 ]; then
    chmod 777 /dev/ttyTHS1
fi

timeout=10
while true; do
    if [ -e /dev/ttyACM1 ]; then
        chmod 777 /dev/ttyACM1
        stty -F /dev/ttyACM1 115200
        echo "UNLOGALL COM3" > /dev/ttyACM1
        echo "LOG COM3 TIMEA ONTIME 1" > /dev/ttyACM1
        echo "LOG COM3 RAWIMUA ONNEW" > /dev/ttyACM1
        # echo "LOG COM3 CORRIMUDATAA ONNEW" > /dev/ttyACM1
        echo "SERIALCONFIG COM3 230400" > /dev/ttyACM1
        stty -F /dev/ttyACM1 230400
        echo "SAVECONFIG" > /dev/ttyACM1
        echo "REBOOT" > /dev/ttyACM1
        sleep 1
        break
    fi
    sleep 1
    timeout =$((timeout - 1))
    if [ $timeout -le 0 ]; then
        echo "Timeout: /dev/ttyACM1 is not found after ${timeout}s"
        break
    fi
done

ifconfig wlP1p1s0 down
ifconfig eno1 up
while true; do dhclient eno1; pkill -f "dhclient" > /dev/null; sleep 10; done &
ip addr add 10.192.1.200/24 dev eno1
#ip route add 10.192.1.0/24 dev eno1
#ip route add 192.168.1.0/24 dev eno1
# while true; do ip addr add 192.168.99.100/24 dev enx00e04c68074f ; sleep 10; done &
timeout=10
echo "Waiting for 10.192.1.2 to become reachable (timeout ${timeout}s)..."
start_time=$(date +%s)
while ! ping -c1 -W1 10.192.1.2 >/dev/null 2>&1 ; do
    now=$(date +%s)
    elapsed=$((now - start_time))
    if [ $elapsed -ge $timeout ]; then
        echo "Timeout: 10.192.1.2 is not reachable after ${timeout}s"
        break
    fi
    sleep 1
done
sudo ntpdate 120.25.115.20
/opt/deeproute/robot/can.sh
while true; do /usr/local/bin/frpc tcp -s 10.16.11.38 -P 7000 -t deeproute -n ${ROBOT_ID} -l 22 && sleep 1; done &
cleanup() {
    echo "Cleaning up robot processes..."
    pkill -9 -f "ros2 run"
    pkill -9 -f "ros2 launch"
    pkill -9 -f "web_ctrl.py"
    pkill -9 -f "rosbridge_server"
    pkill -9 -f "/opt/deeproute/robot/simple_pwm.py"
    pkill -9 -f frpc
    echo "Cleanup completed"
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT
export ROS_DOMAIN_ID=$(tr -d '\0' < /proc/device-tree/serial-number | cut -c4)
export ROBOT_ID=$ROBOT_ID
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run robot_ctrl joy_node" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run robot_ctrl gimbal_node" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 launch robot_ctrl ctrl.launch.py > /tmp/ctrl.log" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 launch robot_sensors sensors.launch.py" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run robot_web robot_web_node" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run robot_web inference_v1.py --screen > /tmp/inference.log" &
# sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run robot_web web_ctrl.py" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 run rosbridge_server rosbridge_websocket" &
# sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /home/nvidia/work/HesaiLidar_ROS_2.0/install/setup.bash && ros2 launch hesai_ros_driver start.py" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 launch robot_ctrl remote.launch.py > /tmp/remote.log" &

sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /home/nvidia/work/robosense_ac_ros2_sdk_infra/install/setup.bash && ros2 launch ac_driver start.py" &
sudo -E -u nvidia -H bash -c "source /opt/anaconda3/etc/profile.d/conda.sh && conda activate robot && source /opt/deeproute/robot/setup.bash && ros2 launch robot_planner occupancy_map.launch.py" &
wait
