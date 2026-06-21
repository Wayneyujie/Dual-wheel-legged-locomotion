#!/bin/bash

cmd=$1

source /opt/ros/humble/setup.bash
if [ "$cmd" = "start" ]; then
    mount_point=$(grep '/dev/sd' /proc/mounts | head -n 1 | awk '{print $2}')
    robto_name=$(cat /proc/device-tree/serial-number 2>/dev/null | tr -d '\0' || echo "UNKNOWN")
    if [ -n "$mount_point" ]; then
        mkdir -p $mount_point/robot/
        dirname=$(date '+%Y%m%d_%H%M%S')
        bag_dir=$mount_point/robot/$dirname/YR-ROBOT-${robto_name}_$dirname
        pkill -SIGTERM -f 'ros2 bag record' > /dev/null
        [ -d "$bag_dir" ] && rm -rf "$bag_dir"
        ros2 bag record -s mcap -d 60 -o $bag_dir \
        /front_1/image_raw/compressed \
        /front_2/image_raw/compressed \
        /camera_1/image_raw/compressed \
        /camera_2/image_raw/compressed \
        /camera_3/image_raw/compressed \
        /camera_4/image_raw/compressed \
        /stitch/image_raw/compressed \
        /robot/imu_raw \
        /vio/pose \
        /robot/navi_info \
        /robot/gps \
        /robot/odom \
        /supervins_estimator/path \
        /supervins_estimator/odometry \
        /supervins_estimator/imu_propagate \
        /robot/track/compressed \
        /lidar_points \
        /camera/color/image_raw/compressed \
        /camera/depth/image_raw/compressedDepth \
        /rs_lidar/points \
        /planner/path \
        /robot/remote_goal \
        /robot/remote_angle \
        /robot/action_done \
        /ctrl/x_linear \
        /ctrl/z_angular \
        /ctrl/x_output \
        /ctrl/z_output \
        /tf \
        /tf_static \
        /robot/navi_screenshot/compressed > /tmp/record.log 2>&1 &
        sleep 1
        echo "{\"device_type\": \"robot\", \"device_id\": \"YR_ROBOT_$robto_name\"}" > $bag_dir/meta.json
        echo "success"
    else
        echo "disk error"
    fi
elif [ "$cmd" = "stop" ]; then
    pkill -SIGTERM -f 'ros2 bag record' > /dev/null
    echo "success"
else
    echo "unsupport cmd"
fi
