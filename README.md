colcon build --install-base /opt/deeproute/robot --merge-install --packages-select robot_ctrl robot_sensors robot_web robot_planner --parallel-workers 8

colcon build --install-base /opt/deeproute/robot --merge-install --packages-select robot_web --parallel-workers 8
