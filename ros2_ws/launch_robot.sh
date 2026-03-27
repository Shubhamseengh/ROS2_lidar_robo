#!/bin/bash
source /opt/ros/jazzy/setup.bash

python3 /workspace/lidar_publisher.py &
sleep 3

ros2 run tf2_ros static_transform_publisher \
  --frame-id base_footprint --child-frame-id laser &
sleep 2

ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/workspace/slam_params.yaml &
sleep 20

rviz2
