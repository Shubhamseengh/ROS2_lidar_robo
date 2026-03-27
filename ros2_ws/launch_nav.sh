#!/bin/bash
source /opt/ros/jazzy/setup.bash

python3 /workspace/lidar_publisher.py &
sleep 3

ros2 run tf2_ros static_transform_publisher \
  --frame-id base_footprint --child-frame-id laser &
sleep 1

# Publish odom -> base_footprint (needed by AMCL unlike SLAM mode)
python3 /workspace/fake_odom.py &
sleep 2

# Serve the saved map
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:=/workspace/my_map.yaml &
sleep 3

# Start AMCL for localization
ros2 run nav2_amcl amcl --ros-args \
  --params-file /workspace/nav2_params.yaml &
sleep 3

# Lifecycle bring up
ros2 run nav2_util lifecycle_bringup map_server &
ros2 run nav2_util lifecycle_bringup amcl &
sleep 5

rviz2
