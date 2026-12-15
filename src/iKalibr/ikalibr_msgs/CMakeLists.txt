# iKalibr ROS2 port: local interface package holding the messages moved out of the
# ROS1 catkin 'ikalibr' package (see ../PORTING.md).
# Started with the Livox custom pointcloud pair used by the LivoxLiDAR loader.

cmake_minimum_required(VERSION 3.8)
project(ikalibr_msgs)

find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/LivoxCustomMsg.msg"
        "msg/LivoxCustomPoint.msg"
        DEPENDENCIES std_msgs
)

ament_package()
