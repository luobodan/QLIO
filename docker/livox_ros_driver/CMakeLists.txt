# Message-only stand-in for livox_ros_driver (Livox-SDK/livox_ros_driver v2.6.0 msg/ definitions):
# QLIO only needs livox_ros_driver/CustomMsg, so the SDK and the driver node are not built.
cmake_minimum_required(VERSION 3.0.2)
project(livox_ros_driver)
find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)
add_message_files(FILES CustomPoint.msg CustomMsg.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
