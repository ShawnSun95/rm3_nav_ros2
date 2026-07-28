cmake_minimum_required(VERSION 3.8)
project(rs_to_velodyne)

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(rs_to_velodyne_node src/rs_to_velodyne.cpp)
target_include_directories(rs_to_velodyne_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(rs_to_velodyne_node ${PCL_LIBRARIES})
ament_target_dependencies(rs_to_velodyne_node pcl_conversions rclcpp sensor_msgs)

install(TARGETS rs_to_velodyne_node DESTINATION lib/${PROJECT_NAME})
ament_package()
