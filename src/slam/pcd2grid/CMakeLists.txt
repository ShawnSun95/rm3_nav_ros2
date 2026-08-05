cmake_minimum_required(VERSION 3.8)
project(pcd2grid)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(rclcpp REQUIRED)

add_executable(pcd2grid_node src/pcd2grid_node.cpp)
target_include_directories(pcd2grid_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd2grid_node ${PCL_LIBRARIES})
ament_target_dependencies(pcd2grid_node nav_msgs rclcpp)

add_executable(pcd2grid_z_node src/pcd2grid_z_node.cpp)
target_include_directories(pcd2grid_z_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd2grid_z_node ${PCL_LIBRARIES})
ament_target_dependencies(pcd2grid_z_node nav_msgs rclcpp)

install(TARGETS pcd2grid_node pcd2grid_z_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
