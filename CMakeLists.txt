cmake_minimum_required(VERSION 3.8)
project(mobile_robot_cv)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(image_transport REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(point_cloud_generator src/point_cloud_generator.cpp)
ament_target_dependencies(point_cloud_generator rclcpp sensor_msgs cv_bridge pcl_conversions pcl_ros OpenCV)
          
add_executable(icp_node src/icp_node.cpp)
ament_target_dependencies(icp_node rclcpp sensor_msgs pcl_conversions pcl_ros tf2_ros )

add_executable(orb_node src/orb_node.cpp)
ament_target_dependencies(orb_node rclcpp sensor_msgs cv_bridge OpenCV)


install(TARGETS
  point_cloud_generator
  icp_node
  orb_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
