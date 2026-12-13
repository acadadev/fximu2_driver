cmake_minimum_required(VERSION 3.16)
project(fximu2_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(fximu2_node src/fximu2_node.cpp src/serial.cpp)
target_include_directories(fximu2_node PRIVATE include)
target_link_libraries(fximu2_node
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${lifecycle_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

install(TARGETS fximu2_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch params rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/fximu2_accel_cal.py scripts/fximu2_mag_cal.py scripts/fximu2_heading.py scripts/fximu2_mag_spin.py DESTINATION lib/${PROJECT_NAME})

ament_package()
