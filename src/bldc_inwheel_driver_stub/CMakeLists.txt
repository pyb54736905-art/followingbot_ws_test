cmake_minimum_required(VERSION 3.8)
project(bldc_inwheel_driver_stub)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(vehicle_bridge_node src/vehicle_bridge_node.cpp)

ament_target_dependencies(vehicle_bridge_node
  rclcpp
  std_msgs
)

install(TARGETS
  vehicle_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
