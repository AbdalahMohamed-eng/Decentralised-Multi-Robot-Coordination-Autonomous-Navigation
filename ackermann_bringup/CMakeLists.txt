cmake_minimum_required(VERSION 3.8)
project(ackermann_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)


install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)


install(PROGRAMS
  src/odom_test.py
  src/circle_test.py
  src/twist_stamper.py
  src/camera_compressor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()