cmake_minimum_required(VERSION 3.20)
project(sdf_state_publisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_compile_definitions(DEBUG)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SDFormat REQUIRED)

add_executable(sdf_state_publisher src/sdf_state_publisher.cpp)
target_link_libraries(sdf_state_publisher 
  ${SDFormat_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${tf2_ros_LIBRARIES}
)
target_include_directories(sdf_state_publisher PUBLIC
  ${SDFormat_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)

install(TARGETS
  sdf_state_publisher
  DESTINATION lib/${PROJECT_NAME})

ament_package()
