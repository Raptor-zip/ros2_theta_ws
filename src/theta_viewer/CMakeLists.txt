cmake_minimum_required(VERSION 3.8)
project(theta_viewer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

set(dependencies
  rclcpp
  sensor_msgs
  image_transport
  cv_bridge
)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(theta_viewer_node src/theta_viewer_node.cpp)
ament_target_dependencies(theta_viewer_node ${dependencies})
target_link_libraries(theta_viewer_node ${OpenCV_LIBS})

target_include_directories(theta_viewer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS theta_viewer_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_package()
