cmake_minimum_required(VERSION 3.8)
project(ruzgar_stabilizasyon)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

add_library(${PROJECT_NAME}_core
  src/roll_rate_fusion_filter.cpp
  src/frame_motion_estimator.cpp
  src/translation_trajectory_smoother.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

add_executable(ruzgar_stabilizasyon_node
  src/ruzgar_stabilizasyon_node.cpp
)
target_link_libraries(ruzgar_stabilizasyon_node
  ${PROJECT_NAME}_core
)
ament_target_dependencies(ruzgar_stabilizasyon_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
)

add_executable(stabilizasyon_demo
  demo/stabilizasyon_demo.cpp
)
target_link_libraries(stabilizasyon_demo
  ${PROJECT_NAME}_core
)

install(TARGETS
  ruzgar_stabilizasyon_node
  stabilizasyon_demo
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  ${PROJECT_NAME}_core
  DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
