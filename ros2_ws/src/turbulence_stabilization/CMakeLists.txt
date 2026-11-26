cmake_minimum_required(VERSION 3.8)
project(turbulence_stabilization)

# Without a build type, colcon builds with no optimization at all.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

add_library(${PROJECT_NAME}_core
  src/roll_rate_fusion_filter.cpp
  src/frame_motion_estimator.cpp
  src/translation_trajectory_smoother.cpp
  src/attitude_estimator.cpp
  src/rotation_stabilizer.cpp
  src/lookahead_stabilizer.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

add_executable(turbulence_stabilization_node
  src/turbulence_stabilization_node.cpp
)
target_link_libraries(turbulence_stabilization_node
  ${PROJECT_NAME}_core
)
ament_target_dependencies(turbulence_stabilization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  cv_bridge
)

add_executable(stabilization_demo
  demo/stabilization_demo.cpp
)
target_link_libraries(stabilization_demo
  ${PROJECT_NAME}_core
)

# Offline replay of recorded flights for the ablation study
# (docs/ablation_plan.md). No ROS dependency: reads the CSV files of
# scripts/ablation/export_bag.py.
add_executable(ablation_replay
  tools/ablation_replay.cpp
)
target_link_libraries(ablation_replay
  ${PROJECT_NAME}_core
)

install(TARGETS
  turbulence_stabilization_node
  stabilization_demo
  ablation_replay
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

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rotation_stabilizer test/test_rotation_stabilizer.cpp)
  target_link_libraries(test_rotation_stabilizer ${PROJECT_NAME}_core)
  ament_add_gtest(test_lookahead_stabilizer test/test_lookahead_stabilizer.cpp)
  target_link_libraries(test_lookahead_stabilizer ${PROJECT_NAME}_core)
  ament_add_gtest(test_attitude_estimator test/test_attitude_estimator.cpp)
  target_link_libraries(test_attitude_estimator ${PROJECT_NAME}_core)
endif()

ament_package()
