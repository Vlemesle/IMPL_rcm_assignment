cmake_minimum_required(VERSION 3.8)
project(impl_rcm_assignment)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# ── Exercise mode ------------------------------------------------------------
# OFF (default): starter — correct JJe, stub JJp, simple EE-only control law
# ON:            solution — full multi-priority RCM control law
option(SOLUTION "Build solution (full RCM control) instead of starter" OFF)

if(SOLUTION)
  set(RCM_KINEMATICS_SRC src/rcm_kinematics.cpp)
  set(CONTROL_SRC        src/control.cpp)
  message(STATUS "impl_rcm_assignment: building SOLUTION")
else()
  set(RCM_KINEMATICS_SRC src/rcm_kinematics_init.cpp)
  set(CONTROL_SRC        src/control_init.cpp)
  message(STATUS "impl_rcm_assignment: building STARTER")
endif()

# ── RCM kinematics library ────────────────────────────────────────────────────
add_library(rcm_kinematics ${RCM_KINEMATICS_SRC})
target_include_directories(rcm_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rcm_kinematics Eigen3)

# ── RCM node ─────────────────────────────────────────────────────────────────
set(RCM_DEPS
  rclcpp sensor_msgs geometry_msgs std_msgs
  example_interfaces rcl_interfaces visualization_msgs Eigen3)

add_executable(rcm_node
  src/rcm_node.cpp
  ${CONTROL_SRC}
  src/subscribe.cpp
  src/publish.cpp
)
target_include_directories(rcm_node PRIVATE include)
target_link_libraries(rcm_node rcm_kinematics)
ament_target_dependencies(rcm_node ${RCM_DEPS})

# ── Virtual force_dimension node ─────────────────────────────────────────────
add_executable(trajectory_generator_node src/trajectory_generator_node.cpp)
target_include_directories(trajectory_generator_node PRIVATE include)
ament_target_dependencies(trajectory_generator_node rclcpp geometry_msgs)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS rcm_node trajectory_generator_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS rcm_kinematics
  EXPORT export_rcm_kinematics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(FILES include/rcm/rcm_kinematics.hpp
  DESTINATION include/rcm)

install(PROGRAMS scripts/joint_state_integrator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME joint_state_integrator)

install(DIRECTORY launch config rviz meshes urdf
  DESTINATION share/${PROJECT_NAME})

ament_package()
