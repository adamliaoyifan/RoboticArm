cmake_minimum_required(VERSION 3.16)
project(prior_native_probe)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(luggage_msgs REQUIRED)
find_package(luggage_planning REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)

# The planning package installs the policy value generated from luggage_description.
get_filename_component(PLANNING_PREFIX "${luggage_planning_DIR}/../../.." ABSOLUTE)
find_path(POLICY_INCLUDE luggage_planning/collision_policy_value.hpp
  PATHS "${PLANNING_PREFIX}/include" NO_DEFAULT_PATH REQUIRED)

add_executable(prior_native_probe native_probe.cpp)
target_include_directories(prior_native_probe PRIVATE ../../src/luggage_planning/include "${POLICY_INCLUDE}")
ament_target_dependencies(prior_native_probe rclcpp moveit_core moveit_msgs urdf srdfdom)
add_executable(prior_cartesian_replay cartesian_replay.cpp)
ament_target_dependencies(prior_cartesian_replay rclcpp moveit_core moveit_ros_planning moveit_msgs)
add_executable(prior_observation_check observation_check.cpp)
ament_target_dependencies(prior_observation_check rclcpp moveit_core moveit_msgs urdf srdfdom)
add_executable(prior_volume_replay volume_replay.cpp)
target_include_directories(prior_volume_replay PRIVATE ../../src/luggage_planning/include "${POLICY_INCLUDE}")
ament_target_dependencies(prior_volume_replay rclcpp moveit_core moveit_msgs urdf srdfdom luggage_msgs)

install(TARGETS prior_native_probe prior_cartesian_replay prior_observation_check prior_volume_replay
  DESTINATION bin)
