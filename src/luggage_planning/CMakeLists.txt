cmake_minimum_required(VERSION 3.8)
project(luggage_planning)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(luggage_description REQUIRED)
file(READ "${luggage_description_DIR}/../config/collision_penetration_tolerance_m.txt" COLLISION_PENETRATION_TOLERANCE_M)
string(STRIP "${COLLISION_PENETRATION_TOLERANCE_M}" COLLISION_PENETRATION_TOLERANCE_M)
if(NOT COLLISION_PENETRATION_TOLERANCE_M MATCHES "^[0-9]+[.][0-9]+$")
  message(FATAL_ERROR "Invalid shared collision tolerance")
endif()
configure_file(include/luggage_planning/collision_policy_value.hpp.in
  generated/luggage_planning/collision_policy_value.hpp @ONLY)
include_directories("${CMAKE_CURRENT_BINARY_DIR}/generated")
set(TOOL_ARM_POLICY_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/luggage_planning/joint_operation/tool_arm_acm_policy.py")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${TOOL_ARM_POLICY_SOURCE}")
execute_process(COMMAND /usr/bin/python3
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_tool_arm_policy.py" "${TOOL_ARM_POLICY_SOURCE}"
  "${CMAKE_CURRENT_BINARY_DIR}/generated/luggage_planning/tool_arm_acm_policy_links.hpp"
  RESULT_VARIABLE TOOL_ARM_POLICY_RESULT)
if(NOT TOOL_ARM_POLICY_RESULT EQUAL 0)
  message(FATAL_ERROR "Cannot generate canonical tool/arm ACM policy")
endif()

# ST09-I: the batched route validation service (ValidateRouteV2) —
# MoveIt-native state/collision/distance checks against a frozen private
# scene copy. Pure C++ so certification needs no per-sample ROS calls.
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(luggage_msgs REQUIRED)
add_executable(validate_route_node src/validate_route_node.cpp)
target_include_directories(validate_route_node PRIVATE include)
ament_target_dependencies(validate_route_node
  rclcpp moveit_core moveit_msgs geometry_msgs urdf srdfdom luggage_msgs)
target_link_libraries(validate_route_node OpenSSL::Crypto)
target_compile_options(validate_route_node PRIVATE -Wall -Wextra)
install(TARGETS validate_route_node DESTINATION lib/${PROJECT_NAME})

add_executable(placement_tool_check_node src/placement_tool_check_node.cpp)
target_include_directories(placement_tool_check_node PRIVATE include)
ament_target_dependencies(placement_tool_check_node rclcpp moveit_core moveit_msgs geometry_msgs urdf srdfdom luggage_msgs)
target_link_libraries(placement_tool_check_node OpenSSL::Crypto)
target_compile_options(placement_tool_check_node PRIVATE -Wall -Wextra)
install(TARGETS placement_tool_check_node DESTINATION lib/${PROJECT_NAME})

find_package(moveit_ros_planning REQUIRED)
add_executable(grasp_local_check_node src/grasp_local_check_node.cpp)
target_include_directories(grasp_local_check_node PRIVATE include)
ament_target_dependencies(grasp_local_check_node rclcpp moveit_core moveit_ros_planning moveit_msgs geometry_msgs luggage_msgs)
target_link_libraries(grasp_local_check_node OpenSSL::Crypto)
target_compile_options(grasp_local_check_node PRIVATE -Wall -Wextra)
install(TARGETS grasp_local_check_node DESTINATION lib/${PROJECT_NAME})
add_executable(operation_local_phase_replay src/operation_local_phase_replay.cpp)
target_include_directories(operation_local_phase_replay PRIVATE include)
ament_target_dependencies(operation_local_phase_replay rclcpp moveit_core moveit_ros_planning moveit_msgs geometry_msgs luggage_msgs)
target_link_libraries(operation_local_phase_replay OpenSSL::Crypto)
target_compile_options(operation_local_phase_replay PRIVATE -Wall -Wextra)
install(TARGETS operation_local_phase_replay DESTINATION lib/${PROJECT_NAME})

find_package(ompl REQUIRED)
find_package(trajectory_msgs REQUIRED)
add_executable(trajectory_postprocess_worker src/trajectory_postprocess_worker.cpp)
target_compile_features(trajectory_postprocess_worker PRIVATE cxx_std_17)
target_include_directories(trajectory_postprocess_worker PRIVATE include ${OMPL_INCLUDE_DIRS})
ament_target_dependencies(trajectory_postprocess_worker rclcpp moveit_core moveit_msgs trajectory_msgs urdf srdfdom)
target_link_libraries(trajectory_postprocess_worker ${OMPL_LIBRARIES})
install(TARGETS trajectory_postprocess_worker DESTINATION lib/${PROJECT_NAME})

add_executable(snapshot_joint_path_node src/snapshot_joint_path_node.cpp src/connection_search.cpp src/connection_experience.cpp)
target_include_directories(snapshot_joint_path_node PRIVATE include ${OMPL_INCLUDE_DIRS})
ament_target_dependencies(snapshot_joint_path_node rclcpp moveit_core moveit_ros_planning moveit_msgs geometry_msgs luggage_msgs)
target_link_libraries(snapshot_joint_path_node OpenSSL::Crypto ${OMPL_LIBRARIES})
target_compile_options(snapshot_joint_path_node PRIVATE -Wall -Wextra)
install(TARGETS snapshot_joint_path_node DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(FILES luggage_planning/deploy/manual_handoff.md
  DESTINATION share/${PROJECT_NAME}/deploy)

# Preserve the exact shared geometric policy as an inspectable native artifact.
install(FILES include/luggage_planning/pickup_departure.hpp
  include/luggage_planning/collision_policy.hpp
  include/luggage_planning/tool_arm_acm_policy.hpp
  "${CMAKE_CURRENT_BINARY_DIR}/generated/luggage_planning/tool_arm_acm_policy_links.hpp"
  "${CMAKE_CURRENT_BINARY_DIR}/generated/luggage_planning/collision_policy_value.hpp"
  DESTINATION include/luggage_planning)

install(DIRECTORY data
  DESTINATION share/${PROJECT_NAME}
  PATTERN "graphs" EXCLUDE
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/waypoint_generator_node.py
  scripts/diagnostic_capture_node.py
  scripts/motion_planner_node.py
  scripts/trajectory_selector_node.py
  scripts/vacuum_controller_node.py
  scripts/scene_manager_node.py
  scripts/hardware_pick_driver.py
  scripts/hardware_pickup_session.py
  scripts/place_prior_node.py
  scripts/joint_operation_prepare_node.py
  scripts/manual_handoff.py
  scripts/static_joint_state_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(p0a_geometry_audit test/p0a_geometry_audit.cpp)
  target_include_directories(p0a_geometry_audit PRIVATE include)
  ament_target_dependencies(p0a_geometry_audit rclcpp moveit_core moveit_msgs luggage_msgs urdf srdfdom)
  add_executable(test_p0a_tool_arm_self_collision test/test_p0a_tool_arm_self_collision.cpp)
  target_include_directories(test_p0a_tool_arm_self_collision PRIVATE include)
  ament_target_dependencies(test_p0a_tool_arm_self_collision moveit_core moveit_msgs urdf srdfdom)
  add_test(NAME p0a_tool_arm_self_collision COMMAND test_p0a_tool_arm_self_collision)
  add_executable(test_collision_policy test/test_collision_policy.cpp)
  target_include_directories(test_collision_policy PRIVATE include)
  ament_target_dependencies(test_collision_policy moveit_core moveit_msgs urdf srdfdom)
  add_test(NAME collision_policy COMMAND test_collision_policy)
  add_executable(test_connection_experience test/test_connection_experience.cpp src/connection_experience.cpp)
  target_include_directories(test_connection_experience PRIVATE include)
  target_compile_options(test_connection_experience PRIVATE -Wall -Wextra -UNDEBUG)
  add_test(NAME connection_experience COMMAND test_connection_experience)
  add_executable(test_snapshot_scene_cache test/test_snapshot_scene_cache.cpp)
  target_include_directories(test_snapshot_scene_cache PRIVATE include)
  ament_target_dependencies(test_snapshot_scene_cache rclcpp moveit_core moveit_msgs urdf srdfdom)
  target_compile_options(test_snapshot_scene_cache PRIVATE -Wall -Wextra)
  add_test(NAME snapshot_scene_cache COMMAND test_snapshot_scene_cache)
  find_package(ZLIB REQUIRED)
  add_executable(snapshot_tool_ik_replay test/snapshot_tool_ik_replay.cpp)
  target_include_directories(snapshot_tool_ik_replay PRIVATE include)
  ament_target_dependencies(snapshot_tool_ik_replay rclcpp moveit_core moveit_ros_planning moveit_msgs luggage_msgs)
  target_link_libraries(snapshot_tool_ik_replay OpenSSL::Crypto ZLIB::ZLIB)
  target_compile_options(snapshot_tool_ik_replay PRIVATE -Wall -Wextra)
  add_executable(snapshot_scene_cache_corpus test/snapshot_scene_cache_corpus.cpp)
  target_include_directories(snapshot_scene_cache_corpus PRIVATE include)
  ament_target_dependencies(snapshot_scene_cache_corpus rclcpp moveit_core moveit_ros_planning moveit_msgs luggage_msgs)
  target_link_libraries(snapshot_scene_cache_corpus OpenSSL::Crypto ZLIB::ZLIB)
  target_compile_options(snapshot_scene_cache_corpus PRIVATE -Wall -Wextra)
  # Supply an archived header directory to compile the identical harness against
  # the prior implementation. This affects only the offline test executable.
  if(SNAPSHOT_IK_BASELINE_INCLUDE_DIR)
    add_executable(snapshot_tool_ik_replay_baseline test/snapshot_tool_ik_replay.cpp)
    target_include_directories(snapshot_tool_ik_replay_baseline BEFORE PRIVATE ${SNAPSHOT_IK_BASELINE_INCLUDE_DIR} include)
    ament_target_dependencies(snapshot_tool_ik_replay_baseline rclcpp moveit_core moveit_ros_planning moveit_msgs luggage_msgs)
    target_link_libraries(snapshot_tool_ik_replay_baseline OpenSSL::Crypto ZLIB::ZLIB)
    target_compile_options(snapshot_tool_ik_replay_baseline PRIVATE -Wall -Wextra)
  endif()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(luggage_planning_pytest test
    TIMEOUT 240
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../.."
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test:${CMAKE_CURRENT_SOURCE_DIR}/../luggage_mapping/test:${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/production"
  )
endif()

ament_package()
