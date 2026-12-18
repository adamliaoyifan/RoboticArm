cmake_minimum_required(VERSION 3.16)
project(luggage_newton)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
# Mirror every source bound by luggage_newton.inputs.runtime() into the
# installed package so the bridge and the -I worker resolve code without the
# research tree or repo root on sys.path. Paths mirror the repo layout and
# must stay in lockstep with inputs.bundled_sources (test_bundle_install).
set(_bundle ${PYTHON_INSTALL_DIR}/luggage_newton/_bundle)
file(GLOB _bundle_package CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/luggage_newton/*.py)
install(FILES ${_bundle_package} DESTINATION ${_bundle}/src/luggage_newton/luggage_newton)
set(_newton_scene
  settle entry_backend drop_newton shape_roles swept_contacts edge_ccd continuity carryon
  pickup_support candidate_inputs body_balance motion_clearance motion_replay control_audit
  cell_scene drop)
foreach(source ${_newton_scene})
  install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../research/newton_scene/${source}.py
    DESTINATION ${_bundle}/research/newton_scene)
endforeach()
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/devices/live.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/devices/attachment.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/devices/pickup_island.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/devices/arm.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/devices/__init__.py
  DESTINATION ${_bundle}/research/packing_newton/devices)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/arm/kinematics.py
  DESTINATION ${_bundle}/research/packing_newton/arm)
file(GLOB _bundle_sensors CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/sensors/live*.py)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/sensors/__init__.py
    ${_bundle_sensors}
  DESTINATION ${_bundle}/research/packing_newton/sensors)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../src/elfin_moveit_config/config/joint_limits.yaml
  DESTINATION ${_bundle}/src/elfin_moveit_config/config)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../src/luggage_description/config/suction_contact_model.yaml
  DESTINATION ${_bundle}/src/luggage_description/config)
find_package(controller_manager REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
add_library(newton_arm SHARED src/control.cpp)
ament_target_dependencies(newton_arm hardware_interface pluginlib rclcpp)
pluginlib_export_plugin_description_file(hardware_interface plugin.xml)
find_package(fcl REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
pybind11_add_module(newton_distance src/mesh_distance.cpp)
target_link_libraries(newton_distance PRIVATE fcl)
install(TARGETS newton_distance LIBRARY DESTINATION ${PYTHON_INSTALL_DIR})
find_package(moveit_core REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)
add_executable(check_motion src/check_motion.cpp)
ament_target_dependencies(check_motion moveit_core urdf srdfdom)
add_executable(newton_manager src/manager.cpp)
ament_target_dependencies(newton_manager rclcpp controller_manager)
install(TARGETS newton_arm LIBRARY DESTINATION lib)
install(TARGETS newton_manager check_motion DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(newton_session test
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../..")
endif()
ament_package()
