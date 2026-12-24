cmake_minimum_required(VERSION 3.8)
project(luggage_sim_runtime)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/joint_operation_sim_driver.py
  scripts/controller_manager_probe.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(sim_runtime_pytest test
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../luggage_planning/test:${CMAKE_CURRENT_SOURCE_DIR}/../luggage_perception/test"
    TIMEOUT 180)
  foreach(suite lidar_evidence uld_scan_audit)
    ament_add_pytest_test(${suite}_pytest "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/production/test_${suite}.py"
      ENV "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1" TIMEOUT 180)
  endforeach()
endif()

ament_package()
