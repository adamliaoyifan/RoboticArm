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
  ament_add_pytest_test(sim_runtime_pytest test)
endif()

ament_package()
