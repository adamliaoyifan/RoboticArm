cmake_minimum_required(VERSION 3.8)
project(luggage_packing)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/placement_planner_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(luggage_packing_pytest test
    TIMEOUT 180
    APPEND_ENV
      PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test
      PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../luggage_planning/test
  )
endif()

ament_package()
