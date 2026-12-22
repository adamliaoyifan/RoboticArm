cmake_minimum_required(VERSION 3.8)
project(luggage_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

find_package(Eigen3 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
pybind11_add_module(_luggage_box_overlap src/box_overlap_python.cpp)
target_include_directories(_luggage_box_overlap PRIVATE include)
target_link_libraries(_luggage_box_overlap PRIVATE Eigen3::Eigen)
ament_get_python_install_dir(python_dir)
install(TARGETS _luggage_box_overlap LIBRARY DESTINATION "${python_dir}")
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

install(DIRECTORY config urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "backups" EXCLUDE
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.launch" EXCLUDE
)

# EEF / suction STLs live in luggage_gazebo/models. Install a copy so RViz can
# resolve them from luggage_description without building the Gazebo stack.
set(_gz_models "${CMAKE_CURRENT_SOURCE_DIR}/../luggage_gazebo/models")
if(EXISTS "${_gz_models}/arm_realsense/arm_realsense_v1.3.stl")
  install(DIRECTORY "${_gz_models}/arm_realsense"
    DESTINATION share/${PROJECT_NAME}/meshes)
endif()
if(EXISTS "${_gz_models}/suction_panel/collision")
  install(DIRECTORY "${_gz_models}/suction_panel/collision/"
    DESTINATION share/${PROJECT_NAME}/meshes/suction_panel)
endif()
if(EXISTS "${_gz_models}/airport_container_real/meshes/container_visual.stl")
  install(DIRECTORY "${_gz_models}/airport_container_real/meshes/"
    DESTINATION share/${PROJECT_NAME}/meshes/airport_container_real)
endif()

install(PROGRAMS
  scripts/container_tf_publisher
  scripts/scene_assets_node
  scripts/xacro_robot_with_scene_base
  scripts/zero_joint_state_publisher
  scripts/generate_sized_suitcases.py
  scripts/he1_d555_cad_seed.py
  scripts/write_handeye_layer3.py
  scripts/align_livox_to_d555.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(luggage_description_pytest test
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../.."
    TIMEOUT 180
  )
endif()

ament_package()
